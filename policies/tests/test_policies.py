"""Policy smoke tests: one training step lowers loss, inference shapes, eval end to end."""
import numpy as np
import pytest
import torch

pytest.importorskip("lerobot")

from policies.data import collate  # noqa: E402
from policies.text_encoder import HashedBowEncoder  # noqa: E402
from policies.train import add_language, build, train  # noqa: E402
from sim.record import record  # noqa: E402


@pytest.fixture(scope="module")
def tiny_ds(tmp_path_factory):
    root = tmp_path_factory.mktemp("data") / "ds"
    record("pick_place", 2, root, image_size=32, verbose=False)
    return root


@pytest.mark.parametrize("kind", ["act", "act_lang", "diffusion"])
def test_training_step_decreases_loss(tiny_ds, kind):
    torch.manual_seed(0)
    cfg, ds, policy, pre, post, enc = build(kind, [tiny_ds], augment_shift=0, text_encoder="hashed_bow",
                                            chunk_size=10)
    if kind == "act":
        assert cfg.chunk_size == 10 and cfg.temporal_ensemble_coeff is not None
    batch = pre(add_language(collate([ds[i] for i in range(0, 64, 8)]), enc))
    opt = torch.optim.Adam(policy.parameters(), 1e-3)
    policy.train()
    torch.manual_seed(1)
    l0 = policy.forward(batch)[0].item()
    for _ in range(5):
        torch.manual_seed(1)  # same VAE / diffusion noise each time so losses are comparable
        loss, _ = policy.forward(batch)
        opt.zero_grad()
        loss.backward()
        opt.step()
    torch.manual_seed(1)
    assert policy.forward(batch)[0].item() < l0


def test_act_chunk_shape(tiny_ds):
    cfg, ds, policy, pre, post, enc = build("act", [tiny_ds], augment_shift=0, chunk_size=50)
    policy.eval()
    b = pre(collate([ds[0]]))
    with torch.no_grad():
        chunk = policy.predict_action_chunk(b)
        assert chunk.shape == (1, 50, 6)
        a = post(policy.select_action(b))
    assert a.shape == (1, 6)


def test_hashed_text_encoder():
    enc = HashedBowEncoder()
    e = enc.encode(["put the red block in the green bowl and the blue block in the yellow bowl",
                    "put the blue block in the green bowl and the red block in the yellow bowl",
                    "put the red block in the green bowl and the blue block in the yellow bowl"])
    assert e.shape == (3, 256)
    assert np.allclose(e[0], e[2])
    assert not np.allclose(e[0], e[1]), "sort assignment must change the embedding"


def test_train_and_eval_end_to_end(tiny_ds, tmp_path):
    from policies.eval_sim import evaluate

    r = train("act_lang", [tiny_ds], tmp_path / "run", steps=2, batch_size=4, text_encoder="hashed_bow",
              chunk_size=10, verbose=False)
    s = evaluate(r["checkpoint"], "pick_place", episodes=2, max_steps=10, verbose=False)
    assert s["episodes"] == 2 and len(s["per_episode"]) == 2
    assert 0.0 <= s["wilson95"][0] <= s["wilson95"][1] <= 1.0


# ---- wave 2: from-scratch small CNN backbone, EE state, augmentation, strict reload -----------

def test_small_cnn_shapes():
    from policies.backbones import SmallCNN

    for stride, hw in ((8, 12), (16, 6)):
        y = SmallCNN(stride=stride)(torch.zeros(2, 3, 96, 96))
        assert y.shape[-2:] == (hw, hw)


def test_state_transform_matches_mujoco_tcp():
    from policies.state import transform_state
    from sim.envs.tabletop import TabletopEnv

    env = TabletopEnv("pick_place", render_images=False)
    env.reset(seed=2)
    s = transform_state(env.joint_state(), "joints_ee")
    assert s.shape == (9,)
    assert np.allclose(s[6:], env.tcp_pos(), atol=1e-4)
    assert transform_state(np.zeros((4, 3, 6)), "joints_ee").shape == (4, 3, 9)


def test_color_jitter_and_shift_are_shared_across_window(tiny_ds):
    from policies.data import ChunkDataset

    ds = ChunkDataset([tiny_ds], list(range(4)), [-1, 0], augment_shift=3, color_jitter=0.3,
                      state_mode="joints_ee")
    item = ds[20]
    img = item["observation.images.wrist"]
    assert img.shape[0] == 2 and 0.0 <= img.min() and img.max() <= 1.0
    assert item["observation.state"].shape == (2, 9)
    assert ds.stats()["observation.state"]["mean"].shape == (9,)
    # same aug on both frames: at an episode start the window repeats the first frame
    first = ds[int(ds.ep_start[0])]["observation.images.wrist"]
    assert torch.allclose(first[0], first[1])


@pytest.mark.parametrize("kind", ["act", "diffusion"])
def test_small_cnn_train_save_strict_reload(tiny_ds, tmp_path, kind):
    from policies.eval_sim import evaluate, load_policy

    bb = {"name": "small_cnn", "stride": 16, "width": 16}
    r = train(kind, [tiny_ds], tmp_path / kind, steps=2, batch_size=4, chunk_size=16, verbose=False,
              backbone=bb, state_mode="joints_ee", color_jitter=0.2, val_roots=[tiny_ds], val_every=1)
    assert r["final_val_loss"] is not None
    policy, pre, post, enc, meta = load_policy(r["checkpoint"])
    assert meta["backbone"] == bb and meta["state_mode"] == "joints_ee"
    assert any("backbone.net" in n for n, _ in policy.named_parameters())
    s = evaluate(r["checkpoint"], "pick_place", episodes=1, max_steps=5, verbose=False, randomize="default")
    assert s["episodes"] == 1 and s["per_episode"][0]["category"] in ("missed_grasp", "dropped", "wrong_object")


# ---- wave 3: ImageNet ResNet-18 and the real MiniLM text encoder ------------------------------

def _installed(kind):
    from policies.pretrained import check

    return check()[kind] is not None


@pytest.mark.skipif(not _installed("resnet18"), reason="ImageNet ResNet-18 not installed (policies.pretrained)")
def test_pretrained_backbone_loads_imagenet_weights(tiny_ds):
    import torchvision

    cfg, ds, policy, pre, post, enc = build("act", [tiny_ds], augment_shift=0, chunk_size=10, pretrained=True)
    ref = torchvision.models.resnet18(weights="ResNet18_Weights.IMAGENET1K_V1").state_dict()
    got = policy.model.backbone.state_dict()
    assert torch.equal(got["conv1.weight"], ref["conv1.weight"])
    assert torch.equal(got["layer4.1.bn2.running_var"], ref["layer4.1.bn2.running_var"])
    # images are normalised with ImageNet statistics, not the dataset's
    b = pre(collate([ds[0]]))
    raw = ds[0][ds.camera_keys[0]]
    expect = (raw[0] - 0.485) / 0.229
    assert torch.allclose(b[ds.camera_keys[0]][0, 0], expect, atol=1e-5)


def test_pretrained_rejects_custom_backbone(tiny_ds):
    with pytest.raises(ValueError):
        build("act", [tiny_ds], augment_shift=0, chunk_size=10, pretrained=True,
              backbone={"name": "small_cnn", "stride": 16})


@pytest.mark.skipif(not _installed("resnet18"), reason="ImageNet ResNet-18 not installed (policies.pretrained)")
def test_pretrained_checkpoint_reloads_strictly(tiny_ds, tmp_path):
    from policies.eval_sim import load_policy

    r = train("act", [tiny_ds], tmp_path / "run", steps=1, batch_size=4, chunk_size=10, verbose=False,
              pretrained=True)
    policy, pre, post, enc, meta = load_policy(r["checkpoint"])
    assert meta["pretrained_backbone"] is True


@pytest.mark.skipif(not _installed("minilm"), reason="MiniLM not installed (policies.pretrained)")
def test_minilm_has_semantics():
    from policies.text_encoder import get_text_encoder

    enc = get_text_encoder("minilm")
    assert not enc.is_stub and enc.dim == 384
    e = enc.encode(["put the red block in the bowl", "place the red cube inside the bowl",
                    "stack the blue block on the green block"])
    assert e[0] @ e[1] > e[0] @ e[2] + 0.1, "a paraphrase must be closer than a different instruction"


@pytest.mark.skipif(not _installed("resnet18"), reason="ImageNet ResNet-18 not installed (policies.pretrained)")
def test_resnet18_layer3_keeps_imagenet_weights_and_reloads(tiny_ds, tmp_path):
    import torchvision

    from policies.eval_sim import load_policy

    cfg, ds, policy, pre, post, enc = build("act", [tiny_ds], augment_shift=0, chunk_size=10, pretrained=True,
                                            backbone={"name": "resnet18_layer3"}, lr_backbone=1e-5)
    ref = torchvision.models.resnet18(weights="ResNet18_Weights.IMAGENET1K_V1").state_dict()
    assert torch.equal(policy.model.backbone.body[6][1].conv2.weight, ref["layer3.1.conv2.weight"])
    groups = cfg.get_optimizer_preset().build(policy.get_optim_params()).param_groups
    assert sorted(g["lr"] for g in groups) == [1e-5, 1e-4]
    r = train("act", [tiny_ds], tmp_path / "run", steps=1, batch_size=4, chunk_size=10, verbose=False,
              pretrained=True, backbone={"name": "resnet18_layer3"})
    policy2, *_ = load_policy(r["checkpoint"])  # strict load re-applies the truncation
    x = torch.zeros(1, 3, 32, 32)
    assert policy2.model.backbone(x)["feature_map"].shape[1] == 256


def test_device_options_and_cuda_checkpoint_loads_on_cpu(tiny_ds, tmp_path):
    """GPU path (Colab notebook): --device/--num-workers train, and a checkpoint saved with
    device=cuda (config + device processor) must still evaluate on a CPU-only machine."""
    import json

    from policies.eval_sim import evaluate, load_policy

    r = train("act", [tiny_ds], tmp_path / "run", steps=2, chunk_size=10, verbose=False, save_every=10_000,
              device="auto", num_workers=2, amp=True)
    assert r["device"] == ("cuda" if torch.cuda.is_available() else "cpu") and r["num_workers"] == 2
    ckpt = tmp_path / "run" / "pretrained_model"
    for f in ckpt.glob("*.json"):  # pretend this checkpoint came off a GPU (no-op if it did)
        f.write_text(f.read_text().replace('"cpu"', '"cuda"'))
    # config.json and the preprocessor's device step both name the GPU now
    assert sum('"cuda"' in f.read_text() for f in ckpt.glob("*.json")) >= 2
    assert json.loads((ckpt / "config.json").read_text())["device"] == "cuda"
    policy, *_ = load_policy(ckpt, "cpu")
    assert next(policy.parameters()).device.type == "cpu"
    s = evaluate(ckpt, "pick_place", episodes=1, max_steps=5, verbose=False, device="cpu")
    assert s["episodes"] == 1


@pytest.mark.skipif(not torch.cuda.is_available(), reason="needs a CUDA GPU")
def test_cuda_train_and_eval(tiny_ds, tmp_path):
    from policies.eval_sim import evaluate

    r = train("act", [tiny_ds], tmp_path / "run", steps=3, chunk_size=10, verbose=False, device="cuda", amp=True)
    assert r["device"] == "cuda"
    s = evaluate(r["checkpoint"], "pick_place", episodes=1, max_steps=5, verbose=False, device="cuda")
    assert s["episodes"] == 1

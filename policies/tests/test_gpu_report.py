"""policies.gpu_report: shard merge, paired McNemar, and the committed CPU baselines it compares to."""
import json

import pytest

from policies.gpu_report import CPU_REFERENCE, WAVE3, load_runs, mcnemar_exact, merge_shards, report


def _shard(path, seeds, ok):
    eps = [{"seed": s, "success": s in ok} for s in seeds]
    path.write_text(json.dumps({"checkpoint": "c", "task": "pick_place", "randomize": "default",
                                "instructions": "train", "per_episode": eps, "seconds": 1.0}))


def test_committed_cpu_baselines_match_status():
    runs = load_runs(WAVE3)
    got = {k: sum(e["success"] for e in v["per_episode"]) for k, v in runs.items()}
    assert got == {"C1_scratch_6k": 3, "P1_imagenet_6k": 6, "P2_imagenet_lrbb1e-5_6k": 3,
                   "P3_imagenet_layer3_6k": 4}
    assert all(len(v["per_episode"]) == 40 for v in runs.values())


def test_merge_rejects_duplicate_seeds(tmp_path):
    _shard(tmp_path / "r.s900000.json", range(900000, 900010), set())
    _shard(tmp_path / "r.s900005.json", range(900005, 900015), set())
    with pytest.raises(ValueError):
        merge_shards(list(tmp_path.glob("*.json")))


def test_mcnemar_exact_known_values():
    a = {i: True for i in range(10)}
    b = {i: False for i in range(10)}
    assert mcnemar_exact(a, b)["p_two_sided"] == pytest.approx(2 / 2 ** 10)
    assert mcnemar_exact(a, a)["p_two_sided"] == 1.0
    c = {0: True, 1: False}
    d = {0: False, 1: True}
    assert mcnemar_exact(c, d)["p_two_sided"] == 1.0


def test_report_pairs_on_first_40_seeds(tmp_path):
    ref = {e["seed"] for e in load_runs(WAVE3)[CPU_REFERENCE]["per_episode"] if e["success"]}
    _shard(tmp_path / "G.s900000.json", range(900000, 900050), ref | {900001, 900045})
    _shard(tmp_path / "G.s900050.json", range(900050, 900100), {900060})
    md, data = report(tmp_path)
    g = data["G"]
    assert g["all"]["n"] == 100 and g["all"]["successes"] == len(ref) + 3 - (900001 in ref)
    assert g["first40"]["n"] == 40
    assert g["mcnemar_vs_cpu_best"]["b_only"] == 0
    assert "| G |" in md

"""Merge sharded sim evals and compare GPU runs with the CPU baselines (wave 4, Colab GPU).

    python -m policies.gpu_report --evals <W>/evals --out <W>/REPORT.md

Each run's eval is split into shards (`<run>.s<seed0>.json`, written by `policies.eval_sim --out`)
so several MuJoCo processes can run at once. This merges them per run and reports

* the success rate on all evaluated held-out layouts, with a Wilson 95 % interval, and
* the rate on the first 40 seeds (900000-900039), which are exactly the 40 layouts wave 2 and 3 used,
  with an exact McNemar test against the best CPU run (wave-3 P1, ImageNet ResNet-18, 6/40), paired
  per seed.

The CPU baselines are the committed wave-3 evals in `policies/results/wave3/`.
"""
from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path

from sim.metrics import wilson_interval
from sim.record import EVAL_SEED_BASE

WAVE3 = Path(__file__).parent / "results" / "wave3"
PAIRED_N = 40  # the wave-2/3 eval set: seeds EVAL_SEED_BASE .. EVAL_SEED_BASE + 39
CPU_REFERENCE = "P1_imagenet_6k"
SHARD_RE = re.compile(r"^(?P<run>.+)\.s(?P<seed0>\d+)\.json$")


def merge_shards(paths: list[Path]) -> dict:
    """Concatenate per-episode results of several shards of the same run (duplicate seeds rejected)."""
    eps, seconds, meta = [], 0.0, None
    for p in sorted(paths):
        d = json.loads(p.read_text())
        meta = meta or {k: d[k] for k in ("checkpoint", "task", "randomize", "instructions")}
        eps += d["per_episode"]
        seconds += d.get("seconds", 0.0)
    seeds = [e["seed"] for e in eps]
    if len(seeds) != len(set(seeds)):
        raise ValueError(f"duplicate seeds across shards: {[str(p) for p in paths]}")
    eps.sort(key=lambda e: e["seed"])
    return {**(meta or {}), "per_episode": eps, "seconds": seconds}


def rate(eps: list[dict]) -> dict:
    n, k = len(eps), sum(bool(e["success"]) for e in eps)
    lo, hi = wilson_interval(k, n) if n else (0.0, 0.0)
    return {"n": n, "successes": k, "rate": k / n if n else 0.0, "wilson95": [lo, hi]}


def mcnemar_exact(a: dict[int, bool], b: dict[int, bool]) -> dict:
    """Two-sided exact McNemar on the seeds both runs evaluated. b10 = a ok & b fail, b01 = the reverse."""
    common = sorted(set(a) & set(b))
    b10 = sum(a[s] and not b[s] for s in common)
    b01 = sum(b[s] and not a[s] for s in common)
    m = b10 + b01
    if m == 0:
        p = 1.0
    else:
        tail = sum(math.comb(m, i) for i in range(0, min(b10, b01) + 1)) / 2 ** m
        p = min(1.0, 2 * tail)
    return {"n_common": len(common), "a_only": b10, "b_only": b01, "p_two_sided": p}


def paired(eps: list[dict], n: int = PAIRED_N) -> list[dict]:
    return [e for e in eps if EVAL_SEED_BASE <= e["seed"] < EVAL_SEED_BASE + n]


def load_runs(evals_dir: Path) -> dict[str, dict]:
    groups: dict[str, list[Path]] = {}
    for p in evals_dir.glob("*.json"):
        m = SHARD_RE.match(p.name)
        name = m.group("run") if m else p.stem
        groups.setdefault(name, []).append(p)
    return {name: merge_shards(paths) for name, paths in sorted(groups.items())}


def load_meta(run_dir: Path | None) -> dict:
    if run_dir is None:
        return {}
    f = run_dir / "pretrained_model" / "vla_arm_meta.json"
    return json.loads(f.read_text()) if f.exists() else {}


def fmt(r: dict) -> str:
    lo, hi = r["wilson95"]
    return f"{r['successes']}/{r['n']} ({100 * r['rate']:.0f} %, CI {100 * lo:.0f}-{100 * hi:.0f})"


def report(evals_dir: Path, runs_dir: Path | None = None) -> tuple[str, dict]:
    gpu = load_runs(evals_dir)
    cpu = load_runs(WAVE3)
    ref = {e["seed"]: bool(e["success"]) for e in cpu[CPU_REFERENCE]["per_episode"]}
    rows, data = [], {}
    for name, d in gpu.items():
        eps = d["per_episode"]
        meta = load_meta(runs_dir / name if runs_dir else None)
        mine = {e["seed"]: bool(e["success"]) for e in paired(eps)}
        r_all, r_40 = rate(eps), rate(paired(eps))
        mc = mcnemar_exact(mine, ref)
        data[name] = {"all": r_all, "first40": r_40, "mcnemar_vs_cpu_best": mc,
                      "steps": meta.get("total_steps"), "batch_size": meta.get("batch_size"),
                      "image_size": meta.get("image_size"), "train_minutes": (meta.get("train_seconds") or 0) / 60,
                      "device_name": meta.get("device_name"), "n_datasets": len(meta.get("datasets", []))}
        rows.append(f"| {name} | {meta.get('total_steps', '?')} | {meta.get('batch_size', '?')} | "
                    f"{meta.get('image_size', '?')} | {fmt(r_all)} | {fmt(r_40)} | "
                    f"+{mc['a_only']} / -{mc['b_only']}, p = {mc['p_two_sided']:.3f} |")
    cpu_rows = [f"| {name} (CPU, wave 3) | 6000 | 16 | 96 | - | {fmt(rate(paired(d['per_episode'])))} | - |"
                for name, d in cpu.items()]
    md = "\n".join([
        "| run | steps | batch | px | held-out success (all seeds) | first 40 seeds (= wave-3 set) | "
        f"vs {CPU_REFERENCE} on those 40 (exact McNemar) |",
        "|---|---|---|---|---|---|---|", *rows, *cpu_rows])
    return md, data


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--evals", type=Path, required=True)
    ap.add_argument("--runs", type=Path, default=None, help="run dirs (for steps/batch/image size)")
    ap.add_argument("--out", type=Path, default=None)
    a = ap.parse_args(argv)
    md, data = report(a.evals, a.runs)
    print(md)
    if a.out:
        a.out.write_text(md + "\n")
        a.out.with_suffix(".json").write_text(json.dumps(data, indent=2))


if __name__ == "__main__":
    main()

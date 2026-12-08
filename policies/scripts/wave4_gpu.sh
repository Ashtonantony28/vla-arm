#!/bin/bash
# Wave 4: the scaled GPU run (Colab). Wave 3 concluded the next lever is compute, not weights; this
# tests that with one variable per run, every run evaluated on 200 held-out DR layouts whose first 40
# are the wave-2/3 set (paired comparison with the CPU baselines in policies/results/wave3/).
#
#   G0   wave-3 CPU recipe, run on the GPU: 100 demos, 96 px, batch 16, 6k steps   (stack sanity check)
#   G1   compute only: same 100 demos and 96 px, batch 64, 50k steps
#   G2s* data + resolution + compute: 300 demos, 128 px, batch 64, 50k steps, seeds 0/1/2
# All: ACT small, ImageNet ResNet-18, domain randomisation, joint state.
#
# Idempotent: a finished step (dataset with a summary, run with train_meta.json, eval shard JSON) is
# skipped, so after a Colab disconnect just run it again. Every run is capped by RUN_MIN minutes.
# Usage (repo root): W=/content/drive/MyDrive/vla-arm-wave4 policies/scripts/wave4_gpu.sh
# Env: W output root (checkpoints, evals, logs), D dataset root (local disk), RUNS, STEPS, RUN_MIN,
#      EVAL_EPISODES, EVAL_PROCS, REC_PROCS, P (python).
set -u
REPO=$(cd "$(dirname "$0")/../.." && pwd)
cd "$REPO"
export MUJOCO_GL=${MUJOCO_GL:-egl} PYTHONPATH=$REPO
P=${P:-python}
W=${W:-$REPO/outputs/wave4}
D=${D:-$REPO/outputs/wave4/datasets}
RUNS=${RUNS:-"G0 G2s0 G1 G2s1 G2s2"}   # most informative first
STEPS=${STEPS:-50000}
RUN_MIN=${RUN_MIN:-90}
EVAL_EPISODES=${EVAL_EPISODES:-200}
EVAL_PROCS=${EVAL_PROCS:-4}
REC_PROCS=${REC_PROCS:-4}
NW=${NW:-4}
DEVICE=${DEVICE:-cuda}
SMOKE=${SMOKE:-0}   # 1 = 2 episodes per dataset at 32 px, 20 steps, 4 eval episodes: checks the pipeline in minutes
if [ "$SMOKE" = 1 ]; then
  W=$W/smoke; D=$D/smoke; STEPS=20; EVAL_EPISODES=4; EVAL_PROCS=2; RUNS=${SMOKE_RUNS:-"G0 G2s0"}
fi
mkdir -p "$W/runs" "$W/evals" "$W/logs" "$D"
log() { echo "[wave4 $(date +%T)] $*"; }

# ---- datasets: name seed0 episodes px ------------------------------------------------------------
# 96 px sets use exactly the wave-2/3 seeds (sim/README.md); the 128 px sets reuse them and add 200.
DATASETS="
pick_place_dr_a 0 50 96
pick_place_dr_b 1000 50 96
pick_place_dr_val 950000 10 96
pick_place_dr128_a 0 50 128
pick_place_dr128_b 1000 50 128
pick_place_dr128_c0 2000 50 128
pick_place_dr128_c1 2050 50 128
pick_place_dr128_c2 2100 50 128
pick_place_dr128_c3 2150 50 128
pick_place_dr128_val 950000 10 128"
record_all() {
  # no pipe into the loop: a piped `while` runs in a subshell, and `wait` below could not see its jobs
  while read -r name seed0 n px; do
    [ -z "$name" ] && continue
    [ "$SMOKE" = 1 ] && { n=2; px=32; }
    [ -f "$D/vla_arm_sim_$name/meta/sim_record_summary.json" ] && continue
    while [ "$(jobs -rp | wc -l)" -ge "$REC_PROCS" ]; do sleep 2; done
    log "record $name (seeds $seed0+$n, ${px}px)"
    OMP_NUM_THREADS=1 $P -m sim.record --task pick_place --episodes "$n" --seed0 "$seed0" --image-size "$px" \
        --randomize default --root "$D" --name-suffix "${name#pick_place}" --overwrite \
        > "$W/logs/record_$name.log" 2>&1 &
  done <<< "$DATASETS"
  wait
  missing=0
  while read -r name _; do
    [ -z "$name" ] && continue
    [ -f "$D/vla_arm_sim_$name/meta/sim_record_summary.json" ] || { log "record $name FAILED:"; tail -5 "$W/logs/record_$name.log"; missing=1; }
  done <<< "$DATASETS"
  [ "$missing" = 0 ] || { log "dataset recording failed; stopping before any training"; exit 1; }
}
ds() { for n in "$@"; do printf '%s ' "$D/vla_arm_sim_pick_place_$n"; done; }
DS96="$(ds dr_a dr_b)"; VAL96="$(ds dr_val)"
DS128="$(ds dr128_a dr128_b dr128_c0 dr128_c1 dr128_c2 dr128_c3)"; VAL128="$(ds dr128_val)"

train_run() {  # name train-args...
  name=$1; shift
  if [ -f "$W/runs/$name/train_meta.json" ]; then log "skip train $name (done)"; return; fi
  log "train $name: $*"
  rm -rf "$W/runs/$name"
  $P -m policies.train --policy act --pretrained-backbone --device "$DEVICE" --num-workers "$NW" \
      --val-every 2500 --save-every 5000 --log-every 100 --time-limit-min "$RUN_MIN" "$@" \
      --out "$W/runs/$name" > "$W/logs/$name.train.log" 2>&1 || { log "train $name FAILED"; tail -20 "$W/logs/$name.train.log"; return 1; }
  tail -1 "$W/logs/$name.train.log"
}
eval_run() {  # name  -> EVAL_PROCS shards over seeds 900000 .. 900000+EVAL_EPISODES-1
  name=$1; per=$(( (EVAL_EPISODES + EVAL_PROCS - 1) / EVAL_PROCS ))
  for ((k = 0; k < EVAL_PROCS; k++)); do
    s0=$(( 900000 + k * per )); n=$(( EVAL_EPISODES - k * per < per ? EVAL_EPISODES - k * per : per ))
    [ "$n" -le 0 ] && continue
    out="$W/evals/$name.s$s0.json"
    [ -f "$out" ] && continue
    OMP_NUM_THREADS=1 $P -m policies.eval_sim --checkpoint "$W/runs/$name/pretrained_model" --task pick_place \
        --episodes "$n" --seed0 "$s0" --randomize default --threads 1 --device "$DEVICE" --out "$out" \
        > "$W/logs/$name.eval.s$s0.log" 2>&1 &
  done
  wait
  $P -m policies.gpu_report --evals "$W/evals" --runs "$W/runs" --out "$W/REPORT.md" | grep -E "^\| ($name|run) "
}

nvidia-smi --query-gpu=name,memory.total --format=csv,noheader || true
log "recording datasets into $D"
record_all
for name in $RUNS; do
  case $name in
    G0)  train_run G0 --datasets $DS96 --val-datasets $VAL96 --batch-size 16 --steps $([ "$SMOKE" = 1 ] && echo 20 || echo 6000) ;;
    G1)  train_run G1 --datasets $DS96 --val-datasets $VAL96 --batch-size 64 --steps "$STEPS" ;;
    G2s*) train_run "$name" --datasets $DS128 --val-datasets $VAL128 --batch-size 64 --steps "$STEPS" \
              --seed "${name#G2s}" ;;
    *) log "unknown run $name"; continue ;;
  esac
  rc=$?
  # evaluate in the background (MuJoCo is mostly CPU) while the next run trains
  [ "$rc" = 0 ] && { eval_run "$name" & }
done
wait
$P -m policies.gpu_report --evals "$W/evals" --runs "$W/runs" --out "$W/REPORT.md"
log "done; report in $W/REPORT.md"

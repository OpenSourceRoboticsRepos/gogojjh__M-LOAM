#!/bin/bash
# Host-side timing benchmark (run from the host, not in the container): per-variant containers (--cpus=3), uptime before/after, gate 1-min load <= 4.
S=${1:?usage: rerun_timing.sh <data dir with kitti/04.bag>}
IMG=osrr/gogojjh__m-loam:demo
REPS=${REPS:-"1 2"}
gate() {
  for i in $(seq 1 120); do
    l=$(cut -d' ' -f1 /proc/loadavg)
    awk -v l=$l 'BEGIN{exit !(l<=4.0)}' && return 0
    echo "[rerun] waiting, load $l > 4"; sleep 15
  done
  echo "[rerun] load never dropped <= 4, abort"; exit 1
}
for rep in $REPS; do
  R=$S/results_idle_r$rep; mkdir -p $R
  if [ $((rep % 2)) -eq 1 ]; then ORDER="wo_gf:1.0 gd_float:0.2 gd_fix:0.2 rnd:0.2 fps:0.2 aloam"
  else ORDER="aloam fps:0.2 rnd:0.2 gd_fix:0.2 gd_float:0.2 wo_gf:1.0"; fi
  for v in $ORDER; do
    gate
    echo "[rerun] rep $rep $v BEFORE: $(uptime)"
    if [ $v = aloam ]; then M=" "; B=aloam; else M=$v; B=""; fi
    docker run --rm --name osrr_mloam_rerun --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
      -e ROS_DOMAIN_ID=62 -e ROS_MASTER_PORT=11762 -e METHODS="$M" -e BASELINES="$B" \
      -v $S:/data -v $R:/results $IMG > $R/run_${v%%:*}.log 2>&1
    echo "[rerun] rep $rep $v rc=$? AFTER: $(uptime)"
    grep -E '^\[demo\] (host load|.*done in|  mapping drop)' $R/run_${v%%:*}.log
  done
  docker run --rm --name osrr_mloam_rerun --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v $R:/results $IMG \
    python /opt/demo/eval_gf.py /results wo_gf:1.0 gd_float:0.2 gd_fix:0.2 rnd:0.2 fps:0.2 aloam | tee $R/eval.log
done

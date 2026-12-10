#!/bin/bash
# Headless M-LOAM-gf demo (ICRA 2021, greedy-based feature selection).
# 1. prepares KITTI odometry seq 04 as a bag (prepare_kitti04.sh)
# 2. for each mapping feature-selection setting runs the repo's launch
#    mloam_realvehicle_kitti.launch (odometry + keyframe mapping) and plays the bag
# 3. runs the A-LOAM baseline on the same bag, then evaluates ATE / relative length error
#    against the GT and the mapping latency (eval_gf.py).
# Env: METHODS (method:ratio list), BASELINES (aloam or empty), PLAY_RATE, ROS_MASTER_PORT, DATA, RESULTS
set -o pipefail
source /opt/ros/melodic/setup.bash
source /root/catkin_ws/devel/setup.bash
export DATA=${DATA:-/data}
RESULTS=${RESULTS:-/results}
METHODS=${METHODS:-"wo_gf:1.0 gd_float:0.2 gd_fix:0.2 rnd:0.2 fps:0.2"}
BASELINES=${BASELINES-aloam}
PLAY_RATE=${PLAY_RATE:-0.5}   # paper: "run the rosbag at a low frequency to ensure no data loss"
PORT=${ROS_MASTER_PORT:-11519}
export ROS_MASTER_URI=http://localhost:$PORT
export ROS_HOME=$RESULTS/ros_home
mkdir -p $RESULTS $ROS_HOME

roscore -p $PORT > $RESULTS/roscore.log 2>&1 &
ROSCORE_PID=$!
cleanup() { kill -INT $ROSCORE_PID 2>/dev/null; wait $ROSCORE_PID 2>/dev/null; }
trap cleanup EXIT
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

/opt/demo/prepare_kitti04.sh || { echo "[demo] RESULT: FAIL (data preparation)"; exit 1; }
BAG=$DATA/kitti/04.bag

echo "[demo] host load: $(cat /proc/loadavg)  nproc: $(nproc)"
for m in $METHODS; do
  meth=${m%%:*}; ratio=${m##*:}
  tag=${meth}_${ratio}
  out=$RESULTS/$tag/
  mkdir -p $out/traj $out/time $out/others
  echo "[demo] === mapping feature selection: gf_method=$meth gf_ratio_ini=$ratio ==="
  roslaunch mloam mloam_realvehicle_kitti.launch \
      config_file:=/opt/demo/config_kitti_demo.yaml \
      bag_file_use:=false result_save:=true output_path:=$out \
      with_ua:=true gf_method:=$meth gf_ratio_ini:=$ratio > $out/launch.log 2>&1 &
  LPID=$!
  sleep 5
  t0=$(date +%s)
  rosbag play --clock -q -r $PLAY_RATE -d 2 $BAG > $out/rosbag.log 2>&1
  sleep 5   # let the mapper finish the last queued frames
  kill -INT $LPID; wait $LPID
  echo "[demo] $tag done in $(( $(date +%s) - t0 )) s; load: $(cut -d' ' -f1-3 /proc/loadavg)"
  grep -h "drop frame" $out/launch.log | sed 's/\x1b\[[0-9;]*m//g' | sed "s/^/[demo]   /"
done

for b in $BASELINES; do   # currently: aloam
  out=$RESULTS/$b/; mkdir -p $out/traj
  echo "[demo] === baseline: A-LOAM (HDL-64 settings, 5 Hz mapping) ==="
  roslaunch /opt/demo/aloam_kitti.launch > $out/launch.log 2>&1 &
  LPID=$!
  python /opt/demo/record_odom.py /aft_mapped_to_init $out/traj/stamped_aloam_map_estimate.txt > $out/record.log 2>&1 &
  RPID=$!
  sleep 5
  t0=$(date +%s)
  rosbag play --clock -q -r $PLAY_RATE -d 2 $BAG > $out/rosbag.log 2>&1
  sleep 5
  kill -INT $RPID $LPID; wait $RPID $LPID
  echo "[demo] $b done in $(( $(date +%s) - t0 )) s; load: $(cut -d' ' -f1-3 /proc/loadavg)"
done

python /opt/demo/eval_gf.py $RESULTS $METHODS $BASELINES

# CLAUDE.md

## What this is

M-LOAM (branch `mloam_gf`): multi-LiDAR odometry and mapping with online extrinsic
calibration (Jiao et al., T-RO 2021), extended with the **greedy-based good-feature
selection** of "Greedy-Based Feature Selection for Efficient LiDAR SLAM" (Jiao et al.,
ICRA 2021), called M-LOAM-gf. ROS 1 (Kinetic/Melodic), C++14, PCL, Ceres, Eigen, glog/gflags, OpenMP.

## Layout

- `estimator/` — catkin package `mloam` (the system)
  - `src/featureExtract`, `src/lidarTracker`, `src/estimator` — scan-to-scan odometry (sliding window, Ceres), extrinsic calibration
  - `src/lidarMapper/lidar_mapper_keyframe.cpp` — keyframe mapping (5 Hz). The ICRA paper lives here:
    flag `-gf_method` = `wo_gf` (full set, "M-LOAM-full"), `gd_float` (stochastic greedy + degeneracy-adaptive
    ratio, "M-LOAM-gf"), `gd_fix` (greedy, fixed ratio), `rnd` (random, "M-LOAM-rnd"), `fps` (farthest point sampling);
    `-gf_ratio_ini` = selected fraction (paper: 0.2, 0.8 when `logdet(H) <= map_deg_thre`=42).
  - `src/lidarMapper/associate_uct.hpp` — `goodFeatureMatching` (data association + feature selection)
  - `src/rosNode*.cpp` — odometry front-ends per platform (SR, RHD, RV Hercules/Oxford/KITTI)
  - `src/kittiHelper.cpp` — converts a KITTI odometry sequence to a rosbag (`/velodyne_points`, `/odometry_gt`)
  - `config/*.yaml`, `launch/*.launch` — per-platform settings; `script/run_mloam.py`, `*_main.sh` batch tests
- `mloam_common/libs`, `mloam_msgs`, `mloam_pcl` — helper catkin packages required by `mloam`
- `mloam_loop`, `mloam_test` — loop closure / tests (extra deps: libpointmatcher, g2o); not needed for the paper
- `docker/Dockerfile` (upstream) — broken (parse error), kept untouched

## Build (native)

Ubuntu 18.04 + ROS Melodic, `apt install libceres-dev libgoogle-glog-dev libgflags-dev libomp-dev`, then
`catkin build mloam_common mloam_msgs mloam_pcl mloam`.

## Run

Results are written when nodes receive SIGINT, into `output_path/{traj,time,others}/` (dirs must exist):
```
roslaunch mloam mloam_realvehicle_kitti.launch bag_file:=04.bag result_save:=true output_path:=/out/ \
    gf_method:=gd_float gf_ratio_ini:=0.2
```
Trajectories are TUM format (`traj/stamped_mloam_map_estimate_<method>_<ratio>.txt`, `traj/stamped_groundtruth.txt`),
mapping timings in `time/time_mloam_mapping_<method>_<ratio>.txt` (rows: N, mean ms, std ms for feature matching,
solver, whole mapping step).

## Docker (replication)

- `docker/Dockerfile.demo` — ROS Melodic perception image, apt Ceres 1.13, builds the 4 needed packages plus the
  A-LOAM baseline (HKUST-Aerial-Robotics/A-LOAM @ e51f88c) (CPU only).
- `docker/demo/prepare_kitti04.sh` — downloads KITTI raw 2011_09_30_drive_0016 (= odometry seq 04, 1.1 GB) + GT poses
  from the public KITTI S3 mirror and writes `04.bag` with the repo's `kittiHelper`.
- `docker/demo/run_demo.sh` — runs odometry + mapping on the bag for `wo_gf:1.0 gd_float:0.2 gd_fix:0.2 rnd:0.2 fps:0.2`
  (env `METHODS`, `PLAY_RATE`, `ROS_MASTER_PORT`), then the A-LOAM baseline (`BASELINES=aloam`, `aloam_kitti.launch`,
  trajectory recorded by `record_odom.py`), then `eval_gf.py` (ATE RMSE after SE(3) alignment, relative length error,
  mapping latency, log det of the selected-feature information matrix) and prints `[demo] RESULT: PASS|FAIL`
  (PASS = every run produced a trajectory with ATE < 5 m).
- `docker/demo/config_kitti_demo.yaml` — upstream KITTI config + `map_deg_thre: 42` (paper's lambda_th).

```
docker build --progress=plain -t osrr/gogojjh__m-loam:demo -f docker/Dockerfile.demo .
docker run --rm --name osrr_mloam -e ROS_DOMAIN_ID=219 -v $PWD/kitti_cache:/data -v $PWD/results:/results osrr/gogojjh__m-loam:demo
```

---
venue: ICRA
year: 2021
repo: gogojjh__M-LOAM
url: https://github.com/gogojjh/M-LOAM
commit: 253d56f
paper: Greedy-Based Feature Selection for Efficient LiDAR SLAM
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: "Dockerfile broken (docker/Dockerfile: parse error, missing \"\\\" continuations and $(ROS_DISTRO); it also never builds the workspace)"
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/{run_demo.sh,rerun_timing.sh,prepare_kitti04.sh,eval_gf.py,record_odom.py,config_kitti_demo.yaml,kitti_helper_demo.launch,aloam_kitti.launch}
base_image: ros:melodic-perception-bionic
gpu_required: "no"
data: downloaded KITTI raw 2011_09_30_drive_0016_sync (= KITTI odometry seq 04, 271 scans, 1.13 GB) + data_odometry_poses/calib (1.9 MB) from the public KITTI S3 mirror; converted to a 1.2 GB bag with the repo's kittiHelper
demo: M-LOAM odometry + keyframe mapping on KITTI seq 04 with mapping feature selection wo_gf (full), gd_float 0.2 (M-LOAM-gf), gd_fix 0.2, rnd 0.2, fps 0.2, plus A-LOAM baseline; ATE, relative length error, mapping latency, log det of the selected-feature information matrix; docker/demo/rerun_timing.sh repeats each variant in its own --cpus=3 container on an idle host for timing
run_command: "docker build --progress=plain -t osrr/gogojjh__m-loam:demo -f docker/Dockerfile.demo . && docker run --rm --name osrr_mloam -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=219 -v <cache>:/data -v <results>:/results osrr/gogojjh__m-loam:demo; timing: REPS=\"1 2\" docker/demo/rerun_timing.sh <cache>"
result: partial
result_detail: "KITTI 04 (390 m), idle-host rerun (load <1, --cpus=3, 2 reps x 6 variants, 0 dropped frames): gf cuts solver time 3.5-3.9 -> 1.6 ms but data association 13 -> 31 ms, so whole mapping 68 -> 97 ms (x1.42 both reps; paper: 128 -> 115 RHD, 230 -> 149 OR); ATE full 0.351 m, gf 0.289/0.292 m; speed-up not reproduced, load was not the cause"
fixes: upstream Dockerfile unparseable -> new Dockerfile.demo with apt Ceres 1.13/PCL 1.8.1 and only the 4 needed packages (mloam_loop/mloam_test skipped); map_deg_thre (paper lambda_th=42) missing from KITTI config -> demo config copy; KITTI odometry velodyne (80 GB) replaced by raw drive 0016 renamed to odometry layout; output dirs traj/time/others must pre-exist; bag played at 0.5x (1.0x drops odometry frames on the loaded host and inflates ATE to 1.2-3.4 m); A-LOAM log parser for interleaved stdout; rerun (image rebuilt unchanged) adds a per-variant timing script with a load gate
image_size: 2.55 GB
build_minutes: 4
work_minutes: 90
date: "2026-12-10"
---

## Summary

M-LOAM (branch `mloam_gf`) contains the ICRA 2021 greedy-based good-feature selection as the
`-gf_method` / `-gf_ratio_ini` options of the keyframe mapper (`lidar_mapper_keyframe`). It was
built in a ROS Melodic container (CPU only) and run headless on KITTI odometry sequence 04,
obtained without an account as KITTI raw drive 2011_09_30_drive_0016 and converted to a bag by the
repository's own `kittiHelper`. The demo runs the complete odometry + mapping pipeline once per
feature-selection setting: full set (M-LOAM-full), stochastic greedy with the degeneracy-adaptive ratio
(M-LOAM-gf, `gd_float` 0.2), greedy with a fixed ratio, random (M-LOAM-rnd) and farthest point sampling,
plus the open-source A-LOAM baseline used in the paper. It then evaluates every trajectory against the GT.
All runs track the 390 m sequence with about 0.3-0.4 m ATE. Feature selection cuts the Ceres solver time
2.6x, but on this CPU and data the greedy selection makes data association about 2x slower, so the
total mapping latency goes up, not down as in the paper's Table III. A rerun on an idle host (2026-12-10, load
below 1, `--cpus=3`, two repetitions per variant) confirmed this: gf mapping takes 97 ms per frame against 68 ms
for the full set (x1.42 in both repetitions). Host load was not the cause, so the result stays `partial`: accuracy
and the solver-time cut are reproduced, the end-to-end latency reduction is not.

## Repository

- `estimator/` (catkin package `mloam`): odometry front-ends (`rosNodeRV*.cpp`), sliding-window
  estimator, keyframe mapper with feature selection (`src/lidarMapper/lidar_mapper_keyframe.cpp`,
  `associate_uct.hpp::goodFeatureMatching`), `kittiHelper`, configs and launch files; `script/run_mloam.py` and
  `*_main.sh` are the authors' batch scripts (paths are hard-coded to the authors' machines).
- `mloam_common/libs`, `mloam_msgs`, `mloam_pcl`: required helper packages. `mloam_loop` and `mloam_test`
  need libpointmatcher and g2o. The paper does not use them, so they are not built.
- Paper datasets (RHD handheld 2x VLP-16, Oxford RobotCar OR01-05) are on the authors' Google Drive. KITTI is
  not used in the paper, but the repository ships a KITTI config, launch file and converter, so KITTI 04 was used
  as the small public sample suggested by the task.

## Steps

1. Read README, launch/config files and the mapper source. The options are `gf_method` = `wo_gf | gd_float |
   gd_fix | rnd | fps` and `gf_ratio_ini`. `gd_float` uses `gf_ratio_ini` when log det H > `map_deg_thre`, else 0.8.
   The batch script `run_mloam.py` uses ratio 0.2, as in the paper.
2. Tried the upstream `docker/Dockerfile`:
   `dockerfile parse error on line 35: unknown instruction: ros-$(ROS_DISTRO)-joint-state-publisher`.
   It also only installs libraries and never builds M-LOAM. Kept it untouched.
3. Wrote `docker/Dockerfile.demo` on `ros:melodic-perception-bionic` with apt `libceres-dev` (1.13), glog, gflags
   and OpenMP, plus `catkin build -j3 mloam_common mloam_msgs mloam_pcl mloam aloam_velodyne`. It built on the
   first try in about 3.5 min, with warnings only.
4. Data: the KITTI odometry velodyne zip is 80 GB, so `prepare_kitti04.sh` downloads raw drive 0016 (1.13 GB)
   plus `data_odometry_poses.zip` and `data_odometry_calib.zip` (for `times.txt`). It renames frames 0-270 into
   the odometry layout (`sequences/04/{velodyne,image_0}`, `poses/04.txt`) and runs the repo's `kittiHelper`
   through a parametrised copy of `kitti_helper.launch` to write `04.bag` (271 scans, 28 s). The S3 download was
   slow (about 80 KB/s on one connection), so on the host it was fetched with 8 parallel HTTP range requests;
   the script itself uses `wget -c`.
5. First run: `unzip` failed because the target dir did not exist. Fixed with `mkdir -p`.
6. `run_demo.sh` starts `roscore -p 11519`. For each method it launches the repo's
   `mloam_realvehicle_kitti.launch` (with `bag_file_use:=false`), plays the bag itself, waits 5 s, then sends
   SIGINT. The nodes write TUM trajectories and timing files on SIGINT, so `traj/`, `time/` and `others/` are
   created beforehand.
7. `config_kitti_demo.yaml` is the upstream KITTI config plus `map_deg_thre: 42`. The paper's lambda_th is set
   in the handheld and Oxford configs but missing from the KITTI one, which would make `gd_float` identical to `gd_fix`.
8. Evaluation: ATE RMSE after SE(3) Umeyama alignment. A KITTI-style relative translation error came out at
   2.6-2.9 % for every method. Diagnosis: the GT made by `kittiHelper`, which uses a hard-coded velo-camera
   rotation, has a constant pitch offset of about 1 deg from the estimator's laser frame (GT climbs 0.45 m per
   13.6 m, the estimate 0.2 m). That metric was therefore replaced by a frame-invariant relative length error.
9. Added the A-LOAM baseline (HKUST-Aerial-Robotics/A-LOAM @ e51f88c, HDL-64 settings, `mapping_skip_frame` 2 so
   that it maps at 5 Hz like M-LOAM). Its trajectory is recorded by `record_odom.py`, and its timings are parsed
   from stdout. A-LOAM's three nodes write interleaved stdout lines, which broke the number parsing twice;
   fixed with a strict regex.
10. A run at 1.0x bag rate under host load about 30 (other replications in parallel) lost odometry frames
    (264/270, so 131 mapping poses), and ATE degraded to 1.25 m (full), 3.37 m (gf) and 2.20 m (gd_fix). The
    default was changed to `PLAY_RATE=0.5`, as the paper does for latency tests ("run the rosbag at a low
    frequency to ensure no data loss"). After that, every run kept 135/135 poses.

## Result

Final run (`PLAY_RATE=0.5`, host load 17-26 on 16 cores, `uptime` 06:38 to 06:47):

```
[demo] wo_gf_1.0 done in 79 s; load: 17.60 18.62 14.38
[demo]   mapping drop frame: 0
...
[eval] KITTI odometry seq 04 (390 m), M-LOAM odometry + keyframe mapping, mapping-stage feature selection (+ A-LOAM baseline)
[eval] method(ratio)    poses    ATE[m]    RLE[%]  match[ms] solver[ms]    map[ms]  logdetH   degfac
[eval] wo_gf(1.0)         135     0.351     0.174      18.61       4.85      98.91    56.64    59.51
[eval] gd_float(0.2)      135     0.290     0.209      38.53       1.84     129.99    45.47    59.53
[eval] gd_fix(0.2)        135     0.392     0.324      39.42       1.65     138.33    44.31    59.50
[eval] rnd(0.2)           135     0.333     0.157      29.89       2.68     119.19    50.74    59.57
[eval] fps(0.2)           135     0.407     0.262      38.95       1.87     133.47    46.17    59.47
[eval] aloam(-)           135     0.338     0.179      17.66      18.75      93.65      nan      nan
[eval] gd_float(0.2)   vs full: ATE -17.3%, solver time x0.38, mapping time x1.31
[eval] gd_fix(0.2)     vs full: ATE +11.5%, solver time x0.34, mapping time x1.40
[eval] rnd(0.2)        vs full: ATE -5.0%, solver time x0.55, mapping time x1.21
[eval] fps(0.2)        vs full: ATE +15.8%, solver time x0.39, mapping time x1.35
[eval] aloam(-)        vs full: ATE -3.6%, solver time x3.87, mapping time x0.95
[demo] RESULT: PASS
```

ATE [m] over three clean repetitions (two at 1.0x with load 5-10, one at 0.5x):

| method | run 2 | run 3 | run 5 |
|---|---|---|---|
| full (`wo_gf`) | 0.351 | 0.351 | 0.351 |
| gf (`gd_float` 0.2) | 0.369 | 0.278 | 0.290 |
| `gd_fix` 0.2 | 0.315 | 0.354 | 0.392 |
| rnd 0.2 | 0.343 | 0.343 | 0.333 |
| fps 0.2 | 0.354 | 0.353 | 0.407 |
| A-LOAM | - | 0.338 | 0.338 |

**Comparison with the paper.** The paper evaluates on RHD and Oxford RobotCar, not KITTI, so the numbers
compare in trend only.

- **Solver time:** reproduced. Feature selection cuts the mapping solver time 2.6-3x (full 3.8-4.9 ms per call
  versus about 1.7-1.8 ms for gf). Paper Table III (OR): 22.85 ms to 4.64 ms.
- **Data association and total latency:** not reproduced. Greedy selection makes data association about 2x
  slower (15-19 ms to 35-39 ms per call), so the whole mapping step is 20-40 % slower with gf (99 to 130 ms in the
  final run). The paper reports gf faster than full in both (OR: 54.35 to 46.18 ms association, 230 to 149 ms
  total). KITTI 64-beam scans at 0.4/0.8 m voxels make the matching cheap and the optimization small, so there is
  little solver time to save.
- **Accuracy:** gf matches the full set. M-LOAM-gf scored 0.28-0.37 m against 0.351 m for full; the paper
  reports gf better than full on all OR sequences (by 22-36 %). Run-to-run spread from stochastic greedy is
  about +-0.05 m, so KITTI 04, a short straight road, cannot separate the methods. A-LOAM is equally accurate
  here (0.338 m).
- **Log det of the selected-feature information matrix (Table I):** full 56.6 > rnd 50.7-51.9 > greedy
  44.3-48.1. Greedy is below random, unlike the paper's conclusion (greedy above rnd on 5 of 7 sequences, though
  also below on OR01-OR02).
- **Degeneracy:** the degeneracy factor stays at about 59.5, above lambda_th = 42 for the whole sequence, so
  `gd_float` always used ratio 0.2. The adaptive 0.8 branch is never exercised; KITTI 04 has no degenerate scenes.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/gogojjh__M-LOAM.git
cd gogojjh__M-LOAM
docker build --progress=plain -t osrr/gogojjh__m-loam:demo -f docker/Dockerfile.demo .
docker run --rm --name osrr_mloam -e ROS_DOMAIN_ID=219 \
    -v /data/ecervera/replication_scratch/gogojjh__M-LOAM:/data \
    -v /data/ecervera/replication_scratch/gogojjh__M-LOAM/results5:/results \
    osrr/gogojjh__m-loam:demo
```
On the first run the KITTI files are downloaded to `/data/dl` (1.14 GB) and `/data/kitti/04.bag` (1.2 GB) is
written. Options: `-e METHODS="wo_gf:1.0 gd_float:0.2"`, `-e BASELINES=` (skip A-LOAM), `-e PLAY_RATE=1.0`.
A full run takes about 8 min at 0.5x. Build logs and all run outputs are in
`/data/ecervera/replication_scratch/gogojjh__M-LOAM/` (`build*.log`, `demo_run{2..5}.log`, `results*/`).

## Limitations / notes

- The paper's own sequences (RHD01lab/RHD02garden and OR01-05 bags on the authors' Google Drive) were not
  used. The demo uses KITTI 04 (single 64-beam LiDAR, 271 scans), a non-degenerate scene where the adaptive
  ratio never switches. Results are single runs (the paper uses 10 repetitions); stochastic greedy varies
  by about +-0.05 m ATE between runs.
- Timings are on a shared host (16 cores, load 5-30 from other replications) and are inflated and noisy.
  At 1.0x real-time playback under load 30 the odometry node dropped frames and ATE degraded 4-10x. Hence the 0.5x default.
- Only mapping-stage selection is varied, as in the paper. Odometry uses `odom_gf_ratio: 0.8` from the upstream
  KITTI config in all runs. `with_ua:=true` (uncertainty-aware mapping) is used for every M-LOAM run.
- The GT frame produced by `kittiHelper` (hard-coded velo-camera transform) differs by about 1 deg in pitch from
  the estimate's frame. The ATE (with SE(3) alignment) is barely affected, but the standard KITTI relative error is
  biased to about 2.7 %, so a frame-invariant relative length error is reported instead.
- F-LOAM and LEGO-LOAM (also baselines in the paper) were not run. The authors' modified `aloam_exp.launch`
  (`aloam_velodyne` fork) is not public in this repository, so upstream A-LOAM with equivalent parameters was used.
- No upstream files were modified. Everything is in untracked `CLAUDE.md`, `docker/Dockerfile.demo` and `docker/demo/`.
- Reviewer note (result changed from success to partial): the paper claims that greedy good-feature selection makes LiDAR mapping more efficient while keeping accuracy. Accuracy holds on KITTI 04: the gf ATE of 0.290 m is the best of the variants. The solver time drops 0.38x, but the whole mapping step got slower (99 to 130 ms per frame, measured on a host at load ~20/16 cores), so the end-to-end efficiency claim was not confirmed. Only one KITTI sequence was used. A rerun on an idle host would settle the timing.

## Rerun (2026-12-10): mapping latency on an idle host

Goal: the first run measured gf mapping slower than full (99 to 130 ms) at host load about 20 on 16 cores.
This rerun checks whether load caused that.

1. The image was gone, so it was rebuilt from the unchanged `docker/Dockerfile.demo` in 3.5 min (same 2.55 GB). The cached
   `kitti/04.bag` was reused.
2. Added `docker/demo/rerun_timing.sh` (host-side). It runs every variant in its own container
   (`--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`, ROS master port 11762), records `uptime` before and after, and does not start a
   variant while the 1-min load exceeds 4. Repetition 1 uses the order full, gf, gd_fix, rnd, fps, A-LOAM. Repetition 2
   reverses it. Bag rate 0.5x and the settings are the same as the first run. Then `eval_gf.py` runs over each repetition's results dir.
3. The host stayed idle throughout: the 1-min load was 0.10-0.81 before and after every variant (07:42 to 07:59), so the gate never had to wait.
   Every M-LOAM run kept 135/135 mapping poses with 0 dropped frames.

Per-frame means (ms) over 135 mapping frames, repetition 1 / repetition 2:

| method | ATE [m] | data assoc. [ms/call] | solver [ms/call] | whole mapping [ms/frame] | mapping vs full | log det H |
|---|---|---|---|---|---|---|
| full (`wo_gf`) | 0.351 / 0.351 | 13.12 / 13.11 | 3.47 / 3.94 | **67.9 / 68.8** | 1.00 | 56.6 |
| gf (`gd_float` 0.2) | 0.289 / 0.292 | 30.64 / 30.68 | 1.62 / 1.65 | **96.5 / 97.6** | x1.42 / x1.42 | 50.3-50.4 |
| `gd_fix` 0.2 | 0.301 / 0.292 | 30.68 / 30.65 | 1.66 / 1.65 | 96.7 / 96.6 | x1.42 / x1.40 | 50.3-50.4 |
| rnd 0.2 | 0.323 / 0.329 | 20.96 / 20.96 | 1.88 / 2.48 | 78.3 / 79.6 | x1.15 / x1.16 | 52.3-52.4 |
| fps 0.2 | 0.361 / 0.360 | 32.31 / 32.12 | 1.66 / 1.68 | 100.6 / 99.4 | x1.48 / x1.44 | 49.6 |
| A-LOAM | 0.338 / 0.338 | 11.10 / 11.33 | 12.92 / 12.71 | 60.5 / 60.4 | x0.89 / x0.88 | - |

Excerpt (`rerun_idle.log` and `results_idle_r{1,2}/eval.log`):

```
[rerun] rep 1 gd_float:0.2 BEFORE:  07:43:55 ... load average: 0.26, 0.57, 0.92
[demo] gd_float_0.2 done in 79 s; load: 0.20 0.50 0.86
[demo]   mapping drop frame: 0
[eval] gd_float(0.2)   vs full: ATE -17.8%, solver time x0.47, mapping time x1.42
[eval] rnd(0.2)        vs full: ATE -6.2%, solver time x0.63, mapping time x1.16   (rep 2)
[demo] RESULT: PASS
```

**Findings.**
- On the idle host every timing drops by about 30 % (full 99 to 68 ms, gf 130 to 97 ms), but the ratio stays the same or gets worse
  (x1.31 under load, x1.42 idle). The two repetitions agree within 1.5 %. **gf does not reduce total mapping time on KITTI 04.**
- Why: greedy selection (the stochastic-greedy log-det evaluation inside `goodFeatureMatching`) raises data association from 13 to
  31 ms per call. The solver saves only about 2 ms per call (3.5-3.9 to 1.6 ms). Random selection, which has no greedy scoring, is
  also slower than full (x1.15), so on this data the selection overhead exceeds the optimization saving.
- Paper Table III (Intel NUC): gf versus full total mapping is 115.48 versus 128.32 ms on RHD (-10 %) and 149.25 versus 230.35 ms
  on OR (-35 %). Data association is about equal or lower with gf there (17.90 vs 16.17 ms on RHD, 46.18 vs 54.35 ms on OR), and the solver
  saving is larger (7.01 to 3.09 ms on RHD, 22.85 to 4.64 ms on OR). On KITTI 04 the full-set solver is already cheap (3.5-3.9 ms), so the
  saving cannot pay for the selection. The paper's sequences (RHD, OR) were not tested, so the claim may still hold on its own data.
- Accuracy is reproducible: gf ATE 0.289/0.292 m against 0.351 m for full (-17 %). This matches the 0.290 m of the first run, and
  `gd_fix` is now close to it (0.29-0.30 m).
- Result stays `partial`: the solver-time cut and accuracy are reproduced, but the end-to-end latency reduction is not,
  and host load is ruled out as the cause.

Reproduce: `REPS="1 2" docker/demo/rerun_timing.sh <cache>` (the cache dir holds `kitti/04.bag` from a first `docker run`).
Logs: `/data/ecervera/replication_scratch/gogojjh__M-LOAM/rerun_idle.log`, `results_idle_r{1,2}/` (per-variant `run_*.log`,
`eval.log`), `build_rerun.log`.

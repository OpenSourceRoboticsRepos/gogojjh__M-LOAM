#!/bin/bash
# Build /data/kitti/04.bag (KITTI odometry sequence 04) from public KITTI files.
# KITTI odometry seq 04 == KITTI raw 2011_09_30_drive_0016_sync, frames 000000-000270.
# Downloads (no account needed, ~1.14 GB total) from the KITTI S3 mirror:
#   raw_data/2011_09_30_drive_0016/2011_09_30_drive_0016_sync.zip (1.13 GB)
#   data_odometry_poses.zip (1.3 MB, ground truth), data_odometry_calib.zip (0.6 MB, times.txt)
# The zips may also be pre-placed in /data/dl/ to skip the download.
# The bag is then written by the repository's own kittiHelper node (estimator/src/kittiHelper.cpp).
set -e
DATA=${DATA:-/data}
SEQ=04
RAW=2011_09_30_drive_0016
BAG=$DATA/kitti/$SEQ.bag
URL=https://s3.eu-central-1.amazonaws.com/avg-kitti

if [ -s "$BAG" ]; then echo "[prepare] $BAG already exists"; exit 0; fi
mkdir -p $DATA/dl $DATA/kitti
cd $DATA/dl
for f in data_odometry_poses.zip data_odometry_calib.zip raw_data/$RAW/${RAW}_sync.zip; do
  b=$(basename $f)
  if [ ! -s $b ]; then echo "[prepare] downloading $b"; wget -q -c $URL/$f -O $b.part && mv $b.part $b; fi
done

echo "[prepare] extracting"
mkdir -p $DATA/kitti/poses $DATA/kitti/sequences/$SEQ
unzip -q -o -j data_odometry_poses.zip "dataset/poses/$SEQ.txt" -d $DATA/kitti/poses
unzip -q -o -j data_odometry_calib.zip "dataset/sequences/$SEQ/times.txt" "dataset/sequences/$SEQ/calib.txt" -d $DATA/kitti/sequences/$SEQ
unzip -q -o ${RAW}_sync.zip "2011_09_30/${RAW}_sync/velodyne_points/data/*" "2011_09_30/${RAW}_sync/image_00/data/*" -d $DATA/dl/raw
S=$DATA/kitti/sequences/$SEQ
mkdir -p $S/velodyne $S/image_0
n=$(wc -l < $S/times.txt)
for i in $(seq 0 $((n-1))); do
  id=$(printf %06d $i); rid=$(printf %010d $i)
  mv $DATA/dl/raw/2011_09_30/${RAW}_sync/velodyne_points/data/$rid.bin $S/velodyne/$id.bin
  mv $DATA/dl/raw/2011_09_30/${RAW}_sync/image_00/data/$rid.png $S/image_0/$id.png
done
ln -sfn image_0 $S/image_1
echo "[prepare] seq $SEQ: $(ls $S/velodyne | wc -l) scans, $(wc -l < $DATA/kitti/poses/$SEQ.txt) GT poses"

echo "[prepare] writing $BAG with kittiHelper (real time, ~30 s)"
roslaunch /opt/demo/kitti_helper_demo.launch dataset_folder:=$DATA/kitti/ seq_num:=$SEQ output_bag_file:=$BAG.tmp > $DATA/kitti/kitti_helper.log 2>&1 || true
mv $BAG.tmp $BAG
rosbag info $BAG | head -20

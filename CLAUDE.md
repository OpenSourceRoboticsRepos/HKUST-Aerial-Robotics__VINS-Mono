# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

VINS-Mono (HKUST Aerial Robotics): monocular visual-inertial SLAM for ROS 1 (Kinetic / Ubuntu 16.04).
Sliding-window optimization VIO (`vins_estimator`) plus a separate global pose graph (`pose_graph`) that does
DBoW2/BRIEF loop detection, relocalization, 4-DoF (x, y, z, yaw) global pose graph optimization, map merging
of several sequences and pose graph save/load (map reuse). The pose graph part is the ICRA 2018 paper
"Relocalization, Global Optimization and Map Merging for Monocular Visual-Inertial SLAM"; the whole system
is the T-RO 2018 paper (`support_files/paper/tro_technical_report.pdf`).

## Packages (catkin workspace, one repo = several packages)

- `camera_model/` - camodocal camera models (pinhole, MEI, equidistant) + calibration tool; Ceres.
- `feature_tracker/` - KLT tracking of FAST/Shi-Tomasi corners, publishes `/feature_tracker/feature`;
  detects image stream gaps (> 1 s or backwards) and publishes `/feature_tracker/restart`.
- `vins_estimator/` - IMU pre-integration, initialization (`src/initial/`), sliding-window bundle adjustment
  with marginalization (`src/factor/`), Ceres. Writes `<output_path>/vins_result_no_loop.csv`
  (`stamp_ns,x,y,z,qw,qx,qy,qz,vx,vy,vz`, IMU body pose). Publishes `/vins_estimator/odometry`,
  `keyframe_pose`, `keyframe_point`, `relo_relative_pose` (fast relocalization).
- `pose_graph/` - `pose_graph_node.cpp` (subscribers, keyboard thread: `s` + Enter on stdin saves the graph,
  `n` starts a new sequence), `pose_graph.cpp` (`addKeyFrame`, `detectLoop` with DBoW2
  `support_files/brief_k10L6.bin`, `optimize4DoF`, `savePoseGraph`/`loadPoseGraph` to
  `pose_graph_save_path` as `pose_graph.txt` + per-keyframe `*_briefdes.dat`/`*_keypoints.txt`),
  `keyframe.cpp` (BRIEF matching + PnP RANSAC `findConnection`). Writes `<output_path>/vins_result_loop.csv`
  (keyframes, rewritten after every optimization). Up to 5 sequences; a new sequence starts when the image
  stream jumps, and is shifted into the base frame at its first cross-sequence loop (map merge).
- `benchmark_publisher/`, `ar_demo/`, `data_generator/` - visualization / AR / simulation helpers.
- `config/` - YAML per dataset (`euroc/euroc_config.yaml`: topics, intrinsics, extrinsics, `loop_closure`,
  `load_previous_pose_graph`, `fast_relocalization`, `output_path`, `pose_graph_save_path`, `save_image`).

## Build / run (native)

Ceres 1.12-1.14 (not 2.x), ROS Kinetic with cv_bridge, tf, image_transport, message_filters.
```
catkin_make   # or catkin build
roslaunch vins_estimator euroc.launch ; rosbag play MH_01_easy.bag
```

## Docker (replication)

- `docker/Dockerfile` (upstream, unmodified) builds on `ros:kinetic-perception` with Ceres 1.12.0 and builds
  as-is. Its `make -j$(USE_PROC)` is a shell typo that becomes `make -j` (unlimited), so on a shared host
  build it with the legacy builder and `--cpuset-cpus 0-2`. Tag: `osrr/hkust-aerial-robotics__vins-mono:upstream`.
- `docker/Dockerfile.demo` layers the headless demo on it (`osrr/hkust-aerial-robotics__vins-mono:demo`).
- `docker/demo/run_demo.sh` (entrypoint): roscore on `$ROS_MASTER_URI` port, `vins_headless.launch`
  (feature_tracker + vins_estimator), pose_graph via `rosrun` with stdin from a FIFO to send `s`.
  Session "merge": V1_01_easy -> save map -> V1_02_medium in the same session (merge). Session "reuse":
  `load_previous_pose_graph: 1` with the V1_01 map, play V1_02 (relocalization). `eval_vins.py` gives ATE
  (SE3) per sequence and with one SE3 for both sequences; `count_loops.py` counts loops in saved graphs.
- Data: `docker/demo/fetch_euroc.sh <data> V1_01_easy V1_02_medium` (range-download from the ETH Research
  Collection), `asl_to_bag.py` converts ASL to rosbag (`/cam0/image_raw`, `/imu0`).
- Run: `docker run --rm --name osrr_vinsmono -e ROS_DOMAIN_ID=190 -e ROS_MASTER_URI=http://localhost:11490
  -v <data>:/data:ro -v <out>:/out -e OUT=/out osrr/hkust-aerial-robotics__vins-mono:demo`

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__vins-mono:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/hkust-aerial-robotics__vins-mono:demo osrr/hkust-aerial-robotics__vins-mono:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).

# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

VINS-Mono (HKUST Aerial Robotics): monocular visual-inertial SLAM for ROS 1 (Kinetic / Ubuntu 16.04).
This copy is used to replicate the IROS 2018 paper "Online Temporal Calibration for Monocular
Visual-Inertial Systems" (Qin & Shen): the time offset `td` between camera and IMU clocks
(`t_IMU = t_cam + td`) is a state of the sliding-window optimization. Feature observations are shifted
along their image-plane velocity by `td` (`vins_estimator/src/factor/projection_td_factor.cpp`), and
`td` is estimated together with poses, velocities, biases and depths. Enabled by `estimate_td: 1` and an
initial `td` in the config YAML. The estimator prints `td <s>` after each optimized frame.

## Packages (catkin workspace)

- `camera_model/` - camodocal camera models + calibration; Ceres.
- `feature_tracker/` - KLT tracking, publishes `/feature_tracker/feature` with per-point image velocity
  (needed by the td factor).
- `vins_estimator/` - IMU pre-integration, initialization, sliding-window BA with marginalization.
  `estimator_node.cpp` aligns IMU and image buffers with `img_t + td`; `estimator.cpp` adds `para_Td`
  as a parameter block (fixed when `ESTIMATE_TD == 0`) and uses `ProjectionTdFactor`. Writes
  `<output_path>/vins_result_no_loop.csv` (`stamp_ns,x,y,z,qw,qx,qy,qz,vx,vy,vz`, stamped with image time).
- `pose_graph/` - loop closure / map merge (ICRA 2018 paper, not used here).
- `config/` - YAML per dataset (`euroc/euroc_config.yaml`: `estimate_td`, `td`, `loop_closure`, ...).

## Build / run (native)

Ceres 1.12-1.14 (not 2.x), ROS Kinetic. `catkin_make`; `roslaunch vins_estimator euroc.launch`;
`rosbag play MH_01_easy.bag`.

## Docker (replication)

- `docker/Dockerfile` (upstream, unmodified): `ros:kinetic-perception` + Ceres 1.12.0, builds as-is.
  Its `make -j$(USE_PROC)` expands to unlimited `make -j`: build with the legacy builder and
  `--cpuset-cpus 0-2` on a shared host. Tag `osrr/hkust-aerial-robotics__vins-mono:upstream`.
- `docker/Dockerfile.demo` adds `docker/demo/` -> `osrr/hkust-aerial-robotics__vins-mono:td`.
- `docker/demo/run_demo.sh` (entrypoint): for each sequence (default V1_01_easy MH_05_difficult) and
  offset (`OFFSETS`, default 0 5 15 30 ms), `imu_shift_bag.py` writes an IMU-only bag with stamps
  shifted by +offset on topic `/imu0_shift` (the paper's protocol). It is played together with the camera
  topic of the original bag. feature_tracker + vins_estimator (`vins_headless.launch`, loop closure off) run
  with `estimate_td` on and off (`MODES`); `PAR` runs in parallel, each with its own roscore port.
  `eval_td.py` gives ATE RMSE (SE3) and the td trace (final, mean over 2nd half, convergence time).
- Data: `docker/demo/fetch_euroc.sh <data> V1_01_easy MH_05_difficult` (ETH Research Collection range
  download), `asl_to_bag.py` (ASL -> rosbag with `/cam0/image_raw`, `/imu0`).
- Run: `docker run --rm --name osrr_vinsmono_td -e ROS_DOMAIN_ID=225 -e ROS_MASTER_URI=http://localhost:11525
  -v <data>:/data:ro -v <out>:/out -e OUT=/out osrr/hkust-aerial-robotics__vins-mono:td`

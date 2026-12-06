---
venue: IROS
year: 2018
repo: HKUST-Aerial-Robotics__VINS-Mono
url: https://github.com/HKUST-Aerial-Robotics/VINS-Mono
commit: 90dabb5
paper: Online Temporal Calibration for Monocular Visual-Inertial Systems
languages: C++
ros: ROS 1 Kinetic
upstream_docker: Dockerfile works (docker/Dockerfile, ros:kinetic-perception + Ceres 1.12.0; image osrr/hkust-aerial-robotics__vins-mono:upstream reused from the ICRA 2018 replication of the same commit, built there with --cpuset-cpus 0-2)
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/imu_shift_bag.py, docker/demo/eval_td.py, docker/demo/vins_headless.launch, docker/demo/fetch_euroc.sh, docker/demo/remote_zip.py, docker/demo/asl_to_bag.py
base_image: ros:kinetic-perception (upstream image osrr/hkust-aerial-robotics__vins-mono:upstream)
gpu_required: "no"
data: downloaded EuRoC V1_01_easy + MH_05_difficult (ASL zips range-extracted from ETH Research Collection, converted to rosbags; reused from the msckf_vio replication scratch); IMU-only shifted bags generated (75 MB)
demo: "EuRoC V1_01_easy and MH_05_difficult with 0/5/15/30 ms added to IMU timestamps (paper protocol), VIO with estimate_td on vs off: estimated td vs injected offset, ATE on vs off"
run_command: docker build --progress=plain -t osrr/hkust-aerial-robotics__vins-mono:td -f docker/Dockerfile.demo . && docker run --rm --name osrr_vinsmono_td -e ROS_DOMAIN_ID=225 -e ROS_MASTER_URI=http://localhost:11525 -v <data>:/data:ro -v <out>:/out -e OUT=/out osrr/hkust-aerial-robotics__vins-mono:td
result: success
result_detail: "estimated td 5.16/15.16/30.19 ms (V1_01) and 5.07/15.07/30.07 ms (MH_05) for injected 5/15/30 ms (paper: 5.16/15.16/30.21 and 5.10/15.30/30.08); ATE with calibration constant 0.088-0.089 m (V1_01, paper 0.088-0.089) and 0.325 m (MH_05, paper 0.303-0.326) vs without calibration 0.100/0.194/0.308 m and 0.332/0.520/0.982 m; RESULT: PASS (16 runs, repeated subset identical)"
fixes: none to upstream; IMU offset injected via separate IMU-only bag on /imu0_shift (keeps record times, played with original camera topic); config rewritten by sed (output path, loop_closure 0, estimate_td, imu_topic); td-log parser made robust to interleaved node stdout
image_size: 2.89 GB
build_minutes: 1 (demo layer; upstream image reused, ~6 min originally)
work_minutes: 50
date: "2026-12-06"
---

## Summary

The IROS 2018 paper adds the camera-IMU time offset `td` (`t_IMU = t_cam + td`) as a state in the VINS-Mono sliding-window optimizer. Feature observations are shifted along their image-plane velocity (`ProjectionTdFactor`), and the option is enabled by `estimate_td: 1`. I reused the upstream image (built unmodified from `docker/Dockerfile` for the ICRA 2018 replication of the same commit). A small demo layer reproduces the paper's EuRoC experiment (Sect. IV-C1, Table II): a fixed offset (0, 5, 15, 30 ms) is added to the IMU timestamps, and the monocular VIO (loop closure off) runs with temporal calibration on and off.

The estimated td matches the injected offset to within 0.2 ms on both sequences and is close to the paper's Table II values. With calibration on, the ATE does not change with the offset. With calibration off, the ATE grows from 0.089 to 0.308 m on V1_01 and from 0.325 to 0.982 m on MH_05. All 16 checks passed: `[demo] RESULT: PASS`.

## Repository

- Catkin multi-package repo (`camera_model`, `feature_tracker`, `vins_estimator`, `pose_graph`, ...). The paper's method is in `vins_estimator`:
  - `estimator_node.cpp` aligns IMU and image buffers at `img_t + td`.
  - `estimator.cpp` adds the `para_Td` parameter block, uses `ProjectionTdFactor` when `ESTIMATE_TD`, and keeps td in marginalization.
  - `factor/projection_td_factor.cpp`.
  - `feature_tracker` publishes the per-point velocities that the factor needs.
- Config: `estimate_td`, `td` in `config/euroc/euroc_config.yaml` (default `estimate_td: 0`). The estimator prints `td <s>` after every optimized frame.
- Upstream `docker/Dockerfile`: `ros:kinetic-perception`, Ceres 1.12.0, `catkin build`. It builds as-is (see the ICRA 2018 log). There are no tests and no evaluation scripts.

## Steps

1. Read the ICRA 2018 replication of the same commit (`/home/ecervera/Desktop/Replication/ICRA/2018/HKUST-Aerial-Robotics__VINS-Mono.md`). The upstream image `osrr/hkust-aerial-robotics__vins-mono:upstream` (unmodified upstream Dockerfile, 2.89 GB) was already present, so I reused it as the base. I did not overwrite the ICRA `:demo` tag: the new image is `osrr/hkust-aerial-robotics__vins-mono:td`.
2. Paper protocol (arXiv 1808.00692, Sect. IV-C1): "we add a fixed millisecond value to IMU timestamps". Offsets are 5/15/30 ms on MH_01/03/05, V1_01/03 and V2_02. Table II gives the estimated td and RMSE for the proposed method, plus OKVIS RMSE. Locally available (from the msckf_vio replication) were V1_01_easy and MH_05_difficult. Both are in Table II.
3. Offset injection: `imu_shift_bag.py` writes an IMU-only bag (2-3 MB per offset). Each IMU `header.stamp` gets +offset, the bag record time is kept, and the topic is renamed to `/imu0_shift`. It is played together with the original bag using `--topics /cam0/image_raw /imu0_shift`, so message arrival order is unchanged and only the IMU clock moves. With `t_IMU = t_cam + td`, the expected estimate is +offset. The outputs are stamped with image time, which stays on the GT clock, so the ATE evaluation does not depend on the shift.
4. `run_demo.sh`: for each (sequence, offset, estimate_td on/off), sed rewrites the EuRoC config:
   - `imu_topic: /imu0_shift`
   - `output_path`
   - `loop_closure: 0` (VIO only, as in the paper's VIO comparison)
   - `estimate_td`
   - `td: 0.0`

   Then it starts roscore + `vins_headless.launch` (feature_tracker + vins_estimator) and plays the bag in real time. Three runs go in parallel, each with its own roscore on port 11525+k inside the container's network namespace. `eval_td.py` computes the SE3-aligned ATE RMSE of `vins_result_no_loop.csv` against the Vicon/Leica GT and parses the td trace.
5. A smoke test (V1_02_medium, 30 ms, on) gave td 29.9 ms. Full run 1: 16 runs in 880 s, host loadavg 13-28. The evaluation crashed on 4 runs: `ValueError: invalid literal for float(): 0.0001878.489852522`. feature_tracker and vins_estimator share the roslaunch stdout, so lines are sometimes interleaved. The fix was a strict regex (`[ INFO] [<10>.<9>]: td <x>.<6>` followed by the colour reset). I added `EVAL_ONLY=1` and re-evaluated the same runs, giving PASS.
6. Full end-to-end confirmation (run 2: V1_01_easy, offsets 0/30 ms, on/off, 4 parallel, 163 s, loadavg 10-13): PASS. The numbers are identical to run 1 within 0.0003 m and 0.01 ms.

## Result

Run 1 (16 runs, CPU only, 3 in parallel, host loadavg 13-28 from other replications; `demo_run1.log` + `demo_eval2.log` in the scratch dir):

```
sequence            inj_ms |  td_final td_mean2h   td_at5s t_conv_s   ATE_on |   ATE_off
V1_01_easy               0 |      0.17      0.17     -0.16      1.6   0.0892 |    0.0888
V1_01_easy               5 |      5.16      5.16      4.61      1.3   0.0890 |    0.0999
V1_01_easy              15 |     15.16     15.16     14.72      1.3   0.0892 |    0.1943
V1_01_easy              30 |     30.19     30.19     30.46      2.1   0.0884 |    0.3084
MH_05_difficult          0 |      0.07      0.04      0.09      0.1   0.3246 |    0.3246
MH_05_difficult          5 |      5.07      5.03      5.08      0.2   0.3246 |    0.3315
MH_05_difficult         15 |     15.07     15.04     15.09      0.2   0.3248 |    0.5197
MH_05_difficult         30 |     30.07     30.04     30.11      0.2   0.3245 |    0.9817
[demo] check OK  : V1_01_easy: estimated td within 3 ms of injected 30 ms
[demo] check OK  : V1_01_easy: estimate_td on, ATE with 30 ms offset < 1.5 x ATE at 0 ms + 0.02 m
[demo] check OK  : V1_01_easy: at 30 ms, ATE without calibration > ATE with calibration
...
[demo] check OK  : MH_05_difficult: at 30 ms, ATE without calibration > ATE with calibration
[demo] RESULT: PASS
```
Column notes:
- `td_mean2h`: mean td over the second half of the run.
- `t_conv_s`: wall time after the first td estimate (right after VIO initialization) until td stays within 1 ms of its final value.

Comparison with paper Table II (proposed method; Esti. td [ms] / RMSE [m]):

| seq | inj | paper td | ours td | paper RMSE | ours RMSE (on) | ours RMSE (off, i.e. plain VINS-Mono) | paper OKVIS |
|---|---|---|---|---|---|---|---|
| V1_01 | 5 | 5.16 | 5.16 | 0.088 | 0.089 | 0.100 | 0.100 |
| V1_01 | 15 | 15.16 | 15.16 | 0.088 | 0.089 | 0.194 | 0.202 |
| V1_01 | 30 | 30.21 | 30.19 | 0.089 | 0.088 | 0.308 | 0.257 |
| MH_05 | 5 | 5.10 | 5.07 | 0.303 | 0.325 | 0.332 | 0.432 |
| MH_05 | 15 | 15.30 | 15.07 | 0.326 | 0.325 | 0.520 | 0.577 |
| MH_05 | 30 | 30.08 | 30.07 | 0.303 | 0.325 | 0.982 | 0.652 |

The V1_01 results match the paper almost exactly. On MH_05 the td estimates match and the RMSE is within the paper's spread (0.303-0.326). The paper's Fig. 9 claim that td converges "within a few seconds" is confirmed: td settles within about 2 s of initialization. The without-calibration column is not in Table II. It reproduces the qualitative claim of Fig. 7 (on MH_03): without calibration the error grows with the offset, and the tolerance is small. Here the error is +12% at 5 ms on V1_01 and roughly doubles at 15 ms. With calibration on, the error does not change with the offset.

## How to reproduce

```bash
git clone -b osrr-replication-iros2018 https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__VINS-Mono.git
cd HKUST-Aerial-Robotics__VINS-Mono
DOCKER_BUILDKIT=0 docker build --cpuset-cpus 0-2 -t osrr/hkust-aerial-robotics__vins-mono:upstream -f docker/Dockerfile .   # if not present
docker build --progress=plain -t osrr/hkust-aerial-robotics__vins-mono:td -f docker/Dockerfile.demo .
docker/demo/fetch_euroc.sh /path/to/data V1_01_easy MH_05_difficult   # ASL + GT; bags created on first run if /data writable
docker run --rm --name osrr_vinsmono_td -e ROS_DOMAIN_ID=225 -e ROS_MASTER_URI=http://localhost:11525 \
  -v /path/to/data:/data:ro -v /path/to/out:/out -e OUT=/out osrr/hkust-aerial-robotics__vins-mono:td
# options: -e OFFSETS="0 5 15 30" -e MODES="on off" -e PAR=3 -e RATE=1.0 -e EVAL_ONLY=1 ; args: sequences
```
On this host the data is at `-v /data/ecervera/replication_scratch/KumarRobotics__msckf_vio/data:/data:ro`. Outputs (per-run config, estimator log, `vins_result_no_loop.csv`, `td_trace.csv`) and logs are in `/data/ecervera/replication_scratch/HKUST-Aerial-Robotics__VINS-Mono_iros2018/{out,out2}`. Runtime is about 15 min for the default 16 runs with 3 in parallel (real-time playback).

## Limitations / notes

- Only 2 of the paper's 6 EuRoC sequences were run (V1_01, MH_05). These were the ones available locally. MH_01/03, V1_03 and V2_02 would need range downloads (`fetch_euroc.sh` supports them).
- The Fig. 7 sweep (-40..40 ms on MH_03), negative offsets, and the real-world Realsense experiment were not run. `OFFSETS` accepts negative values.
- The "off" baseline is VINS-Mono with td fixed at 0, not OKVIS. The paper compares against OKVIS only in Table II.
- The ATE is a rigid SE3 alignment (Horn) on the VIO output at the image rate. The paper's RMSE follows [28] (likely position RMSE after alignment). The absolute numbers match well on V1_01.
- Real-time playback with 3 parallel runs under host load 10-28 (16 cores shared) kept up: every run took bag duration + 10 s, and there were no failure or restart messages from the estimator. CPU only. The GPU is not needed.
- The ICRA 2018 replication of the same commit (pose graph) is in `/data/ecervera/OSRR/ICRA/2018/repos/HKUST-Aerial-Robotics__VINS-Mono`. That copy was left untouched.

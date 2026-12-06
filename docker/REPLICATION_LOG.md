---
venue: ICRA
year: 2018
repo: HKUST-Aerial-Robotics__VINS-Mono
url: https://github.com/HKUST-Aerial-Robotics/VINS-Mono
commit: 90dabb5
paper: Relocalization, Global Optimization and Map Merging for Monocular Visual-Inertial SLAM
languages: C++
ros: ROS 1 Kinetic
upstream_docker: Dockerfile works (docker/Dockerfile, ros:kinetic-perception + Ceres 1.12.0; built with --cpuset-cpus 0-2 because its make -j is unbounded)
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/run_demo.sh, docker/demo/vins_headless.launch, docker/demo/eval_vins.py, docker/demo/count_loops.py, docker/demo/fetch_euroc.sh, docker/demo/remote_zip.py, docker/demo/asl_to_bag.py
base_image: ros:kinetic-perception (upstream image osrr/hkust-aerial-robotics__vins-mono:upstream)
gpu_required: "no"
data: downloaded EuRoC V1_01_easy + V1_02_medium (ASL zips 1.15 + 0.67 GB from ETH Research Collection, converted to rosbags; reused from the msckf_vio replication scratch)
demo: headless loop closure + map merge (V1_01 then V1_02 in one session) + pose graph save/load (V1_02 relocalized into saved V1_01 map), ATE vs Vicon GT
run_command: DOCKER_BUILDKIT=0 docker build --cpuset-cpus 0-2 -t osrr/hkust-aerial-robotics__vins-mono:upstream -f docker/Dockerfile . && docker build -t osrr/hkust-aerial-robotics__vins-mono:demo -f docker/Dockerfile.demo . && docker run --rm --name osrr_vinsmono -e ROS_DOMAIN_ID=190 -e ROS_MASTER_URI=http://localhost:11490 -v <data>:/data:ro -v <out>:/out -e OUT=/out osrr/hkust-aerial-robotics__vins-mono:demo
result: success
result_detail: "V1_01 ATE 0.089 m VIO-only -> 0.050 m with loop closure (102 loops); V1_01+V1_02 one-SE3 ATE 0.883 m VIO-only -> 0.048 m merged (65 cross-sequence loops); saved map reloaded, V1_02 relocalized (73 cross loops), ATE with V1_01 alignment 0.061 m; RESULT: PASS"
fixes: none to upstream build; upstream make -j$(USE_PROC) typo = unbounded make -j -> capped with --cpuset-cpus; headless launch without RViz; pose_graph run via rosrun with stdin FIFO to send 's' (save map); config output/save paths rewritten by sed at run time; EuRoC bag links dead -> ASL zips range-extracted and converted
image_size: 2.89 GB
build_minutes: 6
work_minutes: 60
date: "2026-12-06"
---

## Summary

VINS-Mono builds unmodified with the upstream `docker/Dockerfile` (ROS Kinetic, Ceres 1.12.0) and runs CPU-only. A headless demo layered on the upstream image tests the three contributions of the ICRA 2018 paper on EuRoC Vicon Room 1 sequences: loop closure with 4-DoF pose graph optimization, merging of a second sequence into the map, and saving/loading the pose graph for relocalization. On V1_01_easy, loop closure lowers the ATE from 0.089 m (VIO only) to 0.050 m. When V1_02_medium is played in the same session, pose_graph detects it as a new sequence and finds 65 loops back to V1_01. It merges the two into one frame: a single SE3 alignment for both sequences gives 0.048 m ATE, against 0.883 m for the separate VIO trajectories. The map saved after V1_01 was then loaded in a fresh process and V1_02 was played. V1_02 relocalized into the loaded map: there were 73 loops to the loaded keyframes, and the ATE of V1_02 is 0.061 m using the alignment fitted on V1_01 alone. All 7 checks passed: `[demo] RESULT: PASS`.

## Repository

- Catkin multi-package repo: `camera_model`, `feature_tracker`, `vins_estimator` (sliding-window VIO), `pose_graph` (the paper: DBoW2/BRIEF loop detection, PnP RANSAC verification, 4-DoF optimization, sequence merge, save/load), plus `benchmark_publisher`, `ar_demo`, `data_generator`, configs in `config/`.
- README targets Ubuntu 16.04 + Kinetic + Ceres 1.14. Map merge (README 3.2) = keep playing bags in one session. Map save (3.3.1) = type `s` + Enter in the pose_graph terminal. Map load (3.3.2) = `load_previous_pose_graph: 1`.
- `docker/Dockerfile` + `Makefile` + `run.sh` upstream: `ros:kinetic-perception`, Ceres 1.12.0 from googlesource, `catkin build`.
- No tests and no evaluation scripts. The paper uses EuRoC with RViz.

## Steps

1. Built the upstream `docker/Dockerfile` unmodified (from the repo root, as `docker/Makefile` does). Its `make -j$(USE_PROC)` is a typo: `$(USE_PROC)` is command substitution, so it expands to `make -j` with no limit, and `catkin build` uses all cores. On this shared host I built it with the legacy builder and `--cpuset-cpus 0-2`. apt (the kinetic-perception image's apt key still works), the googlesource Ceres clone and all 8 catkin packages succeeded (`[build] Summary: All 8 packages succeeded!`). It took about 5-6 min. Tag: `osrr/hkust-aerial-robotics__vins-mono:upstream`.
2. Data: the README's EuRoC bag links on the old ETH server are dead. The KumarRobotics__msckf_vio replication on this host had already range-extracted V1_01_easy and V1_02_medium from the ETH Research Collection zips and converted them to rosbags with the official topics. I mounted those read-only and copied its `fetch_euroc.sh`, `remote_zip.py` and `asl_to_bag.py` into `docker/demo/` so the data can be reproduced. V1_01 and V1_02 share the Vicon room frame, so cross-sequence map consistency can be measured.
3. `docker/Dockerfile.demo` (FROM the upstream image) adds `docker/demo/`. In `run_demo.sh`:
   - roscore runs on port 11490.
   - `vins_headless.launch` starts feature_tracker and vins_estimator without RViz.
   - pose_graph starts via `stdbuf -oL rosrun pose_graph pose_graph` with stdin from a FIFO, so the script can send `s` to save the map. roslaunch would not give the node a usable stdin.
   - The config is a sed copy of `config/euroc/euroc_config.yaml` that changes `output_path` and `pose_graph_save_path` (upstream hard-codes `/home/shaozu/...`), `load_previous_pose_graph`, and sets `save_image: 0` and `show_track: 0`.
4. Found while writing the evaluation: the live `addKeyFrame` path prints nothing when it finds a loop (the printf is commented out). Loops are therefore counted from the `loop_index` column of the saved `pose_graph.txt`, with keyframes assigned to sequences by GT time range (`count_loops.py`). `eval_vins.py` reads `vins_result_no_loop.csv` (VIO) and `vins_result_loop.csv` (pose graph keyframes). It computes the ATE with Horn SE3 per sequence, with one joint SE3 for both sequences, and for seq2 using the seq1 alignment ("transfer").
5. First run: PASS. In the reuse session, `vins_result_loop.csv` already contains the loaded V1_01 keyframes, so my extra concatenation of the saved map duplicated them. I removed the concatenation and re-ran. Second (final) run: PASS, 723 s wall time, host loadavg 8-36 during playback (other replications running).
6. pose_graph ends with `terminate called without an active exception` / SIGABRT on SIGINT because upstream never joins its threads. This happens after the graph is saved and does not affect results. bash prints an "Aborted (core dumped)" job line.

## Result

Final run (`/data/ecervera/replication_scratch/HKUST-Aerial-Robotics__VINS-Mono/demo_run2.log`, host loadavg 11-36 during playback, 16 CPUs shared, CPU only, real-time playback rate 1.0):

```
[demo] merge: 4-DoF pose graph optimizations run: 38
[demo] merge: [ WARN] image discontinue! detect a new sequence!
[eval] merged V1_01_easy+V1_02_medium joint: ATE RMSE 0.048 m with ONE SE3 for all sequences; seq2 with seq1 alignment: 0.048 m
[demo] reuse: load pose graph time: 11.902766 s
[demo] reuse: 4-DoF pose graph optimizations run: 16
================ [demo] summary ================
trajectory                                        ATE_m
V1_01_easy VIO only (own SE3)                    0.0889
V1_01_easy with loop closure (own SE3)           0.0503
V1_02_medium VIO only, merge session (own SE3)     0.0873
V1_02_medium merged map (own SE3)                0.0347
V1_01_easy+V1_02_medium VIO only, ONE SE3        0.8827
V1_01_easy+V1_02_medium merged map, ONE SE3      0.0483
V1_02_medium merged, using V1_01_easy alignment     0.0476
V1_02_medium VIO only, reuse session (own SE3)     0.0981
V1_01_easy map + relocalized V1_02_medium, ONE SE3     0.0529
V1_02_medium relocalized, using V1_01_easy map alignment     0.0607
[demo] loops: after V1_01_easy keyframes=1076|kf1=1076|kf2=0|loops=102|intra1=102|intra2=0|cross=0; merged keyframes=1843|kf1=1076|kf2=767|loops=182|intra1=102|intra2=15|cross=65; reuse keyframes=1832|kf1=1076|kf2=756|loops=193|intra1=102|intra2=18|cross=73
[demo] check OK  : V1_01_easy VIO-only ATE < 0.3 m
[demo] check OK  : V1_01_easy loop-closure ATE < 0.15 m
[demo] check OK  : loop closures detected within V1_01_easy
[demo] check OK  : merge: V1_02_medium keyframes looped to V1_01_easy keyframes
[demo] check OK  : merge: joint ATE (one SE3 for both) < 0.2 m
[demo] check OK  : reuse: map loaded and V1_02_medium looped to loaded V1_01_easy keyframes
[demo] check OK  : reuse: V1_02_medium in loaded map frame, ATE with V1_01_easy alignment < 0.2 m
[demo] RESULT: PASS
```

The first run gave nearly identical numbers (loop V1_01 0.048 m, merged joint 0.048 m, reuse transfer 0.058 m), so the results are stable. Loop closure roughly halves the VIO drift error. The ~0.05 m RMSE matches the magnitude reported for VINS-Mono with loop closure on V1_01 in the T-RO paper and later comparisons. Exact paper tables were not re-checked.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HKUST-Aerial-Robotics__VINS-Mono.git
cd HKUST-Aerial-Robotics__VINS-Mono
DOCKER_BUILDKIT=0 docker build --cpuset-cpus 0-2 -t osrr/hkust-aerial-robotics__vins-mono:upstream -f docker/Dockerfile .
docker build --progress=plain -t osrr/hkust-aerial-robotics__vins-mono:demo -f docker/Dockerfile.demo .
docker/demo/fetch_euroc.sh /path/to/data V1_01_easy V1_02_medium    # ASL data + GT (bags made on first run if /data writable)
docker run --rm --name osrr_vinsmono -e ROS_DOMAIN_ID=190 -e ROS_MASTER_URI=http://localhost:11490 \
  -v /path/to/data:/data -v /path/to/out:/out -e OUT=/out osrr/hkust-aerial-robotics__vins-mono:demo
```
On this host the data with existing bags: `-v /data/ecervera/replication_scratch/KumarRobotics__msckf_vio/data:/data:ro`. Outputs (CSVs, saved pose graphs `map_V1_01_easy/`, `map_merged/`, `map_reused/`, node logs) are in `/data/ecervera/replication_scratch/HKUST-Aerial-Robotics__VINS-Mono/out`.

## Limitations / notes

- Headless only: no RViz, so loop-closure visualization (match images, paths) was not checked visually. Results come from the CSVs and the saved graphs.
- Only Vicon Room 1 sequences were used (two sequences, ~4 min of data). Machine Hall MH_01..05 multi-session merging (the paper's showcase) was not run. The MH_01-03 bags were not available locally, and the 12 GB machine_hall zip would have to be range-extracted. `fetch_euroc.sh` supports it: `run_demo.sh MH_04_difficult MH_05_difficult` would work with those bags.
- Fast relocalization (`fast_relocalization: 1`), online temporal calibration and the AR demo were not tested.
- The upstream Dockerfile's unbounded `make -j` / `catkin build` needs a CPU cap on shared hosts (legacy builder `--cpuset-cpus`). The upstream image still builds as-is today, because the kinetic-perception image's apt sources still work and googlesource still serves Ceres 1.12.0.
- pose_graph aborts (SIGABRT) on shutdown because its threads are never joined (upstream). This is harmless after the save.
- Timings: real-time playback kept up with the data even at host loadavg up to 36 (16 cores shared with other replications).

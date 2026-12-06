#!/bin/bash
# Headless VINS-Mono demo of the ICRA 2018 paper (relocalization, 4-DoF global pose graph optimization,
# map merging, map save/load) on two EuRoC sequences recorded in the same room (default V1_01_easy then
# V1_02_medium; same Vicon frame, so map consistency across sequences can be measured):
#  session "merge": feature_tracker + vins_estimator + pose_graph (loop closure on); play SEQ1, save the
#                   pose graph ('s' on pose_graph stdin, as in README 3.3.1), then play SEQ2 in the same
#                   session -> pose_graph detects a new sequence and must merge it into the map (README 3.2)
#  session "reuse": fresh processes with load_previous_pose_graph=1 loading the map saved after SEQ1;
#                   play SEQ2 only -> it must relocalize into the loaded map frame (README 3.3.2)
# Evaluation (eval_vins.py / count_loops.py): ATE of VIO-only (vins_result_no_loop.csv) vs pose graph
# (vins_result_loop.csv), loop closures stored in the saved graphs, and the joint/transfer ATE that is
# only small if both sequences end up in one consistent frame.
# Args: [SEQ1 SEQ2]. Env: DATA=/data (bags/<SEQ>.bag, EuRoC/<SEQ>/mav0/...), OUT=/tmp/vins_out, RATE=1.0
source /opt/ros/kinetic/setup.bash
source /root/catkin_ws/devel/setup.bash
DATA=${DATA:-/data}; OUT=${OUT:-/tmp/vins_out}; RATE=${RATE:-1.0}
S1=${1:-V1_01_easy}; S2=${2:-V1_02_medium}
WS=/root/catkin_ws/src/VINS-Mono
PORT=$(echo "$ROS_MASTER_URI" | sed -E 's|.*:([0-9]+).*|\1|'); PORT=${PORT:-11490}
export ROS_LOG_DIR=$OUT/roslog
mkdir -p "$OUT" "$ROS_LOG_DIR"
echo "[demo] host: $(nproc) CPUs, $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | xargs); loadavg $(cut -d' ' -f1-3 /proc/loadavg)"

for S in $S1 $S2; do
  GT=$DATA/EuRoC/$S/mav0/state_groundtruth_estimate0/data.csv
  [ -s "$GT" ] || { echo "[demo] missing $GT (run docker/demo/fetch_euroc.sh <data> $S)"; echo "[demo] RESULT: FAIL"; exit 1; }
  if [ ! -s "$DATA/bags/$S.bag" ]; then
    mkdir -p "$DATA/bags" && python /opt/demo/asl_to_bag.py "$DATA/EuRoC/$S" "$DATA/bags/$S.bag" || { echo "[demo] RESULT: FAIL"; exit 1; }
  fi
done
GT1=$DATA/EuRoC/$S1/mav0/state_groundtruth_estimate0/data.csv
GT2=$DATA/EuRoC/$S2/mav0/state_groundtruth_estimate0/data.csv

roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
RC=$!; sleep 4

wait_for() { # file pattern min_count timeout
  local n=0; while [ $n -lt $4 ]; do
    [ "$(grep -c "$2" "$1" 2>/dev/null)" -ge "$3" ] && return 0; sleep 1; n=$((n+1)); done; return 1; }

start_session() { # name load_flag
  local D=$OUT/$1; mkdir -p "$D/pose_graph"
  sed -e "s|^output_path:.*|output_path: \"$D/\"|" \
      -e "s|^pose_graph_save_path:.*|pose_graph_save_path: \"$D/pose_graph/\"|" \
      -e "s|^load_previous_pose_graph:.*|load_previous_pose_graph: $2|" \
      -e "s|^save_image:.*|save_image: 0|" -e "s|^show_track:.*|show_track: 0|" \
      $WS/config/euroc/euroc_config.yaml > "$D/config.yaml"
  rm -f "$D/pg_stdin"; mkfifo "$D/pg_stdin"
  roslaunch /opt/demo/vins_headless.launch config_path:="$D/config.yaml" > "$D/estimator.log" 2>&1 &
  RL=$!
  stdbuf -oL -eL rosrun pose_graph pose_graph __name:=pose_graph _config_file:="$D/config.yaml" \
      _visualization_shift_x:=0 _visualization_shift_y:=0 _skip_cnt:=0 _skip_dis:=0.0 \
      < "$D/pg_stdin" > "$D/pose_graph.log" 2>&1 &
  PG=$!
  exec 3> "$D/pg_stdin"
  wait_for "$D/pose_graph.log" "load pose graph finish\|no previous pose graph" 1 180 || echo "[demo] $1: pose_graph did not start"
  grep -E "load pose graph time|lode pose graph error" "$D/pose_graph.log" | sed "s/^/[demo] $1: /"
  sleep 3
}
play() { # name seq
  echo "[demo] $1: playing $2 (rate $RATE), loadavg $(cut -d' ' -f1-3 /proc/loadavg)"
  local t0=$(date +%s)
  rosbag play -q -r "$RATE" "$DATA/bags/$2.bag" --topics /cam0/image_raw /imu0 > /dev/null 2>&1
  sleep 6
  echo "[demo] $1: $2 done in $(( $(date +%s) - t0 )) s, loadavg $(cut -d' ' -f1-3 /proc/loadavg)"
}
save_graph() { # name dest
  local D=$OUT/$1 n
  n=$(grep -c "save pose graph finish" "$D/pose_graph.log")
  echo s >&3
  wait_for "$D/pose_graph.log" "save pose graph finish" $((n+1)) 300 || echo "[demo] $1: save timed out"
  grep "save pose graph time" "$D/pose_graph.log" | tail -n1 | sed "s/^/[demo] $1: /"
  rm -rf "$2"; cp -r "$D/pose_graph" "$2"
}
stop_session() {
  exec 3>&-
  # pose_graph never joins its threads, so SIGINT ends it with "terminate called without an active
  # exception" / SIGABRT (upstream behaviour, after the graph has been saved) - silence the job message
  kill -INT $RL $PG 2>/dev/null; sleep 3; kill -9 $PG 2>/dev/null; { wait $RL $PG; } 2>/dev/null
  echo "[demo] session stopped (pose_graph aborts on SIGINT: upstream threads are never joined)"
}

FAIL=0
check() { # description condition(python expr)
  if python -c "import sys; sys.exit(0 if ($2) else 1)"; then echo "[demo] check OK  : $1"; else echo "[demo] check FAIL: $1"; FAIL=1; fi; }
ev() { # VAR label result.csv gt...
  local v=$1; shift
  python /opt/demo/eval_vins.py "$@" > "$OUT/eval.tmp" 2>&1
  grep -v '^EVAL' "$OUT/eval.tmp"; printf -v "$v" '%s' "$(grep '^EVAL' "$OUT/eval.tmp")"; }
val() { echo "$1" | tr '|' '\n' | grep "^$2=" | cut -d= -f2; }

echo "================ [demo] session merge: $S1 -> save map -> $S2 ================"
start_session merge 0
play merge $S1
save_graph merge "$OUT/map_$S1"
cp "$OUT/merge/vins_result_loop.csv" "$OUT/merge/loop_after_$S1.csv"
play merge $S2
save_graph merge "$OUT/map_merged"
stop_session
grep -c "optimize pose graph" "$OUT/merge/pose_graph.log" | sed 's/^/[demo] merge: 4-DoF pose graph optimizations run: /'
grep -E "new sequence|sequence cnt" "$OUT/merge/pose_graph.log" | sed 's/^/[demo] merge: /'
grep -iE "discontinue|failure|restart" "$OUT/merge/estimator.log" | sort | uniq -c | head -n 5 | sed 's/^/[demo] merge estimator: /'
ev E_VIO1 "VIO-only $S1" "$OUT/merge/vins_result_no_loop.csv" "$GT1"
ev E_LOOP1 "loop $S1" "$OUT/merge/loop_after_$S1.csv" "$GT1"
ev E_VIOM "VIO-only $S1+$S2" "$OUT/merge/vins_result_no_loop.csv" "$GT1" "$GT2"
ev E_MERGE "merged $S1+$S2" "$OUT/merge/vins_result_loop.csv" "$GT1" "$GT2"
L1=$(python /opt/demo/count_loops.py "$OUT/map_$S1/pose_graph.txt" "$GT1" "$GT2"); echo "[demo] map after $S1: $L1"
LM=$(python /opt/demo/count_loops.py "$OUT/map_merged/pose_graph.txt" "$GT1" "$GT2"); echo "[demo] merged map: $LM"

echo "================ [demo] session reuse: load map of $S1, play $S2 ================"
rm -rf "$OUT/reuse"; mkdir -p "$OUT/reuse"; cp -r "$OUT/map_$S1" "$OUT/reuse/pose_graph"
start_session reuse 1
play reuse $S2
save_graph reuse "$OUT/map_reused"
stop_session
grep -c "optimize pose graph" "$OUT/reuse/pose_graph.log" | sed 's/^/[demo] reuse: 4-DoF pose graph optimizations run: /'
# vins_result_loop.csv of this session holds the loaded SEQ1 keyframes (sequence 0, base frame) plus the
# relocalized SEQ2 keyframes, so a single SE3 fit / the SEQ1 alignment tests frame consistency
ev E_VIOR "VIO-only $S2 (reuse session)" "$OUT/reuse/vins_result_no_loop.csv" "$GT2"
ev E_REUSE "reused map $S1 + relocalized $S2" "$OUT/reuse/vins_result_loop.csv" "$GT1" "$GT2"
LR=$(python /opt/demo/count_loops.py "$OUT/map_reused/pose_graph.txt" "$GT1" "$GT2"); echo "[demo] reused map: $LR"
kill -INT $RC 2>/dev/null; wait $RC 2>/dev/null

echo "================ [demo] summary ================"
printf '%-44s %10s\n' "trajectory" "ATE_m"
printf '%-44s %10s\n' "$S1 VIO only (own SE3)" "$(val "$E_VIO1" ate1)"
printf '%-44s %10s\n' "$S1 with loop closure (own SE3)" "$(val "$E_LOOP1" ate1)"
printf '%-44s %10s\n' "$S2 VIO only, merge session (own SE3)" "$(val "$E_VIOM" ate2)"
printf '%-44s %10s\n' "$S2 merged map (own SE3)" "$(val "$E_MERGE" ate2)"
printf '%-44s %10s\n' "$S1+$S2 VIO only, ONE SE3" "$(val "$E_VIOM" joint)"
printf '%-44s %10s\n' "$S1+$S2 merged map, ONE SE3" "$(val "$E_MERGE" joint)"
printf '%-44s %10s\n' "$S2 merged, using $S1 alignment" "$(val "$E_MERGE" transfer)"
printf '%-44s %10s\n' "$S2 VIO only, reuse session (own SE3)" "$(val "$E_VIOR" ate1)"
printf '%-44s %10s\n' "$S1 map + relocalized $S2, ONE SE3" "$(val "$E_REUSE" joint)"
printf '%-44s %10s\n' "$S2 relocalized, using $S1 map alignment" "$(val "$E_REUSE" transfer)"
echo "[demo] loops: after $S1 ${L1#LOOPS|}; merged ${LM#LOOPS|}; reuse ${LR#LOOPS|}"

check "$S1 VIO-only ATE < 0.3 m" "0$(val "$E_VIO1" ate1) > 0 and 0$(val "$E_VIO1" ate1) < 0.3"
check "$S1 loop-closure ATE < 0.15 m" "0$(val "$E_LOOP1" ate1) > 0 and 0$(val "$E_LOOP1" ate1) < 0.15"
check "loop closures detected within $S1" "$(val "$L1" intra1) >= 1"
check "merge: $S2 keyframes looped to $S1 keyframes" "$(val "$LM" cross) >= 1"
check "merge: joint ATE (one SE3 for both) < 0.2 m" "0$(val "$E_MERGE" joint) > 0 and 0$(val "$E_MERGE" joint) < 0.2"
check "reuse: map loaded and $S2 looped to loaded $S1 keyframes" "$(val "$LR" cross) >= 1"
check "reuse: $S2 in loaded map frame, ATE with $S1 alignment < 0.2 m" "0$(val "$E_REUSE" transfer) > 0 and 0$(val "$E_REUSE" transfer) < 0.2"
[ $FAIL -eq 0 ] && echo "[demo] RESULT: PASS" || { echo "[demo] RESULT: FAIL"; exit 1; }

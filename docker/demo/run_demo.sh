#!/bin/bash
# Headless demo of "Online Temporal Calibration for Monocular Visual-Inertial Systems" (Qin & Shen, IROS 2018),
# the estimate_td option of VINS-Mono. Protocol of the paper (Sect. IV-C1): add a fixed offset to the IMU
# timestamps of EuRoC sequences, run the monocular VIO (feature_tracker + vins_estimator, no loop closure)
# with temporal calibration on (estimate_td: 1, initial td 0) and off (estimate_td: 0, td fixed at 0), then
#  - compare the estimated td (printed by vins_estimator) with the injected offset  (paper Table II, Fig. 9)
#  - compare the ATE RMSE of the VIO trajectory with calibration on vs off           (paper Table II, Fig. 7)
# Args: [SEQ ...] (default V1_01_easy MH_05_difficult). Env: DATA=/data (bags/<SEQ>.bag + EuRoC/<SEQ>/mav0 GT),
# OUT=/tmp/vins_td, OFFSETS="0 5 15 30" (ms, added to IMU stamps), MODES="on off", PAR=3 (runs in parallel,
# each with its own roscore on port base+k inside the container), RATE=1.0 (bag playback rate),
# EVAL_ONLY=1 (skip the runs, re-evaluate $OUT/runs).
source /opt/ros/kinetic/setup.bash
source /root/catkin_ws/devel/setup.bash
DATA=${DATA:-/data}; OUT=${OUT:-/tmp/vins_td}; RATE=${RATE:-1.0}; PAR=${PAR:-3}
OFFSETS=${OFFSETS:-0 5 15 30}; MODES=${MODES:-on off}
SEQS=${*:-V1_01_easy MH_05_difficult}
WS=/root/catkin_ws/src/VINS-Mono
PORT0=$(echo "$ROS_MASTER_URI" | sed -E 's|.*:([0-9]+).*|\1|'); PORT0=${PORT0:-11525}
mkdir -p "$OUT/imu_bags" "$OUT/runs"
echo "[demo] host: $(nproc) CPUs, $(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | xargs); loadavg $(cut -d' ' -f1-3 /proc/loadavg)"
echo "[demo] sequences: $SEQS | injected IMU offsets (ms): $OFFSETS | estimate_td: $MODES | parallel: $PAR | rate $RATE"

# ---- data: original bags (camera topic used), IMU-only bags with shifted stamps
for S in $SEQS; do
  GT=$DATA/EuRoC/$S/mav0/state_groundtruth_estimate0/data.csv
  [ -s "$GT" ] || { echo "[demo] missing $GT (run docker/demo/fetch_euroc.sh <data> $S)"; echo "[demo] RESULT: FAIL"; exit 1; }
  if [ ! -s "$DATA/bags/$S.bag" ]; then
    mkdir -p "$DATA/bags" && python /opt/demo/asl_to_bag.py "$DATA/EuRoC/$S" "$DATA/bags/$S.bag" || { echo "[demo] RESULT: FAIL"; exit 1; }
  fi
  for D in $OFFSETS; do
    [ -s "$OUT/imu_bags/${S}_imu_${D}ms.bag" ] || python /opt/demo/imu_shift_bag.py "$DATA/bags/$S.bag" "$OUT/imu_bags/${S}_imu_${D}ms.bag" "$D" \
      || { echo "[demo] RESULT: FAIL"; exit 1; }
  done
done

run_one() { # seq offset_ms mode port
  local S=$1 D=$2 M=$3 P=$4 R=$OUT/runs/${1}_d${2}_td${3}
  local EST=0; [ "$M" = on ] && EST=1
  rm -rf "$R"; mkdir -p "$R/roslog"
  sed -e "s|^imu_topic:.*|imu_topic: \"/imu0_shift\"|" \
      -e "s|^output_path:.*|output_path: \"$R/\"|" -e "s|^pose_graph_save_path:.*|pose_graph_save_path: \"$R/pg/\"|" \
      -e "s|^loop_closure:.*|loop_closure: 0|" -e "s|^estimate_td:.*|estimate_td: $EST|" -e "s|^td:.*|td: 0.0|" \
      -e "s|^save_image:.*|save_image: 0|" -e "s|^show_track:.*|show_track: 0|" \
      $WS/config/euroc/euroc_config.yaml > "$R/config.yaml"
  export ROS_MASTER_URI=http://localhost:$P ROS_LOG_DIR=$R/roslog
  roscore -p $P > "$R/roscore.log" 2>&1 & local RC=$!
  sleep 5
  roslaunch /opt/demo/vins_headless.launch config_path:="$R/config.yaml" > "$R/estimator.log" 2>&1 & local RL=$!
  sleep 5
  local t0=$(date +%s) l0=$(cut -d' ' -f1 /proc/loadavg)
  rosbag play -q -r "$RATE" "$DATA/bags/$S.bag" "$OUT/imu_bags/${S}_imu_${D}ms.bag" --topics /cam0/image_raw /imu0_shift > "$R/play.log" 2>&1
  sleep 5
  kill -INT $RL; wait $RL 2>/dev/null; kill -INT $RC; wait $RC 2>/dev/null
  echo "[demo] run $S offset ${D} ms estimate_td $M: $(( $(date +%s) - t0 )) s, loadavg $l0 -> $(cut -d' ' -f1 /proc/loadavg)"
}

# ---- job list; PAR workers, worker k runs jobs k, k+PAR, ... on master port PORT0+k
JOBS=(); for S in $SEQS; do for D in $OFFSETS; do for M in $MODES; do JOBS+=("$S $D $M"); done; done; done
echo "[demo] ${#JOBS[@]} runs"
T0=$(date +%s)
[ -n "$EVAL_ONLY" ] && PAR=0   # EVAL_ONLY=1: re-evaluate the runs already in $OUT/runs
for k in $(seq 0 $((PAR-1))); do
  ( for ((j=k; j<${#JOBS[@]}; j+=PAR)); do run_one ${JOBS[$j]} $((PORT0+k)); done ) &
done
wait
echo "[demo] all runs done in $(( $(date +%s) - T0 )) s, loadavg $(cut -d' ' -f1-3 /proc/loadavg)"

# ---- evaluation
FAIL=0
check() { if python -c "import sys; sys.exit(0 if ($2) else 1)"; then echo "[demo] check OK  : $1"; else echo "[demo] check FAIL: $1"; FAIL=1; fi; }
val() { echo "$1" | tr '|' '\n' | grep "^$2=" | cut -d= -f2; }
declare -A E
for J in "${JOBS[@]}"; do set -- $J
  E["$1 $2 $3"]=$(python /opt/demo/eval_td.py "$OUT/runs/${1}_d${2}_td${3}" "$DATA/EuRoC/$1/mav0/state_groundtruth_estimate0/data.csv" "$2")
  grep -hE "failure|restart|reboot" "$OUT/runs/${1}_d${2}_td${3}/estimator.log" | sed 's/\x1b\[[0-9;]*m//g' | sort | uniq -c | head -n 3 | sed "s/^/[demo] $1 d=$2 td=$3: /"
done
echo "================ [demo] summary (ATE RMSE of VIO, SE3-aligned; td in ms) ================"
printf '%-18s %7s | %9s %9s %9s %8s %8s | %9s\n' sequence inj_ms td_final td_mean2h td_at5s t_conv_s ATE_on ATE_off
for S in $SEQS; do for D in $OFFSETS; do
  on=${E["$S $D on"]}; off=${E["$S $D off"]}
  printf '%-18s %7s | %9s %9s %9s %8s %8s | %9s\n' $S $D "$(val "$on" td_final)" "$(val "$on" td_mean_last)" "$(val "$on" td_at5s)" \
     "$(val "$on" t_conv)" "$(val "$on" ate)" "$(val "$off" ate)"
done; done
for S in $SEQS; do
  for D in $OFFSETS; do
    on=${E["$S $D on"]}
    [ -n "$on" ] || continue
    check "$S: estimated td within 3 ms of injected $D ms" "abs(float('$(val "$on" td_mean_last)' or 'nan') - $D) < 3"
    [ -n "${E["$S 0 on"]}" ] && [ "$D" != 0 ] && \
    check "$S: estimate_td on, ATE with $D ms offset < 1.5 x ATE at 0 ms + 0.02 m" \
      "float('$(val "$on" ate)' or 'nan') < 1.5*float('$(val "${E["$S 0 on"]}" ate)' or 'nan') + 0.02"
  done
  Dm=$(echo $OFFSETS | tr ' ' '\n' | sort -n | tail -n1)
  if [ -n "${E["$S $Dm off"]}" ] && [ "$Dm" != 0 ]; then
    check "$S: at $Dm ms, ATE without calibration > ATE with calibration" \
      "not float('$(val "${E["$S $Dm on"]}" ate)' or 'nan') >= float('$(val "${E["$S $Dm off"]}" ate)' or 'nan')"
  fi
done
[ $FAIL -eq 0 ] && echo "[demo] RESULT: PASS" || { echo "[demo] RESULT: FAIL"; exit 1; }

#!/bin/bash
# LiLoc demo: "lio" mode on nclt_120115 (prior map), then "relo" mode on nclt_130110 in that map.
# See the Dockerfile header for the data, the environment variables and the outputs.
set -o pipefail
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
here=$(dirname "$(readlink -f "$0")")
data=${DATA_DIR:-/data}
out=${OUT_DIR:-/out}
cores=${CORES:-3}
if [ "${FULL:-0}" = 1 ]; then  # the complete session nclt_130110 in the map of 1000 s, as in REPLICATION_LOG.md
  : "${PRIOR_SECONDS:=1000}" "${RELO_SECONDS:=1000000}" "${RUNS:=2}"
else                            # short version: the first part of both sessions
  : "${PRIOR_SECONDS:=300}" "${RELO_SECONDS:=240}" "${RUNS:=1}"
fi
export OMP_NUM_THREADS=$cores
export HOME=${LILOC_HOME:-$(mktemp -d)}
export ROS_HOME=$HOME/.ros
[ -w "$out" ] || out=$(mktemp -d)
echo "[demo] outputs in $out"
prior=$out/prior_${PRIOR_SECONDS}s
for bag in nclt_120115 nclt_130110; do
  seconds=$(rosbag info -y -k duration "$data/$bag.bag" 2>/dev/null | cut -d. -f1)
  echo "[demo] $bag.bag: ${seconds:-0} s"
  if [ "${FULL:-0}" = 1 ] && [ "${seconds:-0}" -lt 1000 ]; then
    echo "[demo] FULL=1 needs the long bags: run docker/fetch_nclt.sh <data> full, then convert_all.sh"
    exit 1
  fi
done

session() {  # name, mode, bag, rate, extra play.py arguments
  local name=$1 mode=$2 bag=$3 rate=$4 work launch_pid status
  shift 4
  work=$out/$name
  rm -rf "$work" && mkdir -p "$work"
  # save_map deletes savePCDDirectory before writing, also in relo mode where it holds the prior map:
  # every run gets its own directory (a copy of the prior map in relo mode)
  if [ "$mode" = relo ]; then cp -r "$prior/map" "$work/map"; else mkdir -p "$work/map"; fi
  echo "[demo] $name: $mode mode, $(basename "$bag") at ${rate}x, load $(cut -d' ' -f1-3 /proc/loadavg)"
  roslaunch "$here/headless.launch" mode:="$mode" pcd_dir:="$work/map" session_dir:="$work/session" \
      cores:="$cores" config:="${CONFIG:-nclt.yaml}" point_times:="${POINT_TIMES:-true}" > "$work/node.log" 2>&1 &
  launch_pid=$!
  until rosparam get /Sensors/sensor > /dev/null 2>&1; do
    kill -0 "$launch_pid" 2>/dev/null || break
    sleep 1
  done
  timeout "${TIME_LIMIT:-14400}" python3 "$here/play.py" "$bag" --rate "$rate" --out "$work" \
      "$@"
  status=$?
  kill -INT "$launch_pid" 2>/dev/null
  wait "$launch_pid"
  grep -aE 'process has died|exit code' "$work/node.log"
  # after a failed run the directory still has the files of the prior map: do not take them for results
  [ "$status" -eq 0 ] && cp "$work"/map/*.txt "$work"/
  echo "[demo] $name: warnings: $(grep -acE 'Large (velocity|bias)' "$work/node.log") IMU resets," \
       "$(grep -ac 'Not enough features' "$work/node.log") scans with too few features"
  return $status
}

if [ -s "$prior/map/singlesession_posegraph.g2o" ]; then
  echo "[demo] reusing the prior map in $prior"
else
  session "$(basename "$prior")" lio "$data/nclt_120115.bag" "${RATE_LIO:-1.0}" \
    --seconds "$PRIOR_SECONDS" || { echo "[demo] RESULT: FAIL"; exit 1; }
fi
python3 "$here/evaluate.py" score "$prior" "$data/nclt_120115_gt.csv"

if [ "${LIO_ON_NEW:-0}" = 1 ]; then
  session lio_new lio "$data/nclt_130110.bag" "${RATE_LIO:-1.0}" --seconds "$RELO_SECONDS"
  python3 "$here/evaluate.py" score "$out/lio_new" "$data/nclt_130110_gt.csv"
fi

init=${INIT_POSE:-$(python3 "$here/evaluate.py" init "$prior" "$data/nclt_120115_gt.csv" \
    "$data/nclt_130110.bag" "$data/nclt_130110_gt.csv")}
echo "[demo] initial pose in the prior map (x y yaw, from the ground truth, rounded): $init"
runs=()
for i in $(seq "$RUNS"); do
  # a run that ends early leaves no score and counts as failed in the verdict
  session "relo_$i" relo "$data/nclt_130110.bag" "${RATE_RELO:-1.0}" --seconds "$RELO_SECONDS" --init "$init" --save-session \
    && python3 "$here/evaluate.py" score "$out/relo_$i" "$data/nclt_130110_gt.csv" \
      --prior "$prior" --prior-gt "$data/nclt_120115_gt.csv"
  runs+=("$out/relo_$i")
done
# prints every criterion; the exit code covers the working parts, or all criteria with STRICT=1
strict=()
[ "${STRICT:-0}" = 1 ] && strict=(--strict)
python3 "$here/evaluate.py" verdict "${MAX_ATE:-1.54}" "${MIN_FRACTION:-0.95}" "${runs[@]}" "${strict[@]}" \
  | tee "$out/verdict.txt"
exit "${PIPESTATUS[0]}"

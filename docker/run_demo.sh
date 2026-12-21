#!/bin/bash
# Headless RATE demo: plays the first DURATION seconds of an Event Camera Dataset bag
# (default boxes_6dof, as in Table IV of the paper) into the feature detector + RATE
# tracker, records the tracks, and scores the first 30 trackers against KLT tracks on
# the DAVIS frames (rpg_feature_tracking_analysis).
#
# Environment: BAG (default /data/boxes_6dof.bag), DURATION (25), RATE (playback rate, 1.0),
#   FIRST (30), BEST_TRACKER (alignment_score), OUT_DIR (default: a new temp dir),
#   MAX_ERROR_PX (1.58 = 2 x Table IV 0.79 px), AGE_MIN_S / AGE_MAX_S (0.38 / 1.52 = 0.76 s / 2, x 2).
set -u
BAG=${BAG:-/data/boxes_6dof.bag}
DURATION=${DURATION:-25}
RATE=${RATE:-1.0}
FIRST=${FIRST:-30}
BEST_TRACKER=${BEST_TRACKER:-alignment_score}
MAX_ERROR_PX=${MAX_ERROR_PX:-1.58}
AGE_MIN_S=${AGE_MIN_S:-0.38}
AGE_MAX_S=${AGE_MAX_S:-1.52}
OUT_DIR=${OUT_DIR:-$(mktemp -d -t rate_demo_XXXX)}
mkdir -p "$OUT_DIR"
HERE=$(cd "$(dirname "$0")" && pwd)
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1

if [ ! -f "$BAG" ]; then
  echo "[demo] dataset bag not found: $BAG (mount the Event Camera Dataset bag at /data)"
  echo "[demo] RESULT: FAIL"
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/melodic/setup.bash
# shellcheck disable=SC1091
source "$HOME/catkin_ws/devel/setup.bash"

echo "[demo] bag=$BAG duration=${DURATION}s rate=${RATE}x best_tracker=$BEST_TRACKER out=$OUT_DIR"
roscore > "$OUT_DIR/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 1 30); do rosparam list > /dev/null 2>&1 && break; sleep 1; done
rosparam set use_sim_time true

roslaunch "$HERE/rate_headless.launch" best_tracker:="$BEST_TRACKER" > "$OUT_DIR/rate_nodes.log" 2>&1 &
LAUNCH=$!
rosbag record -O "$OUT_DIR/rate_out.bag" /haste_track /ev_feature_detection/seeds > "$OUT_DIR/record.log" 2>&1 &
RECORD=$!
sleep 6

START=$(date +%s.%N)
rosbag play --clock -q -r "$RATE" -u "$DURATION" -d 1 --topics /dvs/events -- "$BAG" > "$OUT_DIR/play.log" 2>&1
END=$(date +%s.%N)
echo "[demo] bag playback finished, wall time $(python -c "print('%.1f' % ($END - $START))") s"
sleep 5
kill -INT "$RECORD"; wait "$RECORD"
kill -INT "$LAUNCH"; wait "$LAUNCH"
kill -INT "$CORE"; wait "$CORE"

echo "[demo] tracker log lines with state updates: $(grep -c 'state updated' "$OUT_DIR/rate_nodes.log")"
echo "[demo] tracking failures removed by Eq.(3): $(grep -c 'Tracking failure' "$OUT_DIR/rate_nodes.log")"
python "$HERE/haste_bag_to_tracks.py" --record "$OUT_DIR/rate_out.bag" --dataset "$BAG" --out "$OUT_DIR/tracks_all.txt" || { echo "[demo] RESULT: FAIL"; exit 1; }
python "$HERE/eval_tracks.py" --tracks "$OUT_DIR/tracks_all.txt" --bag "$BAG" --first "$FIRST" --out_dir "$OUT_DIR/eval" | tee "$OUT_DIR/eval.log" | grep -v '%|'
METRICS=$(grep '^METRICS' "$OUT_DIR/eval.log")
[ -n "$METRICS" ] || { echo "[demo] RESULT: FAIL (evaluation did not finish)"; exit 1; }
ERR=$(echo "$METRICS" | sed 's/.*error_px=\([0-9.]*\).*/\1/')
AGE=$(echo "$METRICS" | sed 's/.*age_s=\([0-9.]*\).*/\1/')
VERDICT=$(python -c "print('PASS' if $ERR <= $MAX_ERROR_PX and $AGE_MIN_S <= $AGE <= $AGE_MAX_S else 'FAIL')")
echo "[demo] paper (Table IV, boxes_6dof first 25 s, RATE): error 0.79 px, lifespan 0.76 s"
echo "[demo] RESULT: $VERDICT (error ${ERR} px <= ${MAX_ERROR_PX}; age ${AGE} s in [${AGE_MIN_S}, ${AGE_MAX_S}])"

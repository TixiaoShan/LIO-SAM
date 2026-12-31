#!/bin/bash
# Plays a bag through the unmodified LIO-SAM nodes, without RViz, in the three configurations of the paper:
#   odom = LIO-odom (no GPS, no loop closure), gps = LIO-GPS (GPS factors), sam = LIO-SAM (GPS factors and loop closure).
# Environment: BAG, SETTINGS (yaml over config/params.yaml), CONFIGS, REPEATS, RATE, OUT_DIR,
#              GT (optional ground truth, "stamp x y z qx qy qz qw" with ECEF positions, instead of the GPS of the bag).
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
BAG=${BAG:-/data/campus_small_dataset.bag}
SETTINGS=${SETTINGS:-$HERE/campus.yaml}
CONFIGS=${CONFIGS:-odom gps sam}
REPEATS=${REPEATS:-1}
RATE=${RATE:-1}
GT=${GT:-}
OUT_DIR=${OUT_DIR:-}
if [ -z "$OUT_DIR" ] || [ ! -w "$OUT_DIR" ]; then OUT_DIR=$(mktemp -d); fi
export ROS_HOME="$OUT_DIR/ros"

if [ ! -f "$BAG" ]; then
    echo "[demo] bag not found: $BAG (see README.md, Sample datasets)"
    echo "[demo] RESULT: FAIL"
    exit 1
fi

set +u
# shellcheck disable=SC1091
source /root/catkin_ws/devel/setup.bash
set -u

cpu_stat() { cat /sys/fs/cgroup/cpu.stat 2>/dev/null; }

echo "[demo] LIO-SAM commit in this image: $(git -C /root/catkin_ws/src/LIO-SAM rev-parse HEAD 2>/dev/null || echo unknown)"
echo "[demo] $(basename "$BAG"), rate $RATE, configurations: $CONFIGS, $REPEATS run(s) each, output in $OUT_DIR"
RUNS=()
for repeat in $(seq "$REPEATS"); do
    for config in $CONFIGS; do
        case $config in
            odom) gps_topic=odometry/gpsz; loop=false ;;
            gps)  gps_topic=odometry/gps;  loop=false ;;
            sam)  gps_topic=odometry/gps;  loop=true ;;
            loop) gps_topic=odometry/gpsz; loop=true ;;   # the defaults of config/params.yaml
            *) echo "[demo] unknown configuration $config"; exit 1 ;;
        esac
        run="$OUT_DIR/$(basename "$BAG" .bag)_${config}_r${RATE}_$repeat"
        mkdir -p "$run"
        RUNS+=("$run")
        read -r load_start _ < /proc/loadavg

        roslaunch "$HERE/demo.launch" settings:="$SETTINGS" gps_topic:="$gps_topic" loop:="$loop" \
            > "$run/lio_sam.log" 2>&1 &
        launch_pid=$!
        for _ in $(seq 60); do
            rostopic list 2>/dev/null | grep -q lio_sam/mapping/path && break
            sleep 1
        done
        python "$HERE/recorder.py" "$run" > "$run/recorder.log" 2>&1 &
        recorder_pid=$!
        sleep 5

        cpu_stat > "$run/cpu_start.txt"
        start=$(date +%s.%N)
        timeout -s INT 3600 rosbag play -q -r "$RATE" "$BAG" > "$run/play.log" 2>&1
        end=$(date +%s.%N)
        cpu_stat > "$run/cpu_end.txt"
        sleep 10
        read -r load_end _ < /proc/loadavg
        printf 'rate %s\nstart %s\nend %s\nload_start %s\nload_end %s\n' \
            "$RATE" "$start" "$end" "$load_start" "$load_end" > "$run/run.txt"

        kill -INT "$recorder_pid"; wait "$recorder_pid"
        kill -INT "$launch_pid"; wait "$launch_pid"
        python "$HERE/evaluate.py" run "$run" "$BAG" "$SETTINGS" "$GT" "$HERE/campus_small_ends.txt"
    done
done
python "$HERE/evaluate.py" summary "${RUNS[@]}" | tee "$OUT_DIR/summary.txt"
grep -q "RESULT: FAIL" "$OUT_DIR/summary.txt" && exit 1
exit 0

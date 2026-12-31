#!/bin/bash
# 1. the authors' node on its default example (10 trials); 2. ten trials with trajectories; both checked by check.py
out="${OUT_DIR:-$(mktemp -d)}"
export ROS_HOME="$out/ros" ROSCONSOLE_STDOUT_LINE_BUFFERED=1
source /ws/devel/setup.bash
bench=/opt/bench/build/cover_bench
fail=0
echo "[demo] step 1: roslaunch opt_sfc, Mode 1, TestNum 10"
timeout 200 roscore > "$out/core.log" 2>&1 &
core=$!
until rostopic list > /dev/null 2>&1; do sleep 0.5; kill -0 $core || exit 1; done
timeout 150 python3 /opt/bench/record_map.py "$out/map_node.bin" &
rec=$!
timeout -s INT -k 20 150 roslaunch /opt/bench/sfc_headless.launch out:="$out" > "$out/node.log" 2>&1 &
pid=$!
for _ in $(seq 140); do
  grep -q "All Tests Finished" "$out/node.log" && break
  kill -0 $pid 2>/dev/null || break
  sleep 1
done
pkill -INT -P $pid 2>/dev/null; wait $pid
wait $rec || fail=1
pkill -INT -P $core 2>/dev/null; wait $core
python3 /opt/bench/check.py h5 "$out/dataset_10.h5" "$out/map_node.bin" || fail=1
echo "[demo] step 2: 10 obstacle maps of 20 x 20 x 5 m, corridor and GCOPTER trajectory (paper, 1000 trials: J 23.83, vol(P) 84.79, J1 19.66)"
echo "[demo] ours: released code; fix0: a copy of it that also counts L-BFGS failures; fix27: the copy with the corrected penalty; rils: DecompUtil"
timeout 200 $bench obstacle 10 1 "$out/bench.jsonl" "$out" 5 1 10,2.0,3.5,0 10,2.0,3.5,0,0 10,2.0,3.5,0,27 > "$out/bench.log" 2>&1 || fail=1
python3 /opt/bench/check.py bench "$out/bench.jsonl" || fail=1
if [ $fail = 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $fail

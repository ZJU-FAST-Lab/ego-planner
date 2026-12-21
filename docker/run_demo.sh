#!/bin/bash
# Headless EGO-Planner demo: for each scenario, launch the CPU quadrotor simulator + EGO-Planner
# (run_in_sim.launch without RViz), send a goal 36 m across the 40 x 40 m map as the README's RViz
# "2D Nav Goal" would, and record flight time, path length, energy, clearance and planning time.
#   SCENARIOS="mockamap forest:200:200 forest:800:0" TIMEOUT=120 GOAL_X=18 GOAL_Y=0 /opt/demo/run_demo.sh
# Scenario tokens: "mockamap" (upstream default Perlin-noise map, seed 127) or
# "forest:<pillars>:<rings>" (upstream random_forest generator, new random map each run).
# PASS: every trial reaches the goal with clearance >= 0.1 m and the mean planning time over all
# replans is <= 1.62 ms (2x the 0.81 ms of Table III in the paper).
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11351}
PORT=${ROS_MASTER_URI##*:}
SCENARIOS=${SCENARIOS:-"mockamap forest:200:200 forest:800:0"}
TIMEOUT=${TIMEOUT:-120}
GOAL_X=${GOAL_X:-18.0}
GOAL_Y=${GOAL_Y:-0.0}
OUT=${OUT:-$(mktemp -d -t ego_demo.XXXXXX)}
mkdir -p "$OUT"
echo "[demo] output folder: $OUT"
roscore -p "$PORT" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 1; done

i=0
for sc in $SCENARIOS; do
  i=$((i+1))
  IFS=: read -r kind pn cn <<< "$sc"
  if [ "$kind" = "forest" ]; then args="map_type:=forest p_num:=${pn:-200} c_num:=${cn:-200}"
  else args="map_type:=mockamap"; fi
  label="t${i}_${sc//:/_}"
  echo "[demo] ---- trial $i: $sc ----"
  rosparam delete / >/dev/null 2>&1
  stdbuf -oL roslaunch /opt/demo/launch/ego_headless.launch $args > "$OUT/$label.launch.log" 2>&1 &
  LP=$!
  python3 /opt/demo/monitor.py _label:="$label" _launch_log:="$OUT/$label.launch.log" _timeout:="$TIMEOUT" \
      _goal_x:="$GOAL_X" _goal_y:="$GOAL_Y" _traj_csv:="$OUT/$label.traj.csv" \
      2>&1 | grep -a '^\[trial\]\|^\[demo\]' | tee "$OUT/$label.result"
  kill -INT $LP; wait $LP 2>/dev/null
  sleep 3
done
kill -INT $CORE; wait $CORE 2>/dev/null

cat "$OUT"/*.launch.log | grep -ao 'total time:.\[42m[0-9.eE+-]*' | sed 's/.*42m//' > "$OUT/plan_times_s.txt"
grep -ah '^\[trial\]' "$OUT"/*.result > "$OUT/trials.txt"
n=$(wc -l < "$OUT/trials.txt")
pass=$(grep -c ' PASS ' "$OUT/trials.txt")
awk '{for(i=1;i<=NF;i++){split($i,a,"="); if(a[1]=="time")t+=a[2]; if(a[1]=="length")l+=a[2]; if(a[1]=="energy")e+=a[2]}} END{if(NR) printf "[demo] mean over %d trials: time=%.2f s length=%.2f m energy=%.1f (paper Table III EGO-Planner: 24.38 s, 42.24 m, 196.64)\n", NR, t/NR, l/NR, e/NR}' "$OUT/trials.txt"
tp=$(awk '{s+=$1; n++} END{if(n) printf "%.3f %d", s/n*1000, n; else print "nan 0"}' "$OUT/plan_times_s.txt")
mean_tp=${tp% *}; n_tp=${tp#* }
echo "[demo] planning time over all $n_tp replans: mean $mean_tp ms (paper Table III: 0.81 ms; threshold 1.62 ms)"
if [ "$n" -gt 0 ] && [ "$pass" -eq "$n" ] && awk -v m="$mean_tp" 'BEGIN{exit !(m+0 > 0 && m+0 <= 1.62)}'; then
  echo "[demo] RESULT: PASS ($pass/$n trials reached the goal collision-free, mean t_plan $mean_tp ms)"; exit 0
else
  echo "[demo] RESULT: FAIL ($pass/$n trials reached the goal collision-free, mean t_plan $mean_tp ms)"; exit 1
fi

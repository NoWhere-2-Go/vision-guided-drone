#!/bin/bash
# Repeated landings from random start points, scored against Gazebo's ground truth.
# Starts a fresh simulator, agent and detection for every run, so nothing else may be
# running. Run it in the container:
#
#   bash /tools/run_landings.sh 10                       # fixed marker
#   SPEED=0.5 bash /tools/run_landings.sh 10             # marker on a pad moving at 0.5 m/s
#   SPEED=0.5 TURN=6 bash /tools/run_landings.sh 10      # ...turning at 6 deg/s
#
# Each run flies to 1-3.5 m from the marker at 5 m, turned through a random heading up
# to +/-90 degrees, then searches and lands. With SPEED, the pad starts 2.5-3.5 m from
# the drone, the drone flies to 0.5-2 m from it, and the pad sets off in a random
# direction when the drone starts searching. Settings come from config/landing.yaml.
# Each run takes about 1.5 minutes. Logs and recordings go to $OUT (default
# /tmp/landings); score them again any time with
#   python3 /tools/eval_landing.py --report /tmp/landings/run*.csv
RUNS=${1:-10}
SPEED=${SPEED:-0}; TURN=${TURN:-0}; SEED=${SEED:-$RANDOM}; OUT=${OUT:-/tmp/landings}
TOOLS=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash; source /opt/px4_ws/install/setup.bash; source /ws/install/setup.bash
PARAMS=$(ros2 pkg prefix vision_landing)/share/vision_landing/config/landing.yaml
PATTERNS=("[d]etect.launch" "[p]arameter_bridge" "[m]arker_node" "[e]val_landing" "[l]anding_node"
          "[m]oving_target" "[M]icroXRCEAgent" "[b]in/px4" "[g]z sim" "[s]leep 400")

stop_all() {
  for pat in "${PATTERNS[@]}"; do pkill -f "$pat" 2>/dev/null; done
  for _ in $(seq 20); do
    pgrep -f "[b]in/px4|[g]z sim|[p]arameter_bridge" >/dev/null || return 0; sleep 1
  done
  for pat in "${PATTERNS[@]}"; do pkill -9 -f "$pat" 2>/dev/null; done; sleep 2
}
if pgrep -f "[b]in/px4|[g]z sim|[l]anding_node" >/dev/null; then
  echo "The simulator or landing_node is already running; stop it first." >&2; exit 1
fi
trap stop_all EXIT
exec 2> >(grep -v --line-buffered 'Terminated' >&2)  # bash reports each process stop_all ends
mkdir -p "$OUT"; rm -f "$OUT"/run*.csv
echo "$RUNS run(s), seed $SEED, $( [ "$SPEED" != 0 ] && echo "target at $SPEED m/s turning $TURN deg/s" || echo "fixed marker"); logs in $OUT"

for i in $(seq 1 "$RUNS"); do
  read -r pn pe n e yaw heading < <(python3 -c "
import math, random
random.seed($SEED * 1000 + $i)
moving = '$SPEED' != '0'
d, a = (random.uniform(2.5, 3.5), random.uniform(0, 2 * math.pi)) if moving else (0.0, 0.0)
pn, pe = d * math.cos(a), d * math.sin(a)          # marker, from the drone's start
r, b = random.uniform(0.5, 2.0) if moving else random.uniform(1.0, 3.5), random.uniform(0, 2 * math.pi)
print(f'{pn:.2f} {pe:.2f} {pn + r * math.cos(b):.2f} {pe + r * math.sin(b):.2f} '
      f'{random.uniform(-90, 90):.0f} {random.uniform(0, 360):.0f}')")

  (sleep 400; echo shutdown) | start-sim.sh > "$OUT/sim$i.log" 2>&1 &
  MicroXRCEAgent udp4 -p 8888 > "$OUT/agent$i.log" 2>&1 &
  sleep 28  # Gazebo starts, PX4 connects and its estimator settles
  if [ "$SPEED" != "0" ]; then
    python3 "$TOOLS/moving_target.py" spawn --north "$pn" --east "$pe" > "$OUT/target$i.log" 2>&1 || {
      echo "run $i: could not place the pad"; stop_all; continue; }
  fi
  ros2 launch vision_landing detect.launch.py > "$OUT/detect$i.log" 2>&1 &
  sleep 8
  python3 "$TOOLS/eval_landing.py" "$OUT/run$i.csv" 100000 > "$OUT/eval$i.log" 2>&1 &  # until stopped
  target=""
  if [ "$SPEED" != "0" ]; then
    python3 "$TOOLS/moving_target.py" drive --speed "$SPEED" --turn-rate "$TURN" --heading "$heading" \
      --start-on search approach --stop-on done failed land --stop-after 4 --timeout 240 \
      >> "$OUT/target$i.log" 2>&1 &
    target=$!
  fi
  sleep 2
  start=$(date +%s)
  # SIGINT: `ros2 run` passes that on to the node; it may not pass on the default SIGTERM.
  timeout -s INT -k 10 240 ros2 run vision_landing landing_node --ros-args --params-file "$PARAMS" \
    -p mode:=land -p takeoff_altitude:=5.0 -p goto_north:="$n" -p goto_east:="$e" -p goto_yaw_deg:="$yaw" \
    > "$OUT/run$i.log" 2>&1
  took=$(( $(date +%s) - start ))
  # The pad stops 4 s after touchdown; don't wait for it longer than that.
  for _ in $(seq 8); do [ -n "$target" ] && kill -0 "$target" 2>/dev/null && sleep 1; done
  sleep 1
  result=$(grep -E 'Mission (complete|failed|ended)' "$OUT/run$i.log" | sed 's/.*landing_node\]: //')
  echo "run $i: to N=$n E=$e, turned $yaw deg$([ -n "$target" ] && echo ", pad from N=$pn E=$pe heading $heading deg"):" \
       "${result:-no result (timed out?)} in $took s, lost the marker $(grep -c 'State: lost' "$OUT/run$i.log") time(s)" \
       "$(grep -q 'Battery unhealthy' "$OUT/sim$i.log" && echo '[PX4 work queues stalled, see README]')"
  stop_all
done

python3 "$TOOLS/eval_landing.py" --report $(ls "$OUT"/run*.csv | sort -V)

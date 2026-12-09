#!/usr/bin/env bash
# One command: Isaac Sim (Meshari scene, Sim -> Real, Play) + rosbridge to the real arm.
# Close the tuner first: rosbridge needs the board's USB port.
#
# Other paths:  MESHARI_SCENE=/path/Meshari2arm_O6.usd  ISAAC_SIM=/path/isaac-sim.sh  tools/start_sim2real.sh
cd "$(dirname "$0")/.."
SCENE="${MESHARI_SCENE:-$HOME/Desktop/Mesharimovmentarm/Meshari2arm_O6.usd}"
ISAAC="${ISAAC_SIM:-$HOME/isaacsim/isaac-sim.sh}"
[ -f "$SCENE" ] || { echo "Scene not found: $SCENE  (set MESHARI_SCENE=/path/Meshari2arm_O6.usd)"; exit 1; }
[ -x "$ISAAC" ] || { echo "Isaac Sim not found: $ISAAC  (set ISAAC_SIM=/path/isaac-sim.sh)"; exit 1; }
if fuser /dev/ttyACM0 >/dev/null 2>&1; then
  echo "The board port is busy (tuner open?). Close it, then run this again."; exit 1
fi
python3 "rosbridge 1.py" &
ROS=$!
trap 'kill $ROS 2>/dev/null' EXIT
"$ISAAC" --exec "$PWD/isaac-sim/real_link.py $SCENE --mode sim2real --play"

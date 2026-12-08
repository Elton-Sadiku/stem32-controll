#!/usr/bin/env bash
# One command: Isaac Sim (Meshari scene, Sim -> Real, Play) + rosbridge to the real arm.
# Close the tuner first: rosbridge needs the board's USB port.
cd "$(dirname "$0")/.."
if fuser /dev/ttyACM0 >/dev/null 2>&1; then
  echo "The board port is busy (tuner open?). Close it, then run this again."; exit 1
fi
python3 "rosbridge 1.py" &
ROS=$!
trap 'kill $ROS 2>/dev/null' EXIT
~/isaacsim/isaac-sim.sh --exec "$PWD/isaac-sim/real_link.py /home/elton/Desktop/Mesharimovmentarm/Meshari2arm_O6.usd --mode sim2real --play"

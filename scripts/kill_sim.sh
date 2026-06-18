#!/bin/bash
echo "Force-killing all simulation processes..."

# Kill the tmux session
tmux kill-session -t target_tracking_sim 2>/dev/null
tmux kill-server 2>/dev/null

# Force kill all related binaries
killall -9 gzserver gzclient arducopter sim_vehicle.py mavproxy.py python3 _ros2_daemon ruby 2>/dev/null

echo "All simulation tasks have been killed. Your environment is clean."

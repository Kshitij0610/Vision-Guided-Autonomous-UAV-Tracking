#!/bin/bash
# Remove set -e to prevent tmux has-session from aborting the script

SESSION_NAME="target_tracking_sim"

# Check if tmux session already exists safely
if tmux has-session -t $SESSION_NAME 2>/dev/null; then
    echo "Session $SESSION_NAME already exists. Attaching to it."
    tmux attach-session -t $SESSION_NAME
    exit 0
fi

# Create a new tmux session
tmux new-session -d -s $SESSION_NAME

# Window 1: Physics Backend
tmux rename-window -t $SESSION_NAME:0 'Physics'
tmux send-keys -t $SESSION_NAME:Physics "echo 'Using ArduPilot internal physics instead of JSON backend'" C-m

# Wait a second for the backend to start
sleep 1

# Window 2: ArduPilot SITL
tmux new-window -t $SESSION_NAME -n 'SITL'
tmux send-keys -t $SESSION_NAME:SITL "cd ~/ardupilot/ArduCopter && sim_vehicle.py -v ArduCopter -f gazebo-iris --add-param-file ~/ros2_ws/src/target_tracking_sim/config/gimbal.param --out 127.0.0.1:14555 --console" C-m

# Wait a bit for SITL to initialize
sleep 5

# Window 3: ROS 2 Gazebo and MAVROS
tmux new-window -t $SESSION_NAME -n 'ROS2'
tmux send-keys -t $SESSION_NAME:ROS2 "source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash && ros2 launch target_tracking_sim target_tracking.launch.py" C-m

# Window 4: MAVProxy Command Center
tmux new-window -t $SESSION_NAME -n 'MAVProxy'
# Explain how to arm and takeoff
tmux send-keys -t $SESSION_NAME:MAVProxy "echo 'To takeoff, type these commands in the SITL console (Window 1):'" C-m
tmux send-keys -t $SESSION_NAME:MAVProxy "echo '  mode guided'" C-m
tmux send-keys -t $SESSION_NAME:MAVProxy "echo '  arm throttle'" C-m
tmux send-keys -t $SESSION_NAME:MAVProxy "echo '  takeoff 5'" C-m
tmux send-keys -t $SESSION_NAME:MAVProxy "echo 'Then MAVROS can be used to send velocity commands to /mavros/setpoint_velocity/cmd_vel_unstamped'" C-m

# Select the SITL window so the user sees the ArduPilot console
tmux select-window -t $SESSION_NAME:SITL

echo "Stack launched successfully in tmux session: $SESSION_NAME"

# Attach to the session
tmux attach-session -t $SESSION_NAME

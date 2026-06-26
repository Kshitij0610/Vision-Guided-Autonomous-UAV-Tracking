#!/bin/bash
set -e

echo "Installing missing dependencies..."
sudo apt-get update
sudo apt-get install -y gazebo libgazebo-dev \
    ros-humble-gazebo-ros-pkgs ros-humble-gazebo-msgs \
    ros-humble-geographic-msgs ros-humble-diagnostic-updater \
    ros-humble-eigen-stl-containers ros-humble-angles \
    ros-humble-rqt-image-view \
    geographiclib-tools tmux python3-pip xterm python3-rosdep
    
# Ardupilot specific dependencies
sudo apt-get install -y git g++ python3-dev python3-opencv python3-wxgtk4.0 \
    python3-pip python3-matplotlib python3-lxml python3-yaml

pip3 install future pymavlink MAVProxy empy==3.3.4 pexpect ultralytics

echo "Setting up geographiclib datasets..."
sudo geographiclib-get-geoids egm96-5 || true

# Clone ArduPilot if absent
if [ ! -d "$HOME/ardupilot/.git" ]; then
    echo "Cloning ArduPilot..."
    if [ -d "$HOME/ardupilot" ]; then
        echo "Backing up existing files..."
        mv $HOME/ardupilot $HOME/ardupilot_backup
    fi
    git clone https://github.com/ArduPilot/ardupilot.git $HOME/ardupilot
    cd $HOME/ardupilot
    git checkout Copter-4.4
    git submodule update --init --recursive
    # Restore the JSON backend we created
    if [ -f "$HOME/ardupilot_backup/Tools/autotest/json/antigravity_physics.py" ]; then
        echo "Restoring antigravity_physics.py..."
        mkdir -p $HOME/ardupilot/Tools/autotest/json
        mv $HOME/ardupilot_backup/Tools/autotest/json/antigravity_physics.py $HOME/ardupilot/Tools/autotest/json/
        chmod +x $HOME/ardupilot/Tools/autotest/json/antigravity_physics.py
        rm -rf $HOME/ardupilot_backup
    fi
    # Install prerequisites for ArduPilot
    Tools/environment_install/install-prereqs-ubuntu.sh -y
else
    echo "ArduPilot already exists at $HOME/ardupilot"
fi

# Setup ROS 2 workspace dependencies
cd $HOME/ros2_ws/src

# Clone MAVROS if absent
if [ ! -d "$HOME/ros2_ws/src/mavros" ]; then
    echo "Cloning MAVROS2..."
    git clone https://github.com/mavlink/mavros.git -b ros2
fi

# Clone ardupilot_gazebo if absent into gazebo_plugins/src
mkdir -p $HOME/gazebo_plugins/src
if [ ! -d "$HOME/gazebo_plugins/src/ardupilot_gazebo" ]; then
    echo "Cloning ardupilot_gazebo..."
    cd $HOME/gazebo_plugins/src
    git clone https://github.com/ArduPilot/ardupilot_gazebo.git
fi

# Resolve missing dependencies using rosdep
echo "Resolving ROS 2 dependencies..."
sudo rosdep init || true
rosdep update
rosdep install --from-paths $HOME/ros2_ws/src --ignore-src -y --rosdistro humble

# Build workspace
echo "Building ROS 2 Workspace..."
cd $HOME/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to target_tracking_sim mavros

# Add exports to bashrc
if ! grep -q "GAZEBO_MODEL_PATH.*target_tracking_sim" $HOME/.bashrc; then
    echo "export GAZEBO_MODEL_PATH=\$GAZEBO_MODEL_PATH:$HOME/ros2_ws/src/target_tracking_sim/models" >> $HOME/.bashrc
fi

if ! grep -q "PATH.*ardupilot/Tools/autotest" $HOME/.bashrc; then
    echo "export PATH=\$PATH:$HOME/ardupilot/Tools/autotest" >> $HOME/.bashrc
fi

echo "Infrastructure installation complete."

# Target Tracking Simulation Stack (ROS 2 + Gazebo + ArduPilot)

This repository provides a complete, out-of-the-box physics simulation environment for a multirotor drone equipped with a downward-facing camera gimbal. It perfectly bridges ArduPilot SITL, Gazebo, and ROS 2 (Humble), allowing you to jump straight into testing autonomous Computer Vision and Target Tracking algorithms without wasting hours on infrastructure setup.

## 🚀 One-Command Setup

We have designed an all-in-one installation script that automatically downloads, compiles, and configures all necessary dependencies (ArduPilot, Gazebo Plugins, MAVROS, and ROS 2 workspaces).

```bash
# Make the script executable
chmod +x scripts/install_infrastructure.sh

# Run the automated setup
./scripts/install_infrastructure.sh
```

## 🎮 Running the Simulation

Everything is bundled into a single launch script that orchestrates `tmux` to start Gazebo, ArduPilot SITL, MAVProxy, MAVROS, and the Gimbal Controller Node in the background simultaneously.

```bash
# Launch the entire stack
./scripts/launch_stack.sh
```

To gracefully kill all background simulation processes and reset your environment, simply run:
```bash
./scripts/kill_sim.sh
```

---

## 📂 Repository Structure

* `scripts/install_infrastructure.sh` - Automated dependency and workspace setup.
* `scripts/launch_stack.sh` - Boots up the entire simulation stack using `tmux`.
* `scripts/kill_sim.sh` - Force-kills all simulation processes for a clean slate.
* `launch/target_tracking.launch.py` - The core ROS 2 launch file orchestrating MAVROS, Gazebo, and Python nodes.
* `models/drone_with_gimbal/model.sdf` - The custom drone model, fully integrated with ArduCopter physics and a revolute camera joint.
* `worlds/target_tracking.world` - The default Gazebo world file.
* `config/gimbal.param` - ArduPilot SITL parameters that default the gimbal to point straight down (-90 degrees).
* `target_tracking_sim/test_gimbal.py` - A ROS 2 Node that publishes continuous MAVROS commands to hold the gimbal pitch.

---

## 🧠 Adding Your Custom Tracking Algorithm

This repository is built as a standard Python ROS 2 package, making it incredibly easy to inject your own Python-based AI (OpenCV, PyTorch, YOLO, etc.).

**Where to add your code:**
1. Create your algorithm script inside the Python module: `target_tracking_sim/target_tracking_sim/my_tracker.py`.
2. Your script should be a ROS 2 node that subscribes to `/cam/image_raw` (using `cv_bridge` to get OpenCV frames).
3. Process the frame to find your target, and publish movement commands to `/mavros/setpoint_velocity/cmd_vel`.

**How to run it:**
1. Register your script in `setup.py` under `console_scripts` (e.g., `'my_tracker = target_tracking_sim.my_tracker:main'`).
2. Add your node to `launch/target_tracking.launch.py` so it starts automatically with the simulation.
3. Run `colcon build` in your workspace.

---

## 🛠️ Customizing the Simulation

### Adding Custom Drone Models
The drone physics and camera definitions live in `models/drone_with_gimbal/model.sdf`. 
If you want to use a custom frame, swap out the `iris_base` include. To adjust the camera perspective, edit the `<sensor name="cam">` pose, FOV, and resolution. Ensure the `libArduPilotPlugin.so` mappings align with your new model's joint names.

### Customizing the World
The world file is located at `worlds/target_tracking.world`. 
You can open Gazebo normally (`gazebo worlds/target_tracking.world`), drag and drop new objects, terrain, or buildings from the Insert tab, and save the world. The changes will automatically load next time you run `launch_stack.sh`.

### Adding Moving Actors (Moving Targets)
If you want to track a moving target (like a walking person or a moving car), you can add `<actor>` tags directly into `worlds/target_tracking.world`. Gazebo allows you to define waypoints and animations for actors, giving your drone a dynamic, unpredictable subject to follow!

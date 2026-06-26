# SITL Testing Manual: Target Tracking & Translation Pipeline

This manual outlines how to run and test the Phase 1 target tracking visual servoing pipeline in the ArduCopter SITL environment.

## 1. Environment Startup

All infrastructure has been packaged into the `launch_stack.sh` script.

1. Open a terminal and run the launch script:
   ```bash
   cd ~/ros2_ws/src/target_tracking_sim
   ./scripts/launch_stack.sh
   ```

2. Wait for the `tmux` session to initialize Gazebo and ArduPilot. You will see the Gazebo physics window and the ArduPilot `sim_vehicle.py` console.

3. The newly integrated `tracker_pipeline` ROS 2 node will automatically pop up an OpenCV window titled `UAV Target Tracking`.

## 2. Flight Initialization

Because we are simulating a physical drone, you must manually arm the drone and take off before the visual servoing can begin controlling it.

In the `sim_vehicle.py` MAVProxy console (which is attached to your terminal if you ran `launch_stack.sh`), enter the following commands sequentially:

```text
mode guided
arm throttle
takeoff 5
```

The drone will spool its motors and ascend to 5 meters.

## 3. Testing the OpenCV Pipeline

The downward-facing camera on the drone is now streaming to the `UAV Target Tracking` window.

### Interface & Controls
* **Mode Switch**: The bottom slider toggles between `YOLO` (1) and `MIL` (0) manual bounding box tracking.
* **Tuning PID**: The top sliders allow you to tune $K_p$, $K_i$, $K_d$, and Max Speed in real-time.
* **Draw Box**: If you switch to Mode 0 (MIL), you can click and drag a green box over any object in the Gazebo view. When you release your mouse, the drone will instantly begin tracking it.
* **YOLO Track**: By default, if the mode is 1, the tracker will automatically search for YOLO classes 0 (person) and 2 (car). *Note: You can use the Gazebo "Insert" tab to spawn a person or a car model into the world directly below the drone!*

### The Control Loop
Once a target is locked, the mathematical pipeline calculates pixel error, transforms it to the NED frame based on the drone's Yaw, and feeds it through Dual PIDs to compute $V_x$ and $V_y$. You will see the Drone physically translate horizontally in Gazebo to center the target in the downward camera.

## 4. Teardown

To shut down the entire environment and the tracking pipeline gracefully, open a new terminal and run:

```bash
cd ~/ros2_ws/src/target_tracking_sim
./scripts/kill_sim.sh
```

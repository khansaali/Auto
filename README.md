# Context-Aware Shared Autonomy for a Simulated Prosthetic Gripper

**Research prototype / intermediate portfolio project** using MuJoCo physics, ROS 2 Jazzy, and Docker. It is a simulated two-finger gripper—not a clinically validated prosthesis.

## Features
- MuJoCo headless physics simulation (no GLFW/X11 dependency)
- ROS 2 inputs: `/user_intent` (`std_msgs/String`, e.g. `power,0.55`), `/object_context` (`std_msgs/String`, e.g. `egg`, `cup`, `box`)
- Physics-derived contact normal/tangential force from MuJoCo contact data
- Tangential/normal force ratio as a **slip-risk proxy** (not a validated tactile slip sensor)
- Context-dependent force ceiling and simple shared-autonomy grip assistance
- Publishes `/tactile/contact` (`Float64`), `/tactile/slip_risk` (`Float64`), `/controller/decision` (`String`), `/hand/state` (`String`)
- CSV experiment logging

## Build and run with Docker (Ubuntu 24.04 host / VirtualBox)
From the project root:
```bash
docker build --no-cache -t shared-autonomy-hand:jazzy .
docker run --rm -it --network host shared-autonomy-hand:jazzy
```
The node runs headlessly by design. The container does not require `.venv`, DISPLAY, X11, or GLFW.

In another host terminal, send commands:
```bash
docker exec -it $(docker ps -q --filter ancestor=shared-autonomy-hand:jazzy | head -1) bash
# Inside container, or run a separate ROS 2 Jazzy terminal with matching network/domain:
ros2 topic pub --once /user_intent std_msgs/msg/String "{data: 'power,0.55'}"
ros2 topic pub --once /object_context std_msgs/msg/String "{data: 'egg'}"
ros2 topic echo /controller/decision
ros2 topic echo /tactile/contact
ros2 topic echo /tactile/slip_risk
```
For easier topic testing, use a second container on host networking:
```bash
docker run --rm -it --network host shared-autonomy-hand:jazzy bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /object_context std_msgs/msg/String "{data: 'egg'}"
```

## Native ROS 2 build (optional)
Install MuJoCo into the same Python interpreter ROS 2 uses, then:
```bash
source /opt/ros/jazzy/setup.bash
python3 -m pip install --break-system-packages mujoco==3.3.6
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 run shared_autonomy_hand hand_sim_node
```

## Model and limitations
`models/gripper.xml` is a simple two-slide-finger gripper grasping a free sphere. MuJoCo contact forces are extracted after physics stepping. The ratio of tangential to normal contact force is used as a heuristic slip-risk indicator. It is not a calibrated tactile sensor or real-world slip estimator. The current object-context setting changes force limits, not object mesh/material fidelity.

## Research progression
1. Verify stable simulation and topic response.
2. Add automated trials across object contexts and user power levels.
3. Compare user-only fixed grip vs shared-autonomy adaptive grip.
4. Report success rate, peak contact force, slip-risk duration, object displacement, and completion time.
5. Add repeatable seeds / initial conditions, CSV aggregation, plots, and documented limitations.
6. Only claim conclusions supported by repeatable runs.

## Citation
Add a Zenodo DOI after publishing a versioned release. Do not cite a DOI before it exists.

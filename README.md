# Pick and place in RViz2 with a Franka Panda or UR5e

![Franka Panda holding an orange cube between its fingers in RViz2](docs/panda.png)

This ROS 2 Jazzy project shows how a Python node can animate an arm and a gripper using joint states. For a presentation, start with the **Franka Panda**. Its two fingers close around the cube, then open again after the arm sets it down. The original **UR5e** demo uses a virtual suction point.

## Run the Panda on this computer

If another demo is running, press **Ctrl+C** in its launch terminal and wait for it to stop. Both demos publish to the same topics. Open a terminal and run the following commands.

```bash
cd ~/Final_Project
source setup_demo.bash
ros2 launch arm_demo demo.launch.py model:=panda mode:=auto
```

Choose **Pick and place targets** (1–6) in **Arm controls**. The arm takes one box from **Start** to each numbered platform in order, then retraces the route and repeats. Green marks the next destination. Changing the count restarts the automatic route.

The arm makes a trip every 12 seconds. The **Arm controls** window shows the current task, from Approach through Retreat. **Stop** freezes the simulation and locks the controls. **Resume** continues from that pose. The cube stays on the platform until the fingers finish closing. At the destination it stays in place as the fingers open. The arm then makes the return trip. Press **Ctrl+C** to stop.

Choose **Switch to manual** to take over at the current pose. **Switch to automatic** moves the arm to its starting pose over two seconds and begins a new trip. To start directly in manual mode, use the following command.

```bash
ros2 launch arm_demo demo.launch.py model:=panda mode:=manual
```

1. In **Arm controls**, find `panda_finger_joint1`. Move it from 0.040 to 0.000 and back. One slider moves both fingers.
2. Move `panda_joint1` to turn the entire arm. Try `panda_joint4` to bend the elbow. Use **Center** to restore the starting pose.
3. In RViz, enable **TF** and expand **TF → Tree**. Trace `panda_link0` through `panda_link1` to `panda_link8`, then `panda_hand`. The two branches from the hand end at `panda_leftfinger` and `panda_rightfinger`.
4. Left-drag to orbit, middle-drag to pan and scroll to zoom in on the fingers. Disable TF for a cleaner view. The platforms and cube only appear in automatic mode.

## Explain the claw in a presentation

The [Panda URDF on GitHub](https://github.com/moveit/moveit_resources/blob/ros2/panda_description/urdf/panda.urdf) describes seven **revolute** joints that rotate in radians and two **prismatic** finger joints that slide in metres. The fingers slide along opposite axes. A `mimic` tag makes the second finger follow the first. The automatic node publishes seven angles and one finger position. The robot state publisher computes the second finger's transform.

| Phase | Time per trip | Gap between fingers | Cube |
| --- | --- | --- | --- |
| Approach | 0–2 s | 80 mm | On the source platform |
| Pick | 2–3 s | 80 → 44 mm | Stays still while the fingers close |
| Lift, transfer and lower | 3–10 s | 44 mm | Follows the hand |
| Release | 10–11 s | 44 → 80 mm | On the destination platform |
| Retreat | 11–12 s | 80 mm | Stays in place |

**Why is the finger value 0.022 for a 44 mm cube?** Each finger is 22 mm from the centre line. The full gap is 2 × 22 mm. The 44 mm cube fits between them.

### Show the numbers live

In a second terminal while the Panda runs, try these commands one at a time. Stop each continuous transform display with Ctrl+C.

```bash
cd ~/Final_Project
source setup_demo.bash
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo panda_leftfinger panda_rightfinger
ros2 run tf2_ros tf2_echo panda_link0 panda_hand
```

Match each joint name to its position at the same index. In the first transform, watch the magnitude of the Y translation change between 0.080 m and 0.044 m in automatic mode. The second transform describes the position and orientation of the hand relative to the base.

### Three-minute presentation

- **0–30 seconds** — Introduce the [Panda description package](https://github.com/moveit/moveit_resources/tree/ros2/panda_description). The URDF describes links, joints and limits. RViz uses meshes to draw each link.
- **30–90 seconds** — Demonstrate the elbow and finger sliders. Ask the audience why one slider moves two fingers. Show the two branches of the TF tree and explain the mimic joint.
- **90–120 seconds** — Show a joint message. Explain that the GUI publishes positions on `/joint_states`. The robot state publisher combines these with the URDF to publish moving transforms on `/tf` and fixed transforms on `/tf_static`.
- **120–165 seconds** — Click **Switch to automatic**. The same node continues publishing at 30 Hz. It also publishes the platforms and a cube on `/scene`. Watch the claw close before lifting and open before retreating.
- **165–180 seconds** — Explain the limitation. RViz displays a scripted grasp. The code chooses when the cube follows the hand. There is no contact physics, gravity, collision checking or hardware control. A future experiment could use Gazebo to test whether friction keeps the cube in the gripper.

## Original UR5e demo

Omitting `model` selects the UR5e. Run one of the following commands after sourcing the workspace. Stop the current launch with Ctrl+C before starting another.

```bash
ros2 launch arm_demo demo.launch.py mode:=manual
ros2 launch arm_demo demo.launch.py mode:=auto
```

See the [manual view](docs/manual.png) and [automatic view](docs/auto.png). Use `ros2 run tf2_ros tf2_echo base_link tool0` to inspect the tool pose. The main path starts at `base_link`, passes through the fixed `base_link_inertia` frame and the six links below, then continues through `flange` to `tool0`. Fixed joints have no slider.

| Joint | Child link | What to watch |
| --- | --- | --- |
| shoulder_pan_joint | shoulder_link | Base rotation |
| shoulder_lift_joint | upper_arm_link | Upper arm elevation |
| elbow_joint | forearm_link | Reach |
| wrist_1_joint | wrist_1_link | Wrist bend |
| wrist_2_joint | wrist_2_link | Tool direction |
| wrist_3_joint | wrist_3_link | Tool roll |

## Read the code

1. [demo.launch.py](src/arm_demo/launch/demo.launch.py) loads the Panda URDF or expands the [UR5e Xacro template](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/jazzy). One publisher handles both modes. The control window follows the `rviz` setting by default. Use `controls:=true` to show it without RViz.
2. In [pick_place.py](src/arm_demo/scripts/pick_place.py), each robot's `pose` defines joint targets. On the Panda, joint 6 keeps the fingers pointing down and joint 7 offsets the base rotation to align the fingers with the cube.
3. `trajectory` interpolates between targets. For elapsed fraction u, the curve 3u² − 2u³ starts and ends with zero speed. The tool can follow a curved path even though the angles interpolate between known targets.
4. `read_chain` and `tool_frame` compute forward kinematics from the same URDF. Each joint contributes a fixed offset and, for moving arm joints, a rotation.
5. `cube_center` places the cube 103 mm below the Panda hand frame, between the finger pads. The UR5e uses half the cube height below its tool. `tick` publishes the angles, finger position where applicable, and RViz markers.

## Build and verify

The workspace on this computer is already built. Keep the local packages in `.deps` and source `setup_demo.bash` from the project root in each new terminal. After changing the package structure, rebuild and run the motion checks.

```bash
cd ~/Final_Project
source setup_demo.bash
colcon build --symlink-install --packages-up-to arm_demo
source setup_demo.bash
python3 check_motion.py
```

The check samples a 24-second round trip for each arm. It verifies joint position and speed limits, cube continuity, pickup and release positions, and the Panda's jaw alignment and opening.

### Reproduce on another Ubuntu 24.04 computer

Start with ROS 2 Jazzy Desktop. Copy the project files excluding `.deps`, `build`, `install` and `log`. From the project root, install the tools and clone any missing descriptions. Skip the corresponding clone steps for repositories already in `src`.

```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions python3-scipy ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui
git clone --depth 1 -b jazzy https://github.com/UniversalRobots/Universal_Robots_ROS2_Description.git src/ur_description
git clone --depth 1 -b ros2 --filter=blob:none --sparse https://github.com/moveit/moveit_resources.git src/moveit_resources
git -C src/moveit_resources sparse-checkout set panda_description
```

Run **Build and verify** above. Only the Panda description package is needed from the MoveIt repository. The tested revisions are [Panda e1657c1](https://github.com/moveit/moveit_resources/tree/e1657c128ea61621777a041e3783c9c7c93db4ca/panda_description) and [UR 8ea2f54](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/tree/8ea2f545ee723b8dbbe9f0509078400228a3e425).

If the model flickers, check `ros2 topic info /joint_states` for extra publishers. If RViz is blank, verify **Fixed Frame** is `panda_link0` for the Panda or `base_link` for the UR5e. Confirm that the description topic is `/robot_description` and check the launch terminal for errors.

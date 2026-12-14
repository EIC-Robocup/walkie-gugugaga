# ROS 2 Concepts for Beginners

New to ROS 2? Read this 5-minute overview before writing your node.

---

## 1. Nodes, Topics, and Messages

A ROS 2 system is a group of independent programs called **nodes** that talk to each other over named channels called **topics**:

- A **Publisher** sends structured data (**messages**) onto a topic.
- A **Subscriber** receives messages from a topic.
- Multiple tools (your code, RViz2, Foxglove, `rqt_plot`, and the benchmark judge) can all listen to the same topic at the same time.

Try inspecting the running simulation in a second terminal:

```bash
pixi run ros2 node list
pixi run ros2 topic list
pixi run rqt-graph
```

---

## 2. How Walkie4's Base Moves (`/cmd_vel` & `twist_mux`)

Walkie4 has a **4-wheel holonomic (omnidirectional) base**:
- `linear.x` (m/s): move **forward** (`+`) or **backward** (`-`)
- `linear.y` (m/s): strafe **left** (`+`) or **right** (`-`)
- `angular.z` (rad/s): rotate **counter-clockwise** (`+`) or **clockwise** (`-`)

Commands flow like this:

```text
Your node  ──(/cmd_vel)──▶  twist_mux  ──(/omni_wheel_drive_controller/cmd_vel)──▶  MuJoCo wheels
```

Two rules that trip up beginners:
1. **Message type is `TwistStamped`, NOT `Twist`!**
   Generic ROS tutorials often publish `geometry_msgs/msg/Twist`. Walkie4 uses `geometry_msgs/msg/TwistStamped` (which includes a `header.stamp` timestamp and `header.frame_id = "base_footprint"`).
2. **Publish continuously (≥ 10 Hz).**
   `twist_mux` has a `0.5 s` safety timeout — if your node stops publishing, Walkie4 automatically brakes to `0 m/s`.

---

## 3. Odometry & TF Frames (`odom` → `base_footprint`)

- **TF** is ROS 2's tree of 3D coordinate frames (where every wheel, camera, and arm link is relative to the robot).
- `odom` is the fixed world-aligned frame where Walkie4 starts at `(0, 0, 0)`.
- `base_footprint` is the frame on the floor directly underneath the center of Walkie4.
- `/omni_wheel_drive_controller/odom` (`nav_msgs/msg/Odometry`) reports Walkie4's estimated `(x, y)` position and orientation quaternion in `odom`.
  - Your starter code already provides `yaw_from_quaternion(x, y, z, w)` to turn the quaternion into a heading angle in radians.

Inspect live odometry with:

```bash
pixi run ros2 topic echo /omni_wheel_drive_controller/odom --field pose.pose.position
```

---

## 4. How Walkie4's Arms Move (`ros2_control` & `JointTrajectory`)

Walkie4 has two 7-DOF **OpenArm** manipulators (`left` and `right`), managed by `ros2_control`:

- Right arm topic: `/right_joint_trajectory_controller/joint_trajectory`
- Left arm topic: `/left_joint_trajectory_controller/joint_trajectory`
- Message type: `trajectory_msgs/msg/JointTrajectory`
- Joint state feedback: `/joint_states` (`sensor_msgs/msg/JointState`)

**Two crucial rules:**
1. **List all 7 joints in every message** (`openarm_<side>_joint1` through `openarm_<side>_joint7`). Partial joint lists are rejected by the controller (`allow_partial_joints_goal: false`). Keep joints 2–7 at their home values `[0.0, 0.0, 0.2618, 0.0, 0.0, 0.0]`.
2. **Watch the sign of J1!** Because the left and right shoulders are mirrored on the torso:
   - **`openarm_right_joint1`**: home `-0.2618 rad` (`-15°`). **Positive (`+`)** raises the arm forward & upward (`+1.57 rad` = horizontal forward, `+1.8` to `+2.0 rad` = raised high).
   - **`openarm_left_joint1`**: home `+0.2618 rad` (`+15°`). **Negative (`-`)** raises the arm forward & upward (`-1.57 rad` = horizontal forward, `-1.8` to `-2.0 rad` = raised high).

---

## 5. Simulated Time (`/clock` and `use_sim_time`)

MuJoCo publishes simulated time on `/clock`. When nodes run with `use_sim_time:=true` (already configured in our `pixi run` tasks), `get_clock().now()` and ROS timers follow simulation time instead of wall-clock time. That keeps timestamps consistent and makes benchmark timing fair even on slower laptops.

---

## 6. Debugging with `rqt`

| Tool | Command | Great for... |
|---|---|---|
| `rqt_graph` | `pixi run rqt-graph` | Checking that your node is connected to `/cmd_vel` and the arm controller |
| `rqt_topic` | `pixi run rqt-topic` | Watching live publish rates and message fields |
| `rqt_console` | `pixi run rqt-console` | Filtering INFO/WARN/ERROR logs from all nodes |
| `rqt_plot` | `pixi run rqt-plot` | Plotting `/omni_wheel_drive_controller/odom/pose/pose/position/x` or `/joint_states/position[0]` |

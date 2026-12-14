# Workshop Assignment: Square Drive + Arm J1 Raise

## Objective

Write a custom ROS 2 node (**Python or C++**) that makes Walkie4:

1. **Drive the base in a `1.0 m × 1.0 m` square** and stop back at the starting position.
   - **Open strategy:** Use whatever method you like!
     - Holonomic strafing (`+x → +y → -x → -y`) **or** drive-and-turn (`forward 1 m + turn 90° × 4`),
     - Closed-loop using `/omni_wheel_drive_controller/odom` **or** open-loop timing,
     - Clockwise or counter-clockwise.
2. **After finishing the square and stopping, raise arm joint J1 upward.**
   - **Open arm choice:** Raise the **right arm**, the **left arm**, or **both arms**.
3. **Record your Final Time** using `pixi run check-assignment` and submit a **video** of the robot completing the run (showing MuJoCo and/or RViz2/Foxglove + the benchmark **Final Time**).

---

## Topic & Joint Cheat Sheet

| Purpose | Topic | Message Type | Notes |
|---|---|---|---|
| Drive base | `/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Publish at ≥ 10 Hz (`frame_id: "base_footprint"`) |
| Read base pose | `/omni_wheel_drive_controller/odom` | `nav_msgs/msg/Odometry` | `(x, y)` and quaternion in `odom` frame |
| Command right arm | `/right_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Joints `openarm_right_joint1`..`7` |
| Command left arm | `/left_joint_trajectory_controller/joint_trajectory` | `trajectory_msgs/msg/JointTrajectory` | Joints `openarm_left_joint1`..`7` |
| Read joint angles | `/joint_states` | `sensor_msgs/msg/JointState` | All wheel, lift, head, and arm joints |
| Live benchmark status | `/workshop/benchmark_status` | `std_msgs/msg/String` | Live stopwatch + final PASS/FAIL scorecard |

### J1 Limits & "Upward" Angles

| Joint | Limits (rad) | Home (rad) | Forward-Upward Direction | Recommended Target |
|---|---|---|---|---|
| `openarm_right_joint1` | `[-1.40, +3.49]` | `-0.2618` (`-15°`) | **Positive (`+`)** | `+1.57` to `+2.0 rad` (`+90°` to `+115°`) |
| `openarm_left_joint1` | `[-3.49, +1.40]` | `+0.2618` (`+15°`) | **Negative (`-`)** | `-1.57` to `-2.0 rad` (`-90°` to `-115°`) |

*(Home values for joints 2–7: `[0.0, 0.0, 0.2618, 0.0, 0.0, 0.0]`.)*

---

## Option A: Python Workflow (Recommended for Beginners)

1. Open and edit the starter file (follow the `TODO` comments):
   ```text
   src/walkie_workshop/walkie_workshop/starter_node.py
   ```
   Because the workspace was built with `--symlink-install`, **Python edits take effect immediately — no rebuild needed!**
2. Run in 3 terminals:
   ```bash
   # Terminal 1 — Simulation + RViz2 + Foxglove
   pixi run sim

   # Terminal 2 — Live benchmark judge & timer
   pixi run check-assignment

   # Terminal 3 — Your node
   pixi run run-starter-py
   ```

---

## Option B: C++ Workflow

1. Open and edit the C++ starter file:
   ```text
   src/walkie_workshop_cpp/src/starter_node.cpp
   ```
2. Rebuild only the C++ package (takes a few seconds):
   ```bash
   pixi run build-cpp
   ```
3. Run alongside `pixi run sim` and `pixi run check-assignment`:
   ```bash
   pixi run run-starter-cpp
   ```

---

## Checking Your Work & Benchmark Timing (`pixi run check-assignment`)

Start `pixi run check-assignment` **before** running your node. It monitors MuJoCo ground truth (`/mujoco_ground_truth/odom`) and `/joint_states` using simulated time (`/clock`):

1. Stopwatch starts automatically the moment Walkie4 starts moving.
2. Verifies the driven square (`1.0 m ± 0.22 m` per side, passes near all 4 corners, closes within `0.38 m` of start, and stops).
3. Verifies arm J1 is raised **after** the square finishes (`openarm_right_joint1 >= +1.0 rad` and/or `openarm_left_joint1 <= -1.0 rad`) and held steady without tipping the robot over (`tilt <= 20°`).
   *(Tip: single-arm raises are rock-solid up to ~2.6 rad; if raising **both** arms simultaneously, keep the target around `1.1–1.3 rad` and duration `>= 2.5 s` so Walkie4 doesn't tip forward!)*
4. Prints your scorecard with **PASS / FAIL** and **FINAL TIME (sim)** — and displays it in Foxglove on `/workshop/benchmark_status`.

> **Want to reset the robot between attempts?** Close the MuJoCo window (or press `Ctrl+C` in Terminal 1) and run `pixi run sim` again.

---

## Recording Your Deliverable Video

1. Arrange **MuJoCo** (or **RViz2**) alongside **Foxglove Desktop** (with `walkie_workshop.json` imported so the 3D view + benchmark Final Time are visible) or your `check-assignment` terminal.
2. On Windows, press **`Win + Shift + R`** (Snipping Tool screen recorder) or **`Win + Alt + R`** (Xbox Game Bar) or use **OBS**.
3. Start recording, run your node, wait for `BENCHMARK RESULT : PASS` and your **FINAL TIME**, then stop recording and submit the video (plus your Final Time).

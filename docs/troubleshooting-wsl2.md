# WSL2 & Workshop Troubleshooting

Run `pixi run check-env` first — it catches most setup problems automatically.

---

## 1. MuJoCo Viewer Crashes or Shows a Black Window on WSL2

WSLg routes OpenGL through Direct3D 12; some laptop GPU drivers have OpenGL 3.3 issues.

**Fix A — Software OpenGL:**
```bash
LIBGL_ALWAYS_SOFTWARE=1 pixi run sim
```

**Fix B — Run MuJoCo headless + view in Windows Foxglove Desktop (always works):**
```bash
pixi run sim-headless
```
Then open **Foxglove Desktop** on Windows and connect to `ws://localhost:8765`.

---

## 2. RViz2 or `rqt_*` Crashes or Fails to Open on WSL2

`pixi.toml` sets `QT_QPA_PLATFORM=xcb` to avoid WSLg Wayland Qt6 bugs. If a window still fails to open:

1. Check that WSLg is active (`echo $DISPLAY` should print `:0` or similar). If empty, run `wsl --update` in Windows PowerShell and restart WSL (`wsl --shutdown`).
2. Try software rendering:
   ```bash
   LIBGL_ALWAYS_SOFTWARE=1 pixi run rviz
   ```

---

## 3. Robot Meshes Are Missing in RViz2 or Foxglove

If you see TF axes but no robot body, or `Error loading mesh`:

1. Check for unpulled Git LFS pointer files:
   ```bash
   pixi run check-env
   ```
2. If pointers are found, pull LFS objects and rebuild:
   ```bash
   git -C src/walkie_description lfs install --local
   git -C src/walkie_description lfs pull
   pixi run build
   ```
3. In **Foxglove**, ensure you connected to `ws://localhost:8765` while `pixi run sim` (or `pixi run foxglove`) is running, and that the 3D panel's **Walkie4 URDF** layer uses `/robot_description`.

---

## 4. Foxglove Studio Cannot Connect to `ws://localhost:8765`

- Make sure `pixi run sim` or `pixi run sim-headless` is running in WSL2.
- If using the browser (`https://app.foxglove.dev`), use **Chrome or Edge** (Firefox/Safari can block `ws://` from `https://`). Better yet, install **Foxglove Desktop** on Windows.
- Check that port 8765 is listening inside WSL2:
  ```bash
  ss -tlnp | grep 8765
  ```

---

## 5. My Node Publishes `/cmd_vel`, but the Robot Doesn't Move

Check these three common causes:
1. **Wrong message type:** Walkie4 requires `geometry_msgs/msg/TwistStamped`, **not** `geometry_msgs/msg/Twist`. Check with:
   ```bash
   pixi run ros2 topic info /cmd_vel -v
   ```
2. **Publishing too slowly:** `twist_mux` times out after `0.5 s`. Publish at `10–50 Hz` inside a timer.
3. **Keyboard teleop is still running:** `/cmd_vel_key` has higher priority (`100`) than `/cmd_vel` (`5`). Close `pixi run teleop` before running your node.

---

## 6. The Arm Doesn't Move When I Publish a `JointTrajectory`

1. **You must include all 7 joints** (`openarm_right_joint1`..`7` or `openarm_left_joint1`..`7`) with 7 positions — the controller rejects partial joint lists.
2. **Check the sign of J1:**
   - Right arm upward: **positive** (e.g. `+1.8 rad`).
   - Left arm upward: **negative** (e.g. `-1.8 rad`).
3. **Non-zero `time_from_start`:** Set `time_from_start` to e.g. `1.5 s` so the arm moves smoothly instead of instantaneously.

---

## 7. `AMENT_PREFIX_PATH` Contains `/opt/ros/...`

If you previously installed Ubuntu system ROS 2, remove any `source /opt/ros/.../setup.bash` line from `~/.bashrc`, open a new terminal, and run `pixi run check-env`. Mixing system ROS with pixi causes library crashes.

---

## 8. `pixi run check-assignment` Says "Early Arm Raise" or Fails the Square

- Wait ~0.5 s after publishing zero velocity `(0, 0, 0)` at the end of the square so the base settles completely before sending the arm trajectory.
- Check the printed square metrics (`u_span x v_span`, `path`, `closure`, `corner_err`): each side must be `1.00 m ± 0.22 m` and return within `0.38 m` of start.
- Note that wheel odometry (`/omni_wheel_drive_controller/odom`) has ~1.5% scale error vs. ground truth; a `1.0 m` closed-loop odometry square passes easily.

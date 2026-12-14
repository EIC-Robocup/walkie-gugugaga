#!/usr/bin/env bash
set -euo pipefail

PASS=0
WARN=0
FAIL=0

ok()   { echo "[PASS] $*"; PASS=$((PASS + 1)); }
warn() { echo "[WARN] $*"; WARN=$((WARN + 1)); }
fail() { echo "[FAIL] $*"; FAIL=$((FAIL + 1)); }

echo "=== Walkie4 Workshop Environment Check ==="
echo "Host: $(uname -srm)"
if grep -qi microsoft /proc/version 2>/dev/null; then
  echo "Environment: WSL2 detected"
else
  echo "Environment: Native Linux"
fi

# 1. Submodule & Git LFS check
if [[ -f src/walkie_description/robots/gz_walkie.urdf.xacro ]]; then
  ok "walkie_description submodule present ($(git -C src/walkie_description rev-parse --short HEAD 2>/dev/null || echo unknown))"
else
  fail "src/walkie_description missing — run: pixi run setup"
fi

POINTER_COUNT=0
while IFS= read -r -d '' f; do
  if head -c 40 "$f" 2>/dev/null | grep -q "version https://git-lfs"; then
    POINTER_COUNT=$((POINTER_COUNT + 1))
  fi
done < <(find src/walkie_description/meshes -type f \( -name '*.dae' -o -name '*.stl' \) -print0 2>/dev/null)

if [[ $POINTER_COUNT -eq 0 ]]; then
  ok "All walkie_description meshes are real binaries (0 LFS pointers)"
else
  fail "$POINTER_COUNT mesh file(s) are still Git LFS pointers — run: git -C src/walkie_description lfs pull"
fi

# 2. System ROS shadowing check
if [[ "${AMENT_PREFIX_PATH:-}" == *"/opt/ros"* ]]; then
  fail "AMENT_PREFIX_PATH contains /opt/ros — remove 'source /opt/ros/...' from ~/.bashrc and open a new terminal"
else
  ok "No /opt/ros shadowing in AMENT_PREFIX_PATH"
fi

# 3. Middleware check
if [[ "${RMW_IMPLEMENTATION:-}" == "rmw_fastrtps_cpp" ]]; then
  ok "RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
else
  warn "RMW_IMPLEMENTATION='${RMW_IMPLEMENTATION:-unset}' (expected rmw_fastrtps_cpp)"
fi

if [[ "${ROS_AUTOMATIC_DISCOVERY_RANGE:-}" == "LOCALHOST" ]]; then
  ok "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (safe on shared workshop Wi-Fi)"
else
  warn "ROS_AUTOMATIC_DISCOVERY_RANGE='${ROS_AUTOMATIC_DISCOVERY_RANGE:-unset}' (recommended: LOCALHOST)"
fi

# 4. Display / GUI check
if [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]]; then
  ok "Display detected (DISPLAY=${DISPLAY:-unset}, WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-unset}, QT_QPA_PLATFORM=${QT_QPA_PLATFORM:-unset})"
else
  warn "No DISPLAY or WAYLAND_DISPLAY set — GUI apps (MuJoCo viewer, RViz2, rqt) need WSLg/X11; use 'pixi run sim-headless' + Foxglove Desktop"
fi

# 5. Python + MuJoCo + ROS 2 imports + walkie.xml load
if python -c "
import rclpy, mujoco
m = mujoco.MjModel.from_xml_path('src/walkie_description/mujoco/scene.xml')
assert m.key('home').id >= 0
print(f'MuJoCo {mujoco.__version__}, nq={m.nq}, nu={m.nu}')
" 2>/dev/null; then
  ok "rclpy + MuJoCo + walkie_description/mujoco/scene.xml loaded cleanly"
else
  fail "Failed to import rclpy/mujoco or load src/walkie_description/mujoco/scene.xml"
fi

# 6. Core CLI tools & rqt plugins check
for tool in ros2 rviz2; do
  if command -v "$tool" >/dev/null 2>&1; then
    ok "Found executable: $tool"
  else
    fail "Missing executable: $tool"
  fi
done

for pkg in rqt_gui rqt_graph rqt_topic rqt_console rqt_plot foxglove_bridge mujoco_ros2_control; do
  if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
    ok "Found ROS package: $pkg"
  else
    fail "Missing ROS package: $pkg"
  fi
done

echo ""
echo "Summary: $PASS passed, $WARN warnings, $FAIL failed"
[[ $FAIL -eq 0 ]]

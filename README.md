# walkie-gugugaga

A simplified, beginner-friendly **ROS 2 Jazzy + MuJoCo** simulation workspace for the **Walkie4** robot, built for juniors with **no prior ROS experience**.

Runs reproducibly on **WSL2 (Ubuntu)** and native Linux using **pixi** — no system ROS installation required.

---

## Prerequisites & Install Pixi

On **WSL2 (Ubuntu)** or **native Linux** (see [WSL2 Setup Guide](docs/setup-wsl2.md) if you still need to install WSL2):

```bash
# 1. Install git, git-lfs, and curl
sudo apt update && sudo apt install -y git git-lfs curl
git lfs install

# 2. Install pixi
curl -fsSL https://pixi.sh/install.sh | bash
```

**Close and reopen your terminal** so `pixi` is on your `PATH`, then verify:

```bash
pixi --version
```

> **Note:** Do **not** install or source system ROS (`/opt/ros/...`). Pixi installs an isolated ROS 2 Jazzy environment inside this repo.

---

## Quick Start

```bash
# 1. Clone (HTTPS — no SSH key needed!)
git clone --recurse-submodules https://github.com/EIC-Robocup/walkie-gugugaga.git
cd walkie-gugugaga

# 2. Install the locked ROS 2 + MuJoCo + RViz2 + Foxglove + rqt environment
pixi install --locked

# 3. Build the workspace (also verifies submodule + Git LFS meshes)
pixi run build

# 4. Verify your environment
pixi run check-env

# 5. Launch Walkie4 in MuJoCo + RViz2 + Foxglove bridge!
pixi run sim
```

---

## One-Command Reference

| Command | What it does |
|---|---|
| `pixi run sim` | Start MuJoCo viewer + controllers + RViz2 + Foxglove bridge (`ws://localhost:8765`) |
| `pixi run sim-headless` | Start MuJoCo **headless** + Foxglove bridge (low-GPU / WSL2 fallback) |
| `pixi run teleop` | Drive Walkie4 with the keyboard (`i/j/k/l` move, hold `Shift` to strafe) |
| `pixi run check-assignment` | Run the live benchmark & grader (prints **PASS/FAIL** and **Final Time**) |
| `pixi run run-starter-py` | Run your Python assignment node ([starter_node.py](src/walkie_workshop/walkie_workshop/starter_node.py)) |
| `pixi run build-cpp` | Rebuild your C++ assignment node ([starter_node.cpp](src/walkie_workshop_cpp/src/starter_node.cpp)) |
| `pixi run run-starter-cpp` | Run your C++ assignment node |
| `pixi run rviz` | Launch RViz2 standalone with the workshop layout |
| `pixi run foxglove` | Launch Foxglove WebSocket bridge standalone (port `8765`) |
| `pixi run rqt-graph` | Inspect the live ROS 2 node/topic graph |
| `pixi run rqt-topic` | Inspect live topic rates and values |
| `pixi run rqt-console` | View ROS 2 node logs |
| `pixi run rqt-plot` | Plot numeric topic fields (e.g. odometry or joint positions) |
| `pixi run check-env` | Check Git LFS meshes, ROS paths, middleware, and MuJoCo |
| `pixi run clean` | Delete `build/`, `install/`, and `log/` |

---

## Workshop Docs

1. **[Setup Guide (WSL2 + Pixi + Foxglove)](docs/setup-wsl2.md)** — From a fresh Windows laptop to a running simulation.
2. **[ROS 2 Concepts for Beginners](docs/concepts.md)** — Nodes, topics, `TwistStamped`, TF, controllers, `use_sim_time`, and `rqt`.
3. **[Workshop Assignment & Benchmark](docs/assignment.md)** — Drive a 1 m × 1 m square, raise arm joint J1 upward, check your Final Time, and record your video.
4. **[WSL2 Troubleshooting](docs/troubleshooting-wsl2.md)** — Fixes for OpenGL/WSLg, Qt, Foxglove meshes, Git LFS, and common ROS mistakes.

---

## Repository Layout

```text
walkie-gugugaga/
├── pixi.toml                     # Locked ROS 2 Jazzy + MuJoCo + viz dependencies & tasks
├── pixi.lock                     # Exact package versions
├── config/
│   └── foxglove/
│       └── walkie_workshop.json  # Pre-configured Foxglove Studio layout (import into Foxglove Desktop)
├── docs/                         # Setup, beginner concepts, assignment, and WSL2 troubleshooting
├── scripts/
│   └── check_wsl_env.sh          # Environment & LFS health check
└── src/
    ├── walkie_description/       # HTTPS git submodule (Walkie4 URDF, meshes, MuJoCo model)
    ├── walkie_bringup/           # Slim MuJoCo launch, RViz2 workshop config, Foxglove bridge, twist_mux
    ├── walkie_workshop/          # Python starter template and benchmark judge
    └── walkie_workshop_cpp/      # C++ starter template
```

# WSL2 + Pixi + Foxglove Setup Guide

This guide takes you from a fresh Windows 11/10 laptop to running **Walkie4** in MuJoCo with RViz2, Foxglove, and `rqt`.

> **Important:** Do **not** install system ROS (`/opt/ros/...`). Everything ROS-related is managed cleanly inside `pixi`.

---

## 1. Install WSL2 (Ubuntu) on Windows

Open **PowerShell as Administrator** and run:

```powershell
wsl --install -d Ubuntu-24.04
```

Restart Windows if prompted, then open **Ubuntu 24.04** from the Start Menu and create your Linux username and password.

> Make sure WSLg (GUI support) is up to date: in PowerShell run `wsl --update`.

---

## 2. Install `git`, `git-lfs`, and `pixi` Inside Ubuntu (WSL2)

Inside your **Ubuntu WSL2 terminal**:

```bash
sudo apt update && sudo apt install -y git git-lfs curl
git lfs install

curl -fsSL https://pixi.sh/install.sh | bash
```

**Close and reopen** your Ubuntu terminal so `pixi` is on your `PATH`. Verify with:

```bash
pixi --version
```

---

## 3. Clone and Build `walkie-gugugaga`

Keep the repo inside your Linux home directory (`~/`), **not** `/mnt/c/...` (Windows NTFS paths are much slower in WSL2):

```bash
cd ~
git clone --recurse-submodules https://github.com/EIC-Robocup/walkie-gugugaga.git
cd walkie-gugugaga

pixi install --locked
pixi run build
pixi run check-env
```

`pixi run check-env` should finish with **0 failed**. If it reports Git LFS pointers, run:

```bash
git -C src/walkie_description lfs pull
```

---

## 4. Launch the Simulation

```bash
pixi run sim
```

This starts:
- **MuJoCo viewer** with Walkie4 standing on a flat floor,
- **ros2_control** base and arm controllers,
- **RViz2** with a 1 m grid and odometry trail,
- **Foxglove Bridge** listening on `ws://localhost:8765`.

To test driving Walkie4 right away, open a **second Ubuntu terminal** in `~/walkie-gugugaga` and run:

```bash
pixi run teleop
```

> **Low-GPU / OpenGL trouble on WSL2?** Run `pixi run sim-headless` instead and visualize everything in **Foxglove Desktop** on Windows (next section)!

---

## 5. Connect Foxglove Studio (on Windows)

1. Download and install **Foxglove Desktop** on Windows (recommended), or open `https://app.foxglove.dev` in Chrome/Edge.
2. Make sure `pixi run sim` (or `pixi run sim-headless`) is running inside WSL2.
3. In Foxglove, click **Open connection → Foxglove WebSocket** and connect to:
   ```text
   ws://localhost:8765
   ```
   *(WSL2 automatically forwards `localhost:8765` from Windows to Ubuntu.)*
4. Import the pre-configured workshop layout:
   - In Foxglove, open the **Layout** menu → **Import from file...**
   - Browse to:
     ```text
     \\wsl$\Ubuntu-24.04\home\<your-username>\walkie-gugugaga\config\foxglove\walkie_workshop.json
     ```
   You will immediately see:
   - **3D panel:** Walkie4 robot model on a 1 m grid with live odometry arrows,
   - **Benchmark panel:** live `/workshop/benchmark_status` stopwatch & Final Time,
   - **Plot panel:** base X/Y position and `/cmd_vel` commands,
   - **Logs panel:** `/rosout` messages from your node.

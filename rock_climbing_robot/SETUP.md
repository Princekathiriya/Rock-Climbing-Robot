# Wall-Climbing Robot — Setup & Run Guide

## What's in this folder

| File | Purpose |
|---|---|
| `climbing_robot.xml` | MuJoCo MJCF robot model (geometry, joints, actuators, wall) |
| `climbing_simulation.py` | Python controller (state machine, gait, viewer) |
| `SETUP.md` | This file |

---

## Step 1 — Install Python

You need **Python 3.9 or newer**.

- **Windows:** https://www.python.org/downloads/ — tick "Add Python to PATH"
- **macOS:** `brew install python` (or download from python.org)
- **Linux:** `sudo apt install python3 python3-pip`

Check it works:
```
python --version
```

---

## Step 2 — Install MuJoCo (via pip)

MuJoCo is now free and installs as a Python package:

```bash
pip install mujoco
```

That's it — no licence file, no separate binary, no Docker needed.

### Verify the install
```bash
python -c "import mujoco; print(mujoco.__version__)"
```
You should see a version number like `3.x.x`.

### (Optional) install numpy if missing
```bash
pip install numpy
```

---

## Step 3 — Run the simulation

Open a terminal in the folder that contains the two files, then:

```bash
python climbing_simulation.py
```

A 3-D viewer window will open. You will see:

- A white 2-metre vertical wall
- The copper-coloured quadruped robot at the base
- The robot climbing up, one leg at a time

### What to expect in the terminal

```
Wall-Climbing Quadruped Robot Simulation
=========================================
Target wall height : 2.0 m
Grade B threshold  : 1.0 m
Rise per leg cycle : 35 mm
Starting simulation … close the viewer window to exit.

  t=   5.0s | height=0.290m | cycle=  2 | leg=FR | phase=1
  t=  10.0s | height=0.465m | cycle=  5 | leg=RL | phase=0
  ...
  🎯  GRADE B REACHED!  height = 1.003 m
  ...
  🏆  GRADE A REACHED!  height = 2.001 m
```

---

## Viewer controls (mouse)

| Action | Effect |
|---|---|
| Left-drag | Rotate camera |
| Right-drag | Pan camera |
| Scroll wheel | Zoom in / out |
| Double-click body | Select & track |
| `Esc` | Reset view |
| Close window | Stop simulation |

---

## Tweaking the simulation

All key parameters are at the top of `climbing_simulation.py`:

| Variable | Default | What it does |
|---|---|---|
| `WALL_HEIGHT` | `2.0` | Target wall height (metres) |
| `GRADE_B` | `1.0` | Grade B milestone (metres) |
| `STEP_RISE` | `0.035` | Height gained per leg cycle (metres) |
| `CTRL_HZ` | `500` | Control loop frequency |

In the XML you can change:

| Attribute | Location | What it does |
|---|---|---|
| `friction="3.0 …"` | wall_geom, foot pads | Wall stickiness |
| `kp="25"` | actuators | Servo stiffness |
| `forcerange="-30 30"` | actuators | Max servo torque |

---

## Common errors & fixes

### `ModuleNotFoundError: No module named 'mujoco'`
Run `pip install mujoco` first.

### `FileNotFoundError: climbing_robot.xml`
Make sure you run the script **from inside the folder** that contains both files:
```bash
cd path/to/climbing_robot
python climbing_simulation.py
```

### Viewer window doesn't open (Linux)
Install display dependencies:
```bash
sudo apt install libgl1-mesa-glx libglib2.0-0
```

### Robot falls off the wall
Increase wall friction in the XML: `friction="4.0 0.005 0.0001"` on both `wall_geom` and the four foot pad geoms.

---

## How the climbing works (quick overview)

1. **One leg moves at a time** — the other three stay glued to the wall (static stability).
2. Each leg goes through: **Lift → Swing → Place → Attach**.
3. During the **Attach** phase the body is kinematically pushed 35 mm upward.
4. Diagonal leg pairs (FL/RR then FR/RL) keep the centre of mass inside the support triangle.
5. Adhesion is modelled by directly setting the body Z position each step (semi-kinematic approach).

---

*Inspired by the quadruped climbing robot at Ostfalia University of Applied Sciences.*

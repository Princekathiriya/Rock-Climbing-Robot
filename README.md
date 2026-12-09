# Wall-Climbing Quadruped Robot Simulation

A MuJoCo-based simulation of a four-legged spider-like robot that climbs a vertical
wall by gripping randomly placed rock holds — like an indoor rock-climbing gym.

The robot picks the best rock for each step using a real-time planner, swings its
leg there via 3-D inverse kinematics, locks the foot on, and pulls the body up
against the other three anchored feet.

---

## Authors

| Name                 | Matriculation Number |
|----------------------|----------------------|
| Prins Kathiriya      | 70490032             |
| Harshal Balar        | 70490214             |
| Nehal Vaghasiya      | 70490292             |
| Latifa Sassi         | 70499382             |

**Course:** Autonomous Systems
**University:** Ostfalia University of Applied Sciences

---

## Project Description

The goal of the project is to simulate a **wall-climbing quadruped robot** that
ascends a 2 m vertical climbing wall studded with discrete rock holds at random
positions. The robot must:

1. **Perceive** all the rock holds on the wall.
2. **Plan**, for each step, which rock is the best reachable hold above the
   current foot.
3. **Move** one leg at a time to that rock using inverse kinematics, while the
   other three legs stay locked on their own rocks.
4. **Pull** the body up against the four anchored feet, repeating until the top
   of the wall is reached.

The simulation runs in **MuJoCo** with a passive viewer for real-time
visualisation. The wall is rendered with a checkerboard texture and the holds
are coloured spheres so the climbing motion is clearly visible from a side
camera that follows the robot up the wall.

### Targets

| Milestone | Height | Reached at |
|-----------|--------|-----------|
| Start     | 0.22 m | step 0    |
| Grade B   | 1.00 m | ≈ step 16 |
| Grade A   | 2.00 m | ≈ step 36 |

---

## Files

```
climbing/
├── README.md                 ← this file
├── climbing_robot.xml        ← MuJoCo model (robot + wall + rocks)
└── climbing_simulation.py    ← controller, planner, IK, viewer loop
```

---

## How It Works

The system is built around four key ideas:

1. **Semi-kinematic control** — MuJoCo has no built-in adhesion model, so the
   robot's body position (Z up the wall) is set kinematically every tick. The
   leg joints are real physics-based PD servos.

2. **Anchored-foot inverse kinematics** — each foot is locked to a fixed point
   on the wall (its rock anchor). Every control tick, a 3-D damped-least-squares
   IK solver computes the joint angles needed to keep the foot at its anchor
   while the body moves. This makes the legs visibly flex to "pull" the body
   upward — the way a real climber would.

3. **Finite-state-machine gait** — one leg at a time cycles through four
   phases:

   | Phase | Duration | What happens |
   |-------|----------|--------------|
   | LIFT  | 0.20 s   | Peel the foot off its current rock |
   | SWING | 0.34 s   | Planner picks the next rock; foot arcs toward it |
   | PLACE | 0.20 s   | Press the foot onto the new rock (new anchor set) |
   | HOLD  | 0.45 s   | Body pulls itself up; the other three legs flex to hold |

   All motion uses *smoothstep easing* (zero velocity at the start and end of
   each phase) so nothing snaps between poses.

4. **Greedy "highest reachable" planner** — for the moving leg, scan all rocks,
   filter to those that are not held by another leg and within IK reach, then
   pick the highest one (with a small lateral penalty). A fallback tier picks a
   lateral rock if nothing above is reachable, and a skip-step lets the leg sit
   out a round if even that fails.

The body height tracks the **average of the four foot anchors**, so it climbs
automatically as legs reach higher rocks — no fixed step size, the pace adapts
to whatever rocks the planner picks.

---

## Robot Design

A small body plate with four spider-like legs of three joints each:

```
   base (PCB plate, parallel to wall)
   ├── FL_hip ── shoulder ── knee ── foot pad   (top-left corner)
   ├── FR_hip ── shoulder ── knee ── foot pad   (top-right)
   ├── RL_hip ── shoulder ── knee ── foot pad   (bottom-left)
   └── RR_hip ── shoulder ── knee ── foot pad   (bottom-right)

   Per leg, three joints:
       pitch  (Y axis)  at hip       — swings the leg up/down
       yaw    (Z axis)  at shoulder  — swings the lower leg sideways
       knee   (Y axis)  at knee      — bends the foot in/out

   Leg segments: 6 cm + 9 cm + 11 cm = 26 cm total reach
```

The wall is 2 m tall and 10 cm thick (so big rocks embed cleanly). It carries
**52 functional rock holds** (4 starter rocks at the robot's initial foot
positions plus 48 stratified random holds in 13 cm vertical bands, 3 per band)
and 10 decorative rocks scattered to the sides. Rocks come in five
climbing-gym colours (red, blue, yellow, green, purple) and range from 4 cm to
5.5 cm radius.

---

## Installation

Requires Python 3.10+ and MuJoCo 3.x.

```bash
pip install mujoco numpy
```

That's it — no other dependencies. Tested with `mujoco 3.8.1` on Windows 10.

---

## Run

```bash
python climbing_simulation.py
```

A MuJoCo viewer window opens. The robot starts at the bottom of the wall
gripping four starter rocks, then begins climbing.

Console output looks like:

```
Wall-Climbing Quadruped Robot Simulation — random rock route
=============================================================
Target wall height : 2.0 m
Grade B threshold  : 1.0 m

  Found 52 rock holds on the wall.
  t=   5.0s | height=0.485m | step=  9 | leg=RL | phase=2

==================================================
  >>> GRADE B REACHED!  height = 1.025 m
==================================================

  t=  20.0s | height=1.620m | step= 28 | leg=FR | phase=0

==================================================
  *** GRADE A REACHED!  height = 2.005 m
==================================================

Climb complete! Holding at the top ...
```

### Viewer controls

| Input        | Action  |
|--------------|---------|
| Left-drag    | Rotate  |
| Right-drag   | Pan     |
| Scroll wheel | Zoom    |
| Close window | Stop    |

---

## Tweaking

Key parameters at the top of `climbing_simulation.py`:

| Parameter   | Default | Meaning |
|-------------|---------|---------|
| `WALL_HEIGHT` | 2.0   | Grade A target height (m) |
| `GRADE_B`     | 1.0   | Grade B target height (m) |
| `SPEED`       | 2.0   | Playback speed (1.0 = real time) |
| `BASE_X`      | 0.07  | Body X distance from the world origin |
| `WALL_X`      | 0.26  | Foot-centre X when gripping a rock |
| `LS, LK, LF`  | 0.060, 0.090, 0.110 | Leg segment lengths (m) |
| `REACH`       | 0.10  | Preferred z-step above the hip when planting |
| `PHASE_DUR`   | [0.20, 0.34, 0.20, 0.45] | LIFT, SWING, PLACE, HOLD durations |

### Re-rolling the rock layout

The rock positions are generated with a fixed random seed for reproducibility.
To get a different climbing route, regenerate the `<geom name="hold_*">` block
inside `climbing_robot.xml` with a new seed in the rock-generator script. The
gait and planner adapt to whatever layout is in the file.

---

## Architecture Summary

| Component                 | Purpose                                                |
|---------------------------|--------------------------------------------------------|
| `_fk(pitch, yaw, knee)`   | Forward kinematics — foot position from joint angles  |
| `_ik3d(hip, foot, init)`  | Numerical inverse kinematics (damped least squares)   |
| `ClimbingSim._collect_holds`        | Parses rock positions from the XML            |
| `ClimbingSim._pick_initial_anchors` | Greedy starter-rock selection per leg         |
| `ClimbingSim._choose_next_hold`     | Planner: highest reachable rock per step      |
| `ClimbingSim._setup_phase`          | Sets the keyframes for each FSM phase         |
| `ClimbingSim._safe_body_cap`        | Limits body rise so stance feet stay in reach |
| `ClimbingSim.update`                | FSM tick — IK + body update + phase clock     |
| `main()`                            | Settles, opens viewer, runs the loop          |

---

## Credits

Built on top of the [MuJoCo](https://mujoco.org/) physics engine.
Submitted for the **Autonomous Systems** course at **Ostfalia University of
Applied Sciences**.

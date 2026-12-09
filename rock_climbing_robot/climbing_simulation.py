import mujoco
import mujoco.viewer
import numpy as np
import math
import time

# ─────────────────────────────────────────────────────────────────────────────
# Configuration
# ─────────────────────────────────────────────────────────────────────────────
MODEL_PATH   = "climbing_robot.xml"
WALL_HEIGHT  = 2.0          # Grade A target (m)
GRADE_B      = 1.0          # Grade B target (m)
CTRL_HZ      = 500
SPEED        = 2.0          # 1.0 = real time

LEGS = ["FL", "RR", "FR", "RL"]

# Actuator order in ctrl (matches XML)
ACT_IDX = {
    "FL": (0, 1, 2),    # (yaw, pitch, knee)
    "FR": (3, 4, 5),
    "RL": (6, 7, 8),
    "RR": (9, 10, 11),
}

# Robot geometry — MUST match climbing_robot.xml
BASE_X   = 0.07          # body sits ~14 cm from the wall — room for long legs
HIP_OFF  = {
    "FL": (0.010,  0.060,  0.085),
    "FR": (0.010, -0.060,  0.085),
    "RL": (0.010,  0.060, -0.085),
    "RR": (0.010, -0.060, -0.085),
}
LS, LK, LF = 0.060, 0.090, 0.110       # spider-like leg segments
L_TOT      = LS + LK + LF              # max straight-line reach (0.260)

WALL_X   = 0.26          # foot-centre X when gripping a rock
OFF_X    = 0.20          # foot-centre X when peeled off the rock
REACH    = 0.10          # preferred z-step above the hip when planting (scoring only)

# Phase durations (seconds)
PHASE_DUR = [0.20, 0.34, 0.20, 0.45]


def smoothstep(t):
    t = min(1.0, max(0.0, t))
    return t * t * (3.0 - 2.0 * t)


def lerp3(a, b, s):
    return (a[0] + (b[0] - a[0]) * s,
            a[1] + (b[1] - a[1]) * s,
            a[2] + (b[2] - a[2]) * s)


# ─────────────────────────────────────────────────────────────────────────────
# 3-D forward / inverse kinematics for one leg
#   pitch (Y axis) at hip   — tilts the whole leg up/down
#   yaw   (Z axis) at shoulder — swings the lower portion sideways
#   knee  (Y axis) at knee   — bends the foot in/out
# ─────────────────────────────────────────────────────────────────────────────
def _fk(theta_p, theta_y, theta_k):
    """Foot position relative to the hip joint, with body un-rotated."""
    cp, sp = math.cos(theta_p), math.sin(theta_p)
    cy, sy = math.cos(theta_y), math.sin(theta_y)
    ck, sk = math.cos(theta_k), math.sin(theta_k)
    a = LK + LF * ck
    b = -LF * sk
    c = LS + a * cy
    return np.array([ c * cp + b * sp,
                      a * sy,
                     -c * sp + b * cp ])


def _ik3d(hip, foot, init=(0.5, 0.0, -1.0), iters=12, tol=1e-4):
    """Numerical IK: find (pitch, yaw, knee) putting the foot at `foot`."""
    theta = np.array(init, dtype=float)
    target = np.asarray(foot) - np.asarray(hip)
    for _ in range(iters):
        p = _fk(*theta)
        err = target - p
        if np.linalg.norm(err) < tol:
            break
        # Numerical Jacobian (3×3)
        h = 1e-5
        J = np.empty((3, 3))
        for j in range(3):
            t2 = theta.copy(); t2[j] += h
            J[:, j] = (_fk(*t2) - p) / h
        # Damped least squares solve
        lam = 1e-3
        try:
            dtheta = np.linalg.solve(J.T @ J + lam * np.eye(3), J.T @ err)
        except np.linalg.LinAlgError:
            break
        # Cap step
        n = np.linalg.norm(dtheta)
        if n > 0.4:
            dtheta *= 0.4 / n
        theta += dtheta
    # Clamp to joint limits (must match XML ranges)
    theta[0] = float(np.clip(theta[0], -1.65, 1.65))   # pitch
    theta[1] = float(np.clip(theta[1], -1.35, 1.35))   # yaw
    theta[2] = float(np.clip(theta[2], -1.65, 1.65))   # knee
    return theta


# ─────────────────────────────────────────────────────────────────────────────
# Simulation class
# ─────────────────────────────────────────────────────────────────────────────
class ClimbingSim:
    def __init__(self, model_path):
        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data  = mujoco.MjData(self.model)

        self.root_jnt  = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "root")
        self.root_qadr = self.model.jnt_qposadr[self.root_jnt]

        self._body_z = 0.22
        self._body_z_target = self._body_z
        self._hold_z0       = self._body_z
        self.grade_b_reached = False
        self.grade_a_reached = False

        # FSM state
        self.current_leg_idx = 0
        self.phase_idx       = 0
        self.phase_timer     = 0.0
        self.cycle_count     = 0

        # Discover all rock-hold positions in world coords
        self.holds = self._collect_holds()
        print(f"  Found {len(self.holds)} rock holds on the wall.")

        # Cache for warm-starting IK
        self._last_ik = {leg: np.array([0.5, 0.0, -1.0]) for leg in LEGS}

        # Pick an initial rock for each leg (greedy: nearest reachable, unused)
        self.anchor = {}
        self._pick_initial_anchors()

        # Moving-leg trajectory keyframes
        self._mf_start    = self.anchor[LEGS[0]]
        self._mf_end      = self.anchor[LEGS[0]]
        self._new_anchor  = self.anchor[LEGS[0]]
        self._skip_step   = False
        self._consecutive_skips = 0
        self.climb_failed = False
        self._setup_phase()

        self._apply_ik(LEGS[0], self._mf_start)
        self._set_body_pos(self._body_z)

    # ── geometry helpers ──────────────────────────────────────────────────────

    def _hip_world(self, leg):
        ox, oy, oz = HIP_OFF[leg]
        return np.array([BASE_X + ox, oy, self._body_z + oz])

    def _collect_holds(self):
        """Return list of world-space rock outer-face positions (only functional 'hold_*' rocks)."""
        holds = []
        m = self.model
        for i in range(m.ngeom):
            name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i)
            if not name or not name.startswith("hold_"):
                continue
            body_id = m.geom_bodyid[i]
            # Rock outer face X is always WALL_X+0.01 (=0.27) by construction; the
            # planner targets foot-centre at WALL_X, so build the target accordingly.
            rock_world = m.body_pos[body_id] + m.geom_pos[i]
            holds.append((WALL_X, float(rock_world[1]), float(rock_world[2])))
        return holds

    def _set_joint(self, leg, yaw, pitch, knee):
        yi, pi, ki = ACT_IDX[leg]
        self.data.ctrl[yi] = yaw
        self.data.ctrl[pi] = pitch
        self.data.ctrl[ki] = knee

    def _apply_ik(self, moving_leg, moving_foot):
        for leg in LEGS:
            target = moving_foot if leg == moving_leg else self.anchor[leg]
            hip    = self._hip_world(leg)
            theta  = _ik3d(hip, target, init=self._last_ik[leg])
            self._last_ik[leg] = theta
            self._set_joint(leg, yaw=theta[1], pitch=theta[0], knee=theta[2])

    def _set_body_pos(self, z):
        a = self.root_qadr
        self.data.qpos[a + 0] = BASE_X
        self.data.qpos[a + 1] = 0.0
        self.data.qpos[a + 2] = z
        self.data.qpos[a + 3] = 1.0
        self.data.qpos[a + 4] = 0.0
        self.data.qpos[a + 5] = 0.0
        self.data.qpos[a + 6] = 0.0
        d0 = self.model.jnt_dofadr[self.root_jnt]
        self.data.qvel[d0:d0 + 6] = 0.0

    # ── planner ────────────────────────────────────────────────────────────────

    def _is_used(self, target, exclude_leg):
        """True if some other leg is already anchored on this rock."""
        for L in LEGS:
            if L == exclude_leg or L not in self.anchor:
                continue
            ax, ay, az = self.anchor[L]
            if abs(ay - target[1]) < 0.005 and abs(az - target[2]) < 0.005:
                return True
        return False

    def _pick_initial_anchors(self):
        """Greedy: each leg grabs the rock closest to its straight-out foot position."""
        for leg in LEGS:
            hip = self._hip_world(leg)
            ideal = np.array([WALL_X, hip[1], hip[2]])
            best = None; best_d = 1e9
            for h in self.holds:
                if self._is_used(h, leg):
                    continue
                d = np.linalg.norm(np.array(h) - ideal)
                if d < best_d:
                    best_d = d; best = h
            self.anchor[leg] = best

    def _choose_next_hold(self, leg):
        """Pick the moving leg's next rock.

        Strategy: maximise climb progress. Among all reachable rocks ABOVE the
        current foot, pick the HIGHEST (mild penalty for big lateral crabs).
        If nothing reachable is above, fall back to any reachable rock that
        isn't a micro-move so the leg can re-position.
        """
        hip      = self._hip_world(leg)
        cur_foot = self.anchor[leg]
        max_r    = L_TOT - 0.001
        tier1 = None; tier1_score = 1e9
        tier2 = None; tier2_score = 1e9
        for h in self.holds:
            if self._is_used(h, leg):
                continue
            r = float(np.linalg.norm(np.array(h) - hip))
            if r > max_r:
                continue
            if h[2] > cur_foot[2] + 0.02:                # above ⇒ tier 1: prefer highest
                score = -h[2] + 0.8 * abs(h[1] - hip[1])
                if score < tier1_score:
                    tier1_score = score; tier1 = h
            else:                                         # lateral / lower ⇒ tier 2
                if abs(h[1] - cur_foot[1]) + abs(h[2] - cur_foot[2]) < 0.04:
                    continue
                score = -h[2] + 0.8 * abs(h[1] - hip[1])
                if score < tier2_score:
                    tier2_score = score; tier2 = h
        return tier1 if tier1 is not None else tier2

    # ── phase setup & FSM ────────────────────────────────────────────────────

    def _setup_phase(self):
        leg = LEGS[self.current_leg_idx]
        ax, ay, az = self.anchor[leg]

        if self.phase_idx == 0:        # LIFT — peel off the rock
            self._mf_start = (ax, ay, az)
            self._mf_end   = (OFF_X, ay, az + 0.02)

        elif self.phase_idx == 1:      # SWING — choose rock, arc toward it
            chosen = self._choose_next_hold(leg)
            if chosen is None:
                # Nothing reachable at all — this leg sits the step out.
                # Other legs may still step and raise the body so this leg's
                # options reappear next round.
                self._skip_step  = True
                self._new_anchor = self.anchor[leg]
                self._mf_start   = self._mf_end
                self._mf_end     = self._mf_start          # don't move
            else:
                self._skip_step  = False
                self._new_anchor = chosen
                self._mf_start   = self._mf_end
                self._mf_end     = (OFF_X, chosen[1], chosen[2])

        elif self.phase_idx == 2:      # PLACE — press onto the new rock
            self._mf_start = self._mf_end
            self._mf_end   = self._mf_start if self._skip_step else tuple(self._new_anchor)

        else:                          # HOLD — body pulls up
            self._mf_start = self._mf_end
            self.anchor[leg] = tuple(self._new_anchor)
            self._hold_z0   = self._body_z
            if self._skip_step:
                # Body doesn't rise during a skip — just wait
                self._body_z_target = self._body_z
            else:
                # Body rises to track the AVERAGE of the four foot anchors,
                # so it naturally climbs as legs reach higher rocks.
                avg_z   = sum(self.anchor[L][2] for L in LEGS) / 4.0
                safe_cap = self._safe_body_cap()
                self._body_z_target = max(self._body_z, min(avg_z, safe_cap))

    def _safe_body_cap(self):
        """Highest body_z that keeps every anchored foot within IK reach."""
        cap = 1e9
        for L in LEGS:
            ax, ay, az = self.anchor[L]
            # |dz| <= sqrt(L_TOT^2 - dx^2 - dy^2)
            dy = ay - HIP_OFF[L][1]
            dx = WALL_X - (BASE_X + HIP_OFF[L][0])
            slack2 = (L_TOT - 0.001) ** 2 - dx * dx - dy * dy
            if slack2 < 0:
                continue
            dz_min = -math.sqrt(slack2)
            max_hip_z = az - dz_min            # hip can rise until dz hits dz_min
            max_body  = max_hip_z - HIP_OFF[L][2]
            cap = min(cap, max_body)
        return cap

    def update(self, dt):
        leg = LEGS[self.current_leg_idx]
        dur = PHASE_DUR[self.phase_idx]
        s   = smoothstep(self.phase_timer / dur)

        # Body climbs only during HOLD
        if self.phase_idx == 3:
            self._body_z = self._hold_z0 + (self._body_z_target - self._hold_z0) * s
        self._set_body_pos(self._body_z)

        # Drive every leg's foot via IK
        moving_foot = lerp3(self._mf_start, self._mf_end, s)
        self._apply_ik(leg, moving_foot)

        # Advance the phase clock
        self.phase_timer += dt
        if self.phase_timer >= dur:
            self.phase_timer = 0.0
            self.phase_idx  += 1
            if self.phase_idx >= len(PHASE_DUR):
                self.phase_idx       = 0
                self.current_leg_idx = (self.current_leg_idx + 1) % len(LEGS)
                self.cycle_count    += 1
                # Track unbroken skips — if every leg in turn has nowhere to go, give up
                if self._skip_step:
                    self._consecutive_skips += 1
                else:
                    self._consecutive_skips = 0
                if self._consecutive_skips >= len(LEGS):
                    self.climb_failed = True
                self._check_grades()
            self._setup_phase()

    def _check_grades(self):
        h = self._body_z
        if not self.grade_b_reached and h >= GRADE_B:
            self.grade_b_reached = True
            print(f"\n{'='*50}\n  >>> GRADE B REACHED!  height = {h:.3f} m\n{'='*50}\n")
        if not self.grade_a_reached and h >= WALL_HEIGHT:
            self.grade_a_reached = True
            print(f"\n{'='*50}\n  *** GRADE A REACHED!  height = {h:.3f} m\n{'='*50}\n")

    @property
    def body_height(self):
        return self._body_z


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────
def main():
    print("Wall-Climbing Quadruped Robot Simulation — random rock route")
    print("=============================================================")
    print(f"Target wall height : {WALL_HEIGHT} m")
    print(f"Grade B threshold  : {GRADE_B} m")
    print()
    print("Starting simulation … close the viewer window to exit.")
    print()

    sim = ClimbingSim(MODEL_PATH)
    dt  = sim.model.opt.timestep

    # Let the legs settle onto their starting holds
    for _ in range(int(0.5 / dt)):
        sim._set_body_pos(sim._body_z)
        sim._apply_ik(LEGS[0], sim.anchor[LEGS[0]])
        mujoco.mj_step(sim.model, sim.data)

    ctrl_every = max(1, int((1.0 / CTRL_HZ) / dt))
    step      = 0
    log_every = int(5.0 / dt)

    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        viewer.cam.azimuth   = 90
        viewer.cam.elevation = -8
        viewer.cam.distance  = 0.95
        viewer.cam.lookat[:] = [0.20, 0, sim.body_height]

        while viewer.is_running():
            step_start = time.time()
            mujoco.mj_step(sim.model, sim.data)

            if step % ctrl_every == 0:
                sim.update(dt * ctrl_every)

            viewer.cam.lookat[2] = sim.body_height

            if step % log_every == 0:
                print(f"  t={step*dt:6.1f}s | height={sim.body_height:.3f}m "
                      f"| step={sim.cycle_count:3d} | leg={LEGS[sim.current_leg_idx]} "
                      f"| phase={sim.phase_idx}")

            viewer.sync()

            if sim.grade_a_reached and sim.body_height >= WALL_HEIGHT:
                print("\nClimb complete! Holding at the top …")
                time.sleep(3); break

            if sim.climb_failed:
                print("\nNo more reachable rocks above — climb stuck.")
                time.sleep(2); break

            step += 1
            time_until_next = sim.model.opt.timestep / SPEED - (time.time() - step_start)
            if time_until_next > 0:
                time.sleep(time_until_next)

    print("\nSimulation finished.")
    print(f"  Final height : {sim.body_height:.3f} m")
    print(f"  Total steps  : {sim.cycle_count}")


if __name__ == "__main__":
    main()

import argparse
import csv
import math
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

MODEL_PATH = Path(__file__).with_name("hexapod_two_joint_experiment_slope20.xml")

# Leg convention:
# 1 LF, 2 RF, 3 RM, 4 LM, 5 LR, 6 RR
TRIPOD_A = [1, 3, 5]
TRIPOD_B = [2, 4, 6]

# Joint targets, radians.
# Positive lift raises the leg for both sides because XML axes are side-specific.
PHI_DOWN = 0.0
PHI_UP = 0.45

THETA_BACK = -0.25
THETA_CENTER = 0.0
THETA_FRONT = 0.35

REST_TIME = 1.0
LIFT_TIME = 0.45
SWING_TIME = 0.85
PLANT_TIME = 0.45
HOLD_TIME = 0.35

# Stance drive produces actual forward motion.
# The stance tripod remains planted while its swing joint slowly moves
# from front to back, like a planted foot staying on ground as body moves over it.
ENABLE_STANCE_DRIVE = True

PHASE_CODES = {
    "REST": 0,
    "A_LIFT": 1,
    "A_SWING": 2,
    "A_PLANT": 3,
    "A_HOLD": 4,
    "B_LIFT": 5,
    "B_SWING": 6,
    "B_PLANT": 7,
    "B_HOLD": 8,
}

def smoothstep(u):
    u = np.clip(u, 0.0, 1.0)
    return u * u * (3.0 - 2.0 * u)

def lerp(a, b, u):
    return (1.0 - u) * a + u * b

def set_leg(ctrl, leg, lift_angle, swing_angle):
    i = 2 * (leg - 1)
    ctrl[i] = lift_angle
    ctrl[i + 1] = swing_angle

def set_tripod(ctrl, legs, lift_angle, swing_angle):
    for leg in legs:
        set_leg(ctrl, leg, lift_angle, swing_angle)

def stance_flags(stance_legs):
    flags = {i: 0 for i in range(1, 7)}
    for leg in stance_legs:
        flags[leg] = 1
    return flags

def phase_targets(t, model):
    ctrl = np.zeros(model.nu)

    if t < REST_TIME:
        for leg in range(1, 7):
            set_leg(ctrl, leg, PHI_DOWN, THETA_BACK)
        return ctrl, "REST", stance_flags([1, 2, 3, 4, 5, 6])

    tau = (t - REST_TIME) % (2 * (LIFT_TIME + SWING_TIME + PLANT_TIME + HOLD_TIME))

    half = LIFT_TIME + SWING_TIME + PLANT_TIME + HOLD_TIME
    p1 = LIFT_TIME
    p2 = p1 + SWING_TIME
    p3 = p2 + PLANT_TIME
    p4 = p3 + HOLD_TIME
    p5 = p4 + LIFT_TIME
    p6 = p5 + SWING_TIME
    p7 = p6 + PLANT_TIME

    def stance_swing_over_half(local_tau):
        if not ENABLE_STANCE_DRIVE:
            return THETA_BACK
        u = smoothstep(np.clip(local_tau / half, 0.0, 1.0))
        return lerp(THETA_FRONT, THETA_BACK, u)

    # A moves first; B supports.
    if tau < p1:
        u = smoothstep(tau / LIFT_TIME)
        a_lift = lerp(PHI_DOWN, PHI_UP, u)
        b_theta = stance_swing_over_half(tau)
        set_tripod(ctrl, TRIPOD_A, a_lift, THETA_BACK)
        set_tripod(ctrl, TRIPOD_B, PHI_DOWN, b_theta)
        return ctrl, "A_LIFT", stance_flags(TRIPOD_B)

    if tau < p2:
        u = smoothstep((tau - p1) / SWING_TIME)
        a_theta = lerp(THETA_BACK, THETA_FRONT, u)
        b_theta = stance_swing_over_half(tau)
        set_tripod(ctrl, TRIPOD_A, PHI_UP, a_theta)
        set_tripod(ctrl, TRIPOD_B, PHI_DOWN, b_theta)
        return ctrl, "A_SWING", stance_flags(TRIPOD_B)

    if tau < p3:
        u = smoothstep((tau - p2) / PLANT_TIME)
        a_lift = lerp(PHI_UP, PHI_DOWN, u)
        b_theta = stance_swing_over_half(tau)
        set_tripod(ctrl, TRIPOD_A, a_lift, THETA_FRONT)
        set_tripod(ctrl, TRIPOD_B, PHI_DOWN, b_theta)
        return ctrl, "A_PLANT", stance_flags(TRIPOD_B)

    if tau < p4:
        set_tripod(ctrl, TRIPOD_A, PHI_DOWN, THETA_FRONT)
        set_tripod(ctrl, TRIPOD_B, PHI_DOWN, THETA_BACK)
        return ctrl, "A_HOLD", stance_flags([1, 2, 3, 4, 5, 6])

    # B moves; A supports.
    local = tau - p4

    if tau < p5:
        u = smoothstep(local / LIFT_TIME)
        b_lift = lerp(PHI_DOWN, PHI_UP, u)
        a_theta = stance_swing_over_half(local)
        set_tripod(ctrl, TRIPOD_A, PHI_DOWN, a_theta)
        set_tripod(ctrl, TRIPOD_B, b_lift, THETA_BACK)
        return ctrl, "B_LIFT", stance_flags(TRIPOD_A)

    if tau < p6:
        u = smoothstep((tau - p5) / SWING_TIME)
        b_theta = lerp(THETA_BACK, THETA_FRONT, u)
        a_theta = stance_swing_over_half(local)
        set_tripod(ctrl, TRIPOD_A, PHI_DOWN, a_theta)
        set_tripod(ctrl, TRIPOD_B, PHI_UP, b_theta)
        return ctrl, "B_SWING", stance_flags(TRIPOD_A)

    if tau < p7:
        u = smoothstep((tau - p6) / PLANT_TIME)
        b_lift = lerp(PHI_UP, PHI_DOWN, u)
        a_theta = stance_swing_over_half(local)
        set_tripod(ctrl, TRIPOD_A, PHI_DOWN, a_theta)
        set_tripod(ctrl, TRIPOD_B, b_lift, THETA_FRONT)
        return ctrl, "B_PLANT", stance_flags(TRIPOD_A)

    set_tripod(ctrl, TRIPOD_A, PHI_DOWN, THETA_BACK)
    set_tripod(ctrl, TRIPOD_B, PHI_DOWN, THETA_FRONT)
    return ctrl, "B_HOLD", stance_flags([1, 2, 3, 4, 5, 6])

def quat_to_euler_wxyz(q):
    w, x, y, z = q
    sinr_cosp = 2.0 * (w*x + y*z)
    cosr_cosp = 1.0 - 2.0 * (x*x + y*y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w*y - z*x)
    pitch = math.copysign(math.pi/2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    siny_cosp = 2.0 * (w*z + x*y)
    cosy_cosp = 1.0 - 2.0 * (y*y + z*z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw

def site_id(model, name):
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, name)

def geom_id(model, name):
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)

def contact_force_totals(model, data, foot_geom_ids, ground_id):
    total = np.zeros(3)
    per_foot = {i: 0.0 for i in range(1, 7)}
    for cidx in range(data.ncon):
        contact = data.contact[cidx]
        g1, g2 = contact.geom1, contact.geom2
        if ground_id not in (g1, g2):
            continue
        other = g2 if g1 == ground_id else g1
        foot_leg = None
        for leg, fid in foot_geom_ids.items():
            if fid == other:
                foot_leg = leg
                break
        if foot_leg is None:
            continue
        cf = np.zeros(6)
        mujoco.mj_contactForce(model, data, cidx, cf)
        frame = np.array(contact.frame).reshape(3, 3)
        f_world = frame.T @ cf[:3]
        if f_world[2] < 0:
            f_world = -f_world
        total += f_world
        per_foot[foot_leg] += max(0.0, f_world[2])
    return total, per_foot

def run(duration=8.0, viewer_enabled=True, output_csv="hexapod_results.csv"):
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    torso_sid = site_id(model, "torso_site")
    egg_sid = site_id(model, "egg_site")
    foot_sids = {i: site_id(model, f"foot{i}_site") for i in range(1, 7)}
    ground_gid = geom_id(model, "ground")
    foot_gids = {i: geom_id(model, f"foot{i}") for i in range(1, 7)}

    total_mass = float(np.sum(model.body_mass))
    g = 9.81

    fieldnames = [
        "time", "phase", "phase_code",
        "torso_x", "torso_y", "torso_z",
        "torso_vx", "torso_vy", "torso_vz",
        "roll", "pitch", "yaw",
        "egg_ax", "egg_ay", "egg_az", "egg_accel_mag",
        "contact_fx", "contact_fy", "contact_fz",
        "potential_energy", "fore_aft_ke",
    ]
    for i in range(1, 7):
        fieldnames += [f"foot{i}_x", f"foot{i}_y", f"foot{i}_z", f"stance{i}", f"slip{i}", f"normal_force{i}"]

    rows = []
    previous_phase = None
    previous_egg_pos = None
    previous_egg_vel = np.zeros(3)
    slip_refs = {i: None for i in range(1, 7)}
    prev_stance = {i: 0 for i in range(1, 7)}
    start_wall = time.time()

    def step_and_log():
        nonlocal previous_phase, previous_egg_pos, previous_egg_vel, slip_refs, prev_stance
        ctrl, phase, stance = phase_targets(data.time, model)
        data.ctrl[:] = ctrl
        mujoco.mj_step(model, data)

        if phase != previous_phase:
            print(f"t = {data.time:6.3f} s | {phase}")
            previous_phase = phase

        torso_pos = data.site_xpos[torso_sid].copy()
        egg_pos = data.site_xpos[egg_sid].copy()
        torso_vel = data.qvel[0:3].copy()
        roll, pitch, yaw = quat_to_euler_wxyz(data.qpos[3:7])

        if previous_egg_pos is None:
            egg_vel = np.zeros(3)
            egg_acc = np.zeros(3)
        else:
            dt = model.opt.timestep
            egg_vel = (egg_pos - previous_egg_pos) / dt
            egg_acc = (egg_vel - previous_egg_vel) / dt
        previous_egg_pos = egg_pos
        previous_egg_vel = egg_vel

        contact_total, per_foot_normal = contact_force_totals(model, data, foot_gids, ground_gid)

        row = {
            "time": data.time,
            "phase": phase,
            "phase_code": PHASE_CODES[phase],
            "torso_x": torso_pos[0], "torso_y": torso_pos[1], "torso_z": torso_pos[2],
            "torso_vx": torso_vel[0], "torso_vy": torso_vel[1], "torso_vz": torso_vel[2],
            "roll": roll, "pitch": pitch, "yaw": yaw,
            "egg_ax": egg_acc[0], "egg_ay": egg_acc[1], "egg_az": egg_acc[2],
            "egg_accel_mag": float(np.linalg.norm(egg_acc)),
            "contact_fx": contact_total[0], "contact_fy": contact_total[1], "contact_fz": contact_total[2],
            "potential_energy": total_mass * g * torso_pos[2],
            "fore_aft_ke": 0.5 * total_mass * torso_vel[0] ** 2,
        }

        for i in range(1, 7):
            p = data.site_xpos[foot_sids[i]].copy()
            is_stance = int(stance[i])
            if is_stance and not prev_stance[i]:
                slip_refs[i] = p[:2].copy()
            if not is_stance:
                slip_refs[i] = None
            slip = float(np.linalg.norm(p[:2] - slip_refs[i])) if is_stance and slip_refs[i] is not None else 0.0
            row[f"foot{i}_x"] = p[0]
            row[f"foot{i}_y"] = p[1]
            row[f"foot{i}_z"] = p[2]
            row[f"stance{i}"] = is_stance
            row[f"slip{i}"] = slip
            row[f"normal_force{i}"] = per_foot_normal[i]
            prev_stance[i] = is_stance
        rows.append(row)

    if viewer_enabled:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer.cam.distance = 1.7
            viewer.cam.azimuth = 120
            viewer.cam.elevation = -20
            while viewer.is_running() and data.time < duration:
                step_and_log()
                viewer.sync()
                elapsed = time.time() - start_wall
                if data.time > elapsed:
                    time.sleep(data.time - elapsed)
    else:
        while data.time < duration:
            step_and_log()

    out_path = Path(output_csv)
    with out_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    print(f"\nSaved {len(rows)} rows to {out_path.resolve()}")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Run two-joint hexapod tripod gait experiment on a 20 degree slope.")
    parser.add_argument("--duration", type=float, default=8.0, help="Simulation duration in seconds.")
    parser.add_argument("--no-viewer", action="store_true", help="Run without opening the MuJoCo viewer.")
    parser.add_argument("--output", default="hexapod_results_slope20.csv", help="Output CSV filename.")
    args = parser.parse_args()
    run(duration=args.duration, viewer_enabled=not args.no_viewer, output_csv=args.output)

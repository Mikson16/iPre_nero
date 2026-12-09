
from pathlib import Path
import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np
import yaml

from whole_arm_filter import capsule_barrier, solve_cbf


# ==================================================
# 1. Configuration
# ==================================================

ROOT = Path(__file__).resolve().parents[1]
DEMO_DIR = Path(__file__).resolve().parent

MODEL_PATH = (
    ROOT / "src" / "mujoco" / "agilex_arm"
    / "agilex_nero" / "scene_nero_arm.xml"
)

parser = argparse.ArgumentParser()

parser.add_argument(
    "--scenario",
    type=Path,
    default=DEMO_DIR / "scenes" / "06_cube_dodge.yaml"
)

parser.add_argument(
    "--no-cbf",
    action="store_true"
)

args = parser.parse_args()

with open(args.scenario) as f:
    config = yaml.safe_load(f)

cbf = config["cbf"]
cube_params = config["cubes"]
visual = config["visualization"]

alpha = float(cbf["alpha"])
d_margin = float(cbf["d_margin"])
tracking_buffer = float(cbf["tracking_buffer"])

cbf_enabled = bool(cbf["enabled"]) and not args.no_cbf

max_velocity = float(
    config["controller"]["max_joint_velocity"]
)

cube_side = float(cube_params["side_length"])
cube_speed = float(cube_params["speed"])

start_distance = float(cube_params["start_distance"])
exit_distance = float(cube_params["exit_distance"])

initial_delay = float(cube_params["initial_delay"])
interval = float(cube_params["interval"])

sequence = cube_params["sequence"]

if min(cube_side, cube_speed,
       start_distance, exit_distance) <= 0:
    raise ValueError("Invalid cube configuration")

if not sequence:
    raise ValueError("Empty cube sequence")

# Circumscribed sphere radius
cube_radius = np.sqrt(3.0) * cube_side / 2.0

flight_duration = (
    start_distance + exit_distance
) / cube_speed


# ==================================================
# 2. Load Nero
# ==================================================

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

home_id = mujoco.mj_name2id(
    model, mujoco.mjtObj.mjOBJ_KEY, "home"
)

if home_id >= 0:
    mujoco.mj_resetDataKeyframe(model, data, home_id)

mujoco.mj_forward(model, data)

dt = model.opt.timestep

physics_steps = 5
control_dt = physics_steps * dt

joint_ids = []
qpos_ids = []
dof_ids = []
actuator_ids = []

for i in range(1, 8):

    name = f"joint{i}"

    jid = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, name
    )

    aid = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_ACTUATOR, name
    )

    if jid < 0 or aid < 0:
        raise RuntimeError(f"Missing {name}")

    joint_ids.append(jid)
    qpos_ids.append(model.jnt_qposadr[jid])
    dof_ids.append(model.jnt_dofadr[jid])
    actuator_ids.append(aid)

qpos_ids = np.array(qpos_ids)
dof_ids = np.array(dof_ids)
actuator_ids = np.array(actuator_ids)

q_min = model.jnt_range[joint_ids, 0].copy()
q_max = model.jnt_range[joint_ids, 1].copy()

q_ref = data.qpos[qpos_ids].copy()
data.ctrl[actuator_ids] = q_ref

body_ids = {}

for name in ["link2", "link4", "link6", "link7"]:

    bid = mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_BODY, name
    )

    if bid < 0:
        raise RuntimeError(f"Missing {name}")

    body_ids[name] = bid

ee_id = body_ids["link7"]

tcp_offset = np.array(
    [0.1733, 0.0, -0.0235]
)


# ==================================================
# 3. Robot geometry and Jacobians
# ==================================================

radii = config["capsules"]

capsules = [
    ("base", "origin", "link2", radii["base"]),
    ("upper_arm", "link2", "link4", radii["upper_arm"]),
    ("forearm", "link4", "link6", radii["forearm"]),
    ("wrist", "link6", "link7", radii["wrist"]),
    ("gripper", "link7", "tcp", radii["gripper"])
]


def robot_points():

    points = {
        "origin": (
            np.zeros(3),
            np.zeros((3, 7))
        )
    }

    for name, bid in body_ids.items():

        jacp = np.zeros((3, model.nv))
        jacr = np.zeros((3, model.nv))

        mujoco.mj_jacBody(
            model, data, jacp, jacr, bid
        )

        points[name] = (
            data.xpos[bid].copy(),
            jacp[:, dof_ids].copy()
        )

    R = data.xmat[ee_id].reshape(3, 3)

    tcp = data.xpos[ee_id] + R @ tcp_offset

    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))

    mujoco.mj_jac(
        model, data, jacp, jacr,
        tcp, ee_id
    )

    points["tcp"] = (
        tcp,
        jacp[:, dof_ids].copy()
    )

    return points


# ==================================================
# 4. Sequential cube launching
# ==================================================

def launch_cube(item, tcp):

    direction = np.array(
        item["from_direction"], dtype=float
    )

    norm = np.linalg.norm(direction)

    if norm < 1e-9:
        raise RuntimeError("Invalid cube direction")

    direction /= norm

    # Aim at TCP position at launch time
    target = tcp.copy()

    start = target + start_distance * direction

    velocity = -cube_speed * direction

    cube = {
        "name": item["name"],
        "start": start,
        "velocity": velocity,
        "launch_time": data.time,
        "target": target,
        "min_clearance": float("inf"),
        "active_steps": 0
    }

    print(f"\n>>> LAUNCHING {cube['name']} <<<")
    print("Start:", start)
    print("Initial TCP target:", target)
    print("Velocity:", velocity)

    return cube


def cube_position(cube):

    elapsed = data.time - cube["launch_time"]

    return (
        cube["start"]
        + cube["velocity"] * elapsed
    )


# ==================================================
# 5. CBF constraints
# ==================================================

def get_constraints(points, cube, buffer=0.0):

    A, b, h, clearance = [], [], [], []

    position = cube_position(cube)

    for name, start, end, radius in capsules:

        p1, J1 = points[start]
        p2, J2 = points[end]

        safety_radius = (
            float(radius)
            + cube_radius
            + d_margin
            + buffer
        )

        Ai, bi, hi, ci = capsule_barrier(
            p1, p2,
            J1, J2,
            position,
            cube["velocity"],
            safety_radius,
            alpha
        )

        A.append(Ai)
        b.append(bi)
        h.append(hi)
        clearance.append(ci)

    return (
        np.array(A),
        np.array(b),
        np.array(h),
        np.array(clearance)
    )


# ==================================================
# 6. Visualization utilities
# ==================================================

def add_geom(scene, geom_type, size, position, color):

    if scene.ngeom >= scene.maxgeom:
        return

    mujoco.mjv_initGeom(
        scene.geoms[scene.ngeom],
        geom_type,
        np.array(size, dtype=float),
        position,
        np.eye(3).flatten(),
        np.array(color, dtype=np.float32)
    )

    scene.ngeom += 1


def add_sphere(scene, position, radius, color):

    add_geom(
        scene,
        mujoco.mjtGeom.mjGEOM_SPHERE,
        [radius] * 3,
        position,
        color
    )


def add_connector(
    scene, p1, p2, width, geom_type, color
):

    if scene.ngeom >= scene.maxgeom:
        return

    if np.linalg.norm(p2 - p1) < 1e-9:
        return

    geom = scene.geoms[scene.ngeom]

    mujoco.mjv_initGeom(
        geom,
        geom_type,
        np.zeros(3),
        np.zeros(3),
        np.eye(3).flatten(),
        np.array(color, dtype=np.float32)
    )

    mujoco.mjv_connector(
        geom,
        geom_type,
        float(width),
        p1,
        p2
    )

    scene.ngeom += 1


points = robot_points()
trajectory = [points["tcp"][0].copy()]


def draw_scene(viewer, points, cube, clearance):

    tcp = points["tcp"][0]

    if np.linalg.norm(tcp - trajectory[-1]) >= 0.002:
        trajectory.append(tcp.copy())

    with viewer.lock():

        scene = viewer.user_scn
        scene.ngeom = 0

        # Current TCP
        add_sphere(
            scene, tcp, 0.008,
            [0.1, 0.4, 1.0, 0.9]
        )

        # Moving cube
        if cube is not None:

            position = cube_position(cube)

            add_geom(
                scene,
                mujoco.mjtGeom.mjGEOM_BOX,
                [cube_side / 2.0] * 3,
                position,
                [1.0, 0.4, 0.0, 0.95]
            )

            # Conservative obstacle envelope
            if visual["show_safety_boundary"]:

                add_sphere(
                    scene,
                    position,
                    cube_radius + d_margin,
                    [1.0, 0.5, 0.0, 0.12]
                )

        # Robot capsules
        if visual["show_capsules"]:

            for i, (_, start, end, radius) in enumerate(capsules):

                if clearance[i] < 0:
                    color = [1.0, 0.0, 0.0, 0.4]

                elif clearance[i] < 0.025:
                    color = [1.0, 0.8, 0.0, 0.35]

                else:
                    color = [0.1, 0.6, 1.0, 0.18]

                p1 = points[start][0]
                p2 = points[end][0]

                if np.linalg.norm(p2 - p1) < 1e-9:

                    add_sphere(
                        scene, p1, float(radius), color
                    )

                else:

                    add_connector(
                        scene, p1, p2,
                        float(radius),
                        mujoco.mjtGeom.mjGEOM_CAPSULE,
                        color
                    )

        # Persistent real TCP trajectory
        if visual["show_trajectory"] and len(trajectory) > 1:

            available = scene.maxgeom - scene.ngeom

            if available > 0:

                indices = np.linspace(
                    0,
                    len(trajectory) - 1,
                    min(len(trajectory), available + 1),
                    dtype=int
                )

                for i, j in zip(indices[:-1], indices[1:]):

                    add_connector(
                        scene,
                        trajectory[i],
                        trajectory[j],
                        3.0,
                        mujoco.mjtGeom.mjGEOM_LINE,
                        [0.1, 1.0, 0.15, 1.0]
                    )


# ==================================================
# 7. Reactive control simulation
# ==================================================

np.set_printoptions(precision=4, suppress=True)

print("\n========== NERO REACTIVE CBF ==========")
print("CBF enabled:", cbf_enabled)
print("Goal: NONE")
print("Nominal velocity: ZERO")
print("Number of cubes:", len(sequence))
print("Cube side:", cube_side)
print("Cube speed:", cube_speed)
print("Bounding sphere radius:", cube_radius)
print("Flight duration:", flight_duration)

current_cube = None
cube_index = 0
next_launch = initial_delay

total_active_steps = 0
global_min_clearance = float("inf")

clearance = np.full(len(capsules), np.inf)

results = []
last_print = -1.0
finished = False
failed = False
frame = 0

try:

    with mujoco.viewer.launch_passive(model, data) as viewer:

        while viewer.is_running():

            start_time = time.monotonic()

            mujoco.mj_forward(model, data)

            points = robot_points()
            tcp = points["tcp"][0]

            # Launch next cube after previous cube exits
            if (
                current_cube is None
                and cube_index < len(sequence)
                and data.time >= next_launch
            ):

                current_cube = launch_cube(
                    sequence[cube_index], tcp
                )

                _, _, _, initial_clearance = get_constraints(
                    points, current_cube, tracking_buffer
                )

                if cbf_enabled and np.min(initial_clearance) < 0:

                    raise RuntimeError(
                        "Cube spawned inside safety region. "
                        "Increase start_distance."
                    )

            # No nominal motion and no target
            dq_nom = np.zeros(7)

            q = data.qpos[qpos_ids].copy()

            ref_min = np.maximum(q_min, q - 0.25)
            ref_max = np.minimum(q_max, q + 0.25)

            q_ref = np.clip(q_ref, ref_min, ref_max)

            lower = np.maximum(
                -max_velocity,
                (ref_min - q_ref) / control_dt
            )

            upper = np.minimum(
                max_velocity,
                (ref_max - q_ref) / control_dt
            )

            dq_safe = np.zeros(7)
            active = False

            # Only CBF can generate a movement command
            if current_cube is not None and cbf_enabled:

                A, b, _, _ = get_constraints(
                    points,
                    current_cube,
                    tracking_buffer
                )

                dq_safe, active = solve_cbf(
                    dq_nom, A, b, lower, upper
                )

                if active:

                    total_active_steps += 1
                    current_cube["active_steps"] += 1

            # Send integrated joint position references
            q_ref += dq_safe * control_dt

            data.ctrl[actuator_ids] = q_ref

            for _ in range(physics_steps):
                mujoco.mj_step(model, data)

            # Measure actual simulated configuration
            mujoco.mj_forward(model, data)
            points = robot_points()

            if current_cube is not None:

                _, _, h, clearance = get_constraints(
                    points, current_cube
                )

                closest = int(np.argmin(clearance))
                minimum = float(clearance[closest])

                global_min_clearance = min(
                    global_min_clearance, minimum
                )

                current_cube["min_clearance"] = min(
                    current_cube["min_clearance"],
                    minimum
                )

                if data.time - last_print >= 0.5:

                    print(
                        f"t={data.time:6.2f} s | "
                        f"{current_cube['name']} | "
                        f"clearance={minimum:.7f} m | "
                        f"closest={capsules[closest][0]} | "
                        f"active={total_active_steps}"
                    )

                    last_print = data.time

            else:

                clearance = np.full(
                    len(capsules), np.inf
                )

            # Update viewer at approximately 50 Hz
            if frame % 2 == 0:

                draw_scene(
                    viewer, points,
                    current_cube, clearance
                )

                viewer.sync()

            frame += 1

            # Remove cube after crossing its target plane
            if current_cube is not None:

                elapsed = (
                    data.time - current_cube["launch_time"]
                )

                if elapsed >= flight_duration:

                    minimum = current_cube["min_clearance"]

                    print(
                        f"\n>>> {current_cube['name']} "
                        f"FINISHED <<<"
                    )

                    print("Minimum clearance:", minimum)
                    print(
                        "CBF interventions:",
                        current_cube["active_steps"]
                    )

                    results.append({
                        "name": current_cube["name"],
                        "min_clearance": minimum,
                        "active_steps":
                            current_cube["active_steps"]
                    })

                    current_cube = None
                    cube_index += 1
                    next_launch = data.time + interval

            # Finish after all cubes and a short settling period
            if (
                cube_index == len(sequence)
                and current_cube is None
                and data.time >= next_launch
            ):

                finished = True

                print("\n>>> SEQUENCE COMPLETED <<<")

                draw_scene(
                    viewer, points, None,
                    np.full(len(capsules), np.inf)
                )

                viewer.sync()
                break

            elapsed = time.monotonic() - start_time

            time.sleep(
                max(0.0, control_dt - elapsed)
            )

        # Keep the final trajectory visible
        while viewer.is_running():

            viewer.sync()
            time.sleep(0.02)

except KeyboardInterrupt:

    pass

except RuntimeError as error:

    failed = True

    print("\n>>> SIMULATION STOPPED <<<")
    print(error)

finally:

    print("\n========== FINAL RESULTS ==========")

    for result in results:

        print(
            f"{result['name']} | "
            f"min clearance="
            f"{result['min_clearance']:.7f} m | "
            f"active={result['active_steps']}"
        )

    print("\nCompleted cubes:", len(results))
    print("CBF active steps:", total_active_steps)

    if np.isfinite(global_min_clearance):

        print(
            "Global minimum clearance:",
            global_min_clearance
        )

        print(
            "Sampled safety boundary respected:",
            global_min_clearance >= 0.0
        )

    print("Sequence completed:", finished)
    print("Solver failure:", failed)

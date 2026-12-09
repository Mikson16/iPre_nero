
from pathlib import Path
import argparse
import time

import mujoco
import mujoco.viewer
import numpy as np
import yaml

from nominal_controller import nominal_controller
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
    default=DEMO_DIR / "scenes" / "scenario_multiple.yaml"
)

parser.add_argument(
    "--no-cbf",
    action="store_true"
)

args = parser.parse_args()

with open(args.scenario) as f:
    config = yaml.safe_load(f)

goal = np.array(config["goal_ee_pos"], dtype=float)

controller = config["controller"]
cbf = config["cbf"]
visual = config["visualization"]

kp = float(controller["kp"])
damping = float(controller["damping"])
max_velocity = float(controller["max_joint_velocity"])
tolerance = float(controller["goal_tolerance"])

alpha = float(cbf["alpha"])
d_margin = float(cbf["d_margin"])
tracking_buffer = float(cbf.get("tracking_buffer", 0.005))

cbf_enabled = bool(cbf["enabled"]) and not args.no_cbf

max_duration = float(
    config["simulation"]["max_duration"]
)


# ==================================================
# 2. Load robot
# ==================================================

model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
data = mujoco.MjData(model)

home_id = mujoco.mj_name2id(
    model, mujoco.mjtObj.mjOBJ_KEY, "home"
)

if home_id >= 0:
    mujoco.mj_resetDataKeyframe(
        model, data, home_id
    )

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
        raise RuntimeError(f"Missing body {name}")

    body_ids[name] = bid

ee_id = body_ids["link7"]

tcp_offset = np.array(
    [0.1733, 0.0, -0.0235]
)


# ==================================================
# 3. Robot geometry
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
# 4. Constraints for one obstacle
# ==================================================

def obstacle_constraints(
    points, obstacle_pos, obstacle_radius, obstacle_vel,
    buffer=0.0
):

    A, b, h, clearance = [], [], [], []

    for name, start, end, radius in capsules:

        p1, J1 = points[start]
        p2, J2 = points[end]

        safety_radius = (
            float(radius)
            + obstacle_radius
            + d_margin
            + buffer
        )

        Ai, bi, hi, ci = capsule_barrier(
            p1, p2,
            J1, J2,
            obstacle_pos,
            obstacle_vel,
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
# 5. Multiple obstacle initialization
# ==================================================

points = robot_points()
initial_tcp = points["tcp"][0].copy()
trajectory = [initial_tcp.copy()]

direction = goal - initial_tcp
path_length = np.linalg.norm(direction)

if path_length < 1e-6:
    raise RuntimeError("Goal equals initial TCP")

direction /= path_length

axis = np.array([0.0, 1.0, 0.0])

if abs(axis @ direction) > 0.9:
    axis = np.array([1.0, 0.0, 0.0])

lateral = axis - (axis @ direction) * direction
lateral /= np.linalg.norm(lateral)

normal = np.cross(direction, lateral)

obstacles = []

for item in config["obstacles"]:

    name = item["name"]
    radius = float(item["radius"])

    velocity = np.array(
        item["velocity"], dtype=float
    )

    if radius <= 0:
        raise RuntimeError(f"Invalid radius: {name}")

    if item["position"] is not None:

        position = np.array(
            item["position"], dtype=float
        )

    else:

        fraction = float(item["path_fraction"])
        offset = float(item["auto_offset"])
        side = float(item["side"])

        if not 0.0 < fraction < 1.0:
            raise RuntimeError(
                f"Invalid path fraction: {name}"
            )

        center = (
            initial_tcp
            + fraction * (goal - initial_tcp)
        )

        # Keep candidates near the direct TCP path
        max_offset = (
            radius + float(radii["gripper"])
            + d_margin - 0.005
        )

        position = None

        # Search nearby safe initial positions
        offsets = np.arange(
            offset, max_offset + 1e-9, 0.005
        )

        for trial_offset in offsets:

            angles = [0.0]

            for k in range(1, 13):
                angles.extend([
                    k * np.pi / 12,
                    -k * np.pi / 12
                ])

            for angle in angles:

                candidate = center + trial_offset * (
                    side * np.cos(angle) * lateral
                    + np.sin(angle) * normal
                )

                _, _, _, c = obstacle_constraints(
                    points,
                    candidate,
                    radius,
                    velocity
                )

                goal_clearance = (
                    np.linalg.norm(goal - candidate)
                    - radius
                    - float(radii["gripper"])
                    - d_margin
                )

                separated = all(
                    np.linalg.norm(
                        candidate - other["start"]
                    ) > radius + other["radius"] + 0.01
                    for other in obstacles
                )

                if (
                    np.min(c) > 0.005
                    and goal_clearance > 0.005
                    and separated
                ):
                    position = candidate
                    break

            if position is not None:
                break

        if position is None:

            raise RuntimeError(
                f"No feasible initial placement: {name}. "
                "Reduce radius, change path_fraction "
                "or set position manually."
            )

    obstacles.append({
        "name": name,
        "start": position,
        "radius": radius,
        "velocity": velocity
    })

if not obstacles:
    raise RuntimeError("No obstacles configured")


def obstacle_position(obs):

    return obs["start"] + obs["velocity"] * data.time


# ==================================================
# 6. All CBF constraints
# ==================================================

constraint_names = [
    (obs["name"], capsule[0])
    for obs in obstacles
    for capsule in capsules
]


def get_constraints(points, buffer=0.0):

    all_A = []
    all_b = []
    all_h = []
    all_clearance = []

    for obs in obstacles:

        A, b, h, clearance = obstacle_constraints(
            points,
            obstacle_position(obs),
            obs["radius"],
            obs["velocity"],
            buffer
        )

        all_A.append(A)
        all_b.append(b)
        all_h.append(h)
        all_clearance.append(clearance)

    return (
        np.vstack(all_A),
        np.concatenate(all_b),
        np.concatenate(all_h),
        np.concatenate(all_clearance)
    )


_, _, initial_h, initial_clearance = get_constraints(
    points
)

if np.min(initial_h) <= 0:

    closest = np.argmin(initial_clearance)

    raise RuntimeError(
        f"Unsafe initial configuration: "
        f"{constraint_names[closest]}"
    )


# ==================================================
# 7. Visualization
# ==================================================

def add_sphere(scene, position, radius, color):

    if scene.ngeom >= scene.maxgeom:
        return

    mujoco.mjv_initGeom(
        scene.geoms[scene.ngeom],
        mujoco.mjtGeom.mjGEOM_SPHERE,
        np.array([radius] * 3),
        position,
        np.eye(3).flatten(),
        np.array(color, dtype=np.float32)
    )

    scene.ngeom += 1


def add_capsule(scene, p1, p2, radius, color):

    if scene.ngeom >= scene.maxgeom:
        return

    if np.linalg.norm(p2 - p1) < 1e-8:
        add_sphere(scene, p1, radius, color)
        return

    geom = scene.geoms[scene.ngeom]

    mujoco.mjv_initGeom(
        geom,
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        np.zeros(3),
        np.zeros(3),
        np.eye(3).flatten(),
        np.array(color, dtype=np.float32)
    )

    mujoco.mjv_connector(
        geom,
        mujoco.mjtGeom.mjGEOM_CAPSULE,
        float(radius),
        p1,
        p2
    )

    scene.ngeom += 1


def draw_trajectory(scene, tcp):

    # Store a new point every 2 mm of displacement
    if np.linalg.norm(tcp - trajectory[-1]) >= 0.002:
        trajectory.append(tcp.copy())

    if len(trajectory) < 2:
        return

    # Reserve geometry slots for the other markers
    available = (
        scene.maxgeom - scene.ngeom
        - 2 - 2 * len(obstacles) - len(capsules)
    )

    if available < 1:
        return

    # Preserve the full path if decimation is needed
    indices = np.linspace(
        0, len(trajectory) - 1,
        min(len(trajectory), available + 1),
        dtype=int
    )

    for i, j in zip(indices[:-1], indices[1:]):

        geom = scene.geoms[scene.ngeom]

        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_LINE,
            np.zeros(3),
            np.zeros(3),
            np.eye(3).flatten(),
            np.array(
                [0.1, 1.0, 0.15, 1.0],
                dtype=np.float32
            )
        )

        mujoco.mjv_connector(
            geom,
            mujoco.mjtGeom.mjGEOM_LINE,
            3.0,
            trajectory[i],
            trajectory[j]
        )

        scene.ngeom += 1


def draw_scene(viewer, points, clearance):

    with viewer.lock():

        scene = viewer.user_scn
        scene.ngeom = 0

        draw_trajectory(scene, points["tcp"][0])

        # Green goal
        add_sphere(
            scene, goal, 0.018,
            [0.1, 1.0, 0.1, 0.9]
        )

        # Blue TCP
        add_sphere(
            scene, points["tcp"][0], 0.008,
            [0.1, 0.4, 1.0, 0.9]
        )

        # Draw every obstacle
        for obs in obstacles:

            position = obstacle_position(obs)

            add_sphere(
                scene,
                position,
                obs["radius"],
                [1.0, 0.4, 0.0, 0.85]
            )

            if visual["show_safety_boundary"]:

                add_sphere(
                    scene,
                    position,
                    obs["radius"] + d_margin,
                    [1.0, 0.5, 0.0, 0.12]
                )

        # Closest obstacle for each capsule
        capsule_clearance = clearance.reshape(
            len(obstacles), len(capsules)
        ).min(axis=0)

        if visual["show_capsules"]:

            for i, (_, start, end, radius) in enumerate(capsules):

                if capsule_clearance[i] < 0.0:
                    color = [1.0, 0.0, 0.0, 0.4]

                elif capsule_clearance[i] < 0.025:
                    color = [1.0, 0.8, 0.0, 0.35]

                else:
                    color = [0.1, 0.6, 1.0, 0.18]

                add_capsule(
                    scene,
                    points[start][0],
                    points[end][0],
                    float(radius),
                    color
                )


# ==================================================
# 8. Simulation
# ==================================================

np.set_printoptions(precision=4, suppress=True)

print("\n========== NERO MULTIPLE CBF ==========")
print("Initial TCP:", initial_tcp)
print("Goal:", goal)
print("CBF enabled:", cbf_enabled)
print("Tracking buffer:", tracking_buffer, "m")
print("Number of obstacles:", len(obstacles))
print("Number of capsules:", len(capsules))
print("Number of CBF constraints:", len(constraint_names))

for obs in obstacles:

    print(
        f'{obs["name"]}: '
        f'position={obs["start"]}, '
        f'radius={obs["radius"]}, '
        f'velocity={obs["velocity"]}'
    )

min_h = initial_h.copy()
min_clearance = initial_clearance.copy()

active_steps = 0
last_print = -1.0
goal_announced = False
violation_announced = False

error = np.linalg.norm(goal - initial_tcp)

try:

    with mujoco.viewer.launch_passive(model, data) as viewer:

        while viewer.is_running():

            start_time = time.monotonic()

            if data.time >= max_duration:

                print("\n>>> MAX DURATION REACHED <<<")
                print("Final error:", error)

                # Keep final configuration visible
                draw_scene(viewer, points, clearance)
                viewer.sync()
                break

            for _ in range(2):

                mujoco.mj_forward(model, data)

                points = robot_points()
                position, J = points["tcp"]

                q = data.qpos[qpos_ids].copy()

                dq_nom = nominal_controller(
                    position,
                    goal,
                    J,
                    kp,
                    damping,
                    max_velocity
                )

                # Joint reference bounds
                ref_min = np.maximum(q_min, q - 0.25)
                ref_max = np.minimum(q_max, q + 0.25)

                q_ref = np.clip(
                    q_ref, ref_min, ref_max
                )

                lower = np.maximum(
                    -max_velocity,
                    (ref_min - q_ref) / control_dt
                )

                upper = np.minimum(
                    max_velocity,
                    (ref_max - q_ref) / control_dt
                )

                # All obstacle-capsule pairs
                A, b, h, clearance = get_constraints(
                    points
                )

                min_h = np.minimum(min_h, h)

                min_clearance = np.minimum(
                    min_clearance, clearance
                )

                if cbf_enabled:

                    A_robust, b_robust, _, _ = get_constraints(
                        points, tracking_buffer
                    )

                    dq_safe, active = solve_cbf(
                        dq_nom, A_robust, b_robust,
                        lower, upper
                    )

                    if active:
                        active_steps += 1

                else:

                    dq_safe = np.clip(
                        dq_nom, lower, upper
                    )

                q_ref += dq_safe * control_dt

                data.ctrl[actuator_ids] = q_ref

                for _ in range(physics_steps):

                    mujoco.mj_step(model, data)

            # Evaluate actual robot configuration
            mujoco.mj_forward(model, data)

            points = robot_points()
            position = points["tcp"][0]

            _, _, h, clearance = get_constraints(
                points
            )

            min_h = np.minimum(min_h, h)

            min_clearance = np.minimum(
                min_clearance, clearance
            )

            error = np.linalg.norm(goal - position)

            closest = int(np.argmin(clearance))

            obs_name, capsule_name = constraint_names[closest]

            if np.min(h) < -1e-6 and not violation_announced:

                print("\n>>> SAFETY BOUNDARY VIOLATED <<<")
                print("Obstacle:", obs_name)
                print("Capsule:", capsule_name)
                print("Clearance:", clearance[closest])

                violation_announced = True

            if data.time - last_print >= 1.0:

                print(
                    f"t={data.time:6.2f} s | "
                    f"error={error:.4f} m | "
                    f"clearance={clearance[closest]:.7f} m | "
                    f"closest={obs_name}/{capsule_name} | "
                    f"active={active_steps}"
                )

                last_print = data.time

            if error < tolerance and not goal_announced:

                print("\n>>> GOAL REACHED <<<\n")

                goal_announced = True

            draw_scene(viewer, points, clearance)
            viewer.sync()

            elapsed = time.monotonic() - start_time

            time.sleep(
                max(0.0, 2 * control_dt - elapsed)
            )

        # Display final state until viewer is closed
        while viewer.is_running():

            viewer.sync()
            time.sleep(0.02)

except KeyboardInterrupt:

    pass

except RuntimeError as err:

    print("\n>>> SIMULATION STOPPED <<<")
    print(err)

finally:

    print("\n========== FINAL RESULTS ==========")

    for i, (obs_name, capsule_name) in enumerate(constraint_names):

        print(
            f"{obs_name:12s} | "
            f"{capsule_name:12s} | "
            f"min h={min_h[i]:.6f} | "
            f"clearance={min_clearance[i]:.7f} m"
        )

    print("\nGlobal minimum h:", np.min(min_h))
    print("Global minimum clearance:", np.min(min_clearance))
    print("CBF active steps:", active_steps)
    print("Goal reached:", goal_announced)
    print("Final goal error:", error)

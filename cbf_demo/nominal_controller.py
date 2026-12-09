
import numpy as np


def nominal_controller(
    position,
    goal,
    jacobian,
    kp=2.0,
    damping=0.04,
    max_joint_velocity=0.5
):
    """
    Cartesian position controller based on
    damped least-squares inverse kinematics.

    Returns nominal joint velocities [rad/s].
    """

    # Cartesian position error
    error = goal - position

    # Desired Cartesian velocity
    v_des = kp * error

    # Damped pseudoinverse
    J = jacobian

    J_pinv = J.T @ np.linalg.solve(
        J @ J.T + damping**2 * np.eye(3),
        np.eye(3)
    )

    # Nominal joint velocities
    dq_nom = J_pinv @ v_des

    # Joint velocity saturation
    peak = np.max(np.abs(dq_nom))

    if peak > max_joint_velocity:
        dq_nom *= max_joint_velocity / peak

    return dq_nom

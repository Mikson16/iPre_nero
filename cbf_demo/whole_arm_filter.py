
import numpy as np
from scipy.optimize import minimize


def capsule_barrier(
    p1, p2, J1, J2,
    obstacle_pos, obstacle_vel,
    safety_radius, alpha
):
    """
    CBF constraint for a capsule and a moving sphere.

    Returns:
        A: constraint coefficients
        b: lower bound
        h: barrier value
        clearance: distance to safety boundary
    """

    segment = p2 - p1
    length_sq = segment @ segment

    if length_sq < 1e-12:
        s = 0.0
    else:
        s = np.clip(
            ((obstacle_pos - p1) @ segment)
            / length_sq,
            0.0,
            1.0
        )

    # Closest point on capsule axis
    pc = (1.0 - s) * p1 + s * p2

    # Jacobian for the distance derivative
    Jc = (1.0 - s) * J1 + s * J2

    e = pc - obstacle_pos

    distance = np.linalg.norm(e)

    h = float(
        e @ e - safety_radius**2
    )

    clearance = distance - safety_radius

    # CBF inequality: A @ dq >= b
    A = 2.0 * e @ Jc

    b = (
        2.0 * e @ obstacle_vel
        - alpha * h
    )

    return A, b, h, clearance


def solve_cbf(dq_nom, A, b, lower, upper):
    """
    Solve all CBF constraints simultaneously.
    """

    if np.any(lower > upper):
        raise RuntimeError("Invalid joint bounds")

    dq_initial = np.clip(
        dq_nom, lower, upper
    )

    # No optimization needed if nominal action is safe
    if np.all(A @ dq_initial >= b):
        return dq_initial, False

    def objective(dq):
        error = dq - dq_nom
        return 0.5 * error @ error

    def objective_jac(dq):
        return dq - dq_nom

    constraints = {
        "type": "ineq",
        "fun": lambda dq: A @ dq - b,
        "jac": lambda dq: A
    }

    result = minimize(
        objective,
        dq_initial,
        jac=objective_jac,
        method="SLSQP",
        bounds=list(zip(lower, upper)),
        constraints=[constraints],
        options={
            "ftol": 1e-10,
            "maxiter": 100
        }
    )

    if not result.success:
        raise RuntimeError(
            f"CBF optimization failed: {result.message}"
        )

    dq_safe = result.x

    if np.any(A @ dq_safe < b - 1e-7):
        raise RuntimeError(
            "CBF constraint violation"
        )

    return dq_safe, True

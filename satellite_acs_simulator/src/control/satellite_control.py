import numpy as np

class SatelliteControl:
    """PD + LQR attitude control with actuator noise simulation."""

    def __init__(self, kp: float, kd: float, max_torque: float,
                 q_weight: float = 1.0, w_weight: float = 1.0):

        self.kp = kp
        self.kd = kd
        self.max_torque = max_torque

        # Desired states
        self.q_desired = np.array([1.0, 0.0, 0.0, 0.0])
        self.w_desired = np.array([0.0, 0.0, 0.0])

        # 6x6 LQR gain matrix (for [q_error (3), w_error (3)])
        self.K = np.diag([
            0.2, 0.2, 0.2,   # quaternion vector part error gains
            0.1, 0.1, 0.1    # angular velocity error gains
        ])

    def set_target(self, q_desired: np.ndarray, w_desired: np.ndarray):
        """Sets desired quaternion and angular velocity."""
        self.q_desired = q_desired / np.linalg.norm(q_desired)
        self.w_desired = w_desired

    # ---------------------- PD TORQUE --------------------------
    def compute_pd_torque(self, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        """PD control torque with actuator noise."""

        # Ensure shortest quaternion rotation
        if np.dot(q, self.q_desired) < 0:
            q = np.array([q[0], -q[1], -q[2], -q[3]])

        w_err = w - self.w_desired

        tau = -self.kp * q[1:4] - self.kd * w_err

        # Actuator noise
        tau += 0.002 * np.random.randn(3)

        return np.clip(tau, -self.max_torque, self.max_torque)

    # ---------------------- FIXED LQR TORQUE ----------------------
    def compute_lqr_torque(self, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        """LQR control with actuator noise. Fully fixed implementation."""

        # Ensure shortest quaternion rotation
        if np.dot(q, self.q_desired) < 0:
            q = np.array([q[0], -q[1], -q[2], -q[3]])

        # State error: q_vec_error(3) + w_error(3) → total (6 elements)
        state_err = np.hstack((q[1:4], w - self.w_desired))  # shape (6,)

        # LQR output → 6 values
        tau_full = -self.K @ state_err

        # Only first 3 are reaction wheel torques
        tau = tau_full[:3]  # shape (3,)

        # Actuator noise (3 elements)
        tau += 0.002 * np.random.randn(3)

        return np.clip(tau, -self.max_torque, self.max_torque)

    # ------------------------------------------------------------
    def compute_control_torque(self, q: np.ndarray, w: np.ndarray, use_lqr: bool = True) -> np.ndarray:
        """Select between LQR and PD."""
        return self.compute_lqr_torque(q, w) if use_lqr else self.compute_pd_torque(q, w)

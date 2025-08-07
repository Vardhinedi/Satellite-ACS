import numpy as np

class SatelliteDynamics:
    """Handles the attitude dynamics of a satellite using quaternion-based kinematics."""
    
    def __init__(self, mass: float, inertia: np.ndarray, wheel_inertia: float, max_torque: float):
        """Initialize satellite parameters."""
        self.mass = mass
        self.inertia = inertia
        self.wheel_inertia = wheel_inertia
        self.max_torque = max_torque
        self.q = np.array([1.0, 0.0, 0.0, 0.0])  # Initial quaternion
        self.w = np.array([0.0, 0.0, 0.0])       # Initial angular velocity

    def quat_mult(self, q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
        """Multiply two quaternions."""
        w1, x1, y1, z1 = q1
        w2, x2, y2, z2 = q2
        return np.array([
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2
        ])

    def quat_conj(self, q: np.ndarray) -> np.ndarray:
        """Compute the conjugate of a quaternion."""
        return np.array([q[0], -q[1], -q[2], -q[3]])

    def normalize_quat(self, q: np.ndarray) -> np.ndarray:
        """Normalize a quaternion."""
        norm = np.linalg.norm(q)
        return q / norm if norm > 0 else q

    def update_dynamics(self, tau_control: np.ndarray, tau_disturbance: np.ndarray, dt: float) -> tuple:
        """Update satellite attitude and angular velocity."""
        tau_total = tau_control + tau_disturbance
        w_dot = np.linalg.inv(self.inertia) @ (tau_total - np.cross(self.w, self.inertia @ self.w))
        self.w += w_dot * dt

        w_quat = np.array([0, *self.w])
        q_dot = 0.5 * self.quat_mult(self.q, w_quat)
        self.q += q_dot * dt
        self.q = self.normalize_quat(self.q)

        return self.q, self.w

import numpy as np

class SatelliteControl:
    """Manages advanced attitude control using PD and LQR methods with reaction wheels."""
    
    def __init__(self, kp: float, kd: float, max_torque: float, q_weight: float = 1.0, w_weight: float = 1.0):
        """Initialize control parameters.
        Args:
            q_weight (float): Weight for quaternion error in LQR (default: 1.0).
            w_weight (float): Weight for angular velocity error in LQR (default: 1.0).
        """
        self.kp = kp  # Proportional gain for PD
        self.kd = kd  # Derivative gain for PD
        self.max_torque = max_torque
        self.q_desired = np.array([1.0, 0.0, 0.0, 0.0])  # Default desired quaternion
        self.w_desired = np.array([0.0, 0.0, 0.0])       # Default desired angular velocity
        self.q_weight = q_weight
        self.w_weight = w_weight
        # Simplified LQR gain matrix (precomputed for demo; in practice, use LQR solver)
        self.K = np.diag([0.1, 0.1, 0.1, 0.05, 0.05, 0.05])  # Gain matrix for [q_err, w_err]

    def set_target(self, q_desired: np.ndarray, w_desired: np.ndarray):
        """Set the desired quaternion and angular velocity."""
        self.q_desired = q_desired / np.linalg.norm(q_desired)  # Normalize desired quaternion
        self.w_desired = w_desired

    def compute_pd_torque(self, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        """Compute control torque using PD control."""
        q_error = np.array([q[0], -q[1], -q[2], -q[3]]) if np.dot(q, self.q_desired) < 0 else q  # Shortest path
        w_error = w - self.w_desired
        tau = -self.kp * q_error[1:4] - self.kd * w_error
        return np.clip(tau, -self.max_torque, self.max_torque)

    def compute_lqr_torque(self, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        """Compute control torque using a simplified LQR approach."""
        q_error = np.array([q[0], -q[1], -q[2], -q[3]]) if np.dot(q, self.q_desired) < 0 else q
        state_error = np.hstack((q_error[1:4], w - self.w_desired))  # [q_err_vec, w_err]
        tau = -self.K @ state_error  # LQR control law: u = -Kx
        return np.clip(tau[:3], -self.max_torque, self.max_torque)  # Only torque components

    def compute_control_torque(self, q: np.ndarray, w: np.ndarray, use_lqr: bool = False) -> np.ndarray:
        """Compute control torque, selectable between PD and LQR."""
        return self.compute_lqr_torque(q, w) if use_lqr else self.compute_pd_torque(q, w)

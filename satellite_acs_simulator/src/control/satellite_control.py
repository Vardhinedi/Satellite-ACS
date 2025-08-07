import numpy as np

class SatelliteControl:
    """Manages attitude control using PD control with reaction wheels."""
    
    def __init__(self, kp: float, kd: float, max_torque: float):
        """Initialize control parameters."""
        self.kp = kp  # Proportional gain
        self.kd = kd  # Derivative gain
        self.max_torque = max_torque
        self.q_desired = np.array([1.0, 0.0, 0.0, 0.0])  # Default desired quaternion
        self.w_desired = np.array([0.0, 0.0, 0.0])       # Default desired angular velocity

    def set_target(self, q_desired: np.ndarray, w_desired: np.ndarray):
        """Set the desired quaternion and angular velocity."""
        self.q_desired = q_desired / np.linalg.norm(q_desired)  # Normalize desired quaternion
        self.w_desired = w_desired

    def compute_control_torque(self, q: np.ndarray, w: np.ndarray) -> np.ndarray:
        """Compute control torque using PD control."""
        q_error = np.array([q[0], -q[1], -q[2], -q[3]]) if np.dot(q, self.q_desired) < 0 else q  # Shortest path
        w_error = w - self.w_desired
        tau = -self.kp * q_error[1:4] - self.kd * w_error
        return np.clip(tau, -self.max_torque, self.max_torque)
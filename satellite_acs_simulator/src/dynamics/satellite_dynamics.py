
import numpy as np

class SatelliteDynamics:
    """Handles advanced attitude dynamics with orbital perturbations."""
    
    def __init__(self, mass: float, inertia: np.ndarray, wheel_inertia: float, max_torque: float, 
                 altitude: float = 400e3, inclination: float = 0.0):
        """Initialize satellite parameters with orbital context.
        Args:
            altitude (float): Orbital altitude in meters (default: 400 km LEO).
            inclination (float): Orbital inclination in radians (default: 0°).
        """
        self.mass = mass
        self.inertia = inertia
        self.wheel_inertia = wheel_inertia
        self.max_torque = max_torque
        self.q = np.array([1.0, 0.0, 0.0, 0.0])  # Initial quaternion
        self.w = np.array([0.1, -0.05, 0.08])    # Initial angular velocity
        self.altitude = altitude
        self.inclination = inclination
        self.mu = 3.986e14  # Earth's gravitational parameter (m³/s²)
        self.omega_orbit = np.sqrt(self.mu / (self.altitude + 6.371e6)**3)  # Orbital rate (rad/s)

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
        
        norm = np.linalg.norm(q)
        return q / norm if norm > 0 else q

    def gravitational_gradient_torque(self, q: np.ndarray) -> np.ndarray:
        
        rot_matrix = self.quat_to_rot_matrix(q)
        r_vec = rot_matrix @ np.array([1, 0, 0])  #  body-fixed radius vector
        I_diff = self.inertia[0, 0] - self.inertia[2, 2]
        torque = 3 * self.omega_orbit**2 * I_diff * np.cross(r_vec, np.array([0, 0, 1]))
        return torque

    def quat_to_rot_matrix(self, q: np.ndarray) -> np.ndarray:
        """Convert quaternion to rotation matrix."""
        w, x, y, z = q
        return np.array([
            [1 - 2*y**2 - 2*z**2, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x**2 - 2*y**2]
        ])

    def update_dynamics(self, tau_control: np.ndarray, tau_disturbance: np.ndarray, dt: float) -> tuple:
        """Update satellite attitude and angular velocity with advanced perturbations."""
        tau_grav = self.gravitational_gradient_torque(self.q)
        tau_total = tau_control + tau_disturbance + tau_grav
        w_dot = np.linalg.inv(self.inertia) @ (tau_total - np.cross(self.w, self.inertia @ self.w))
        self.w += w_dot * dt

        w_quat = np.array([0, *self.w])
        q_dot = 0.5 * self.quat_mult(self.q, w_quat)
        self.q += q_dot * dt
        self.q = self.normalize_quat(self.q)

        return self.q, self.w

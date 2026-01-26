import numpy as np

class SatelliteDynamics:
    """Satellite attitude dynamics with high-realism disturbances and random initial conditions."""

    def __init__(self, mass: float, inertia: np.ndarray, wheel_inertia: float,
                 max_torque: float, altitude: float = 400e3, inclination: float = 0.0):

        self.mass = mass
        self.inertia = inertia
        self.wheel_inertia = wheel_inertia
        self.max_torque = max_torque

        # Randomized initial quaternion
        self.q = np.array([1.0, 0.0, 0.0, 0.0])
        self.q += 0.02 * np.random.randn(4)
        self.q /= np.linalg.norm(self.q)

        # Randomized initial angular velocity
        self.w = np.array([0.1, -0.05, 0.08])
        self.w += 0.01 * np.random.randn(3)

        # Orbital properties
        self.altitude = altitude
        self.inclination = inclination
        self.mu = 3.986e14  
        self.omega_orbit = np.sqrt(self.mu / (self.altitude + 6.371e6)**3)

    def quat_mult(self, q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
        w1, x1, y1, z1 = q1
        w2, x2, y2, z2 = q2
        return np.array([
            w1*w2 - x1*x2 - y1*y2 - z1*z2,
            w1*x2 + x1*w2 + y1*z2 - z1*y2,
            w1*y2 - x1*z2 + y1*w2 + z1*x2,
            w1*z2 + x1*y2 - y1*x2 + z1*w2
        ])

    def normalize_quat(self, q: np.ndarray) -> np.ndarray:
        norm = np.linalg.norm(q)
        return q / norm if norm > 0 else q

    def quat_to_rot_matrix(self, q: np.ndarray) -> np.ndarray:
        w, x, y, z = q
        return np.array([
            [1 - 2*(y**2 + z**2),     2*(x*y - z*w),       2*(x*z + y*w)],
            [2*(x*y + z*w),           1 - 2*(x**2 + z**2), 2*(y*z - x*w)],
            [2*(x*z - y*w),           2*(y*z + x*w),       1 - 2*(x**2 + y**2)]
        ])

    def gravitational_gradient_torque(self, q: np.ndarray) -> np.ndarray:
        rot_matrix = self.quat_to_rot_matrix(q)
        r_vec = rot_matrix @ np.array([1, 0, 0])
        I_diff = self.inertia[0,0] - self.inertia[2,2]
        torque = 3 * self.omega_orbit**2 * I_diff * np.cross(r_vec, np.array([0, 0, 1]))
        return torque

    def update_dynamics(self, tau_control: np.ndarray, tau_disturbance: np.ndarray, dt: float):
        tau_grav = self.gravitational_gradient_torque(self.q)
        tau_total = tau_control + tau_disturbance + tau_grav

        # Angular acceleration with noise
        w_dot = np.linalg.inv(self.inertia) @ (tau_total - np.cross(self.w, self.inertia @ self.w))
        w_dot += 0.0008 * np.random.randn(3)   # additional angular acceleration noise

        self.w += w_dot * dt

        # Quaternion update
        w_quat = np.array([0, *self.w])
        q_dot = 0.5 * self.quat_mult(self.q, w_quat)
        self.q += q_dot * dt
        self.q = self.normalize_quat(self.q)

        return self.q, self.w

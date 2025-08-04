import numpy as np

class Satellite:
    def __init__(self, initial_orientation=(0.0, 0.0, 0.0), control_mode="reaction_wheel"):
        self.orientation = np.array(initial_orientation)  # roll, pitch, yaw in radians
        self.angular_velocity = np.array([0.0, 0.0, 0.0])
        self.inertia = np.diag([10, 10, 10])
        self.inertia_inv = np.linalg.inv(self.inertia)
        self.disturbance_strength = 0.01
        self.control_mode = control_mode  # Add this line

    def apply_torque(self, torque_or_moment, dt):
        # Add random external disturbance
        disturbance = np.random.uniform(-self.disturbance_strength, self.disturbance_strength, size=3)

        if self.control_mode == "magnetorquer":
            magnetic_field = self.get_magnetic_field()
            magnetic_moment = np.clip(torque_or_moment, -0.1, 0.1)  # This is the commanded 'm'
            total_torque = np.cross(magnetic_moment, magnetic_field) + disturbance
        else:
            total_torque = torque_or_moment + disturbance

        # Update angular velocity
        angular_acceleration = self.inertia_inv @ total_torque
        self.angular_velocity += angular_acceleration * dt

        # Update orientation
        self.orientation += self.angular_velocity * dt

    def get_orientation_deg(self):
        return np.degrees(self.orientation)

    def get_magnetic_field(self):
        # Simulated Earth's magnetic field vector (in satellite body frame)
        return np.array([0.0, 0.0, 1.0])  # pointing in Z direction

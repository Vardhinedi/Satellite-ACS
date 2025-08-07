import numpy as np

class PIDController:
    def __init__(self, kp=5.0, ki=0.0, kd=2.0):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.integral = np.zeros(3)
        self.prev_error = np.zeros(3)

    def compute_torque(self, target_orientation, current_orientation, angular_velocity, dt):
        # Calculate error
        error = target_orientation - current_orientation

        # Wrap angles between -pi to pi to avoid overflow
        error = (error + np.pi) % (2 * np.pi) - np.pi

        # Derivative of error
        derivative = (error - self.prev_error) / dt

        # Integral of error
        self.integral += error * dt

        # PID control law
        torque = self.kp * error + self.ki * self.integral - self.kd * angular_velocity

        # Save error for next step
        self.prev_error = error

        return torque

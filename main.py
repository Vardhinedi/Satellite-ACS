import numpy as np
import matplotlib.pyplot as plt
from dynamics.satellite_dynamics import Satellite
from controllers.pid_controller import PIDController
from utils.plot_utils import plot_attitude_comparison

def run_simulation(control_mode):
    dt = 0.1
    total_time = 100
    steps = int(total_time / dt)

    satellite = Satellite(mode=control_mode)
    controller = PIDController(Kp=0.6, Ki=0.1, Kd=0.05)

    desired_attitude = np.deg2rad(10)  # 10 degrees target
    attitudes, times = [], []

    for step in range(steps):
        current_attitude = satellite.state[0]
        error = desired_attitude - current_attitude
        torque = controller.compute(error, dt)
        satellite.update(torque, dt)

        attitudes.append(np.rad2deg(current_attitude))
        times.append(step * dt)

    return times, attitudes

# Run both modes
rw_time, rw_attitude = run_simulation('reaction_wheel')
mtq_time, mtq_attitude = run_simulation('magnetorquer')

# 📊 Plot comparison
plot_attitude_comparison(rw_time, rw_attitude, mtq_time, mtq_attitude)

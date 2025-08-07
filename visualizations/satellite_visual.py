import sys
import os
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))

from vpython import box, vector, rate, scene
import numpy as np
from physics.satellite_dynamics import Satellite
from controllers.pid_controller import PIDController

# Setup VPython scene
scene.title = "Satellite Attitude Control - 3D Visualization"
scene.width = 800
scene.height = 600
scene.autoscale = True

# Create satellite as a 3D box
sat_body = box(pos=vector(0, 0, 0), size=vector(2, 1, 0.5), color=vector(0.2, 0.6, 0.9))

# Simulation setup
dt = 0.05
total_time = 60
steps = int(total_time / dt)

sat = Satellite()
controller = PIDController(kp=5.0, ki=0.0, kd=2.5)
target_orientation = np.radians([10.0, 5.0, -15.0])

for step in range(steps):
    if step == steps // 2:
        target_orientation = np.radians([-20.0, 15.0, 30.0])

    # Calculate control torque
    torque = controller.compute_torque(
        target_orientation,
        sat.orientation,
        sat.angular_velocity,
        dt
    )
    sat.apply_torque(torque, dt)

    # Update 3D orientation (convert to degrees, then to radians for axis rotations)
    roll, pitch, yaw = sat.orientation  # in radians

    # VPython uses intrinsic Tait-Bryan angles (roll->pitch->yaw)
    sat_body.axis = vector(np.cos(yaw), 0, np.sin(yaw))
    sat_body.up = vector(np.sin(pitch), np.cos(pitch), 0)

    rate(1 / dt)

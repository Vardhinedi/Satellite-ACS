import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from physics.satellite_dynamics import Satellite
from controllers.pid_controller import PIDController

# Simulation parameters
dt = 0.1
total_time = 60
steps = int(total_time / dt)

# Init
sat = Satellite()
controller = PIDController(kp=5.0, ki=0.0, kd=2.5)
target_orientation = np.radians([10.0, 5.0, -15.0])

# Setup plot
fig, ax = plt.subplots()
lines = {
    'roll': ax.plot([], [], label='Roll (°)', color='r')[0],
    'pitch': ax.plot([], [], label='Pitch (°)', color='g')[0],
    'yaw': ax.plot([], [], label='Yaw (°)', color='b')[0]
}
ax.set_xlim(0, total_time)
ax.set_ylim(-50, 50)
ax.set_xlabel("Time (s)")
ax.set_ylabel("Orientation (°)")
ax.legend()
ax.grid(True)

# Data
time_data = []
roll_data = []
pitch_data = []
yaw_data = []

def update(frame):
    global target_orientation

    # Change target mid-sim
    if frame == steps // 2:
        target_orientation = np.radians([-20.0, 15.0, 30.0])
        print("🔁 Switched Target at", frame * dt)

    current_orientation = sat.orientation
    current_velocity = sat.angular_velocity
    torque = controller.compute_torque(target_orientation, current_orientation, current_velocity, dt)
    sat.apply_torque(torque, dt)

    # Log data
    time_data.append(frame * dt)
    roll, pitch, yaw = sat.get_orientation_deg()
    roll_data.append(roll)
    pitch_data.append(pitch)
    yaw_data.append(yaw)

    # Update plots
    lines['roll'].set_data(time_data, roll_data)
    lines['pitch'].set_data(time_data, pitch_data)
    lines['yaw'].set_data(time_data, yaw_data)

    ax.set_xlim(0, max(10, frame * dt + 1))
    return lines.values()

ani = animation.FuncAnimation(fig, update, frames=steps, interval=dt * 1000, blit=False)
plt.tight_layout()
plt.show()

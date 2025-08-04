import numpy as np
import matplotlib.pyplot as plt
from physics.satellite_dynamics import Satellite
from controllers.pid_controller import PIDController

def run_simulation(control_mode, kp=5.0, ki=0.0, kd=2.5, total_time=100, dt=0.1, target_deg=[10.0, 5.0, -15.0]):
    steps = int(total_time / dt)
    satellite = Satellite(initial_orientation=(0.0, 0.0, 0.0), control_mode=control_mode)
    controller = PIDController(kp=kp, ki=ki, kd=kd)
    target_orientation = np.radians(target_deg)
    
    times = []
    attitudes = []
    angular_velocities = []
    torques = []
    
    for step in range(steps):
        if step == steps // 2:
            target_orientation = np.radians([-20.0, 15.0, 30.0])
        
        current_orientation = satellite.orientation
        current_velocity = satellite.angular_velocity
        torque = controller.compute_torque(target_orientation, current_orientation, current_velocity, dt)
        satellite.apply_torque(torque, dt)
        
        times.append(step * dt)
        attitudes.append(np.degrees(satellite.orientation))
        angular_velocities.append(np.degrees(satellite.angular_velocity))
        torques.append(torque)
    
    return times, np.array(attitudes), np.array(angular_velocities), np.array(torques)

# Run simulations
rw_times, rw_attitudes, rw_velocities, rw_torques = run_simulation('reaction_wheel')
mtq_times, mtq_attitudes, mtq_velocities, mtq_torques = run_simulation('magnetorquer')
switch_time = rw_times[len(rw_times)//2]

# Plot angular velocity
plt.figure(figsize=(12, 6))
for i, label in enumerate(['Roll', 'Pitch', 'Yaw']):
    plt.subplot(3, 1, i+1)
    plt.plot(rw_times, rw_velocities[:, i], label='Reaction Wheel', linewidth=2)
    plt.plot(mtq_times, mtq_velocities[:, i], label='Magnetorquer', linestyle='--', linewidth=2)
    plt.axvline(switch_time, color='k', linestyle='--', label='Target Switch')
    plt.title(f'Angular Velocity - {label}')
    plt.xlabel('Time (s)')
    plt.ylabel(f'Angular Velocity (°/s)')
    plt.legend()
    plt.grid(True)
plt.tight_layout()
plt.savefig('angular_velocity_comparison.png')
print("Angular velocity plot saved")
plt.close()  # Replace plt.show() with plt.close()

# Plot torque/magnetic moment
plt.figure(figsize=(12, 6))
for i, label in enumerate(['Roll', 'Pitch', 'Yaw']):
    plt.subplot(3, 1, i+1)
    plt.plot(rw_times, rw_torques[:, i], label='Reaction Wheel Torque', linewidth=2)
    plt.plot(mtq_times, mtq_torques[:, i], label='Magnetorquer Moment', linestyle='--', linewidth=2)
    plt.axvline(switch_time, color='k', linestyle='--', label='Target Switch')
    plt.title(f'Torque/Magnetic Moment - {label}')
    plt.xlabel('Time (s)')
    plt.ylabel('Torque/Moment (N·m)')
    plt.legend()
    plt.grid(True)
plt.tight_layout()
plt.savefig('torque_comparison.png')
print("Torque plot saved")
plt.close()  # Replace plt.show() with plt.close()
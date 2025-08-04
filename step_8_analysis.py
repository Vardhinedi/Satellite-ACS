import numpy as np
import matplotlib.pyplot as plt
from physics.satellite_dynamics import Satellite
from controllers.pid_controller import PIDController
from utils.plot_utils import plot_attitude_comparison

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

def analyze_performance(times, attitudes, target_deg, settling_threshold=1.0):
    target = np.array(target_deg)
    errors = np.abs(attitudes - target)
    settling_times = []
    overshoots = []
    final_errors = []
    
    for i in range(3):  # Roll, Pitch, Yaw
        settled_idx = np.where(errors[:, i] < settling_threshold)[0]
        settling_time = times[settled_idx[0]] if settled_idx.size > 0 else times[-1]
        overshoot = np.max(np.abs(attitudes[:, i] - target[i]))
        final_error = np.abs(attitudes[-1, i] - target[i])
        
        settling_times.append(settling_time)
        overshoots.append(overshoot)
        final_errors.append(final_error)
    
    return settling_times, overshoots, final_errors

# Run simulations
rw_times, rw_attitudes, rw_velocities, rw_torques = run_simulation('reaction_wheel')
mtq_times, mtq_attitudes, mtq_velocities, mtq_torques = run_simulation('magnetorquer')

# Analyze performance for initial target (first half)
initial_target = [10.0, 5.0, -15.0]
switch_time = rw_times[len(rw_times)//2]
rw_settling_initial, rw_overshoots_initial, rw_final_errors_initial = analyze_performance(
    rw_times[:len(rw_times)//2], rw_attitudes[:len(rw_attitudes)//2], initial_target)
mtq_settling_initial, mtq_overshoots_initial, mtq_final_errors_initial = analyze_performance(
    mtq_times[:len(mtq_times)//2], mtq_attitudes[:len(mtq_attitudes)//2], initial_target)

# Analyze performance for switched target (second half)
switched_target = [-20.0, 15.0, 30.0]
rw_settling_switched, rw_overshoots_switched, rw_final_errors_switched = analyze_performance(
    rw_times[len(rw_times)//2:], rw_attitudes[len(rw_attitudes)//2:], switched_target)
mtq_settling_switched, mtq_overshoots_switched, mtq_final_errors_switched = analyze_performance(
    mtq_times[len(mtq_times)//2:], mtq_attitudes[len(mtq_attitudes)//2:], switched_target)

# Print comparison
print("Reaction Wheel - Initial Target:")
print(f"Settling Times (s): Roll={rw_settling_initial[0]:.2f}, Pitch={rw_settling_initial[1]:.2f}, Yaw={rw_settling_initial[2]:.2f}")
print(f"Overshoots (°): Roll={rw_overshoots_initial[0]:.2f}, Pitch={rw_overshoots_initial[1]:.2f}, Yaw={rw_overshoots_initial[2]:.2f}")
print(f"Final Errors (°): Roll={rw_final_errors_initial[0]:.2f}, Pitch={rw_final_errors_initial[1]:.2f}, Yaw={rw_final_errors_initial[2]:.2f}")
print("\nMagnetorquer - Initial Target:")
print(f"Settling Times (s): Roll={mtq_settling_initial[0]:.2f}, Pitch={mtq_settling_initial[1]:.2f}, Yaw={mtq_settling_initial[2]:.2f}")
print(f"Overshoots (°): Roll={mtq_overshoots_initial[0]:.2f}, Pitch={mtq_overshoots_initial[1]:.2f}, Yaw={mtq_overshoots_initial[2]:.2f}")
print(f"Final Errors (°): Roll={mtq_final_errors_initial[0]:.2f}, Pitch={mtq_final_errors_initial[1]:.2f}, Yaw={mtq_final_errors_initial[2]:.2f}")
print("\nReaction Wheel - Switched Target:")
print(f"Settling Times (s): Roll={rw_settling_switched[0]:.2f}, Pitch={rw_settling_switched[1]:.2f}, Yaw={rw_settling_switched[2]:.2f}")
print(f"Overshoots (°): Roll={rw_overshoots_switched[0]:.2f}, Pitch={rw_overshoots_switched[1]:.2f}, Yaw={rw_overshoots_switched[2]:.2f}")
print(f"Final Errors (°): Roll={rw_final_errors_switched[0]:.2f}, Pitch={rw_final_errors_switched[1]:.2f}, Yaw={rw_final_errors_switched[2]:.2f}")
print("\nMagnetorquer - Switched Target:")
print(f"Settling Times (s): Roll={mtq_settling_switched[0]:.2f}, Pitch={mtq_settling_switched[1]:.2f}, Yaw={mtq_settling_switched[2]:.2f}")
print(f"Overshoots (°): Roll={mtq_overshoots_switched[0]:.2f}, Pitch={mtq_overshoots_switched[1]:.2f}, Yaw={mtq_overshoots_switched[2]:.2f}")
print(f"Final Errors (°): Roll={mtq_final_errors_switched[0]:.2f}, Pitch={mtq_final_errors_switched[1]:.2f}, Yaw={mtq_final_errors_switched[2]:.2f}")

# Plot comparison
plt.figure(figsize=(12, 6))
for i, label in enumerate(['Roll', 'Pitch', 'Yaw']):
    plt.subplot(3, 1, i+1)
    plt.plot(rw_times, rw_attitudes[:, i], label='Reaction Wheel', linewidth=2)
    plt.plot(mtq_times, mtq_attitudes[:, i], label='Magnetorquer', linestyle='--', linewidth=2)
    plt.axhline(initial_target[i], color='gray', linestyle=':', label='Initial Target')
    plt.axhline(switched_target[i], color='gray', linestyle=':', label='Switched Target')
    plt.axvline(switch_time, color='k', linestyle='--', label='Target Switch')
    plt.title(f'{label} Comparison')
    plt.xlabel('Time (s)')
    plt.ylabel(f'{label} (°)')
    plt.legend()
    plt.grid(True)
plt.tight_layout()
plt.show()
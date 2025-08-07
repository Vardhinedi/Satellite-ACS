import numpy as np
import matplotlib.pyplot as plt
<<<<<<< HEAD
from reportlab.lib.pagesizes import letter
from reportlab.pdfgen import canvas
from satellite_acs_simulator.src.dynamics.satellite_dynamics import SatelliteDynamics
from satellite_acs_simulator.src.control.satellite_control import SatelliteControl
from satellite_acs_simulator.src.visualization.satellite_visualization import SatelliteVisualization

def generate_disturbance_torque(t: float) -> np.ndarray:
    """Generate realistic disturbance torques (e.g., gravitational gradient, solar pressure)."""
    return 0.01 * np.array([np.sin(0.1 * t), np.cos(0.1 * t), np.sin(0.2 * t)])

def main():
    # Simulation parameters
    DT = 0.01  # Time step (s)
    SIM_DURATION = 120  # Simulation time (s)
    
    # Initialize modules
    dynamics = SatelliteDynamics(mass=50.0, inertia=np.diag([10, 8, 12]), wheel_inertia=0.01, max_torque=0.1)
    control = SatelliteControl(kp=10.0, kd=5.0, max_torque=0.1)
    viz = SatelliteVisualization()

    # Set desired orientation (e.g., 30° yaw)
    q_desired = np.array([0.9239, 0.3827, 0.0, 0.0])  # Normalized quaternion
    w_desired = np.array([0.0, 0.0, 0.0])
    control.set_target(q_desired, w_desired)

    # Logging
    t_log = []
    q_log = []
    w_log = []
    tau_control_log = []
    tau_disturbance_log = []

    # Simulation loop
    t = 0
    while t < SIM_DURATION:
        tau_control = control.compute_control_torque(dynamics.q, dynamics.w)
        tau_disturbance = generate_disturbance_torque(t)
        
        q, w = dynamics.update_dynamics(tau_control, tau_disturbance, DT)
        
        # Log data
        t_log.append(t)
        q_log.append(q.copy())
        w_log.append(w.copy())
        tau_control_log.append(tau_control.copy())
        tau_disturbance_log.append(tau_disturbance.copy())
        
        # Update visualization
        viz.update_visualization(q)
        
        t += DT

    # Convert logs to numpy arrays
    t_log = np.array(t_log)
    q_log = np.array(q_log)
    w_log = np.array(w_log)
    tau_control_log = np.array(tau_control_log)
    tau_disturbance_log = np.array(tau_disturbance_log)

    # Plot results
    plt.figure(figsize=(12, 8))
    plt.subplot(2, 1, 1)
    plt.plot(t_log, w_log[:, 0], label='ω_x')
    plt.plot(t_log, w_log[:, 1], label='ω_y')
    plt.plot(t_log, w_log[:, 2], label='ω_z')
    plt.axhline(0, color='k', linestyle='--', label='Desired ω')
    plt.title('Angular Velocity vs Time')
    plt.xlabel('Time (s)')
    plt.ylabel('Angular Velocity (rad/s)')
    plt.legend()
    plt.grid()

    plt.subplot(2, 1, 2)
    plt.plot(t_log, tau_control_log[:, 0], label='τ_control_x')
    plt.plot(t_log, tau_control_log[:, 1], label='τ_control_y')
    plt.plot(t_log, tau_control_log[:, 2], label='τ_control_z')
    plt.plot(t_log, tau_disturbance_log[:, 0], '--', label='τ_dist_x')
    plt.plot(t_log, tau_disturbance_log[:, 1], '--', label='τ_dist_y')
    plt.plot(t_log, tau_disturbance_log[:, 2], '--', label='τ_dist_z')
    plt.title('Control and Disturbance Torque vs Time')
    plt.xlabel('Time (s)')
    plt.ylabel('Torque (N·m)')
    plt.legend()
    plt.grid()

    plt.tight_layout()
    plt.savefig('acs_results.png')
    plt.show()

    # Generate PDF report
    c = canvas.Canvas("acs_report.pdf", pagesize=letter)
    c.drawString(100, 750, "Satellite ACS Simulation Report")
    c.drawImage("acs_results.png", 100, 400, width=400, height=300)
    c.drawString(100, 350, f"Simulation Duration: {SIM_DURATION} s")
    c.save()

    print("Simulation complete. Check plots and acs_report.pdf for results.")

if __name__ == "__main__":
    main()
=======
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
>>>>>>> e55bc939b3909577fe697edb6b9f4021312f1149

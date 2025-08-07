import numpy as np
import matplotlib.pyplot as plt
from vpython import *
import time

# Satellite parameters
MASS = 50  # kg
INERTIA = np.diag([10, 8, 12])  # Inertia matrix (kg·m²)
WHEEL_MAX_TORQUE = 0.1  # N·m
WHEEL_INERTIA = 0.01  # kg·m²
DT = 0.01  # Time step (s)
SIM_DURATION = 60  # Simulation time (s)

# PD controller gains
KP = 10.0  # Proportional gain
KD = 5.0   # Derivative gain

# Initialize state
q = np.array([1.0, 0.0, 0.0, 0.0])  # Initial quaternion (identity)
w = np.array([0.1, -0.05, 0.08])    # Initial angular velocity (rad/s)
q_desired = np.array([0.9239, 0.3827, 0.0, 0.0])  # Desired quaternion (~30° yaw)
w_desired = np.array([0.0, 0.0, 0.0])            # Desired angular velocity

# Logging arrays
t_log = []
q_log = []
w_log = []
tau_control_log = []
tau_disturbance_log = []

# Quaternion multiplication
def quat_mult(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2
    ])

# Quaternion conjugate
def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])

# Normalize quaternion
def normalize_quat(q):
    return q / np.linalg.norm(q)

# Quaternion to Euler angles (degrees)
def quat_to_euler(q):
    w, x, y, z = q
    roll = np.arctan2(2*(w*x + y*z), 1 - 2*(x**2 + y**2))
    pitch = np.arcsin(2*(w*y - z*x))
    yaw = np.arctan2(2*(w*z + x*y), 1 - 2*(y**2 + z**2))
    return np.array([roll, pitch, yaw]) * 180 / np.pi

# PD controller
def pd_control(q, q_desired, w, w_desired):
    q_error = quat_mult(quat_conj(q_desired), q)
    if q_error[0] < 0:
        q_error = -q_error  # Ensure shortest path
    w_error = w - w_desired
    tau = -KP * q_error[1:4] - KD * w_error
    return np.clip(tau, -WHEEL_MAX_TORQUE, WHEEL_MAX_TORQUE)

# Disturbance torque (sinusoidal for realism)
def disturbance_torque(t):
    return 0.01 * np.array([np.sin(0.1*t), np.cos(0.1*t), np.sin(0.2*t)])

# Simulation step
def simulation_step(q, w, t):
    tau_control = pd_control(q, q_desired, w, w_desired)
    tau_dist = disturbance_torque(t)
    tau_total = tau_control + tau_dist
    
    # Angular acceleration (Euler's equations)
    w_dot = np.linalg.inv(INERTIA) @ (tau_total - np.cross(w, INERTIA @ w))
    
    # Update angular velocity (Euler integration)
    w_new = w + w_dot * DT
    
    # Quaternion derivative
    w_quat = np.array([0, *w])
    q_dot = 0.5 * quat_mult(q, w_quat)
    
    # Update quaternion
    q_new = q + q_dot * DT
    q_new = normalize_quat(q_new)
    
    return q_new, w_new, tau_control, tau_dist

# Optional VPython visualization
def setup_vpython():
    scene = canvas(width=800, height=600, title="Satellite ACS Visualization")
    satellite = box(pos=vector(0, 0, 0), size=vector(1, 1, 1), color=color.blue)
    x_axis = arrow(pos=vector(0, 0, 0), axis=vector(2, 0, 0), color=color.red)
    y_axis = arrow(pos=vector(0, 0, 0), axis=vector(0, 2, 0), color=color.green)
    z_axis = arrow(pos=vector(0, 0, 0), axis=vector(0, 0, 2), color=color.white)
    return satellite, x_axis, y_axis, z_axis

# Convert quaternion to rotation matrix for VPython
def quat_to_rot_matrix(q):
    w, x, y, z = q
    return np.array([
        [1 - 2*y**2 - 2*z**2, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
        [2*x*y + 2*z*w, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
        [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x**2 - 2*y**2]
    ])

# Main simulation loop
t = 0
use_vpython = True  # Set to True for 3D visualization
if use_vpython:
    satellite, x_axis, y_axis, z_axis = setup_vpython()

while t < SIM_DURATION:
    q, w, tau_control, tau_dist = simulation_step(q, w, t)
    
    # Log data
    t_log.append(t)
    q_log.append(q.copy())
    w_log.append(w.copy())
    tau_control_log.append(tau_control.copy())
    tau_disturbance_log.append(tau_dist.copy())
    
    # Update VPython visualization
    if use_vpython:
        rot_matrix = quat_to_rot_matrix(q)
        satellite.axis = vector(rot_matrix[0, 0], rot_matrix[1, 0], rot_matrix[2, 0])
        satellite.up = vector(rot_matrix[0, 1], rot_matrix[1, 1], rot_matrix[2, 1])
        x_axis.axis = vector(rot_matrix[0, 0], rot_matrix[1, 0], rot_matrix[2, 0]) * 2
        y_axis.axis = vector(rot_matrix[0, 1], rot_matrix[1, 1], rot_matrix[2, 1]) * 2
        z_axis.axis = vector(rot_matrix[0, 2], rot_matrix[1, 2], rot_matrix[2, 2]) * 2
        rate(100)
    
    t += DT

# Convert logs to arrays
t_log = np.array(t_log)
q_log = np.array(q_log)
w_log = np.array(w_log)
tau_control_log = np.array(tau_control_log)
tau_disturbance_log = np.array(tau_disturbance_log)

# Plot results
plt.figure(figsize=(12, 8))

# Angular velocity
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

# Control and disturbance torque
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

# Optional PDF report
from reportlab.lib.pagesizes import letter
from reportlab.pdfgen import canvas

def generate_pdf_report():
    c = canvas.Canvas("acs_report.pdf", pagesize=letter)
    c.drawString(100, 750, "Satellite ACS Simulation Report")
    c.drawImage("acs_results.png", 100, 400, width=400, height=300)
    c.drawString(100, 350, f"Simulation Duration: {SIM_DURATION} s")
    c.drawString(100, 330, f"Final Euler Angles: {quat_to_euler(q_log[-1])} deg")
    c.save()

generate_pdf_report()

print("Simulation complete. Check plots and acs_report.pdf for results.")
if use_vpython:
    print("3D visualization displayed.")



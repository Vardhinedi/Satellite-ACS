import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from mpl_toolkits.mplot3d import Axes3D

def euler_to_rotation_matrix(roll, pitch, yaw):
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)

    R_x = np.array([[1, 0, 0],
                    [0, cr, -sr],
                    [0, sr, cr]])
    R_y = np.array([[cp, 0, sp],
                    [0, 1, 0],
                    [-sp, 0, cp]])
    R_z = np.array([[cy, -sy, 0],
                    [sy, cy, 0],
                    [0, 0, 1]])

    return R_z @ R_y @ R_x

class AttitudeAnimator:
    def __init__(self, satellite):
        self.satellite = satellite
        self.fig = plt.figure()
        self.ax = self.fig.add_subplot(111, projection='3d')

        self.ax.set_xlim([-1, 1])
        self.ax.set_ylim([-1, 1])
        self.ax.set_zlim([-1, 1])

        self.quiver = self.ax.quiver(0, 0, 0, 1, 0, 0, color='r')
        self.quiver2 = self.ax.quiver(0, 0, 0, 0, 1, 0, color='g')
        self.quiver3 = self.ax.quiver(0, 0, 0, 0, 0, 1, color='b')

    def update(self, frame):
        roll, pitch, yaw = self.satellite.orientation
        R = euler_to_rotation_matrix(roll, pitch, yaw)

        self.quiver.remove()
        self.quiver2.remove()
        self.quiver3.remove()

        self.quiver = self.ax.quiver(0, 0, 0, *R[:, 0], color='r')  # X-axis
        self.quiver2 = self.ax.quiver(0, 0, 0, *R[:, 1], color='g')  # Y-axis
        self.quiver3 = self.ax.quiver(0, 0, 0, *R[:, 2], color='b')  # Z-axis

    def animate(self):
        self.ani = FuncAnimation(self.fig, self.update, frames=range(200), interval=50)
        plt.show()

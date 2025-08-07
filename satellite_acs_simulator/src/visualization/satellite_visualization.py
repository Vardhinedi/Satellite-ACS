from vpython import *
import numpy as np

class SatelliteVisualization:
    """Handles 3D visualization of the satellite attitude."""
    
    def __init__(self):
        """Initialize the VPython scene."""
        self.scene = canvas(width=800, height=600, title="Satellite Attitude Visualization")
        self.satellite = box(pos=vector(0, 0, 0), size=vector(1, 1, 1), color=color.blue)
        self.x_axis = arrow(pos=vector(0, 0, 0), axis=vector(2, 0, 0), color=color.red)
        self.y_axis = arrow(pos=vector(0, 0, 0), axis=vector(0, 2, 0), color=color.green)
        self.z_axis = arrow(pos=vector(0, 0, 0), axis=vector(0, 0, 2), color=color.white)

    def quat_to_rot_matrix(self, q: np.ndarray) -> np.ndarray:
        """Convert quaternion to rotation matrix."""
        w, x, y, z = q
        return np.array([
            [1 - 2*y**2 - 2*z**2, 2*x*y - 2*z*w, 2*x*z + 2*y*w],
            [2*x*y + 2*z*w, 1 - 2*x**2 - 2*z**2, 2*y*z - 2*x*w],
            [2*x*z - 2*y*w, 2*y*z + 2*x*w, 1 - 2*x**2 - 2*y**2]
        ])

    def update_visualization(self, q: np.ndarray):
        """Update the 3D visualization based on current quaternion."""
        rot_matrix = self.quat_to_rot_matrix(q)
        self.satellite.axis = vector(rot_matrix[0, 0], rot_matrix[1, 0], rot_matrix[2, 0])
        self.satellite.up = vector(rot_matrix[0, 1], rot_matrix[1, 1], rot_matrix[2, 1])
        self.x_axis.axis = vector(rot_matrix[0, 0], rot_matrix[1, 0], rot_matrix[2, 0]) * 2
        self.y_axis.axis = vector(rot_matrix[0, 1], rot_matrix[1, 1], rot_matrix[2, 1]) * 2
        self.z_axis.axis = vector(rot_matrix[0, 2], rot_matrix[1, 2], rot_matrix[2, 2]) * 2
        rate(100)
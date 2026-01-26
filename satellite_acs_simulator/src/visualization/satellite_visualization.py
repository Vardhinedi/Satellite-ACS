from vpython import *
import numpy as np

class SatelliteVisualization:
    """High-detail CubeSat visualization."""

    def __init__(self):
        self.scene = canvas(width=900, height=700, title="CubeSat ACS Visualization")
        self.scene.lights = []
        distant_light(direction=vector(1,1,1), color=color.white)

        # Main body
        self.body = box(size=vector(1,1,1),
                        color=vector(0.35,0.35,0.4),
                        shininess=0.9)

        # Solar panels
        pc = vector(0.1,0.3,1)
        t = 0.05
        self.panels = [
            box(pos=vector(0,0,0.55), size=vector(1,1,t), color=pc),
            box(pos=vector(0,0,-0.55), size=vector(1,1,t), color=pc),
            box(pos=vector(0.55,0,0), size=vector(t,1,1), color=pc),
            box(pos=vector(-0.55,0,0), size=vector(t,1,1), color=pc),
            box(pos=vector(0,0.55,0), size=vector(1,t,1), color=pc),
            box(pos=vector(0,-0.55,0), size=vector(1,t,1), color=pc),
        ]

        # Reaction wheels
        self.rw = [
            cylinder(pos=vector(0.25,0.25,0), axis=vector(0.25,0,0), radius=0.08, color=color.yellow),
            cylinder(pos=vector(-0.25,0.25,0), axis=vector(0,0.25,0), radius=0.08, color=color.orange),
            cylinder(pos=vector(0,-0.25,0.25), axis=vector(0,0,0.25), radius=0.08, color=color.cyan),
        ]

    def quat_to_rot_matrix(self, q):
        w,x,y,z=q
        return np.array([
            [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
            [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
            [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]
        ])

    def update(self, q, tau_control):
        R = self.quat_to_rot_matrix(q)
        self.body.axis = vector(R[0,0],R[1,0],R[2,0])
        self.body.up   = vector(R[0,1],R[1,1],R[2,1])

        for p in self.panels:
            p.axis = self.body.axis
            p.up   = self.body.up

        for wheel, tc in zip(self.rw, tau_control):
            wheel.rotate(angle=tc*5, axis=wheel.axis)

        rate(60)

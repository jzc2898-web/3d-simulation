import numpy as np
import itertools
material = {}
class world():
    def __init__(self, N= 64, M=24, J=16, JL=32, height=5, depth=15, width=15, material=None, override=False, mu = 0, e = 0, FPS=60):
        self.N = N # the number of bodies padded to max
        self.M = M # the number of springs padded to max
        self.J = J # the number of joints padded to max
        self.JL = JL # the number of joint limits padded to max (lower limit first)
        self.pos = np.zeros((N, 3)) # stores the position of each body in each cardinal direction
        self.vel = np.zeros((N, 3)) # stores the velocity of each body in each cardinal direction
        self.f = np.zeros((N, 3)) # stores the force acting on each body in each cardinal direction
        self.mass = np.zeros((N, 1)) 
        self.q = np.zeros((N, 4)) # stores the orientation of each body as a quaternion
        self.rot_f = np.zeros((N, 3)) # stores the angular velocity of each body in each cardinal direction
        self.joints = np.zeros((J, 2)) # stores the indices of the two bodies that are connected by a joint
        self.spring.connection_offset = np.zeros((M, 2, 3)) # stores the offset of the spring connection point from the center of mass of each body
        self.joint_limits = np.zeros((JL, 2)) # stores the upward and lower limits of each joint (J*2)
        self.spring.compression = np.zeros(M) # stores the compression of each spring
        self.spring.rest_length = np.zeros(M) # stores the rest length of each spring
        self.spring.stiffness = np.zeros(M) # stores the stiffness of each spring
        self.spring.damping = np.zeros(M) # stores the damping of each spring
        self.height = height
        self.width = width
        self.depth = depth
        self.dt = 1/FPS
        if material is not None:
            self.mu = material[mu]
            self.e = material[e]
        if override == True:
            self.mu = mu,
            self.e = e

    def step(self):
        for body in self.chunk[self.main_chunk].b:
            body.fx, body.fy, body.fz, body.wx, body.wy, body.wz = 0,0,0,0,0,0
            body.app_force(0, 9.81*body.mass)


    def solve_interact(self):
        for a, b in itertools.combinations(self.pos, 2):
            if a.no_interact == b.no_interact and a.no_interact is not None:
                continue
            for c in contacts(a,b):
                contacts.append(c)
                self.contact_bodies = [x for c in contacts for x in (c[0], c[1])]

class Body():
    def __init__(self, x_pos, y_pos, z_pos, x_vel =0, y_vel = 0, z_vel = 0, fx=0, fy=0, fz=0, orientation = (1,0,0,0),wx=0, wy=0, wz=0, mu=0, e=0, override = False, material=None, no_interact=None, mass = None):
        self.x = x_pos
        self.y = y_pos
        self.z = z_pos
        self.no_interact = no_interact
        self.x_vel, self.y_vel, self.z_vel = x_vel, y_vel, z_vel
        self.fx, self.fy, self.fz = fx, fy, fz
        self.mass = mass
        self.rot_f = np.array[0, wx, wy, wz]
        self.q = np.array(orientation)
        if material is not None:
            self.mu = material[mu]
            self.e = material[e]
        if override == True:
            self.mu = mu
            self.e = e
    def app_force(self, fx, fy, fz):
        self.fx += fx
        self.fy += fy
        self.fz += fz
    def app_vel(self, dt):
        self.x += self.x_vel*dt
        self.y += self.y_vel*dt
        self.z += self.z_vel*dt
    def app_rotation(self, dt):
        q_dot = 0.5*quat_mul(self.rot_f, self.q)
        q = q + q_dot * dt
        self.q = q/np.linalg.norm(q)


def quat_mul(q1, q2):
    w1, x1, y1, z1 = q1[0], q1[1], q1[2], q1[3]
    w2, x2, y2, z2 = q2[0], q2[1], q2[2], q2[3]
    w = w1*w2 - x1*x2 - y1*y2 - z1*z2
    x = w1*x2 + x1*w2 + y1*z2 - z1*y2
    y = w1*y2 - x1*z2 + y1*w2 + z1*x2
    z = w1*z2 + x1*y2 - y1*x2 + z1*w2
    q_new = np.array([w,x,y,z])
    return q_new
        
def contacts(a, b):
    pass
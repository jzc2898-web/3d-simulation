import numpy as np
import math
from typing import NamedTuple
import random

class State(NamedTuple):
    pos: np.ndarray # (N,3)
    vel: np.ndarray # (N,3)
    q: np.ndarray # (N,4)
class Model(NamedTuple):
    mass: np.ndarray # (N,1)
    radius: np.ndarray # (N,)
    active: np.ndarray # (N,) bool
    spring_i: np.ndarray # (M,) int
    spring_j: np.ndarray # (M,) int
    stiffness: np.ndarray # (M,)
    rest_length: np.ndarray # (M,)
def make_world(N=64, M=24):
    state = State(
        pos = np.zeros((N,3)),
        vel = np.zeros((N,3)),
        q = np.tile([1.0, 0.0, 0.0, 0.0], (N,1))
    )
    model = Model(
        mass = np.ones((N,1)),
        radius = np.full(N, 0.5),
        active = np.zeros(N, dtype=bool),
        spring_i = np.zeros(M, dtype=int),
        spring_j = np.zeros(M, dtype=int),
        stiffness= np.zeros(M),
        rest_length= np.zeros(M),
                  )
    return state, model
def step(state, model, dt):
    f = np.zeros_like(state.pos)
    f += model.mass * np.array([0.0, 0.0, -9.81])
    f += circle_interaction(state)
    acc = f/model.mass
    n_vel = state.vel + np.where(model.active[:, None], acc, 0.0) * dt
    n_pos = state.pos + n_vel * dt
    return state._replace(pos=n_pos, vel=n_vel)

def circle_interaction(state, model):
    diff = state.pos[:, None, :] - state.pos[None, :, :]
    dist = np.linalg.norm(diff, axis = -1)
    touching = np.where(dist < 1, True, False)
    same_self = np.eye(len(state.pos), dtype=bool)
    should_interact = touching & ~same_self & model.active[:, None]
    safe_dist = np.where(should_interact, dist, 1.0)
    normal = diff/safe_dist[:,:,None]
    magnitude = (1-dist)*500
    push = np.where(should_interact[:,:,None], magnitude[:,:,None]*normal, 0.0)
    return push.sum(axis=1)
    
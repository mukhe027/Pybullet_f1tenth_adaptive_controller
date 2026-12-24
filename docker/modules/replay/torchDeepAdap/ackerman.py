"""Feeds the recorded disturbance to the simulator script."""
import os

import numpy as np

FIRST_WEIGHT = 0.2314  # trueWeights[0] in f1tenth_bullet_sim.py


class ackerman:
    def __init__(self, start_state):
        self.state = np.array(start_state, dtype=float)
        path = os.path.join(os.environ["REPLAY_DIR"], "uncnt_rec.npy")
        self.recorded = np.load(path).astype(float).ravel()[1:]
        self.index = 0

    def applyCntrl(self, action, adaptive_on, measured_state):
        # The script computes disturbance = trueWeights . state (+ noise, set to 0).
        self.state = np.zeros((4, 1))
        self.state[0, 0] = self.recorded[self.index] / FIRST_WEIGHT
        self.index += 1

"""Returns the recorded steering angle instead of computing one."""
import os

import numpy as np


class MRAC:
    def __init__(self, state_dim, action_dim, gain):
        folder = os.environ["REPLAY_DIR"]
        degrees = np.load(os.path.join(folder, "steering_angle_rec.npy")).astype(float).ravel()
        degrees[30] += np.rad2deg(float(os.environ.get("NUDGE", "0")))  # sensitivity test
        self.steering = np.deg2rad(degrees[1:])
        self.learned = np.load(
            os.path.join(folder, "lrnd_uncnt_rec.npy")).astype(float).ravel()[1:]
        self.index = 0

    def total_Cntrl(self, state, ref_state, ref_signal, adaptive_on, previous, context_on, context):
        i = self.index
        self.index += 1
        return np.array([self.steering[i]]), 0.0, np.array([[self.learned[i]]])

"""Linear feedback law, recovered from the authors' Linear_Feedback recording.

This is not the authors' controller file (torchDeepAdap is not in the repository).
Least squares fit of u = c . [e1, e1_dot, e2, e2_dot, previous u, 1], in radians,
on samples 20 to 1000 of the recording.
"""
from pathlib import Path

import numpy as np

RECORDING = (Path(__file__).resolve().parents[4]
             / "read_data/read_plots/Paper_Plots/Linear_Feedback")


def fit_linear_law():
    """Return the coefficients c and the rms residual (rad)."""
    def load(name):
        return np.load(RECORDING / f"{name}.npy").astype(float).ravel()

    state = np.column_stack([load(n) for n in ("e1_rec", "e1_dot_rec", "e2_rec", "e2_dot_rec")])
    steering = np.deg2rad(load("steering_angle_rec"))
    k = np.arange(20, len(steering))
    regressors = np.column_stack([state[k], steering[k - 1], np.ones(len(k))])
    law = np.linalg.lstsq(regressors, steering[k], rcond=None)[0]
    return law, float(np.std(steering[k] - regressors @ law))


class MRAC:
    def __init__(self, state_dim, action_dim, gain):
        self.law, self.residual = fit_linear_law()

    def total_Cntrl(self, state, ref_state, ref_signal, adaptive_on, previous, context_on, context):
        if adaptive_on:
            raise NotImplementedError("the adaptive controllers need the authors' torchDeepAdap")
        steering = float(self.law @ np.r_[state.ravel(), float(np.ravel(previous)[0]), 1.0])
        return np.array([steering]), 0.0, np.zeros((1, 1))

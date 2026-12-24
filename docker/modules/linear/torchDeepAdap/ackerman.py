"""Hands the measured error state to the controller."""
import numpy as np


class ackerman:
    def __init__(self, start_state):
        self.state = np.array(start_state, dtype=float)

    def applyCntrl(self, action, adaptive_on, measured_state):
        self.state = np.array(measured_state, dtype=float)

"""Zero reference signal, as regCMD() in the public DeepMRAC code."""
import numpy as np


class refSignal:
    def __init__(self, length):
        self.refsignal = np.zeros((length, 1))

    def regCMD(self):
        self.refsignal = np.zeros_like(self.refsignal)

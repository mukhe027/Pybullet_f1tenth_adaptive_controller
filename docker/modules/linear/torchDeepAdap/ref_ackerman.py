"""No reference model is needed for linear feedback."""


class refModel:
    def __init__(self, start_state):
        self.state = start_state

    def stepRefModel(self, ref_signal, adaptive_control, adaptive_on):
        pass

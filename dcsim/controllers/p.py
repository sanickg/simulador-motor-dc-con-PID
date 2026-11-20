"""Controlador proporcional: el ejemplo más simple de cómo añadir un controlador.

    u = Kp e          C(s) = Kp

Con P puro el error en régimen NO es cero: e_ss = r / (1 + Kp G(0)).
"""
from __future__ import annotations

import numpy as np

from .base import Controller, register


@register("p")
class PController(Controller):
    name = "P"

    def __init__(self, kp: float = 0.5, u_min: float = -12.0, u_max: float = 12.0):
        super().__init__(u_min, u_max)
        self.kp = kp

    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        return self.saturate(self.kp * (setpoint - measurement))

    def transfer_function(self):
        return np.array([self.kp]), np.array([1.0])

    def params(self) -> dict:
        return {"kp": self.kp}

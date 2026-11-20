"""Controlador PIF: PI con acción anticipativa (feedforward) de la referencia.

    u = Kff * r  +  Kp e  +  Ki ∫ e dt

El término anticipativo usa el modelo de la planta: para alcanzar una velocidad r en
régimen se necesita un voltaje r / G(0). Entonces Kff = 1 / G(0) = (R b + Kt Ke) / Kt.
Así el PI solo corrige el error residual (carga, imprecisiones del modelo) y la
respuesta al escalón es más rápida y con menos esfuerzo del integrador.

Como el feedforward actúa sobre la referencia (fuera del lazo), NO modifica los polos
de lazo cerrado: la ecuación característica es la del PI,

    1 + C_PI(s) G(s) = 0,      C_PI(s) = (Kp s + Ki) / s

La respuesta a la referencia pasa a ser:

    Y/R = (C_PI + Kff) G / (1 + C_PI G)
"""
from __future__ import annotations

import numpy as np

from .base import Controller, register


@register("pif")
class PIFController(Controller):
    name = "PIF"

    # Kp, Ki obtenidos con pi_design (wn=20, zeta=0.9) para el motor por defecto.
    def __init__(self, kp: float = 0.65, ki: float = 8.0, kff: float = 0.07,
                 u_min: float = -12.0, u_max: float = 12.0):
        super().__init__(u_min, u_max)
        self.kp, self.ki, self.kff = kp, ki, kff
        self.reset()

    def reset(self) -> None:
        self._i = 0.0

    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        e = setpoint - measurement
        i_candidate = self._i + self.ki * e * dt
        u_unsat = self.kff * setpoint + self.kp * e + i_candidate
        u = self.saturate(u_unsat)

        # Anti-windup (clamping condicional)
        pushing_up = u_unsat > self.u_max and e > 0
        pushing_down = u_unsat < self.u_min and e < 0
        if not (pushing_up or pushing_down):
            self._i = i_candidate
        return u

    def transfer_function(self):
        # Solo la parte en lazo (PI): el feedforward no afecta la estabilidad.
        return np.array([self.kp, self.ki]), np.array([1.0, 0.0])

    def params(self) -> dict:
        return {"kp": self.kp, "ki": self.ki, "kff": self.kff}

    @classmethod
    def default_for(cls, motor=None, **kwargs):
        # Si hay motor, Kff = 1/G(0) exacto (a menos que el usuario lo fije).
        if motor is not None and "kff" not in kwargs:
            kwargs["kff"] = 1.0 / motor.dc_gain()
        return cls(**kwargs)

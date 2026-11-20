"""Controlador PID discreto con filtro derivativo y anti-windup.

Ley de control continua (forma paralela, con derivada filtrada):

    C(s) = Kp + Ki/s + Kd s / (Tf s + 1)

Implementación discreta (periodo dt):

    P[k] = Kp e[k]
    I[k] = I[k-1] + Ki e[k] dt                       (Euler hacia adelante)
    D[k] = Tf/(Tf+dt) D[k-1] - Kd/(Tf+dt) (y[k]-y[k-1])   (derivada sobre la medición)
    u[k] = sat(P + I + D)

- Derivada sobre la medición: evita el "derivative kick" cuando la referencia da escalón.
  No cambia los polos de lazo cerrado (solo los ceros de r -> y).
- Anti-windup por "clamping": no se integra si la salida está saturada y el error
  empujaría aún más hacia la saturación.

Función de transferencia usada para el análisis:

          (Kp Tf + Kd) s^2 + (Kp + Ki Tf) s + Ki
    C(s) = ----------------------------------------
                      s (Tf s + 1)
"""
from __future__ import annotations

import numpy as np

from .base import Controller, register


@register("pid")
class PIDController(Controller):
    name = "PID"

    # Ganancias por defecto: pid_pole_placement(wn=40, zeta=0.8, p=60) para el motor
    # por defecto (ver dcsim/design.py), redondeadas.
    def __init__(self, kp: float = 1.0, ki: float = 19.0, kd: float = 0.005,
                 tf: float = 0.002, u_min: float = -12.0, u_max: float = 12.0):
        super().__init__(u_min, u_max)
        self.kp, self.ki, self.kd, self.tf = kp, ki, kd, tf
        self.reset()

    def reset(self) -> None:
        self._i = 0.0
        self._d = 0.0
        self._y_prev: float | None = None

    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        e = setpoint - measurement

        p = self.kp * e

        if self._y_prev is None:
            self._y_prev = measurement
        if self.kd > 0.0:
            self._d = (self.tf / (self.tf + dt)) * self._d \
                      - (self.kd / (self.tf + dt)) * (measurement - self._y_prev)
        self._y_prev = measurement

        i_candidate = self._i + self.ki * e * dt
        u_unsat = p + i_candidate + self._d
        u = self.saturate(u_unsat)

        # Anti-windup (clamping condicional)
        pushing_up = u_unsat > self.u_max and e > 0
        pushing_down = u_unsat < self.u_min and e < 0
        if not (pushing_up or pushing_down):
            self._i = i_candidate
        return u

    def transfer_function(self):
        if self.kd > 0.0:
            num = [self.kp * self.tf + self.kd, self.kp + self.ki * self.tf, self.ki]
            den = [self.tf, 1.0, 0.0]
        else:
            num = [self.kp, self.ki]
            den = [1.0, 0.0]
        return (np.trim_zeros(np.array(num, float), "f"),
                np.trim_zeros(np.array(den, float), "f"))

    def params(self) -> dict:
        return {"kp": self.kp, "ki": self.ki, "kd": self.kd, "tf": self.tf}

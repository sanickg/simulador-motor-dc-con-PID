"""Lazo cerrado: conecta cualquier Controller con el DCMotor.

Esquema (el controlador corre a periodo dt; el motor se integra con subpasos RK4):

    r -->(+)--> [ Controlador ] --v--> [ Motor DC ] --> w --+--> y
          ^-                                  ^ T_load      |
          |__________ (+ ruido de sensor) _________________|
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Union

import numpy as np

from .controllers.base import Controller
from .motor import DCMotor

Signal = Union[float, Callable[[float], float]]


@dataclass
class SimResult:
    controller_name: str
    t: np.ndarray        # tiempo [s]
    r: np.ndarray        # referencia [rad/s]
    y: np.ndarray        # velocidad real [rad/s]
    y_meas: np.ndarray   # velocidad medida (con ruido) [rad/s]
    u: np.ndarray        # voltaje aplicado [V]
    i: np.ndarray        # corriente [A]
    load: np.ndarray     # par de carga [N·m]


def step_signal(t0: float, value: float, initial: float = 0.0) -> Callable[[float], float]:
    """Escalón: vale `initial` antes de t0 y `value` después."""
    return lambda t: value if t >= t0 else initial


def simulate(motor: DCMotor,
             controller: Controller,
             t_end: float = 4.0,
             dt: float = 1e-3,
             setpoint: Signal = 100.0,
             load: Signal = 0.0,
             noise_std: float = 0.0,
             v_limit: float = 12.0,
             substeps: int = 5,
             seed: int = 0) -> SimResult:
    """Simula el lazo cerrado.

    setpoint / load: número constante o función f(t).
    noise_std: desviación estándar del ruido del sensor de velocidad [rad/s].
    v_limit: saturación del actuador (fuente de alimentación) [V].
    """
    sp = setpoint if callable(setpoint) else (lambda t, v=setpoint: v)
    ld = load if callable(load) else (lambda t, v=load: v)

    n = int(round(t_end / dt))
    t = np.zeros(n)
    r = np.zeros(n)
    y = np.zeros(n)
    ym = np.zeros(n)
    u = np.zeros(n)
    cur = np.zeros(n)
    tl = np.zeros(n)

    rng = np.random.default_rng(seed)
    motor.reset()
    controller.reset()
    h = dt / substeps

    for k in range(n):
        tk = k * dt
        speed = motor.speed
        meas = speed + (rng.normal(0.0, noise_std) if noise_std > 0 else 0.0)
        rk, lk = sp(tk), ld(tk)

        uk = controller.compute(rk, meas, dt)
        uk = float(np.clip(uk, -v_limit, v_limit))

        t[k], r[k], y[k], ym[k], u[k], cur[k], tl[k] = tk, rk, speed, meas, uk, motor.current, lk

        for _ in range(substeps):
            motor.step(uk, lk, h)

    return SimResult(controller.name, t, r, y, ym, u, cur, tl)

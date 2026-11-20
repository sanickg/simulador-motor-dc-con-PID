"""Cálculos de teoría de control: polos, márgenes de estabilidad y métricas de desempeño.

Lazo abierto:       L(s) = C(s) G(s)       con C = Nc/Dc,  G = Ng/Dg
Ecuación característica de lazo cerrado:   1 + L(s) = 0   =>   Dc Dg + Nc Ng = 0
"""
from __future__ import annotations

import numpy as np

from .controllers.base import Controller
from .motor import DCMotor
from .simulation import SimResult


# ---------------------------------------------------------------------- #
# Análisis en el dominio de s / frecuencia
# ---------------------------------------------------------------------- #
def open_loop_polys(motor: DCMotor, controller: Controller):
    """Numerador y denominador de L(s) = C(s) G(s). None si C no es lineal."""
    tf = controller.transfer_function()
    if tf is None:
        return None
    nc, dc = tf
    ng, dg = motor.transfer_function()
    return np.polymul(nc, ng), np.polymul(dc, dg)


def closed_loop_poles(motor: DCMotor, controller: Controller):
    """Raíces de  Dc Dg + Nc Ng = 0.  None si el controlador no tiene C(s)."""
    polys = open_loop_polys(motor, controller)
    if polys is None:
        return None
    num, den = polys
    return np.roots(np.polyadd(den, num))


def open_loop_response(motor: DCMotor, controller: Controller, w: np.ndarray):
    """L(jw) evaluada en las frecuencias w [rad/s]."""
    polys = open_loop_polys(motor, controller)
    if polys is None:
        return None
    num, den = polys
    s = 1j * w
    return np.polyval(num, s) / np.polyval(den, s)


def stability_margins(motor: DCMotor, controller: Controller) -> dict | None:
    """Margen de fase, margen de ganancia y sus frecuencias (interpolación en log w)."""
    w = np.logspace(-1, 5, 30000)
    L = open_loop_response(motor, controller, w)
    if L is None:
        return None
    mag = np.abs(L)
    phase = np.degrees(np.unwrap(np.angle(L)))

    out = {"wgc": None, "pm": None, "wpc": None, "gm_db": None}

    # Cruce de ganancia: |L| = 1
    idx = np.where((mag[:-1] >= 1.0) & (mag[1:] < 1.0))[0]
    if len(idx):
        k = idx[0]
        frac = (0.0 - np.log(mag[k])) / (np.log(mag[k + 1]) - np.log(mag[k]))
        out["wgc"] = float(w[k] * (w[k + 1] / w[k]) ** frac)
        out["pm"] = float(180.0 + phase[k] + frac * (phase[k + 1] - phase[k]))

    # Cruce de fase: fase = -180°
    idx = np.where((phase[:-1] > -180.0) & (phase[1:] <= -180.0))[0]
    if len(idx):
        k = idx[0]
        frac = (-180.0 - phase[k]) / (phase[k + 1] - phase[k])
        out["wpc"] = float(w[k] * (w[k + 1] / w[k]) ** frac)
        mag_pc = np.exp(np.log(mag[k]) + frac * (np.log(mag[k + 1]) - np.log(mag[k])))
        out["gm_db"] = float(-20.0 * np.log10(mag_pc))
    return out


# ---------------------------------------------------------------------- #
# Métricas en el dominio del tiempo
# ---------------------------------------------------------------------- #
def _trapz(f: np.ndarray, t: np.ndarray) -> float:
    return float(np.sum((f[1:] + f[:-1]) / 2.0 * np.diff(t)))


def step_metrics(res: SimResult, t_step: float, t_window_end: float, r_final: float) -> dict:
    """Métricas de la respuesta al escalón de referencia en [t_step, t_window_end).

    Tr: tiempo de subida 10%->90%   Mp: sobreimpulso   Ts: asentamiento al 2%
    ess: error en régimen   IAE = ∫|e|dt   ITAE = ∫ t|e| dt
    """
    mask = (res.t >= t_step) & (res.t < t_window_end)
    t = res.t[mask] - t_step
    y = res.y[mask]
    u = res.u[mask]
    cur = res.i[mask]
    e = r_final - y
    nan = float("nan")

    m = {"Mp [%]": nan, "Tr [s]": nan, "Ts [s]": nan,
         "ess [rad/s]": float(e[-1]), "IAE": _trapz(np.abs(e), t),
         "ITAE": _trapz(t * np.abs(e), t),
         "Voltaje pico [V]": float(np.max(np.abs(u))),
         "Corriente pico [A]": float(np.max(np.abs(cur)))}
    if r_final == 0:
        return m

    yn = y / r_final
    m["Mp [%]"] = max(0.0, float(yn.max()) - 1.0) * 100.0

    if (yn >= 0.1).any() and (yn >= 0.9).any():
        m["Tr [s]"] = float(t[np.argmax(yn >= 0.9)] - t[np.argmax(yn >= 0.1)])

    outside = np.abs(yn - 1.0) > 0.02
    if not outside.any():
        m["Ts [s]"] = 0.0
    else:
        last = int(np.where(outside)[0][-1])
        m["Ts [s]"] = float(t[last + 1]) if last + 1 < len(t) else nan
    return m


def disturbance_metrics(res: SimResult, t_dist: float, r_final: float) -> dict:
    """Rechazo de perturbación (escalón de par de carga en t_dist)."""
    nan = float("nan")
    idx0 = max(int(np.searchsorted(res.t, t_dist)) - 1, 0)
    t = res.t[idx0 + 1:]
    y = res.y[idx0 + 1:]
    m = {"Caída máx. [rad/s]": float(max(0.0, res.y[idx0] - y.min())),
         "T. recuperación [s]": nan,
         "ess final [rad/s]": float(r_final - res.y[-1])}
    outside = np.abs(y - r_final) > 0.02 * abs(r_final)
    if not outside.any():
        m["T. recuperación [s]"] = 0.0
    else:
        last = int(np.where(outside)[0][-1])
        if last + 1 < len(t):
            m["T. recuperación [s]"] = float(t[last + 1] - t_dist)
    return m

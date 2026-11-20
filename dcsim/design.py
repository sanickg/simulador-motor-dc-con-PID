"""Diseño analítico de ganancias por ubicación de polos.

Notación del motor:  LJ = L J,  a1 = L b + R J,  a0 = R b + Kt Ke
    G(s) = Kt / (LJ s^2 + a1 s + a0)
"""
from __future__ import annotations

import numpy as np

from .motor import DCMotor


def pid_pole_placement(motor: DCMotor, wn: float, zeta: float, p: float) -> dict:
    """PID ideal (sin filtro) con polos de lazo cerrado en  (s + p)(s^2 + 2 ζ wn s + wn^2).

    Ecuación característica con C(s) = (Kd s^2 + Kp s + Ki)/s :

        LJ s^3 + (a1 + Kt Kd) s^2 + (a0 + Kt Kp) s + Kt Ki = 0

    Igualando con  LJ [ s^3 + (p + 2ζwn) s^2 + (wn^2 + 2ζwn p) s + p wn^2 ] :

        Kd = [ LJ (p + 2ζwn) - a1 ] / Kt
        Kp = [ LJ (wn^2 + 2ζwn p) - a0 ] / Kt
        Ki = LJ p wn^2 / Kt
    """
    m = motor.params
    LJ = m.L * m.J
    a1 = m.L * m.b + m.R * m.J
    a0 = m.R * m.b + m.Kt * m.Ke
    kd = (LJ * (p + 2 * zeta * wn) - a1) / m.Kt
    kp = (LJ * (wn ** 2 + 2 * zeta * wn * p) - a0) / m.Kt
    ki = LJ * p * wn ** 2 / m.Kt
    poles = np.roots(np.polymul([1.0, p], [1.0, 2 * zeta * wn, wn ** 2]))
    return {"kp": kp, "ki": ki, "kd": kd, "poles": poles,
            "valid": bool(kp >= 0 and ki >= 0 and kd >= 0)}


def pi_design(motor: DCMotor, wn: float, zeta: float) -> dict:
    """PI(F) usando el modelo de 1er orden (se desprecia L, que es la dinámica rápida).

        G(s) ≈ K / (τ s + 1),   K = Kt / a0,   τ = R J / a0

    Lazo cerrado con C = Kp + Ki/s:   τ s^2 + (1 + K Kp) s + K Ki = 0
    Igualando con  τ (s^2 + 2ζ wn s + wn^2):

        Ki = τ wn^2 / K
        Kp = (2 ζ wn τ - 1) / K
        Kff = 1 / K          (feedforward de régimen permanente)

    Es una aproximación: se recomienda verificar con los polos exactos (analysis.py).
    """
    m = motor.params
    a0 = m.R * m.b + m.Kt * m.Ke
    K = m.Kt / a0
    tau = m.R * m.J / a0
    kp = (2 * zeta * wn * tau - 1.0) / K
    ki = tau * wn ** 2 / K
    return {"kp": kp, "ki": ki, "kff": 1.0 / K, "K": K, "tau": tau,
            "valid": bool(kp >= 0 and ki >= 0)}


def design_report(motor: DCMotor) -> str:
    pid = pid_pole_placement(motor, wn=40.0, zeta=0.8, p=60.0)
    pi = pi_design(motor, wn=20.0, zeta=0.9)
    return "\n".join([
        "=" * 64,
        "DISEÑO ANALÍTICO DE GANANCIAS",
        "=" * 64,
        "PID por ubicación de polos (wn=40, zeta=0.8, p=60):",
        f"  Kp={pid['kp']:.4f}  Ki={pid['ki']:.4f}  Kd={pid['kd']:.5f}"
        f"  {'(válido)' if pid['valid'] else '(¡alguna ganancia negativa!)'}",
        "  Polos deseados: " + ", ".join(f"{q:.4g}" for q in pid["poles"]),
        "PI(F) con modelo de 1er orden (wn=20, zeta=0.9):",
        f"  K={pi['K']:.4f}  tau={pi['tau']:.4f} s",
        f"  Kp={pi['kp']:.4f}  Ki={pi['ki']:.4f}  Kff={pi['kff']:.4f}"
        f"  {'(válido)' if pi['valid'] else '(¡alguna ganancia negativa!)'}",
    ])

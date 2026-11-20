"""Modelo del motor DC de imán permanente.

Este módulo NO conoce a los controladores: solo recibe voltaje y par de carga
y devuelve corriente y velocidad. Así se puede conectar cualquier controlador.

Ecuaciones (eléctrica y mecánica):

    L di/dt = v - R i - Ke w
    J dw/dt = Kt i - b w - T_load

Espacio de estados con x = [i, w]^T y u = [v, T_load]^T:

    dx/dt = A x + B u
    A = [[-R/L, -Ke/L],      B = [[1/L,  0  ],
         [ Kt/J, -b/J ]]          [ 0 , -1/J ]]

Función de transferencia voltaje -> velocidad (T_load = 0):

              Kt
    G(s) = -----------------------------------------
           L J s^2 + (L b + R J) s + (R b + Kt Ke)

Función de transferencia perturbación (par de carga) -> velocidad:

                -(L s + R)
    Gd(s) = -----------------------------------------
           L J s^2 + (L b + R J) s + (R b + Kt Ke)
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class MotorParams:
    """Parámetros físicos (SI). Los valores por defecto son de un motor pequeño."""

    R: float = 1.0      # Resistencia de armadura [ohm]
    L: float = 0.01     # Inductancia de armadura [H]
    Ke: float = 0.05    # Constante de fuerza contraelectromotriz [V·s/rad]
    Kt: float = 0.05    # Constante de par [N·m/A]
    J: float = 0.001    # Inercia del rotor + carga [kg·m²]
    b: float = 0.001    # Fricción viscosa [N·m·s/rad]


class DCMotor:
    """Planta: motor DC integrado numéricamente con Runge-Kutta 4."""

    def __init__(self, params: MotorParams | None = None):
        self.params = params or MotorParams()
        p = self.params
        self.A = np.array([[-p.R / p.L, -p.Ke / p.L],
                           [p.Kt / p.J, -p.b / p.J]])
        self.B = np.array([[1.0 / p.L, 0.0],
                           [0.0, -1.0 / p.J]])
        self.x = np.zeros(2)

    # ------------------------------------------------------------------ #
    # Simulación
    # ------------------------------------------------------------------ #
    def reset(self, i0: float = 0.0, w0: float = 0.0) -> None:
        self.x = np.array([i0, w0], dtype=float)

    @property
    def current(self) -> float:
        return float(self.x[0])

    @property
    def speed(self) -> float:
        return float(self.x[1])

    def _f(self, x: np.ndarray, u: np.ndarray) -> np.ndarray:
        return self.A @ x + self.B @ u

    def step(self, voltage: float, load_torque: float, dt: float) -> np.ndarray:
        """Avanza dt segundos con entradas constantes (retenedor de orden cero)."""
        u = np.array([voltage, load_torque], dtype=float)
        x = self.x
        k1 = self._f(x, u)
        k2 = self._f(x + 0.5 * dt * k1, u)
        k3 = self._f(x + 0.5 * dt * k2, u)
        k4 = self._f(x + dt * k3, u)
        self.x = x + (dt / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)
        return self.x

    # ------------------------------------------------------------------ #
    # Cálculos analíticos
    # ------------------------------------------------------------------ #
    def transfer_function(self) -> tuple[np.ndarray, np.ndarray]:
        """G(s) = w(s)/V(s) como (numerador, denominador) en potencias de s."""
        p = self.params
        num = np.array([p.Kt])
        den = np.array([p.L * p.J,
                        p.L * p.b + p.R * p.J,
                        p.R * p.b + p.Kt * p.Ke])
        return num, den

    def disturbance_transfer_function(self) -> tuple[np.ndarray, np.ndarray]:
        """Gd(s) = w(s)/T_load(s)."""
        p = self.params
        _, den = self.transfer_function()
        return np.array([-p.L, -p.R]), den

    def poles(self) -> np.ndarray:
        return np.roots(self.transfer_function()[1])

    def dc_gain(self) -> float:
        """Ganancia estática G(0) = Kt / (R b + Kt Ke)  [rad/s por volt]."""
        p = self.params
        return p.Kt / (p.R * p.b + p.Kt * p.Ke)

    def load_gain(self) -> float:
        """Caída de velocidad en régimen por N·m de carga: R / (R b + Kt Ke)."""
        p = self.params
        return p.R / (p.R * p.b + p.Kt * p.Ke)

    def natural_frequency(self) -> float:
        _, den = self.transfer_function()
        return float(np.sqrt(den[2] / den[0]))

    def damping_ratio(self) -> float:
        _, den = self.transfer_function()
        return float(den[1] / (2.0 * np.sqrt(den[0] * den[2])))

    def time_constants(self) -> list[float]:
        """Constantes de tiempo -1/p (solo si los polos son reales)."""
        poles = self.poles()
        if np.any(np.abs(poles.imag) > 1e-9):
            return []
        return sorted(float(-1.0 / p.real) for p in poles)

    def steady_state(self, voltage: float, load_torque: float = 0.0) -> tuple[float, float]:
        """Régimen permanente (i, w): 0 = A x + B u  =>  x = -A^-1 B u."""
        u = np.array([voltage, load_torque], dtype=float)
        x = -np.linalg.solve(self.A, self.B @ u)
        return float(x[0]), float(x[1])

    def summary(self) -> str:
        p = self.params
        poles = self.poles()
        tcs = self.time_constants()
        lines = [
            "=" * 64,
            "MOTOR DC - análisis de la planta",
            "=" * 64,
            f"R={p.R} ohm  L={p.L} H  Ke={p.Ke}  Kt={p.Kt}  J={p.J}  b={p.b}",
            "G(s) = {:.4g} / ({:.4g} s^2 + {:.4g} s + {:.4g})".format(
                self.transfer_function()[0][0], *self.transfer_function()[1]),
            "Polos de lazo abierto: " + ", ".join(f"{q:.4g}" for q in poles),
            f"Ganancia estática G(0) = {self.dc_gain():.4g} rad/s/V",
            f"Frecuencia natural wn = {self.natural_frequency():.4g} rad/s,"
            f"  amortiguamiento zeta = {self.damping_ratio():.4g}",
        ]
        if tcs:
            lines.append("Constantes de tiempo: " + ", ".join(f"{t * 1e3:.4g} ms" for t in tcs))
        return "\n".join(lines)

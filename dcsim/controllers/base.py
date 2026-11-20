"""Interfaz común de todos los controladores + registro (plugins).

Para agregar un controlador nuevo basta con:

    from dcsim.controllers.base import Controller, register

    @register("mi_ctrl")
    class MiControlador(Controller):
        name = "Mi controlador"
        def compute(self, setpoint, measurement, dt):
            return ...   # voltaje a aplicar

y queda disponible en la línea de comandos:  python main.py --controllers mi_ctrl
"""
from __future__ import annotations

from abc import ABC, abstractmethod

import numpy as np

REGISTRY: dict[str, type["Controller"]] = {}


def register(key: str):
    """Decorador que añade una clase de controlador al registro."""
    def decorator(cls):
        REGISTRY[key.lower()] = cls
        return cls
    return decorator


def create(key: str, motor=None, **kwargs) -> "Controller":
    """Crea un controlador por nombre, usando los valores por defecto de su clase."""
    try:
        cls = REGISTRY[key.lower()]
    except KeyError:
        raise ValueError(
            f"Controlador '{key}' desconocido. Disponibles: {', '.join(sorted(REGISTRY))}"
        ) from None
    return cls.default_for(motor, **kwargs)


class Controller(ABC):
    """Controlador discreto: recibe referencia y medición, devuelve voltaje."""

    name = "Controlador"

    def __init__(self, u_min: float = -12.0, u_max: float = 12.0):
        self.u_min = u_min
        self.u_max = u_max

    @abstractmethod
    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        """Calcula la señal de control (volts) en cada periodo de muestreo."""

    def reset(self) -> None:
        """Reinicia estados internos (integrador, etc.)."""

    def saturate(self, u: float) -> float:
        return float(np.clip(u, self.u_min, self.u_max))

    # --- Opcionales: habilitan el análisis teórico (polos, márgenes) ----- #
    def transfer_function(self) -> tuple[np.ndarray, np.ndarray] | None:
        """C(s) = U(s)/E(s) como (num, den). None si el controlador no es lineal."""
        return None

    def params(self) -> dict:
        return {}

    @classmethod
    def default_for(cls, motor=None, **kwargs) -> "Controller":
        """Construcción por defecto; los controladores pueden ajustar según el motor."""
        return cls(**kwargs)

    def __repr__(self) -> str:
        args = ", ".join(f"{k}={v:g}" for k, v in self.params().items())
        return f"{self.name}({args})"

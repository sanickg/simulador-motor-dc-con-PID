"""Ejemplo: agregar un controlador nuevo (ON-OFF con histéresis) y usarlo con el motor.

Ejecutar desde la raíz del proyecto:
    python examples/custom_controller.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib.pyplot as plt

from dcsim import DCMotor, create, register, simulate, step_signal
from dcsim.controllers.base import Controller
from dcsim.plots import plot_time_response


@register("onoff")
class OnOffController(Controller):
    """Relevador con histéresis: aplica `amplitude` volts o 0 V."""

    name = "ON-OFF"

    def __init__(self, amplitude: float = 8.0, hysteresis: float = 2.0, **kwargs):
        super().__init__(**kwargs)
        self.amplitude = amplitude
        self.hysteresis = hysteresis
        self._out = 0.0

    def reset(self) -> None:
        self._out = 0.0

    def compute(self, setpoint: float, measurement: float, dt: float) -> float:
        e = setpoint - measurement
        if e > self.hysteresis:
            self._out = self.amplitude
        elif e < -self.hysteresis:
            self._out = 0.0
        return self._out

    def params(self) -> dict:
        return {"amplitude": self.amplitude, "hysteresis": self.hysteresis}


if __name__ == "__main__":
    motor = DCMotor()
    results = []
    for key in ("pid", "pif", "onoff"):
        ctrl = create(key, motor)
        results.append(simulate(motor, ctrl, t_end=3.0, setpoint=step_signal(0.1, 100.0)))
    plot_time_response(results)
    plt.show()

"""dcsim: simulador de motor DC con controladores intercambiables."""
from .controllers import REGISTRY, Controller, create, register
from .motor import DCMotor, MotorParams
from .simulation import SimResult, simulate, step_signal

__all__ = ["DCMotor", "MotorParams", "Controller", "REGISTRY", "create", "register",
           "SimResult", "simulate", "step_signal"]

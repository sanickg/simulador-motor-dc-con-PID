"""Importar los módulos aquí los registra automáticamente en REGISTRY."""
from .base import REGISTRY, Controller, create, register
from .p import PController
from .pid import PIDController
from .pif import PIFController

__all__ = ["REGISTRY", "Controller", "create", "register",
           "PController", "PIDController", "PIFController"]

"""Diagrama de bloques en tiempo real (sin dependencias de interfaz gráfica).

Cada bloque envuelve algo que ya existe en dcsim (DCMotor, Controller, ...). Los
bloques se conectan por puertos tipados y `Diagram.step()` avanza UN periodo de
muestreo, igual que `simulate()`:

    1. cada bloque calcula sus salidas (el motor solo usa su estado: no tiene
       transmisión directa, por eso el lazo cerrado no es un lazo algebraico);
    2. las gráficas registran las señales que les llegan;
    3. el motor se integra con RK4 (retenedor de orden cero) usando V y T_L.

Tipos de señal:  speed_ref (referencia), speed (velocidad medida), volt, torque, current.
"""
from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass, replace
from typing import Optional

import numpy as np

from .analysis import closed_loop_poles, stability_margins
from .controllers import create
from .design import pi_design, pid_pole_placement
from .motor import DCMotor, MotorParams

BLOCK_W, BLOCK_H = 124, 68


class WireError(Exception):
    """Conexión inválida entre bloques (el mensaje es apto para mostrarse al usuario)."""


# ---------------------------------------------------------------------- #
# Puertos y parámetros
# ---------------------------------------------------------------------- #
@dataclass(frozen=True)
class Port:
    name: str
    label: str
    kind: str                       # tipo de señal que lleva / produce
    multi: bool = False             # entrada que admite varios cables (gráficas)
    side: str = "left"              # "left" | "top" (entradas); salidas siempre a la derecha
    accepts: tuple = ()             # tipos aceptados (entradas); ("*",) = todos

    def can_take(self, out: "Port") -> bool:
        acc = self.accepts or (self.kind,)
        return "*" in acc or out.kind in acc


@dataclass(frozen=True)
class ParamSpec:
    key: str
    label: str
    unit: str = ""
    lo: float = 0.0
    hi: float = 1.0
    choices: Optional[tuple] = None


@dataclass(frozen=True)
class Wire:
    src: int
    sport: str
    dst: int
    dport: str


class TraceBuffer:
    """Buffer numérico (t, v) de capacidad fija; al llenarse descarta la mitad más vieja."""

    def __init__(self, cap: int = 60000):
        self.cap = cap
        self.t = np.empty(cap)
        self.v = np.empty(cap)
        self.n = 0

    def append(self, t: float, v: float) -> None:
        if self.n == self.cap:
            h = self.cap // 2
            self.t[:h] = self.t[h:]
            self.v[:h] = self.v[h:]
            self.n = h
        self.t[self.n] = t
        self.v[self.n] = v
        self.n += 1

    def view(self):
        return self.t[:self.n], self.v[:self.n]


# ---------------------------------------------------------------------- #
# Señales de prueba
# ---------------------------------------------------------------------- #
SIGNAL_TYPES = ("Escalón", "Cuadrada", "Senoidal")


def signal_value(kind: str, amp: float, t0: float, freq: float, t: float) -> float:
    if t < t0:
        return 0.0
    if kind == "Escalón":
        return amp
    if kind == "Cuadrada":
        return amp if ((t - t0) * freq) % 1.0 < 0.5 else 0.0
    return amp * math.sin(2.0 * math.pi * freq * (t - t0))          # Senoidal


# ---------------------------------------------------------------------- #
# Bloques
# ---------------------------------------------------------------------- #
class Block:
    type_key = ""
    label = "Bloque"
    color = "#ffffff"
    edge = "#555555"
    inputs: tuple = ()
    outputs: tuple = ()
    feedthrough = True          # False = las salidas solo dependen del estado (motor)

    def __init__(self):
        self.id = -1
        self.name = self.label
        self.x = 0.0
        self.y = 0.0
        self.values: dict = {}

    # --- geometría --------------------------------------------------- #
    def port_xy(self, port: Port) -> tuple:
        if port.side == "top":
            return self.x + 0.75 * BLOCK_W, self.y
        is_out = port in self.outputs
        group = [p for p in (self.outputs if is_out else self.inputs) if p.side != "top"]
        k = group.index(port)
        return (self.x + (BLOCK_W if is_out else 0.0),
                self.y + BLOCK_H * (k + 1) / (len(group) + 1))

    def port(self, name: str) -> Port:
        return next(p for p in (*self.inputs, *self.outputs) if p.name == name)

    # --- parámetros -------------------------------------------------- #
    def param_specs(self) -> list:
        return []

    def get_param(self, key):
        return getattr(self, key)

    def set_param(self, key, value) -> None:
        setattr(self, key, value)

    # --- simulación -------------------------------------------------- #
    def reset(self) -> None:
        self.values = {}

    def evaluate(self, t: float, dt: float, ins: dict) -> dict:
        return {}

    def advance(self, t: float, dt: float, ins: dict, v_limit: float, substeps: int) -> None:
        pass

    def display(self) -> str:
        return ""


def _f(x, fmt="{:.4g}"):
    return "—" if x is None else fmt.format(x)


class ReferenceBlock(Block):
    type_key, label = "reference", "Referencia"
    color, edge = "#dbeafe", "#3b82f6"
    outputs = (Port("r", "r", "speed_ref"),)

    def __init__(self):
        super().__init__()
        self.tipo, self.amp, self.t0, self.freq = "Escalón", 100.0, 0.1, 0.5

    def param_specs(self):
        return [ParamSpec("tipo", "Tipo", choices=SIGNAL_TYPES),
                ParamSpec("amp", "Amplitud", "rad/s", 0, 300),
                ParamSpec("t0", "Inicio", "s", 0, 5),
                ParamSpec("freq", "Frecuencia", "Hz", 0.05, 5)]

    def evaluate(self, t, dt, ins):
        self.values = {"r": signal_value(self.tipo, self.amp, self.t0, self.freq, t)}
        return self.values

    def display(self):
        return f"{_f(self.values.get('r'), '{:.1f}')} rad/s"


class LoadBlock(Block):
    type_key, label = "load", "Carga"
    color, edge = "#fee2e2", "#ef4444"
    outputs = (Port("tl", "T", "torque"),)

    def __init__(self):
        super().__init__()
        self.tipo, self.amp, self.t0, self.freq = "Escalón", 0.02, 2.0, 0.5

    def param_specs(self):
        return [ParamSpec("tipo", "Tipo", choices=SIGNAL_TYPES),
                ParamSpec("amp", "Par de carga", "N·m", 0, 0.08),
                ParamSpec("t0", "Inicio", "s", 0, 10),
                ParamSpec("freq", "Frecuencia", "Hz", 0.05, 5)]

    def evaluate(self, t, dt, ins):
        self.values = {"tl": signal_value(self.tipo, self.amp, self.t0, self.freq, t)}
        return self.values

    def display(self):
        return f"{_f(self.values.get('tl'), '{:.3f}')} N·m"


class BeltBlock(Block):
    """Banda transportadora: convierte la velocidad del motor en par de carga.

    Rodillo de radio r que mueve una banda con carga de masa m:
        v_banda = r * w
        T = r * (mu * m * g * tanh(w/0.5) + c * r * w)      [N·m]
    La inercia que la banda agrega al eje (m * r^2) NO sale de este bloque:
    se suma a J del Motor (la plantilla ya lo hace).
    """
    type_key, label = "belt", "Banda"
    color, edge = "#fce7f3", "#db2777"
    inputs = (Port("w", "ω", "speed"),)
    outputs = (Port("tl", "T", "torque"), Port("v", "v", "speed"))

    def __init__(self):
        super().__init__()
        self.m, self.r, self.mu, self.c = 2.0, 0.02, 0.05, 0.2

    def param_specs(self):
        return [ParamSpec("m", "Masa en banda", "kg", 0, 10),
                ParamSpec("r", "Radio rodillo", "m", 0.005, 0.05),
                ParamSpec("mu", "Fricción μ", "", 0, 0.3),
                ParamSpec("c", "Fricción viscosa", "N·s/m", 0, 1)]

    def evaluate(self, t, dt, ins):
        w = ins.get("w")
        if w is None:
            self.values = {"tl": None, "v": None}
        else:
            seco = self.mu * self.m * 9.81 * math.tanh(w / 0.5)   # tanh suaviza el signo cerca de 0
            self.values = {"tl": self.r * (seco + self.c * self.r * w),
                           "v": self.r * w}
        return self.values

    def display(self):
        return (f"{_f(self.values.get('tl'), '{:.3f}')} N·m\n"
                f"{_f(self.values.get('v'), '{:.2f}')} m/s")


class SensorBlock(Block):
    type_key, label = "sensor", "Sensor"
    color, edge = "#ede9fe", "#8b5cf6"
    inputs = (Port("in", "ω", "speed"),)
    outputs = (Port("out", "y", "speed"),)

    def __init__(self):
        super().__init__()
        self.noise = 0.0
        self._rng = np.random.default_rng(0)

    def param_specs(self):
        return [ParamSpec("noise", "Ruido (σ)", "rad/s", 0, 5)]

    def reset(self):
        super().reset()
        self._rng = np.random.default_rng(0)

    def evaluate(self, t, dt, ins):
        w = ins.get("in")
        if w is None:
            self.values = {"out": None}
        else:
            self.values = {"out": w + (self._rng.normal(0.0, self.noise) if self.noise > 0 else 0.0)}
        return self.values

    def display(self):
        return f"{_f(self.values.get('out'), '{:.1f}')} rad/s"


class MotorBlock(Block):
    type_key, label = "motor", "Motor"
    color, edge = "#fef3c7", "#d97706"
    inputs = (Port("v", "V", "volt"), Port("tl", "T", "torque", side="top"))
    outputs = (Port("w", "ω", "speed"), Port("i", "i", "current"))
    feedthrough = False

    def __init__(self, params: MotorParams | None = None):
        super().__init__()
        self.motor = DCMotor(params or MotorParams())

    def param_specs(self):
        return [ParamSpec("R", "R", "Ω", 0.1, 5), ParamSpec("L", "L", "H", 0.001, 0.05),
                ParamSpec("Ke", "Ke", "V·s/rad", 0.01, 0.2), ParamSpec("Kt", "Kt", "N·m/A", 0.01, 0.2),
                ParamSpec("J", "J", "kg·m²", 0.0002, 0.005), ParamSpec("b", "b", "N·m·s/rad", 0.0001, 0.01)]

    def get_param(self, key):
        return getattr(self.motor.params, key)

    def set_param(self, key, value):
        if value <= 0:
            raise ValueError(f"{key} debe ser > 0")
        x = self.motor.x.copy()
        self.motor = DCMotor(replace(self.motor.params, **{key: float(value)}))
        self.motor.x = x

    def reset(self):
        super().reset()
        self.motor.reset()

    def evaluate(self, t, dt, ins):
        self.values = {"w": self.motor.speed, "i": self.motor.current}
        return self.values

    def advance(self, t, dt, ins, v_limit, substeps):
        v = ins.get("v")
        v = 0.0 if v is None else float(np.clip(v, -v_limit, v_limit))
        tl = ins.get("tl") or 0.0
        h = dt / substeps
        for _ in range(substeps):
            self.motor.step(v, tl, h)

    def display(self):
        return f"{_f(self.values.get('w'), '{:.1f}')} rad/s\n{_f(self.values.get('i'), '{:.2f}')} A"


class ControllerBlock(Block):
    type_key, label = "controller", "Controlador"
    color, edge = "#dcfce7", "#16a34a"
    inputs = (Port("r", "r", "speed_ref"), Port("y", "y", "speed"))
    outputs = (Port("u", "u", "volt"),)

    def __init__(self, key: str = "pid", motor: DCMotor | None = None, v_limit: float = 12.0):
        super().__init__()
        self.set_type(key, motor, v_limit)

    def set_type(self, key, motor=None, v_limit=12.0):
        self.key = key
        try:
            self.ctrl = create(key, motor, u_min=-v_limit, u_max=v_limit)
        except TypeError:                       # controlador propio sin u_min/u_max
            self.ctrl = create(key, motor)
        self.name = self.ctrl.name
        self.values = {}

    def set_limit(self, v):
        self.ctrl.u_min, self.ctrl.u_max = -v, v

    def param_specs(self):
        return [ParamSpec(k, k, "", 0.0, max(3.0 * abs(v), 1e-3))
                for k, v in self.ctrl.params().items()]

    def get_param(self, key):
        return self.ctrl.params()[key]

    def set_param(self, key, value):
        if not hasattr(self.ctrl, key):
            raise ValueError(f"El controlador no tiene '{key}'")
        setattr(self.ctrl, key, float(value))

    def reset(self):
        super().reset()
        self.ctrl.reset()

    def evaluate(self, t, dt, ins):
        r, y = ins.get("r"), ins.get("y")
        if r is None or y is None:              # lazo sin cerrar: no actuar ni acumular integral
            self.values = {"u": 0.0, "_open": True}
        else:
            self.values = {"u": self.ctrl.compute(r, y, dt)}
        return self.values

    def display(self):
        if self.values.get("_open"):
            return "sin conexión"
        return f"{_f(self.values.get('u'), '{:.2f}')} V"

    def tune(self, motor: DCMotor) -> bool:
        """Auto-sintonía con design.py (mismos objetivos que `main.py --design`)."""
        if self.key == "pid":
            d = pid_pole_placement(motor, wn=40.0, zeta=0.8, p=60.0)
            vals = {"kp": d["kp"], "ki": d["ki"], "kd": d["kd"]}
        elif self.key == "pif":
            d = pi_design(motor, wn=20.0, zeta=0.9)
            vals = {"kp": d["kp"], "ki": d["ki"], "kff": d["kff"]}
        else:
            return False
        if not d["valid"]:
            return False
        for k, v in vals.items():
            self.set_param(k, v)
        return True


class ScopeBlock(Block):
    type_key, label = "scope", "Gráfica"
    color, edge = "#f3f4f6", "#6b7280"
    inputs = (Port("in", "", "*", multi=True, accepts=("*",)),)

    def __init__(self):
        super().__init__()
        self.traces: dict = {}          # (src_id, src_port) -> TraceBuffer

    def reset(self):
        super().reset()
        for b in self.traces.values():
            b.n = 0

    def record(self, t, items):
        for key, v in items:
            if v is not None:
                self.traces.setdefault(key, TraceBuffer()).append(t, v)

    def display(self):
        return f"{len(self.traces)} señales"


BLOCK_TYPES = {c.type_key: c for c in (ReferenceBlock, ControllerBlock, MotorBlock,
                                       LoadBlock, SensorBlock, BeltBlock, ScopeBlock)}


# ---------------------------------------------------------------------- #
# Diagrama
# ---------------------------------------------------------------------- #
class Diagram:
    def __init__(self, dt: float = 1e-3, substeps: int = 5, v_limit: float = 12.0,
                 record_every: int = 5):
        self.blocks: dict[int, Block] = {}
        self.wires: list[Wire] = []
        self.dt, self.substeps, self.v_limit, self.record_every = dt, substeps, v_limit, record_every
        self.t = 0.0
        self._tick = 0
        self._next_id = 1
        self._incoming: dict = defaultdict(list)
        self.algebraic_loop = False

    # --- edición ----------------------------------------------------- #
    def add(self, block: Block, x: float = 0.0, y: float = 0.0) -> Block:
        block.id, block.x, block.y = self._next_id, x, y
        self._next_id += 1
        block.name = self.unique_name(block.name)
        self.blocks[block.id] = block
        return block

    def unique_name(self, base: str, ignore: int | None = None) -> str:
        used = {b.name for b in self.blocks.values() if b.id != ignore}
        name, n = base, 2
        while name in used:
            name, n = f"{base} {n}", n + 1
        return name

    def remove_block(self, bid: int) -> None:
        self.blocks.pop(bid, None)
        self.wires = [w for w in self.wires if bid not in (w.src, w.dst)]
        self._rebuild()

    def remove_wire(self, wire: Wire) -> None:
        if wire in self.wires:
            self.wires.remove(wire)
        self._rebuild()

    def connect(self, src_id: int, dst_id: int, src_port: str | None = None,
                dst_port: str | None = None) -> list:
        """Conecta salidas de `src` con entradas compatibles de `dst`.

        Sin nombres de puerto se emparejan automáticamente todas las salidas de `src`
        que tengan una entrada compatible en `dst` (motor -> gráfica conecta ω e i).
        """
        if src_id == dst_id:
            raise WireError("Un bloque no se puede conectar consigo mismo.")
        src, dst = self.blocks[src_id], self.blocks[dst_id]
        used, made, existing = set(), [], 0
        for o in (p for p in src.outputs if src_port in (None, p.name)):
            for i in (p for p in dst.inputs if dst_port in (None, p.name)):
                if not i.can_take(o) or (not i.multi and i.name in used):
                    continue
                w = Wire(src_id, o.name, dst_id, i.name)
                if w in self.wires:
                    existing += 1
                else:
                    if not i.multi:
                        self.wires = [x for x in self.wires if not (x.dst == dst_id and x.dport == i.name)]
                    self.wires.append(w)
                    made.append(w)
                used.add(i.name)
                break
        if not made and not existing:
            raise WireError(f"{src.name} → {dst.name}: las señales no son compatibles.")
        self._rebuild()
        return made

    def _rebuild(self) -> None:
        inc = defaultdict(list)
        for w in self.wires:
            inc[(w.dst, w.dport)].append(w)
        self._incoming = inc
        keys = {(w.src, w.sport) for w in self.wires}
        for b in self.blocks.values():
            if isinstance(b, ScopeBlock):
                mine = {(w.src, w.sport) for w in self.wires if w.dst == b.id}
                b.traces = {k: v for k, v in b.traces.items() if k in mine}

    def trace_label(self, key: tuple) -> str:
        b = self.blocks[key[0]]
        return f"{b.name} {b.port(key[1]).label}".strip()

    # --- simulación -------------------------------------------------- #
    def reset(self) -> None:
        self.t, self._tick = 0.0, 0
        for b in self.blocks.values():
            b.reset()

    def set_v_limit(self, v: float) -> None:
        self.v_limit = v
        for b in self.blocks.values():
            if isinstance(b, ControllerBlock):
                b.set_limit(v)

    def step(self) -> None:
        dt = self.dt
        t = self._tick * dt            # k*dt (no acumulado): igual que simulate()
        cache: dict = {}
        visiting: set = set()

        def gather(b: Block) -> dict:
            ins = {}
            for p in b.inputs:
                ws = self._incoming.get((b.id, p.name), [])
                if p.multi:
                    ins[p.name] = [((w.src, w.sport), out(w.src, w.sport)) for w in ws]
                else:
                    ins[p.name] = out(ws[0].src, ws[0].sport) if ws else None
            return ins

        def evaluate(bid: int):
            if bid not in cache:
                if bid in visiting:                       # lazo algebraico: se corta
                    self.algebraic_loop = True
                    return {}, {}
                visiting.add(bid)
                b = self.blocks[bid]
                ins = gather(b) if b.feedthrough else {}
                cache[bid] = (b.evaluate(t, dt, ins), ins)
                visiting.discard(bid)
            return cache[bid]

        def out(bid: int, port: str):
            return evaluate(bid)[0].get(port)

        for bid in list(self.blocks):
            evaluate(bid)

        if self._tick % self.record_every == 0:
            for bid, b in self.blocks.items():
                if isinstance(b, ScopeBlock):
                    b.record(t, cache[bid][1].get("in", []))

        for bid, b in self.blocks.items():
            if not b.feedthrough:
                b.advance(t, dt, gather(b), self.v_limit, self.substeps)

        self._tick += 1
        self.t = self._tick * dt

    # --- análisis ---------------------------------------------------- #
    def loop_motor(self, ctrl_id: int) -> MotorBlock | None:
        """Motor que está en lazo cerrado con este controlador (V -> motor, ω -> [sensor] -> y)."""
        outs = [w for w in self.wires if w.src == ctrl_id and w.sport == "u"]
        motors = {w.dst for w in outs if isinstance(self.blocks[w.dst], MotorBlock) and w.dport == "v"}
        ws = self._incoming.get((ctrl_id, "y"), [])
        seen = 0
        while ws and seen < 20:
            src = self.blocks[ws[0].src]
            if isinstance(src, SensorBlock):
                ws, seen = self._incoming.get((src.id, "in"), []), seen + 1
                continue
            if isinstance(src, MotorBlock) and ws[0].sport == "w" and src.id in motors:
                return src
            return None
        return None

    def analysis(self, ctrl_id: int) -> dict | None:
        cb = self.blocks[ctrl_id]
        mb = self.loop_motor(ctrl_id)
        if mb is None:
            return None
        poles = closed_loop_poles(mb.motor, cb.ctrl)
        if poles is None:
            return {"linear": False}
        return {"linear": True, "poles": poles, "stable": bool(all(p.real < 0 for p in poles)),
                "margins": stability_margins(mb.motor, cb.ctrl)}


# ---------------------------------------------------------------------- #
# Plantillas
# ---------------------------------------------------------------------- #
def _wire(dg: Diagram, a: Block, b: Block, sp=None, dp=None) -> None:
    dg.connect(a.id, b.id, sp, dp)


def template_pid(v_limit: float = 12.0) -> Diagram:
    """Lazo cerrado clásico: Referencia -> PID -> Motor, con carga y dos gráficas."""
    dg = Diagram(v_limit=v_limit)
    ref = dg.add(ReferenceBlock(), 20, 150)
    pid = dg.add(ControllerBlock("pid", v_limit=v_limit), 200, 150)
    mot = dg.add(MotorBlock(), 400, 150)
    load = dg.add(LoadBlock(), 200, 30)
    s1 = dg.add(ScopeBlock(), 660, 60)
    s2 = dg.add(ScopeBlock(), 660, 230)
    s1.name, s2.name = "Velocidad", "Voltaje y corriente"
    _wire(dg, ref, pid)
    _wire(dg, pid, mot)
    _wire(dg, mot, pid, "w", "y")
    _wire(dg, load, mot)
    _wire(dg, ref, s1)
    _wire(dg, mot, s1, "w")
    _wire(dg, pid, s2)
    _wire(dg, mot, s2, "i")
    return dg


def template_compare(v_limit: float = 12.0) -> Diagram:
    """Dos lazos en paralelo (PID vs PIF) con la misma referencia y la misma carga."""
    dg = Diagram(v_limit=v_limit)
    ref = dg.add(ReferenceBlock(), 20, 170)
    pid = dg.add(ControllerBlock("pid", v_limit=v_limit), 200, 30)
    pif = dg.add(ControllerBlock("pif", MotorBlock().motor, v_limit=v_limit), 200, 320)
    load = dg.add(LoadBlock(), 200, 175)
    m1 = dg.add(MotorBlock(), 400, 30)
    m2 = dg.add(MotorBlock(), 400, 320)
    s1 = dg.add(ScopeBlock(), 660, 100)
    s2 = dg.add(ScopeBlock(), 660, 260)
    s1.name, s2.name = "Velocidad", "Voltaje"
    for c, m in ((pid, m1), (pif, m2)):
        _wire(dg, ref, c)
        _wire(dg, c, m)
        _wire(dg, m, c, "w", "y")
        _wire(dg, load, m)
        _wire(dg, m, s1, "w")
        _wire(dg, c, s2)
    _wire(dg, ref, s1)
    return dg


def template_belt(v_limit: float = 12.0) -> Diagram:
    """Lazo cerrado con PID moviendo una banda transportadora (carga mecánica)."""
    dg = Diagram(v_limit=v_limit)
    ref = dg.add(ReferenceBlock(), 20, 150)
    pid = dg.add(ControllerBlock("pid", v_limit=v_limit), 200, 150)
    mot = dg.add(MotorBlock(), 400, 150)
    belt = dg.add(BeltBlock(), 400, 20)
    s1 = dg.add(ScopeBlock(), 660, 60)
    s2 = dg.add(ScopeBlock(), 660, 230)
    s1.name, s2.name = "Velocidad", "Voltaje, corriente y par de la banda"
    # La banda suma inercia al eje: J_total = J_motor + m*r^2
    mot.set_param("J", mot.get_param("J") + belt.m * belt.r ** 2)
    pid.tune(mot.motor)                         # re-sintoniza con la J nueva
    _wire(dg, ref, pid)
    _wire(dg, pid, mot)
    _wire(dg, mot, pid, "w", "y")
    _wire(dg, mot, belt, "w", "w")              # ω del motor -> banda
    _wire(dg, belt, mot, "tl", "tl")            # par de la banda -> motor
    _wire(dg, ref, s1)
    _wire(dg, mot, s1, "w")
    _wire(dg, pid, s2)
    _wire(dg, mot, s2, "i")
    _wire(dg, belt, s2, "tl")
    return dg


TEMPLATES = {"Lazo cerrado con PID": template_pid,
             "Comparar PID vs PIF": template_compare,
             "PID con banda transportadora": template_belt,
             "Vacío": lambda v_limit=12.0: Diagram(v_limit=v_limit)}

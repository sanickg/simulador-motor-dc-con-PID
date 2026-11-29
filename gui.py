"""Interfaz gráfica: diagrama de bloques del motor + gráficas en tiempo real.

    python gui.py
    python gui.py --plugin examples/custom_controller.py     # agrega tu controlador (ON-OFF)

Cómo se usa
  * Clic en un bloque  -> edita sus parámetros en el panel derecho (en vivo).
  * Arrastrar un bloque -> lo mueve.
  * Conectar: arrastra desde el punto ● de salida (derecha de un bloque) hasta el bloque
    destino, o activa «Modo conectar» y haz clic en un bloque y luego en otro.
  * Clic en un cable -> lo selecciona;  Supr -> borra el cable o bloque seleccionado.
Todo corre mientras lo editas: no hace falta volver a ejecutar nada.
"""
from __future__ import annotations

import argparse
import csv
import importlib.util
import sys
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, ttk

import matplotlib
import numpy as np

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from dcsim.blocks import (BLOCK_H, BLOCK_W, TEMPLATES, BeltBlock, ControllerBlock, Diagram,  # noqa: E402
                          LoadBlock, MotorBlock, ReferenceBlock, ScopeBlock,
                          SensorBlock, Wire, WireError)
from dcsim.controllers import REGISTRY  # noqa: E402
from dcsim.motor import DCMotor  # noqa: E402

KIND_COLOR = {"speed_ref": "#2563eb", "speed": "#d97706", "volt": "#16a34a",
              "torque": "#dc2626", "current": "#7c3aed"}
TRACE_COLORS = ["#1f77b4", "#d62728", "#2ca02c", "#ff7f0e", "#9467bd", "#8c564b",
                "#e377c2", "#17becf"]
SPEEDS = {"0.1×": 0.1, "0.25×": 0.25, "0.5×": 0.5, "1×": 1.0, "2×": 2.0, "5×": 5.0, "10×": 10.0}
WINDOWS = {"2 s": 2.0, "5 s": 5.0, "10 s": 10.0, "20 s": 20.0, "Todo": None}
FRAME_MS = 30
HINT = ("Arrastra desde el punto ● de salida de un bloque hasta otro para conectarlos  ·  "
        "clic en un bloque para editarlo  ·  Supr borra lo seleccionado")


def load_plugins(paths):
    for p in paths:
        spec = importlib.util.spec_from_file_location(Path(p).stem, p)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Simulador de motor DC — diagrama de bloques")
        self.geometry("1340x840")
        self.minsize(980, 640)

        self.vmax = 12.0
        self.dg: Diagram = TEMPLATES["Lazo cerrado con PID"](v_limit=self.vmax)
        self.running = True
        self.speed = 1.0
        self.window = 5.0
        self.selected = None            # ("block", id) | ("wire", Wire) | None
        self.pending = None             # (block_id, port_name | None) esperando destino
        self.drag = None
        self.wire_items: dict = {}
        self.val_items: dict = {}
        self.val_cache: dict = {}
        self.colors: dict = {}
        self.axes_map: list = []
        self.plot_dirty = True
        self.analysis_var = None
        self._analysis_job = None
        self._spawn = 0
        self._carry = 0.0
        self._last = time.perf_counter()
        self._factor = 1.0

        self._build_ui()
        self.fit_canvas()
        self.redraw()
        self.build_props()
        self.after(FRAME_MS, self._loop)
        self.protocol("WM_DELETE_WINDOW", self.destroy)

    # ================================================================== #
    # Construcción de la ventana
    # ================================================================== #
    def _build_ui(self):
        bar = ttk.Frame(self, padding=(6, 4))
        bar.pack(fill="x")
        self.btn_run = ttk.Button(bar, text="⏸ Pausa", width=10, command=self.toggle_run)
        self.btn_run.pack(side="left")
        ttk.Button(bar, text="⟲ Reiniciar", command=self.reset).pack(side="left", padx=(4, 10))

        ttk.Label(bar, text="Velocidad").pack(side="left")
        cb = ttk.Combobox(bar, values=list(SPEEDS), width=5, state="readonly")
        cb.set("1×")
        cb.pack(side="left", padx=(3, 10))
        cb.bind("<<ComboboxSelected>>", lambda e: setattr(self, "speed", SPEEDS[cb.get()]))

        ttk.Label(bar, text="Ventana").pack(side="left")
        cw = ttk.Combobox(bar, values=list(WINDOWS), width=5, state="readonly")
        cw.set("5 s")
        cw.pack(side="left", padx=(3, 10))
        cw.bind("<<ComboboxSelected>>", lambda e: self._set_window(WINDOWS[cw.get()]))

        ttk.Label(bar, text="V máx [V]").pack(side="left")
        self.vmax_var = tk.StringVar(value="12")
        sp = ttk.Spinbox(bar, from_=1, to=48, increment=1, width=5, textvariable=self.vmax_var,
                         command=self._apply_vmax)
        sp.pack(side="left", padx=(3, 12))
        sp.bind("<Return>", lambda e: self._apply_vmax())
        sp.bind("<FocusOut>", lambda e: self._apply_vmax())

        add = ttk.Menubutton(bar, text="＋ Agregar bloque")
        menu = tk.Menu(add, tearoff=False)
        menu.add_command(label="Referencia", command=lambda: self.add_block(ReferenceBlock()))
        ctl = tk.Menu(menu, tearoff=False)
        for key in sorted(REGISTRY):
            ctl.add_command(label=f"{REGISTRY[key].name}  ({key})",
                            command=lambda k=key: self.add_block(
                                ControllerBlock(k, self._any_motor(), self.vmax)))
        menu.add_cascade(label="Controlador", menu=ctl)
        menu.add_command(label="Motor", command=lambda: self.add_block(MotorBlock()))
        menu.add_command(label="Carga (perturbación)", command=lambda: self.add_block(LoadBlock()))
        menu.add_command(label="Banda transportadora", command=lambda: self.add_block(BeltBlock()))
        menu.add_command(label="Sensor (ruido)", command=lambda: self.add_block(SensorBlock()))
        menu.add_command(label="Gráfica", command=lambda: self.add_block(ScopeBlock()))
        add["menu"] = menu
        add.pack(side="left")

        tpl = ttk.Menubutton(bar, text="Plantillas")
        tm = tk.Menu(tpl, tearoff=False)
        for name in TEMPLATES:
            tm.add_command(label=name, command=lambda n=name: self.load_template(n))
        tpl["menu"] = tm
        tpl.pack(side="left", padx=6)

        self.connect_mode = tk.BooleanVar(value=False)
        ttk.Checkbutton(bar, text="Modo conectar", variable=self.connect_mode,
                        command=self._cancel_pending).pack(side="left", padx=(4, 0))

        ttk.Button(bar, text="CSV", width=5, command=self.export_csv).pack(side="right")
        ttk.Button(bar, text="PNG", width=5, command=self.export_png).pack(side="right", padx=4)

        sb = ttk.Frame(self, relief="sunken")
        sb.pack(side="bottom", fill="x")
        self.status = tk.StringVar(value=HINT)
        self.info = tk.StringVar()
        ttk.Label(sb, textvariable=self.info, padding=(8, 2), font=("TkFixedFont", 9)).pack(side="right")
        ttk.Label(sb, textvariable=self.status, anchor="w", padding=(6, 2)).pack(side="left", fill="x")

        main = ttk.Panedwindow(self, orient="horizontal")
        main.pack(fill="both", expand=True)
        self.vpane = ttk.Panedwindow(main, orient="vertical")
        main.add(self.vpane, weight=1)

        # --- diagrama -------------------------------------------------- #
        cf = ttk.Frame(self.vpane)
        self.canvas = tk.Canvas(cf, bg="#f8fafc", highlightthickness=0, height=300)
        hs = ttk.Scrollbar(cf, orient="horizontal", command=self.canvas.xview)
        vs = ttk.Scrollbar(cf, orient="vertical", command=self.canvas.yview)
        self.canvas.configure(xscrollcommand=hs.set, yscrollcommand=vs.set)
        hs.pack(side="bottom", fill="x")
        vs.pack(side="right", fill="y")
        self.canvas.pack(fill="both", expand=True)
        self.vpane.add(cf, weight=0)
        c = self.canvas
        c.bind("<ButtonPress-1>", self._on_press)
        c.bind("<B1-Motion>", self._on_motion)
        c.bind("<Motion>", self._on_motion)
        c.bind("<ButtonRelease-1>", self._on_release)
        c.bind("<Delete>", lambda e: self.delete_selected())
        c.bind("<BackSpace>", lambda e: self.delete_selected())
        c.bind("<Escape>", lambda e: self._cancel_pending())

        # --- gráficas -------------------------------------------------- #
        pf = ttk.Frame(self.vpane)
        self.fig = Figure(figsize=(7, 4), dpi=100)
        self.mpl = FigureCanvasTkAgg(self.fig, master=pf)
        self.mpl.get_tk_widget().pack(fill="both", expand=True)
        self.mpl.mpl_connect("resize_event", self._layout)
        self.vpane.add(pf, weight=1)

        # --- propiedades ----------------------------------------------- #
        outer = ttk.Frame(main, width=310)
        outer.pack_propagate(False)
        self.props = ttk.Frame(outer, padding=10)
        self.props.pack(fill="both", expand=True)
        main.add(outer, weight=0)

    # ================================================================== #
    # Diagrama: dibujo
    # ================================================================== #
    def _hits(self, pts, skip):
        """¿Algún tramo (horizontal/vertical) de la ruta pisa un bloque que no sea origen/destino?"""
        for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
            bx0, bx1 = sorted((x1, x2))
            by0, by1 = sorted((y1, y2))
            for b in self.dg.blocks.values():
                if b.id in skip:
                    continue
                if (bx0 < b.x + BLOCK_W + 8 and bx1 > b.x - 8
                        and by0 < b.y + BLOCK_H + 8 and by1 > b.y - 8):
                    return True
        return False

    def route(self, w: Wire):
        """Cable ortogonal; prueba varias rutas y se queda con la primera que no cruce bloques."""
        blocks = self.dg.blocks
        sb, db = blocks[w.src], blocks[w.dst]
        xs, ys = sb.port_xy(sb.port(w.sport))
        dp = db.port(w.dport)
        xd, yd = db.port_xy(dp)
        low = max(b.y for b in blocks.values()) + BLOCK_H + 24        # carril inferior libre
        high = min(b.y for b in blocks.values()) - 26                  # carril superior libre
        if dp.side == "top":                       # perturbación: entra por arriba
            cands = []
            if ys <= yd - 24 and xd >= xs + 10:
                cands.append([(xs, ys), (xd, ys), (xd, yd)])
            cands += [[(xs, ys), (xs + 20, ys), (xs + 20, yd - 24), (xd, yd - 24), (xd, yd)],
                      [(xs, ys), (xs + 20, ys), (xs + 20, high), (xd, high), (xd, yd)]]
        elif xd - xs >= 40:
            mids = [(xs + xd) / 2, xd - 30, xs + 30]
            cands = [[(xs, ys), (m, ys), (m, yd), (xd, yd)] for m in mids]
            cands += [[(xs, ys), (xs + 16, ys), (xs + 16, lane), (xd - 16, lane), (xd - 16, yd), (xd, yd)]
                      for lane in (low, high)]
        else:
            own = max(sb.y, db.y) + BLOCK_H + 30
            cands = [[(xs, ys), (xs + 20, ys), (xs + 20, ln), (xd - 20, ln), (xd - 20, yd), (xd, yd)]
                     for ln in (own, low, high)]
        for c in cands:
            if not self._hits(c, {sb.id, db.id}):
                return c
        return cands[0]

    def redraw(self):
        c, dg = self.canvas, self.dg
        c.delete("all")
        self.wire_items, self.val_items, self.val_cache = {}, {}, {}
        sel_wire = self.selected[1] if self.selected and self.selected[0] == "wire" else None
        for w in dg.wires:
            kind = dg.blocks[w.src].port(w.sport).kind
            pts = [v for p in self.route(w) for v in p]
            item = c.create_line(*pts, width=4 if w == sel_wire else 2, arrow="last",
                                 arrowshape=(9, 11, 4), joinstyle="round",
                                 fill="#111827" if w == sel_wire else KIND_COLOR.get(kind, "#555"))
            self.wire_items[item] = w
        sel_block = self.selected[1] if self.selected and self.selected[0] == "block" else None
        for b in dg.blocks.values():
            self._draw_block(b, b.id == sel_block, bool(self.pending and self.pending[0] == b.id))
        bb = c.bbox("all")
        if bb:
            c.configure(scrollregion=(0, 0, bb[2] + 40, bb[3] + 40))

    def _draw_block(self, b, selected, pending):
        c = self.canvas
        outline = "#2563eb" if selected else ("#f59e0b" if pending else b.edge)
        c.create_rectangle(b.x, b.y, b.x + BLOCK_W, b.y + BLOCK_H, fill=b.color, outline=outline,
                           width=3 if (selected or pending) else 2)
        c.create_text(b.x + 2, b.y - 4, text=b.name, anchor="sw", font=("TkDefaultFont", 10, "bold"),
                      fill="#1f2937")
        self.val_items[b.id] = c.create_text(b.x + BLOCK_W / 2, b.y + BLOCK_H / 2, text=b.display(),
                                             font=("TkFixedFont", 9), fill="#111827", justify="center")
        for p in b.inputs:
            x, y = b.port_xy(p)
            c.create_oval(x - 5, y - 5, x + 5, y + 5, fill="white", outline=b.edge, width=2)
            if p.label:
                if p.side == "top":
                    c.create_text(x, y + 8, text=p.label, anchor="n", font=("TkDefaultFont", 8))
                else:
                    c.create_text(x + 8, y, text=p.label, anchor="w", font=("TkDefaultFont", 8))
        for p in b.outputs:
            x, y = b.port_xy(p)
            c.create_oval(x - 5, y - 5, x + 5, y + 5, fill=b.edge, outline=b.edge)
            c.create_text(x - 8, y, text=p.label, anchor="e", font=("TkDefaultFont", 8))

    def fit_canvas(self):
        """Ajusta el alto del panel del diagrama al contenido."""
        bottom = max((b.y + BLOCK_H for b in self.dg.blocks.values()), default=200) + 60
        h = int(min(max(bottom, 260), 460))
        self.update_idletasks()
        try:
            self.vpane.sashpos(0, h)
        except tk.TclError:
            pass

    # ================================================================== #
    # Diagrama: interacción
    # ================================================================== #
    def _xy(self, e):
        return self.canvas.canvasx(e.x), self.canvas.canvasy(e.y)

    def block_at(self, x, y):
        for b in reversed(list(self.dg.blocks.values())):
            if b.x <= x <= b.x + BLOCK_W and b.y <= y <= b.y + BLOCK_H:
                return b
        return None

    def out_port_at(self, x, y):
        for b in self.dg.blocks.values():
            for p in b.outputs:
                px, py = b.port_xy(p)
                if (x - px) ** 2 + (y - py) ** 2 <= 100:
                    return b, p
        return None

    def wire_at(self, x, y):
        for it in self.canvas.find_overlapping(x - 4, y - 4, x + 4, y + 4):
            if it in self.wire_items:
                return self.wire_items[it]
        return None

    def _on_press(self, e):
        self.canvas.focus_set()
        x, y = self._xy(e)
        hit, b = self.out_port_at(x, y), self.block_at(x, y)
        if self.pending and not hit:
            if b and b.id != self.pending[0]:
                self._finish_connect(b)
                return
            self._cancel_pending()
        if hit:
            self.pending = (hit[0].id, hit[1].name)
            self.drag = ("wire", x, y)
            self.status.set(f"Conectando desde «{hit[0].name}» → suelta sobre el bloque destino")
            self._rubber(x, y)
            return
        if b:
            self._select(("block", b.id))
            if self.connect_mode.get():
                self.pending = (b.id, None)
                self.status.set(f"«{b.name}» → haz clic en el bloque destino")
                self.redraw()
            else:
                self.drag = ("move", x - b.x, y - b.y, b.id)
            return
        w = self.wire_at(x, y)
        self._select(("wire", w) if w else None)

    def _on_motion(self, e):
        x, y = self._xy(e)
        d = self.drag
        if d and d[0] == "move":
            b = self.dg.blocks[d[3]]
            b.x, b.y = max(0, x - d[1]), max(18, y - d[2])
            self.redraw()
        elif self.pending:
            self._rubber(x, y)

    def _on_release(self, e):
        d, self.drag = self.drag, None
        if d and d[0] == "wire" and self.pending:
            x, y = self._xy(e)
            if (x - d[1]) ** 2 + (y - d[2]) ** 2 > 25:        # arrastró de verdad
                b = self.block_at(x, y)
                if b and b.id != self.pending[0]:
                    self._finish_connect(b)
                else:
                    self._cancel_pending()
            else:                                              # clic sin arrastrar: queda armado
                self.status.set("Ahora haz clic en el bloque destino (Esc cancela)")
        elif d and d[0] == "move":
            self.fit_scroll()

    def fit_scroll(self):
        bb = self.canvas.bbox("all")
        if bb:
            self.canvas.configure(scrollregion=(0, 0, bb[2] + 40, bb[3] + 40))

    def _rubber(self, x, y):
        c = self.canvas
        c.delete("rubber")
        if not self.pending:
            return
        b = self.dg.blocks[self.pending[0]]
        if self.pending[1]:
            sx, sy = b.port_xy(b.port(self.pending[1]))
        else:
            sx, sy = b.x + BLOCK_W, b.y + BLOCK_H / 2
        c.create_line(sx, sy, x, y, dash=(5, 3), width=2, fill="#f59e0b", tags="rubber", arrow="last")

    def _cancel_pending(self):
        self.pending = None
        self.canvas.delete("rubber")
        self.status.set(HINT)
        self.redraw()

    def _finish_connect(self, dst):
        src_id, port = self.pending
        self.pending = None
        self.canvas.delete("rubber")
        src = self.dg.blocks[src_id]
        try:
            made = self.dg.connect(src_id, dst.id, port, None)
            self.status.set(f"Conectado: {src.name} → {dst.name}" if made else "Ya estaban conectados.")
        except WireError as ex:
            self.status.set(f"⚠ {ex}")
        self.plot_dirty = True
        self.redraw()
        self._schedule_analysis()

    # ================================================================== #
    # Selección y panel de propiedades
    # ================================================================== #
    def _select(self, sel):
        self.selected = sel
        self.redraw()
        self.build_props()

    def delete_selected(self):
        if not self.selected:
            return
        kind, obj = self.selected
        if kind == "block":
            self.dg.remove_block(obj)
        else:
            self.dg.remove_wire(obj)
        self.selected = None
        self.plot_dirty = True
        self.redraw()
        self.build_props()

    def _any_motor(self):
        m = next((b for b in self.dg.blocks.values() if isinstance(b, MotorBlock)), None)
        return m.motor if m else DCMotor()

    def build_props(self):
        for w in self.props.winfo_children():
            w.destroy()
        self.analysis_var = None
        p = self.props
        p.columnconfigure(0, weight=1)
        sel = self.selected
        if sel and sel[0] == "block" and sel[1] not in self.dg.blocks:
            sel = self.selected = None
        if sel is None:
            ttk.Label(p, text="Propiedades", font=("TkDefaultFont", 12, "bold")).grid(sticky="w")
            ttk.Label(p, wraplength=270, justify="left", foreground="#4b5563", text=(
                "\nSelecciona un bloque para editar sus parámetros mientras corre la simulación.\n\n"
                "Conectar: arrastra desde el punto ● de salida (a la derecha de un bloque) hasta el "
                "bloque destino. Si el destino tiene varias entradas compatibles, se elige la que "
                "corresponde por tipo de señal.\n\n"
                "Un bloque «Gráfica» dibuja todo lo que le conectes; puedes tener varias.\n\n"
                "Para comparar controladores, duplica el lazo (Plantillas → Comparar PID vs PIF).")
                ).grid(sticky="w")
            return
        if sel[0] == "wire":
            w = sel[1]
            a, b = self.dg.blocks[w.src], self.dg.blocks[w.dst]
            ttk.Label(p, text="Cable", font=("TkDefaultFont", 12, "bold")).grid(sticky="w")
            ttk.Label(p, text=f"{a.name} {a.port(w.sport).label}  →  {b.name} "
                              f"{b.port(w.dport).label}").grid(sticky="w", pady=6)
            ttk.Button(p, text="Eliminar cable", command=self.delete_selected).grid(sticky="w")
            return

        b = self.dg.blocks[sel[1]]
        ttk.Label(p, text=b.label, font=("TkDefaultFont", 12, "bold")).grid(sticky="w")
        r = ttk.Frame(p)
        r.grid(sticky="ew", pady=(6, 2))
        r.columnconfigure(1, weight=1)
        ttk.Label(r, text="Nombre").grid(row=0, column=0, sticky="w")
        name = tk.StringVar(value=b.name)
        e = ttk.Entry(r, textvariable=name)
        e.grid(row=0, column=1, sticky="ew", padx=(8, 0))
        e.bind("<Return>", lambda ev: self._rename(b, name.get()))
        e.bind("<FocusOut>", lambda ev: self._rename(b, name.get()))
        if isinstance(b, ControllerBlock):
            ttk.Label(r, text="Tipo").grid(row=1, column=0, sticky="w", pady=4)
            tv = tk.StringVar(value=b.key)
            cb = ttk.Combobox(r, textvariable=tv, values=sorted(REGISTRY), state="readonly")
            cb.grid(row=1, column=1, sticky="ew", padx=(8, 0))
            cb.bind("<<ComboboxSelected>>", lambda ev: self._change_controller(b, tv.get()))

        specs = b.param_specs()
        if specs:
            ttk.Separator(p).grid(sticky="ew", pady=8)
            pf = ttk.Frame(p)
            pf.grid(sticky="ew")
            pf.columnconfigure(0, weight=1)
            for i, spec in enumerate(specs):
                self._param_row(pf, b, spec, i)

        if isinstance(b, ControllerBlock) and b.key in ("pid", "pif"):
            ttk.Button(p, text="Auto-sintonizar (design.py)",
                       command=lambda: self._autotune(b)).grid(sticky="w", pady=(10, 0))
        ttk.Separator(p).grid(sticky="ew", pady=8)
        if isinstance(b, (ControllerBlock, MotorBlock)):
            self.analysis_var = tk.StringVar()
            ttk.Label(p, textvariable=self.analysis_var, font=("TkFixedFont", 9), justify="left",
                      wraplength=280).grid(sticky="w")
            self._refresh_analysis()
            ttk.Separator(p).grid(sticky="ew", pady=8)
        ttk.Button(p, text="Eliminar bloque", command=self.delete_selected).grid(sticky="w")

    def _param_row(self, parent, b, spec, i):
        cur = b.get_param(spec.key)
        unit = f" [{spec.unit}]" if spec.unit else ""
        ttk.Label(parent, text=f"{spec.label}{unit}").grid(row=2 * i, column=0, sticky="w", pady=(6, 0))
        if spec.choices:
            var = tk.StringVar(value=cur)
            cb = ttk.Combobox(parent, textvariable=var, values=spec.choices, state="readonly", width=10)
            cb.grid(row=2 * i, column=1, sticky="e", pady=(6, 0))
            cb.bind("<<ComboboxSelected>>", lambda ev: self._set_param(b, spec.key, var.get()))
            return
        var = tk.StringVar(value=f"{cur:.4g}")
        ent = ttk.Entry(parent, textvariable=var, width=10, justify="right")
        ent.grid(row=2 * i, column=1, sticky="e", pady=(6, 0))
        sc = ttk.Scale(parent, from_=spec.lo, to=max(spec.hi, cur), orient="horizontal")
        sc.set(cur)
        sc.grid(row=2 * i + 1, column=0, columnspan=2, sticky="ew")
        busy = [False]

        def from_scale(v):
            if busy[0]:
                return
            val = float(v)
            if self._set_param(b, spec.key, val):
                var.set(f"{val:.4g}")

        def from_entry(_=None):
            try:
                val = float(var.get().replace(",", "."))
            except ValueError:
                var.set(f"{b.get_param(spec.key):.4g}")
                return
            if self._set_param(b, spec.key, val):
                busy[0] = True
                if val > float(sc.cget("to")):
                    sc.configure(to=val)
                sc.set(val)
                busy[0] = False
            else:
                var.set(f"{b.get_param(spec.key):.4g}")

        sc.configure(command=from_scale)
        ent.bind("<Return>", from_entry)
        ent.bind("<FocusOut>", from_entry)

    def _set_param(self, b, key, val) -> bool:
        try:
            b.set_param(key, val)
        except ValueError as ex:
            self.status.set(f"⚠ {ex}")
            return False
        self._schedule_analysis()
        return True

    def _rename(self, b, text):
        text = text.strip()
        if text and text != b.name:
            b.name = self.dg.unique_name(text, ignore=b.id)
            self.plot_dirty = True
            self.redraw()

    def _change_controller(self, b, key):
        loop = self.dg.loop_motor(b.id)
        b.set_type(key, loop.motor if loop else self._any_motor(), self.dg.v_limit)
        b.name = self.dg.unique_name(b.ctrl.name, ignore=b.id)
        self.plot_dirty = True
        self.redraw()
        self.build_props()

    def _autotune(self, b):
        loop = self.dg.loop_motor(b.id)
        motor = loop.motor if loop else self._any_motor()
        if b.tune(motor):
            self.status.set(f"{b.name}: ganancias recalculadas con design.py para el motor actual.")
        else:
            self.status.set("⚠ El diseño analítico dio ganancias negativas para este motor.")
        self.build_props()

    def _schedule_analysis(self):
        if self._analysis_job:
            self.after_cancel(self._analysis_job)
        self._analysis_job = self.after(120, self._refresh_analysis)

    def _refresh_analysis(self):
        self._analysis_job = None
        if self.analysis_var is None or not self.selected or self.selected[0] != "block":
            return
        b = self.dg.blocks.get(self.selected[1])
        if isinstance(b, MotorBlock):
            m = b.motor
            tcs = ", ".join(f"{t * 1e3:.3g} ms" for t in m.time_constants())
            poles = ", ".join(f"{q:.4g}" for q in m.poles())
            self.analysis_var.set(f"Polos (lazo abierto):\n  {poles}\nG(0) = {m.dc_gain():.4g} rad/s/V\n"
                                  + (f"Constantes de tiempo: {tcs}" if tcs else ""))
        elif isinstance(b, ControllerBlock):
            self.analysis_var.set(self._controller_analysis(b))

    def _controller_analysis(self, b) -> str:
        a = self.dg.analysis(b.id)
        if a is None:
            return ("Cierra el lazo (Controlador V→Motor y Motor ω→y)\n"
                    "para ver polos y márgenes.")
        if not a["linear"]:
            return "Controlador no lineal: solo simulación\n(sin polos ni márgenes)."

        def fmt(q):
            return f"{q.real:.4g}" + (f"{q.imag:+.3g}j" if abs(q.imag) > 1e-9 else "")
        mg = a["margins"]
        pm = f"{mg['pm']:.1f}° @ {mg['wgc']:.1f} rad/s" if mg["pm"] is not None else "n/a"
        gm = f"{mg['gm_db']:.1f} dB @ {mg['wpc']:.1f} rad/s" if mg["gm_db"] is not None else "∞"
        return (f"Polos de lazo cerrado:\n  " + "\n  ".join(fmt(q) for q in a["poles"])
                + f"\nEstable: {'sí' if a['stable'] else 'NO'}\nMargen de fase: {pm}\nMargen de ganancia: {gm}")

    # ================================================================== #
    # Acciones de la barra
    # ================================================================== #
    def add_block(self, block):
        k = self._spawn
        self._spawn += 1
        self.dg.add(block, 20 + (k * 26) % 260, 30 + (k * 26) % 160)
        self.plot_dirty = True
        self._select(("block", block.id))
        self.status.set(f"«{block.name}» agregado: arrástralo y conéctalo.")

    def load_template(self, name):
        self.dg = TEMPLATES[name](v_limit=self.vmax)
        self.selected, self.pending = None, None
        self.plot_dirty = True
        self._carry = 0.0
        self.fit_canvas()
        self.redraw()
        self.build_props()
        self.status.set(f"Plantilla: {name}")

    def toggle_run(self):
        self.running = not self.running
        self.btn_run.configure(text="⏸ Pausa" if self.running else "▶ Continuar")

    def reset(self):
        self.dg.reset()
        self._carry = 0.0
        self.plot_dirty = True

    def _set_window(self, w):
        self.window = w
        self.plot_dirty = True

    def _apply_vmax(self):
        try:
            v = float(self.vmax_var.get())
            if v <= 0:
                raise ValueError
        except ValueError:
            self.vmax_var.set(f"{self.vmax:g}")
            return
        self.vmax = v
        self.dg.set_v_limit(v)

    def export_png(self):
        path = filedialog.asksaveasfilename(defaultextension=".png", filetypes=[("PNG", "*.png")],
                                            initialfile="grafica.png")
        if path:
            self.fig.savefig(path, dpi=150)
            self.status.set(f"Gráfica guardada en {path}")

    def export_csv(self):
        path = filedialog.asksaveasfilename(defaultextension=".csv", filetypes=[("CSV", "*.csv")],
                                            initialfile="datos.csv")
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["grafica", "senal", "t_s", "valor"])
            for b in self.dg.blocks.values():
                if isinstance(b, ScopeBlock):
                    for key, buf in b.traces.items():
                        t, v = buf.view()
                        label = self.dg.trace_label(key)
                        wr.writerows((b.name, label, f"{ti:.6g}", f"{vi:.8g}") for ti, vi in zip(t, v))
        self.status.set(f"Datos guardados en {path}")

    # ================================================================== #
    # Gráficas en tiempo real
    # ================================================================== #
    def _color(self, key):
        if key not in self.colors:
            self.colors[key] = TRACE_COLORS[len(self.colors) % len(TRACE_COLORS)]
        return self.colors[key]

    def rebuild_plot(self):
        fig, dg = self.fig, self.dg
        fig.clear()
        self.axes_map = []
        scopes = [b for b in dg.blocks.values() if isinstance(b, ScopeBlock)]
        if not scopes:
            fig.text(0.5, 0.5, "Agrega un bloque «Gráfica» y conéctale señales", ha="center",
                     va="center", color="#6b7280")
        else:
            axs = fig.subplots(len(scopes), 1, sharex=True, squeeze=False)[:, 0]
            for ax, sc in zip(axs, scopes):
                ax.set_title(sc.name, loc="left", fontsize=10, fontweight="bold")
                ax.grid(True, alpha=0.3)
                lines = {}
                for w in dg.wires:
                    if w.dst != sc.id:
                        continue
                    key = (w.src, w.sport)
                    kind = dg.blocks[w.src].port(w.sport).kind
                    lines[key], = ax.plot([], [], lw=1.7, color=self._color(key),
                                          ls="--" if kind == "speed_ref" else "-",
                                          label=dg.trace_label(key))
                if lines:
                    ax.legend(loc="upper right", fontsize=8, framealpha=0.85)
                self.axes_map.append((sc, ax, lines))
            axs[-1].set_xlabel("t [s]")
            self._layout()
        self.plot_dirty = False
        self.mpl.draw_idle()

    def _layout(self, *_):
        """Márgenes en píxeles (no en fracción) para que título y eje t nunca se corten."""
        n = len(self.axes_map)
        if not n:
            return
        h = max(self.fig.get_figheight() * self.fig.dpi, 200.0)
        H = h - 88.0
        hs = 40.0 * n / max(H - 40.0 * (n - 1), 40.0) if n > 1 else 0.2
        self.fig.subplots_adjust(left=0.07, right=0.985, bottom=58.0 / h, top=1 - 30.0 / h, hspace=hs)

    def update_plot(self):
        t = self.dg.t
        W = self.window
        x0 = max(0.0, t - W) if W else 0.0
        x1 = max(t, W) if W else max(t, 1.0)
        for sc, ax, lines in self.axes_map:
            lo, hi = np.inf, -np.inf
            for key, line in lines.items():
                buf = sc.traces.get(key)
                if buf is None or buf.n == 0:
                    line.set_data([], [])
                    continue
                tt, vv = buf.view()
                i0 = int(np.searchsorted(tt, x0))
                tt, vv = tt[i0:], vv[i0:]
                step = max(1, len(tt) // 1500)
                line.set_data(tt[::step], vv[::step])
                if len(vv):
                    lo, hi = min(lo, float(vv.min())), max(hi, float(vv.max()))
            ax.set_xlim(x0, x1 if x1 > x0 else x0 + 1)
            if lo <= hi:
                pad = 0.08 * (hi - lo) if hi - lo > 1e-9 else 1.0
                ax.set_ylim(lo - pad, hi + pad)
        self.mpl.draw_idle()

    # ================================================================== #
    # Bucle principal
    # ================================================================== #
    def _loop(self):
        now = time.perf_counter()
        wall, self._last = min(now - self._last, 0.1), now
        dg = self.dg
        if self.running:
            self._carry += wall * self.speed / dg.dt
            n = int(self._carry)
            self._carry -= n
            deadline = now + 0.022
            done = 0
            for _ in range(n):
                dg.step()
                done += 1
                if done % 20 == 0 and time.perf_counter() > deadline:
                    break
            if n and wall > 0:
                self._factor = 0.8 * self._factor + 0.2 * (done * dg.dt / wall)
        for bid, item in self.val_items.items():
            b = dg.blocks.get(bid)
            if b is None:
                continue
            txt = b.display()
            if self.val_cache.get(bid) != txt:
                self.val_cache[bid] = txt
                self.canvas.itemconfigure(item, text=txt)
        rebuilt = self.plot_dirty
        if rebuilt:
            self.rebuild_plot()
        if self.running or rebuilt:
            self.update_plot()
        warn = "  ⚠ lazo algebraico (se cortó)" if dg.algebraic_loop else ""
        self.info.set(f"t = {dg.t:7.2f} s  ·  {'simulando' if self.running else 'en pausa':9s}"
                      f"  ·  ×{self._factor:.2f} del tiempo real{warn}")
        self.after(FRAME_MS, self._loop)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--plugin", action="append", default=[], metavar="ARCHIVO.py",
                    help="módulo con controladores propios (@register) a cargar")
    args = ap.parse_args()
    load_plugins(args.plugin)
    App().mainloop()


if __name__ == "__main__":
    main()

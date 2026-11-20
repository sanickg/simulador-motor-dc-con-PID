"""Simulador de motor DC con controladores intercambiables (PID, PIF, P, ...).

Ejemplos:
    python main.py                                  # PID vs PIF
    python main.py --controllers pid pif p          # agrega el P
    python main.py --set pid.kp=2 --set pif.ki=10   # cambia ganancias
    python main.py --set motor.J=0.002              # cambia parámetros del motor
    python main.py --noise 0.5 --design             # ruido de sensor + diseño analítico
    python main.py --save resultados --no-show      # guarda figuras sin abrirlas
    python main.py --list                           # controladores disponibles
"""
from __future__ import annotations

import argparse
import math
import os

import matplotlib.pyplot as plt

from dcsim.analysis import (closed_loop_poles, disturbance_metrics,
                            stability_margins, step_metrics)
from dcsim.controllers import REGISTRY, create
from dcsim.design import design_report
from dcsim.motor import DCMotor, MotorParams
from dcsim.plots import plot_analysis, plot_time_response
from dcsim.simulation import simulate, step_signal


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--controllers", nargs="+", default=["pid", "pif"],
                    help="controladores a comparar (ver --list)")
    ap.add_argument("--list", action="store_true", help="lista los controladores")
    ap.add_argument("--set", action="append", default=[], metavar="OBJ.PARAM=VAL",
                    help="override, p.ej. pid.kp=2  o  motor.R=1.5 (repetible)")
    ap.add_argument("--setpoint", type=float, default=100.0, help="referencia [rad/s]")
    ap.add_argument("--t-step", type=float, default=0.1, help="instante del escalón [s]")
    ap.add_argument("--load", type=float, default=0.02, help="par de carga [N·m] (0 = sin perturbación)")
    ap.add_argument("--t-load", type=float, default=2.0, help="instante de la carga [s]")
    ap.add_argument("--t-end", type=float, default=4.0, help="duración [s]")
    ap.add_argument("--dt", type=float, default=1e-3, help="periodo de muestreo [s]")
    ap.add_argument("--vmax", type=float, default=12.0, help="voltaje máximo [V]")
    ap.add_argument("--noise", type=float, default=0.0, help="ruido del sensor (desv. est.) [rad/s]")
    ap.add_argument("--design", action="store_true", help="imprime diseño analítico de ganancias")
    ap.add_argument("--save", metavar="DIR", help="guarda las figuras en DIR")
    ap.add_argument("--no-show", action="store_true", help="no abrir ventanas de gráficas")
    return ap.parse_args()


def parse_overrides(items):
    out: dict[str, dict[str, float]] = {}
    for item in items:
        try:
            key, val = item.split("=")
            obj, param = key.split(".")
            out.setdefault(obj.lower(), {})[param] = float(val)
        except ValueError:
            raise SystemExit(f"--set inválido: '{item}' (formato: objeto.parametro=valor)")
    return out


def fmt(x, digits=4):
    return "   -   " if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{digits}g}"


def print_table(title, columns):
    """columns: {nombre_controlador: {métrica: valor}}"""
    names = list(columns)
    metrics = list(next(iter(columns.values())))
    print(f"\n{title}")
    print(f"{'':24s}" + "".join(f"{n:>14s}" for n in names))
    for m in metrics:
        print(f"{m:24s}" + "".join(f"{fmt(columns[n][m]):>14s}" for n in names))


def main():
    args = parse_args()
    if args.list:
        print("Controladores disponibles:", ", ".join(sorted(REGISTRY)))
        return

    overrides = parse_overrides(args.set)
    motor = DCMotor(MotorParams(**overrides.get("motor", {})))
    print(motor.summary())
    if args.design:
        print(design_report(motor))

    has_load = args.load != 0.0
    t_window_end = args.t_load if has_load else args.t_end
    setpoint = step_signal(args.t_step, args.setpoint)
    load = step_signal(args.t_load, args.load)

    controllers, results = [], []
    for key in args.controllers:
        kw = dict(overrides.get(key.lower(), {}))
        kw.setdefault("u_min", -args.vmax)
        kw.setdefault("u_max", args.vmax)
        ctrl = create(key, motor, **kw)
        res = simulate(motor, ctrl, t_end=args.t_end, dt=args.dt, setpoint=setpoint,
                       load=load, noise_std=args.noise, v_limit=args.vmax)
        controllers.append(ctrl)
        results.append(res)

    # ---------------- Análisis teórico ---------------- #
    print("\n" + "=" * 64)
    print("ANÁLISIS TEÓRICO DE LAZO CERRADO")
    print("=" * 64)
    for ctrl in controllers:
        print(f"\n{ctrl}")
        poles = closed_loop_poles(motor, ctrl)
        if poles is None:
            print("  (sin C(s): controlador no lineal, solo simulación)")
            continue
        print("  Polos: " + ", ".join(f"{p:.4g}" for p in poles))
        print("  Estable: " + ("sí" if all(p.real < 0 for p in poles) else "NO"))
        mg = stability_margins(motor, ctrl)
        pm = f"{mg['pm']:.1f}° @ {mg['wgc']:.1f} rad/s" if mg["pm"] is not None else "n/a"
        gm = f"{mg['gm_db']:.1f} dB @ {mg['wpc']:.1f} rad/s" if mg["gm_db"] is not None else "infinito"
        print(f"  Margen de fase: {pm}   Margen de ganancia: {gm}")

    # ---------------- Métricas ---------------- #
    step_cols = {r.controller_name: step_metrics(r, args.t_step, t_window_end, args.setpoint)
                 for r in results}
    print_table(f"RESPUESTA AL ESCALÓN ({args.setpoint:g} rad/s en t={args.t_step:g} s)", step_cols)
    if has_load:
        dist_cols = {r.controller_name: disturbance_metrics(r, args.t_load, args.setpoint)
                     for r in results}
        print_table(f"RECHAZO DE PERTURBACIÓN ({args.load:g} N·m en t={args.t_load:g} s)", dist_cols)
        print(f"\nCaída teórica en lazo abierto por la carga: {motor.load_gain() * args.load:.3g} rad/s")

    # ---------------- Gráficas ---------------- #
    fig1 = plot_time_response(results, t_load=args.t_load if has_load else None,
                              show_measured=args.noise > 0)
    fig2 = plot_analysis(motor, controllers)
    if args.save:
        os.makedirs(args.save, exist_ok=True)
        fig1.savefig(os.path.join(args.save, "respuesta_temporal.png"), dpi=150)
        fig2.savefig(os.path.join(args.save, "polos_y_bode.png"), dpi=150)
        print(f"\nFiguras guardadas en: {args.save}/")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()

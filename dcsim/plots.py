"""Gráficas con matplotlib."""
from __future__ import annotations

import matplotlib.pyplot as plt
import numpy as np

from .analysis import closed_loop_poles, open_loop_response
from .motor import DCMotor


def plot_time_response(results, t_load: float | None = None, show_measured: bool = False):
    """Velocidad, voltaje y corriente de cada controlador."""
    fig, axs = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
    axs[0].plot(results[0].t, results[0].r, "k--", lw=1.2, label="Referencia")
    for res in results:
        if show_measured:
            axs[0].plot(res.t, res.y_meas, alpha=0.25, lw=0.8)
        axs[0].plot(res.t, res.y, lw=1.6, label=res.controller_name)
        axs[1].plot(res.t, res.u, lw=1.4, label=res.controller_name)
        axs[2].plot(res.t, res.i, lw=1.4, label=res.controller_name)

    axs[0].set_ylabel("Velocidad [rad/s]")
    axs[1].set_ylabel("Voltaje [V]")
    axs[2].set_ylabel("Corriente [A]")
    axs[2].set_xlabel("Tiempo [s]")
    for ax in axs:
        ax.grid(True, alpha=0.3)
        if t_load is not None:
            ax.axvline(t_load, color="gray", ls=":", lw=1)
    if t_load is not None:
        axs[0].text(t_load, axs[0].get_ylim()[0], " perturbación de carga",
                    va="bottom", fontsize=8, color="gray")
    axs[0].legend()
    axs[0].set_title("Motor DC en lazo cerrado")
    fig.tight_layout()
    return fig


def plot_analysis(motor: DCMotor, controllers):
    """Mapa de polos de lazo cerrado y diagrama de Bode de L(s) = C(s) G(s)."""
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.8))
    w = np.logspace(-1, 4, 2000)

    ol = motor.poles()
    axs[0].scatter(ol.real, ol.imag, marker="s", facecolors="none",
                   edgecolors="k", label="Polos de la planta")

    for c in controllers:
        poles = closed_loop_poles(motor, c)
        L = open_loop_response(motor, c, w)
        if poles is None or L is None:
            continue
        axs[0].scatter(poles.real, poles.imag, marker="x", s=60, label=f"{c.name} (lazo cerrado)")
        axs[1].semilogx(w, 20 * np.log10(np.abs(L)), label=c.name)
        axs[2].semilogx(w, np.degrees(np.unwrap(np.angle(L))), label=c.name)

    axs[0].axvline(0, color="gray", lw=0.8)
    axs[0].axhline(0, color="gray", lw=0.8)
    axs[0].set_title("Mapa de polos")
    axs[0].set_xlabel("Re(s)")
    axs[0].set_ylabel("Im(s)")

    axs[1].axhline(0, color="k", lw=0.8)
    axs[1].set_title("Bode L(s): magnitud")
    axs[1].set_ylabel("|L| [dB]")
    axs[2].axhline(-180, color="k", lw=0.8)
    axs[2].set_title("Bode L(s): fase")
    axs[2].set_ylabel("Fase [°]")
    for ax in axs[1:]:
        ax.set_xlabel("Frecuencia [rad/s]")
    for ax in axs:
        ax.grid(True, alpha=0.3, which="both")
        ax.legend(fontsize=8)
    fig.tight_layout()
    return fig

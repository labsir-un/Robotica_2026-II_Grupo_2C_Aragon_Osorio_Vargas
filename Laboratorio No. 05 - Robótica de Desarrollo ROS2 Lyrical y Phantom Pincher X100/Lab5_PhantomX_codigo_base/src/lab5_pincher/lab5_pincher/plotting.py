"""Gráficas para el informe. Se guardan como PNG en la carpeta de resultados."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Optional, Sequence

import matplotlib
matplotlib.use('Agg')  # sin ventana: funciona también por SSH
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from lab5_pincher.config import NOMBRES  # noqa: E402


def deseado_vs_medido(t, qd, qm, path: Path, titulo: str,
                      articulaciones: Optional[Sequence[int]] = None) -> Path:
    """Una fila por articulación: posición deseada y medida contra el tiempo."""
    idx = list(articulaciones) if articulaciones is not None else list(range(qd.shape[1]))
    fig, axes = plt.subplots(len(idx), 1, figsize=(9, 2.3 * len(idx)), sharex=True,
                             squeeze=False)
    for ax, i in zip(axes[:, 0], idx):
        ax.plot(t, qd[:, i], label='deseada', linewidth=1.8)
        ax.plot(t, qm[:, i], '--', label='medida', linewidth=1.4)
        ax.set_ylabel(f'{NOMBRES[i]} [°]')
        ax.grid(alpha=0.3)
    axes[0, 0].legend(loc='upper right')
    axes[-1, 0].set_xlabel('tiempo [s]')
    fig.suptitle(titulo)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def calibracion(datos: Dict[int, Dict[str, np.ndarray]], path: Path) -> Path:
    """Posición medida contra deseada por articulación, con la recta ideal."""
    fig, axes = plt.subplots(1, len(datos), figsize=(3.4 * len(datos), 3.4), squeeze=False)
    for ax, (i, d) in zip(axes[0], datos.items()):
        lo = min(d['deseado'].min(), d['medido'].min())
        hi = max(d['deseado'].max(), d['medido'].max())
        ax.plot([lo, hi], [lo, hi], color='0.6', linewidth=1, label='ideal')
        ax.plot(d['deseado'], d['medido'], 'o-', label='medida')
        ax.set_title(NOMBRES[i])
        ax.set_xlabel('deseada [°]')
        ax.grid(alpha=0.3)
    axes[0, 0].set_ylabel('medida [°]')
    axes[0, 0].legend()
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def interpolacion(resultados: Dict[str, Dict[str, np.ndarray]], articulacion: int,
                  path: Path) -> Path:
    """Posición, velocidad y aceleración de una articulación para cada método."""
    fig, axes = plt.subplots(3, 1, figsize=(9, 7.5), sharex=True)
    for nombre, r in resultados.items():
        axes[0].plot(r['t'], r['q'][:, articulacion], label=nombre)
        axes[1].plot(r['t'], r['qd'][:, articulacion], label=nombre)
        axes[2].plot(r['t'], r['qdd'][:, articulacion], label=nombre)
    for ax, lab in zip(axes, ['posición [°]', 'velocidad [°/s]', 'aceleración [°/s²]']):
        ax.set_ylabel(lab)
        ax.grid(alpha=0.3)
    suaves = [r['qdd'][:, articulacion] for n, r in resultados.items() if n != 'lineal']
    if suaves and 'lineal' in resultados:
        tope = 1.5 * max(float(np.abs(a).max()) for a in suaves) or 1.0
        axes[2].set_ylim(-tope, tope)
        axes[2].text(0.01, 0.95, 'lineal: picos de aceleración al arrancar y frenar '
                     '(fuera de escala)', transform=axes[2].transAxes, va='top', fontsize=9)
    axes[0].legend()
    axes[-1].set_xlabel('tiempo [s]')
    fig.suptitle(f'Interpolación: {NOMBRES[articulacion]}')
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path


def tcp_3d(trayectorias: Dict[str, np.ndarray], path: Path, titulo: str) -> Path:
    """Recorrido del TCP en 3D y en planta (vista superior)."""
    fig = plt.figure(figsize=(11, 4.8))
    ax3 = fig.add_subplot(1, 2, 1, projection='3d')
    ax2 = fig.add_subplot(1, 2, 2)
    for nombre, P in trayectorias.items():
        P = np.asarray(P) * 1000.0
        ax3.plot(P[:, 0], P[:, 1], P[:, 2], label=nombre)
        ax2.plot(-P[:, 1], P[:, 0], label=nombre)
    ax3.set_xlabel('x [mm]')
    ax3.set_ylabel('y [mm]')
    ax3.set_zlabel('z [mm]')
    ax2.set_xlabel('-y [mm]  (derecha vista desde detrás del robot)')
    ax2.set_ylabel('x [mm]  (lejos del robot)')
    ax2.set_aspect('equal', adjustable='datalim')
    ax2.grid(alpha=0.3)
    ax2.legend()
    fig.suptitle(titulo)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    return path

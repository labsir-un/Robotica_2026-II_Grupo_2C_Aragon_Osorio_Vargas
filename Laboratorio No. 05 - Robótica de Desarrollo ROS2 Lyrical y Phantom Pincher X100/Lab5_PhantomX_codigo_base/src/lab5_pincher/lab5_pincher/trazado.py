"""Planeación cartesiana del trazado (Actividad 14), sin dependencias de ROS.

Pasos: figura en 2D -> puntos 3D en el plano de dibujo -> se densifica cada
segmento -> cinemática inversa punto a punto (eligiendo la solución más
cercana a la anterior) -> trayectoria articular con tiempos según la
velocidad de trazo.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

import numpy as np

from lab5_pincher.kinematics import Robot, closest_solution, ik


@dataclass
class Plano:
    centro_mm: Tuple[float, float] = (140.0, 0.0)
    tamano_mm: float = 50.0
    z_mm: float = 20.0            # altura de la punta al dibujar (frame world)
    levantar_mm: float = 20.0     # altura extra al mover sin dibujar
    rotacion_deg: float = 0.0     # gira la figura en el plano
    theta_deg: float = 90.0       # inclinación de la herramienta (90 = vertical)


def a_3d(trazos, plano: Plano) -> List[np.ndarray]:
    """Convierte trazos 2D (u derecha, v arriba) a puntos 3D en metros.

    "Arriba" de la figura apunta a +X (lejos del robot) y "derecha" a -Y:
    se lee correctamente mirando desde detrás del robot.
    """
    cx, cy = plano.centro_mm
    s = plano.tamano_mm
    c, sn = math.cos(math.radians(plano.rotacion_deg)), math.sin(math.radians(plano.rotacion_deg))
    out = []
    for tr in trazos:
        pts = []
        for u, v in tr:
            ur, vr = c * u - sn * v, sn * u + c * v
            pts.append([(cx + vr * s) / 1000, (cy - ur * s) / 1000, plano.z_mm / 1000])
        out.append(np.array(pts))
    return out


def recorrido(trazos3d: List[np.ndarray], plano: Plano, paso_mm: float = 2.0):
    """Lista densa de puntos (N,3) y bandera pluma abajo (N,)."""
    lift = plano.levantar_mm / 1000
    puntos: List[np.ndarray] = []
    pluma: List[bool] = []

    def segmento(a, b, abajo):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) * 1000 / paso_mm)))
        for k in range(1, n + 1):
            puntos.append(a + (b - a) * k / n)
            pluma.append(abajo)

    arriba = lambda p: p + np.array([0, 0, lift])  # noqa: E731
    puntos.append(arriba(trazos3d[0][0]))
    pluma.append(False)
    for k, tr in enumerate(trazos3d):
        if k > 0:
            segmento(puntos[-1], arriba(tr[0]), False)
        segmento(puntos[-1], tr[0], False)          # bajar
        for p in tr[1:]:
            segmento(puntos[-1], p, True)            # dibujar
        segmento(puntos[-1], arriba(tr[-1]), False)  # subir
    return np.array(puntos), np.array(pluma)


def resolver(P: np.ndarray, theta_deg: float, robot: Robot,
             limites_deg: Sequence[Tuple[float, float]], q_inicio_deg: Sequence[float],
             salto_max_deg: float = 5.0):
    """IK de todos los puntos. Devuelve Q (N,4) en grados o lanza ValueError."""
    lim = np.radians(np.asarray(limites_deg, dtype=float)[:4])
    q_prev = np.radians(np.asarray(q_inicio_deg, dtype=float)[:4])
    Q = []
    for k, p in enumerate(P):
        sols = ik(*p, math.radians(theta_deg), robot, limits_rad=lim)
        best = closest_solution(sols, q_prev)
        if best is None:
            motivo = 'no alcanzable' if not sols else 'fuera de límites'
            raise ValueError(f'Punto {k} {np.round(p * 1000, 1)} mm: {motivo}. '
                             'Acerca la figura, cambia z, theta o el tamaño.')
        q = np.array(best.q)
        if k > 0 and np.max(np.abs(np.degrees(q - q_prev))) > salto_max_deg:
            raise ValueError(f'Salto articular grande en el punto {k}: la IK cambió de '
                             'rama. Reduce el tamaño o mueve el centro de la figura.')
        Q.append(q)
        q_prev = q
    return np.degrees(np.array(Q))


def tiempos(P: np.ndarray, velocidad_mm_s: float) -> np.ndarray:
    d = np.linalg.norm(np.diff(P, axis=0), axis=1) * 1000
    return np.concatenate([[0.0], np.cumsum(d / velocidad_mm_s)])

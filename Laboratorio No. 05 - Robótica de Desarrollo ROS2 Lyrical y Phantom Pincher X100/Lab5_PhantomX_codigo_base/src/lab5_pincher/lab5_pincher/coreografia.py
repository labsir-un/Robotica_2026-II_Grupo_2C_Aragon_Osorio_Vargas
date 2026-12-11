"""Validación de la coreografía (Actividad 15), sin dependencias de ROS."""

from __future__ import annotations

from typing import List, Tuple

import numpy as np

from lab5_pincher.config import NOMBRES
from lab5_pincher.trajectories import keyframes

DURACION_MIN_S = 45.0
USO_MIN_DEG = 10.0          # recorrido mínimo para decir que una articulación "se usa"
VEL_MAX_DEG_S = 150.0       # aviso si la trayectoria pide más que esto


def validar(data: dict, lower, upper, safe, rate: float = 50.0):
    """Devuelve (t, Q, errores, avisos). Si hay errores no se debe ejecutar."""
    errores: List[str] = []
    avisos: List[str] = []
    kf = data.get('keyframes', [])
    if len(kf) < 2:
        return None, None, ['Se necesitan al menos dos keyframes.'], avisos
    tiempos = np.array([float(k['t']) for k in kf])
    poses = np.array([[float(v) for v in k['q']] for k in kf])
    if poses.shape[1] != 5:
        errores.append('Cada keyframe necesita 5 valores en q.')
        return None, None, errores, avisos
    if np.any(np.diff(tiempos) <= 0):
        errores.append('Los tiempos deben ir en aumento.')
    if abs(tiempos[0]) > 1e-9:
        errores.append('El primer keyframe debe estar en t = 0.')
    for nombre, q in (('inicial', poses[0]), ('final', poses[-1])):
        if np.max(np.abs(q - safe)) > 0.5:
            errores.append(f'La pose {nombre} debe ser la pose segura {safe.tolist()}.')
    for k, (t, q) in enumerate(zip(tiempos, poses)):
        for i in range(5):
            if not lower[i] <= q[i] <= upper[i]:
                errores.append(f'Keyframe {k} (t={t:g} s): {NOMBRES[i]}={q[i]:g}° fuera de '
                               f'[{lower[i]:g}, {upper[i]:g}]')
    if tiempos[-1] - tiempos[0] < DURACION_MIN_S:
        errores.append(f'Dura {tiempos[-1] - tiempos[0]:.1f} s; el mínimo es {DURACION_MIN_S:g} s.')
    rango = poses.max(axis=0) - poses.min(axis=0)
    for i in range(5):
        if rango[i] < USO_MIN_DEG:
            errores.append(f'{NOMBRES[i]} casi no se mueve ({rango[i]:.0f}°): la guía pide '
                           'usar las cinco articulaciones.')
    if errores:
        return None, None, errores, avisos
    t, Q = keyframes(tiempos, poses, rate)
    vel = np.abs(np.gradient(Q, t, axis=0)).max(axis=0)
    for i in range(5):
        if vel[i] > VEL_MAX_DEG_S:
            avisos.append(f'{NOMBRES[i]} llega a {vel[i]:.0f}°/s: separa más esos keyframes.')
    return t, Q, errores, avisos


def resumen(t: np.ndarray, Q: np.ndarray) -> Tuple[float, np.ndarray]:
    return float(t[-1]), Q.max(axis=0) - Q.min(axis=0)

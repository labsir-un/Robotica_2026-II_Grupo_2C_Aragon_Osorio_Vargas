"""Generadores de trayectorias articulares (Actividades 9 y 10).

Todas las funciones trabajan en las unidades que reciben (grados o radianes)
y devuelven arreglos numpy: t (N,), q (N, n), qd (N, n), qdd (N, n).
"""

from __future__ import annotations

from typing import Sequence, Tuple

import numpy as np

Traj = Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]


def _base(q0: Sequence[float], qf: Sequence[float], T: float, rate: float):
    if T <= 0:
        raise ValueError('La duración T debe ser positiva.')
    n = max(2, int(round(T * rate)) + 1)
    t = np.linspace(0.0, T, n)
    q0 = np.asarray(q0, dtype=float)
    qf = np.asarray(qf, dtype=float)
    return t, q0, qf - q0


def linear(q0, qf, T: float, rate: float = 50.0) -> Traj:
    """Velocidad constante: la velocidad salta al inicio y al final."""
    t, q0, dq = _base(q0, qf, T, rate)
    s = (t / T)[:, None]
    q = q0 + s * dq
    qd = np.repeat((dq / T)[None, :], len(t), axis=0)
    qd[0] = qd[-1] = 0.0          # el robot parte y llega quieto: salto de velocidad
    qdd = np.gradient(qd, t, axis=0)
    return t, q, qd, qdd


def cubic(q0, qf, T: float, rate: float = 50.0) -> Traj:
    """Polinomio de grado 3 con velocidad cero en los extremos."""
    t, q0, dq = _base(q0, qf, T, rate)
    s = (t / T)[:, None]
    q = q0 + dq * (3 * s ** 2 - 2 * s ** 3)
    qd = dq * (6 * s - 6 * s ** 2) / T
    qdd = dq * (6 - 12 * s) / T ** 2
    return t, q, qd, qdd


def quintic(q0, qf, T: float, rate: float = 50.0) -> Traj:
    """Polinomio de grado 5: velocidad y aceleración cero en los extremos."""
    t, q0, dq = _base(q0, qf, T, rate)
    s = (t / T)[:, None]
    q = q0 + dq * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
    qd = dq * (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / T
    qdd = dq * (60 * s - 180 * s ** 2 + 120 * s ** 3) / T ** 2
    return t, q, qd, qdd


METHODS = {'lineal': linear, 'cubica': cubic, 'quintica': quintic}


def interpolate(q0, qf, T: float, method: str = 'quintica', rate: float = 50.0) -> Traj:
    try:
        fn = METHODS[method]
    except KeyError as exc:
        raise ValueError(f'Método desconocido: {method}. Usa {list(METHODS)}') from exc
    return fn(q0, qf, T, rate)


def sinusoid(q0: float, A: float, f: float, T: float, rate: float = 50.0):
    """q(t) = q0 + A sin(2 pi f t) para una articulación."""
    n = max(2, int(round(T * rate)) + 1)
    t = np.linspace(0.0, T, n)
    w = 2 * np.pi * f
    q = q0 + A * np.sin(w * t)
    qd = A * w * np.cos(w * t)
    qdd = -A * w ** 2 * np.sin(w * t)
    return t, q, qd, qdd


def keyframes(times: Sequence[float], poses: Sequence[Sequence[float]],
              rate: float = 50.0) -> Tuple[np.ndarray, np.ndarray]:
    """Une poses con tramos quínticos que pasan por cada pose en su tiempo.

    Se usa en la coreografía (Actividad 15) y en la repetición de poses.
    """
    if len(times) != len(poses) or len(times) < 2:
        raise ValueError('Se necesitan al menos dos poses, cada una con su tiempo.')
    ts, qs = [], []
    for i in range(len(times) - 1):
        T = float(times[i + 1] - times[i])
        if T <= 0:
            raise ValueError(f'Los tiempos deben crecer: {times[i]} -> {times[i + 1]}')
        t, q, _, _ = quintic(poses[i], poses[i + 1], T, rate)
        if i > 0:
            t, q = t[1:], q[1:]
        ts.append(t + times[i])
        qs.append(q)
    return np.concatenate(ts), np.vstack(qs)


def smoothness(t: np.ndarray, q: np.ndarray) -> dict:
    """Métricas simples para comparar suavidad: aceleración y jerk máximos."""
    qd = np.gradient(q, t, axis=0)
    qdd = np.gradient(qd, t, axis=0)
    jerk = np.gradient(qdd, t, axis=0)
    return {
        'vel_max': float(np.abs(qd).max()),
        'acc_max': float(np.abs(qdd).max()),
        'jerk_max': float(np.abs(jerk).max()),
        'jerk_rms': float(np.sqrt(np.mean(jerk ** 2))),
    }

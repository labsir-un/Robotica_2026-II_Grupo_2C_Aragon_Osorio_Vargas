"""Cinemática directa e inversa del PhantomX Pincher X100 (Actividades 11 y 12).

Convenciones (las mismas del modelo pincher_description del curso):
- Ángulos articulares en RADIANES dentro de este módulo, con el mismo signo
  que usa /pincher/command y RViz.
- En q = (0, 0, 0, 0) el brazo superior está casi vertical, el antebrazo y la
  pinza horizontales, apuntando hacia +X.
- q2, q3 y q4 positivos inclinan el brazo hacia abajo.
- theta (Actividad 12) = inclinación de la pinza respecto a la horizontal,
  positiva hacia abajo: theta = 0 pinza horizontal, theta = pi/2 apuntando
  al piso. Se cumple theta = q2 + q3 + q4.

Medidas tomadas de robot.xacro (pincher_description). Reemplázalas por las
que midas en la Actividad 3 si son distintas.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

# ------------------------------------------------------------------ medidas [m]
D1 = 0.08945            # altura del eje del hombro sobre la base
LM = 0.0315             # desfase horizontal del brazo superior (forma de L)
L2_RAW = 0.1010         # largo vertical del brazo superior
L2 = math.hypot(L2_RAW, LM)          # distancia efectiva hombro -> codo
BETA = math.atan2(L2_RAW, LM)        # ángulo del brazo superior en q2 = 0
L3 = 0.1010             # codo -> muñeca
L4 = 0.1190             # muñeca -> TCP (frame gripper_bar del modelo)


@dataclass
class Robot:
    """Parámetros geométricos. tool_extra alarga la herramienta (marcador)."""

    d1: float = D1
    l2: float = L2
    beta: float = BETA
    l3: float = L3
    l4: float = L4
    tool_extra: float = 0.0

    @property
    def tool(self) -> float:
        return self.l4 + self.tool_extra


# ------------------------------------------------------------- Denavit-Hartenberg
def dh_table(q: Sequence[float], robot: Robot = Robot()) -> List[Tuple[float, float, float, float]]:
    """Tabla DH estándar (theta, d, a, alpha) para q = (q1, q2, q3, q4)."""
    q1, q2, q3, q4 = q[:4]
    return [
        (q1, robot.d1, 0.0, -math.pi / 2),
        (q2 - robot.beta, 0.0, robot.l2, 0.0),
        (q3 + robot.beta, 0.0, robot.l3, 0.0),
        (q4, 0.0, robot.tool, 0.0),
    ]


def dh_matrix(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array([
        [ct, -st * ca, st * sa, a * ct],
        [st, ct * ca, -ct * sa, a * st],
        [0.0, sa, ca, d],
        [0.0, 0.0, 0.0, 1.0],
    ])


# Rotaciones fijas desde el último frame DH hasta el frame de la herramienta.
# 'pinza': x hacia donde apunta la pinza, z hacia arriba en q = 0. Con este
#          frame roll = 0, pitch = theta (inclinación) y yaw = q1.
# 'gripper_bar': el frame del modelo URDF que muestra RViz (z = aproximación).
_R_TOOL = {
    'pinza': np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]]),
    'gripper_bar': np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]),
}


def fk_matrix(q: Sequence[float], robot: Robot = Robot(), marco: str = 'pinza') -> np.ndarray:
    """Transformación homogénea base -> TCP."""
    T = np.eye(4)
    for row in dh_table(q, robot):
        T = T @ dh_matrix(*row)
    tool = np.eye(4)
    tool[:3, :3] = _R_TOOL[marco]
    return T @ tool


def rot_to_rpy(R: np.ndarray) -> Tuple[float, float, float]:
    """Roll, pitch, yaw (convención ZYX, la misma de URDF/RViz)."""
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if abs(math.cos(pitch)) < 1e-9:          # singularidad (gimbal lock)
        roll = 0.0
        yaw = math.atan2(-R[0, 1], R[1, 1])
    else:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def fk(q: Sequence[float], robot: Robot = Robot(),
       marco: str = 'pinza') -> Tuple[float, float, float, float, float, float]:
    """Devuelve (x, y, z, roll, pitch, yaw) del TCP. Metros y radianes."""
    T = fk_matrix(q, robot, marco)
    roll, pitch, yaw = rot_to_rpy(T[:3, :3])
    return float(T[0, 3]), float(T[1, 3]), float(T[2, 3]), roll, pitch, yaw


def fk_position(q: Sequence[float], robot: Robot = Robot()) -> np.ndarray:
    """Posición del TCP con la forma cerrada (más rápida, misma respuesta)."""
    q1, q2, q3, q4 = q[:4]
    r = (robot.l2 * math.cos(robot.beta - q2) + robot.l3 * math.cos(q2 + q3)
         + robot.tool * math.cos(q2 + q3 + q4))
    z = (robot.d1 + robot.l2 * math.sin(robot.beta - q2) - robot.l3 * math.sin(q2 + q3)
         - robot.tool * math.sin(q2 + q3 + q4))
    return np.array([r * math.cos(q1), r * math.sin(q1), z])


# ----------------------------------------------------------- cinemática inversa
@dataclass
class IKSolution:
    q: Tuple[float, float, float, float]      # radianes
    codo: str                                 # 'arriba' o 'abajo'
    base: str                                 # 'frente' o 'atras' (base girada 180°)
    dentro_limites: bool = True
    motivo: str = ''
    error_fk: float = field(default=0.0)      # verificación con FK [m]


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _solve_planar(r: float, z: float, phi: float, robot: Robot):
    """Resuelve q2, q3, q4 para el TCP en el plano (r, z) con inclinación phi."""
    # Punto de la muñeca: se retrocede el largo de la herramienta
    wr = r - robot.tool * math.cos(phi)
    wz = z + robot.tool * math.sin(phi)
    u, v = wr, wz - robot.d1                  # relativo al hombro
    c = (u * u + v * v - robot.l2 ** 2 - robot.l3 ** 2) / (2 * robot.l2 * robot.l3)
    if c > 1.0 + 1e-9 or c < -1.0 - 1e-9:
        return []
    c = max(-1.0, min(1.0, c))
    sols = []
    for delta in (math.acos(c), -math.acos(c)):
        # alpha: dirección del brazo superior, gamma = alpha + delta: antebrazo
        alpha = math.atan2(v, u) - math.atan2(robot.l3 * math.sin(delta),
                                              robot.l2 + robot.l3 * math.cos(delta))
        gamma = alpha + delta
        q2 = robot.beta - alpha
        q3 = -gamma - q2
        q4 = phi - q2 - q3
        # codo arriba si el codo queda a la izquierda del vector hombro -> muñeca
        ex, ez = robot.l2 * math.cos(alpha), robot.l2 * math.sin(alpha)
        cross = u * ez - v * ex
        codo = 'arriba' if cross > 0 else 'abajo'
        sols.append((_wrap(q2), _wrap(q3), _wrap(q4), codo))
    return sols


def ik(x: float, y: float, z: float, theta: float, robot: Robot = Robot(),
       limits_rad: Optional[Sequence[Tuple[float, float]]] = None) -> List[IKSolution]:
    """Todas las soluciones para el TCP en (x, y, z) con inclinación theta.

    limits_rad: lista de 4 pares (min, max) en radianes para marcar las
    soluciones que se salen de los límites. Devuelve lista vacía si el punto
    no es alcanzable.
    """
    rxy = math.hypot(x, y)
    variantes = [('frente', math.atan2(y, x), rxy, theta)]
    # La base girada 180° alcanza el mismo punto inclinándose hacia atrás.
    variantes.append(('atras', _wrap(math.atan2(y, x) + math.pi), -rxy, math.pi - theta))

    out: List[IKSolution] = []
    for base, q1, r, phi in variantes:
        for q2, q3, q4, codo in _solve_planar(r, z, phi, robot):
            q = (q1, q2, q3, q4)
            err = float(np.linalg.norm(fk_position(q, robot) - np.array([x, y, z])))
            sol = IKSolution(q=q, codo=codo, base=base, error_fk=err)
            if limits_rad is not None:
                for i, (lo, hi) in enumerate(limits_rad[:4]):
                    if not (lo - 1e-9 <= q[i] <= hi + 1e-9):
                        sol.dentro_limites = False
                        sol.motivo = (f'q{i + 1} = {math.degrees(q[i]):.1f}° fuera de '
                                      f'[{math.degrees(lo):.0f}, {math.degrees(hi):.0f}]')
                        break
            out.append(sol)
    return out


def closest_solution(solutions: List[IKSolution], q_actual: Sequence[float]) -> Optional[IKSolution]:
    """Solución válida más cercana a la configuración actual (radianes)."""
    validas = [s for s in solutions if s.dentro_limites]
    if not validas:
        return None
    qa = np.array(q_actual[:4])
    return min(validas, key=lambda s: float(np.sum(np.abs(np.array(
        [_wrap(a - b) for a, b in zip(s.q, qa)])))))

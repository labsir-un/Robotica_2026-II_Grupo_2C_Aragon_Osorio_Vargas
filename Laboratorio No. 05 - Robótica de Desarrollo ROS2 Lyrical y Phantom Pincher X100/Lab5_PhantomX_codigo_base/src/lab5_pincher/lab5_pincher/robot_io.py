"""Comunicación con el controlador del curso (pincher_control/control_servo).

El controlador del repositorio base:
- recibe objetivos en /pincher/command (sensor_msgs/JointState, radianes);
- publica la posición en /joint_states (leída del motor si use_hardware:=true).

Esta clase es la única que habla con ROS. Las actividades usan GRADOS y
llaman a move_to(), send() y run(); aquí se aplican los límites seguros, la
corrección de cero y el control de saltos grandes.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import csv
import math
from pathlib import Path
import threading
import time
from typing import List, Optional, Sequence

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from lab5_pincher import config
from lab5_pincher.config import JOINTS, NOMBRES
from lab5_pincher.kinematics import fk_position
from lab5_pincher import trajectories as tr


class LimitError(ValueError):
    """Un comando se sale de los límites seguros o salta demasiado."""


@dataclass
class Log:
    """Registro de una ejecución: tiempo, deseado y medido (grados)."""

    t: List[float] = field(default_factory=list)
    deseado: List[List[float]] = field(default_factory=list)
    medido: List[List[float]] = field(default_factory=list)

    def add(self, t: float, qd: Sequence[float], qm: Sequence[float]) -> None:
        self.t.append(t)
        self.deseado.append(list(qd))
        self.medido.append(list(qm))

    def arrays(self):
        return np.array(self.t), np.array(self.deseado), np.array(self.medido)

    def tcp(self, cual: str = 'medido') -> np.ndarray:
        """Trayectoria del TCP (m) calculada con cinemática directa."""
        Q = np.radians(np.array(self.medido if cual == 'medido' else self.deseado))
        return np.array([fk_position(q) for q in Q]) if len(Q) else np.zeros((0, 3))

    def save_csv(self, path: Path) -> Path:
        t, qd, qm = self.arrays()
        with open(path, 'w', newline='', encoding='utf-8') as fh:
            w = csv.writer(fh)
            w.writerow(['t_s'] + [f'{j}_deseado_deg' for j in JOINTS]
                       + [f'{j}_medido_deg' for j in JOINTS])
            for i in range(len(t)):
                w.writerow([f'{t[i]:.4f}'] + [f'{v:.3f}' for v in qd[i]]
                           + [f'{v:.3f}' for v in qm[i]])
        return path


class PincherIO:
    """Cliente del robot. Crea su propio nodo y lo atiende en un hilo aparte."""

    def __init__(self, node_name: str = 'lab5_cliente', enforce_limits: bool = True,
                 use_offsets: bool = True) -> None:
        if not rclpy.ok():
            rclpy.init()
        self.node = Node(node_name)
        self.enforce_limits = enforce_limits
        self.reload_config(use_offsets)

        self._lock = threading.Lock()
        self._medido: Optional[np.ndarray] = None
        self._ultimo_comando: Optional[np.ndarray] = None

        self._pub = self.node.create_publisher(JointState, '/pincher/command', 10)
        self.node.create_subscription(JointState, '/joint_states', self._on_state, 20)
        self._stop_cli = self.node.create_client(Trigger, '/pincher/software_stop')

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    # ---------------------------------------------------------------- config
    def reload_config(self, use_offsets: bool = True) -> None:
        lim = config.load('limites.yaml')
        self.lower = np.array(lim['limite_inferior_deg'], dtype=float)
        self.upper = np.array(lim['limite_superior_deg'], dtype=float)
        self.safe_pose = np.array(lim['pose_segura_deg'], dtype=float)
        self.ref_pose = np.array(lim.get('pose_referencia_deg', lim['pose_segura_deg']), dtype=float)
        self.max_jump = float(lim.get('salto_maximo_deg', 8.0))
        self.speed = float(lim.get('velocidad_deg_s', 45.0))
        self.rate = float(lim.get('frecuencia_hz', 50.0))
        cal = config.load('calibracion.yaml')
        self.offsets = np.array(cal.get('offset_deg', [0.0] * 5), dtype=float)
        if not use_offsets:
            self.offsets = np.zeros(5)

    def log(self, text: str) -> None:
        self.node.get_logger().info(text)

    # ----------------------------------------------------------------- estado
    def _on_state(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        if all(j in pos for j in JOINTS):
            with self._lock:
                self._medido = np.degrees([pos[j] for j in JOINTS])

    def wait_for_state(self, timeout: float = 5.0) -> None:
        t0 = time.monotonic()
        while self._medido is None:
            if time.monotonic() - t0 > timeout:
                raise RuntimeError(
                    'No llega /joint_states. ¿Está corriendo '
                    '"ros2 launch pincher_control pincher_system.launch.py"?')
            time.sleep(0.05)

    def measured(self) -> np.ndarray:
        """Posición reportada por el controlador, en grados."""
        self.wait_for_state()
        with self._lock:
            return self._medido.copy()

    def settle(self, espera: float = 1.0, ventana: float = 0.5) -> np.ndarray:
        """Espera a que el robot se asiente y promedia la posición medida."""
        time.sleep(espera)
        muestras = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < ventana:
            muestras.append(self.measured())
            time.sleep(0.02)
        return np.mean(muestras, axis=0)

    def last_command(self) -> np.ndarray:
        if self._ultimo_comando is None:
            return self.measured()
        return self._ultimo_comando.copy()

    # ----------------------------------------------------------------- límites
    def violations(self, q_deg: Sequence[float]) -> List[str]:
        q = np.asarray(q_deg, dtype=float)
        out = []
        for i in range(5):
            if q[i] < self.lower[i] - 1e-6 or q[i] > self.upper[i] + 1e-6:
                out.append(f'{NOMBRES[i]} = {q[i]:.1f}° fuera de '
                           f'[{self.lower[i]:.1f}, {self.upper[i]:.1f}]')
        return out

    def clamp(self, q_deg: Sequence[float]) -> np.ndarray:
        return np.clip(np.asarray(q_deg, dtype=float), self.lower, self.upper)

    # ---------------------------------------------------------------- comandos
    def send(self, q_deg: Sequence[float], check_jump: bool = True) -> None:
        """Envía UNA pose. Rechaza valores fuera de límites o saltos grandes."""
        q = np.asarray(q_deg, dtype=float)
        if q.shape != (5,):
            raise ValueError('Se esperan 5 valores: base, hombro, codo, muñeca, pinza.')
        if self.enforce_limits:
            bad = self.violations(q)
            if bad:
                raise LimitError('; '.join(bad))
        if check_jump and self._ultimo_comando is not None:
            salto = float(np.max(np.abs(q - self._ultimo_comando)))
            if salto > self.max_jump:
                raise LimitError(f'Salto de {salto:.1f}° sin interpolar (máximo '
                                 f'{self.max_jump:.1f}°). Usa move_to().')
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = list(JOINTS)
        msg.position = [math.radians(v) for v in (q + self.offsets)]
        self._pub.publish(msg)
        self._ultimo_comando = q.copy()

    def run(self, t: np.ndarray, Q: np.ndarray, stop: Optional[threading.Event] = None,
            log: Optional[Log] = None, t_offset: float = 0.0, callback=None) -> Log:
        """Ejecuta una trayectoria (t en s, Q en grados) en tiempo real.

        callback(i, q_deseado, q_medido) se llama después de cada punto.
        """
        log = log if log is not None else Log()
        if self.enforce_limits:
            for i in range(len(Q)):
                bad = self.violations(Q[i])
                if bad:
                    raise LimitError(f'Punto {i} (t={t[i]:.2f} s): ' + '; '.join(bad))
        t0 = time.monotonic()
        for i in range(len(t)):
            if stop is not None and stop.is_set():
                break
            espera = t0 + t[i] - time.monotonic()
            if espera > 0:
                time.sleep(espera)
            self.send(Q[i])
            medido = self.measured()
            log.add(t_offset + time.monotonic() - t0, Q[i], medido)
            if callback is not None:
                callback(i, Q[i], medido)
        return log

    def default_duration(self, q0, qf) -> float:
        delta = float(np.max(np.abs(np.asarray(qf) - np.asarray(q0))))
        return max(1.0, delta / self.speed)

    def move_to(self, q_deg: Sequence[float], T: Optional[float] = None,
                metodo: str = 'quintica', stop: Optional[threading.Event] = None,
                log: Optional[Log] = None, t_offset: float = 0.0) -> Log:
        """Movimiento interpolado desde el último comando hasta q_deg."""
        q0 = self.last_command()
        qf = np.asarray(q_deg, dtype=float)
        if self.enforce_limits:
            bad = self.violations(qf)
            if bad:
                raise LimitError('; '.join(bad))
        T = T if T is not None else self.default_duration(q0, qf)
        t, Q, _, _ = tr.interpolate(q0, qf, T, metodo, self.rate)
        return self.run(t, Q, stop=stop, log=log, t_offset=t_offset)

    def go_safe(self, T: Optional[float] = None) -> None:
        self.log('Moviendo a la pose segura...')
        self.move_to(self.safe_pose, T)
        self.settle(0.5, 0.2)

    def software_stop(self) -> None:
        if self._stop_cli.wait_for_service(timeout_sec=0.5):
            self._stop_cli.call_async(Trigger.Request())

    def shutdown(self) -> None:
        self._executor.shutdown()
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def parse_q(text: str) -> np.ndarray:
    """Convierte '25, 25, 20, -20, 0' o '25 25 20 -20 0' en un arreglo."""
    vals = [float(v) for v in text.replace(',', ' ').split()]
    if len(vals) != 5:
        raise ValueError('Escribe 5 valores: base hombro codo muñeca pinza (grados).')
    return np.array(vals)

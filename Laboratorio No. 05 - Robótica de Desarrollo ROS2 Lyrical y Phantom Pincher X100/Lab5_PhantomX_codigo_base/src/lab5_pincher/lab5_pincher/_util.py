"""Utilidades comunes de los programas de cada actividad."""

from __future__ import annotations

import sys
import traceback
from typing import Callable

import numpy as np

from lab5_pincher.config import JOINTS, NOMBRES
from lab5_pincher.robot_io import LimitError, PincherIO


def fmt(q, dec: int = 1) -> str:
    return '[' + ', '.join(f'{v:.{dec}f}' for v in np.asarray(q)) + ']'


def joint_index(text: str) -> int:
    """Acepta 1-5, el nombre en español o el nombre ROS de la articulación."""
    t = text.strip().lower()
    if t.isdigit() and 1 <= int(t) <= 5:
        return int(t) - 1
    for i, (a, b) in enumerate(zip(NOMBRES, JOINTS)):
        if t in (a.lower(), b, a.lower().replace('ñ', 'n')):
            return i
    raise ValueError(f'Articulación desconocida: {text}. Usa 1-5 o {NOMBRES}.')


def confirm(pregunta: str) -> bool:
    return input(f'{pregunta} [s/N]: ').strip().lower() in ('s', 'si', 'sí', 'y', 'yes')


def tabla_md(encabezado, filas) -> str:
    """Tabla en Markdown, lista para pegar en el README del repositorio."""
    lines = ['| ' + ' | '.join(encabezado) + ' |',
             '|' + '---|' * len(encabezado)]
    lines += ['| ' + ' | '.join(str(c) for c in fila) + ' |' for fila in filas]
    return '\n'.join(lines)


def run_main(body: Callable[[PincherIO], None], node_name: str, **io_kwargs) -> None:
    """Crea el cliente, ejecuta la actividad y cierra limpio con Ctrl+C."""
    io = PincherIO(node_name, **io_kwargs)
    try:
        io.wait_for_state(10.0)
        body(io)
    except KeyboardInterrupt:
        print('\nInterrumpido por el usuario: el robot se queda en el último comando.')
    except LimitError as exc:
        print(f'\nComando rechazado por seguridad: {exc}')
    except Exception:  # noqa: BLE001 - mostrar cualquier error al estudiante
        traceback.print_exc()
        sys.exit(1)
    finally:
        io.shutdown()

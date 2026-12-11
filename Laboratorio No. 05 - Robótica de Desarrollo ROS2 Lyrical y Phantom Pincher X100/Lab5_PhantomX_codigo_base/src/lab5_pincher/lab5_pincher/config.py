"""Archivos de configuración y carpeta de datos del laboratorio.

Todo lo que cambia durante el laboratorio (límites, calibración, poses,
coreografía y resultados) vive en una carpeta de datos fuera del workspace:
por defecto ~/lab5_datos, o la ruta de la variable de entorno LAB5_DATOS.
La primera vez se copian ahí las plantillas que trae el paquete.
"""

from __future__ import annotations

import datetime as _dt
import os
from pathlib import Path
import shutil
from typing import Any, Dict

import yaml

JOINTS = ['waist', 'shoulder', 'elbow', 'wrist', 'gripper']
NOMBRES = ['Base', 'Hombro', 'Codo', 'Muñeca', 'Pinza']
PLANTILLAS = ['limites.yaml', 'calibracion.yaml', 'poses.yaml', 'coreografia.yaml']


def _share_config_dir() -> Path:
    """Carpeta config del paquete instalado (o del código fuente)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('lab5_pincher')) / 'config'
    except Exception:  # sin ROS o sin instalar: se usa la carpeta del código
        return Path(__file__).resolve().parent.parent / 'config'


def data_dir() -> Path:
    path = Path(os.environ.get('LAB5_DATOS', Path.home() / 'lab5_datos')).expanduser()
    path.mkdir(parents=True, exist_ok=True)
    src = _share_config_dir()
    for name in PLANTILLAS:
        dst = path / name
        if not dst.exists() and (src / name).exists():
            shutil.copy(src / name, dst)
    return path


def load(name: str) -> Dict[str, Any]:
    with open(data_dir() / name, 'r', encoding='utf-8') as fh:
        return yaml.safe_load(fh) or {}


def save(name: str, data: Dict[str, Any], header: str = '') -> Path:
    path = data_dir() / name
    with open(path, 'w', encoding='utf-8') as fh:
        if header:
            fh.write(''.join(f'# {line}\n' for line in header.splitlines()))
        yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)
    return path


def results_dir(actividad: str) -> Path:
    stamp = _dt.datetime.now().strftime('%Y%m%d_%H%M%S')
    path = data_dir() / 'resultados' / f'{actividad}_{stamp}'
    path.mkdir(parents=True, exist_ok=True)
    return path

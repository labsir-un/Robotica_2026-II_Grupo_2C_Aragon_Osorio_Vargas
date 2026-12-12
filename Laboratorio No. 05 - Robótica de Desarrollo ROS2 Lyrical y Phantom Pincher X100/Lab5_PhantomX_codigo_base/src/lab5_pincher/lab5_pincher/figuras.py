"""Figuras y letras como trazos (listas de puntos 2D) para la Actividad 14.

Cada letra vive en una caja de 0.6 de ancho por 1 de alto (u a la derecha,
v hacia arriba). Agrega o corrige letras en LETRAS si tus iniciales no están.
"""

from __future__ import annotations

import math
from typing import Dict, List, Tuple

Trazo = List[Tuple[float, float]]


def _arco(cx, cy, rx, ry, a0, a1, n=16) -> Trazo:
    return [(cx + rx * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
             cy + ry * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


LETRAS: Dict[str, List[Trazo]] = {
    'A': [[(0, 0), (0.3, 1), (0.6, 0)], [(0.12, 0.4), (0.48, 0.4)]],
    'B': [[(0, 0), (0, 1), (0.42, 1), (0.55, 0.88), (0.55, 0.62), (0.42, 0.5), (0, 0.5)],
          [(0.42, 0.5), (0.6, 0.38), (0.6, 0.12), (0.45, 0), (0, 0)]],
    'C': [_arco(0.3, 0.5, 0.3, 0.5, 50, 310)],
    'D': [[(0, 0), (0, 1), (0.35, 1), (0.55, 0.8), (0.6, 0.5), (0.55, 0.2), (0.35, 0), (0, 0)]],
    'E': [[(0.6, 1), (0, 1), (0, 0), (0.6, 0)], [(0, 0.5), (0.45, 0.5)]],
    'F': [[(0.6, 1), (0, 1), (0, 0)], [(0, 0.5), (0.45, 0.5)]],
    'G': [_arco(0.3, 0.5, 0.3, 0.5, 50, 330) + [(0.6, 0.45), (0.35, 0.45)]],
    'H': [[(0, 0), (0, 1)], [(0.6, 0), (0.6, 1)], [(0, 0.5), (0.6, 0.5)]],
    'I': [[(0.3, 0), (0.3, 1)], [(0.1, 1), (0.5, 1)], [(0.1, 0), (0.5, 0)]],
    'J': [[(0.1, 1), (0.6, 1)],
          [(0.45, 1), (0.45, 0.25), (0.4, 0.08), (0.3, 0), (0.15, 0.05), (0.05, 0.2)]],
    'K': [[(0, 0), (0, 1)], [(0.6, 1), (0, 0.4)], [(0.18, 0.55), (0.6, 0)]],
    'L': [[(0, 1), (0, 0), (0.6, 0)]],
    'M': [[(0, 0), (0, 1), (0.3, 0.5), (0.6, 1), (0.6, 0)]],
    'N': [[(0, 0), (0, 1), (0.6, 0), (0.6, 1)]],
    'O': [_arco(0.3, 0.5, 0.3, 0.5, 90, 450, 24)],
    'P': [[(0, 0), (0, 1), (0.45, 1), (0.6, 0.88), (0.6, 0.62), (0.45, 0.5), (0, 0.5)]],
    'Q': [_arco(0.3, 0.5, 0.3, 0.5, 90, 450, 24), [(0.4, 0.2), (0.65, -0.05)]],
    'R': [[(0, 0), (0, 1), (0.45, 1), (0.6, 0.88), (0.6, 0.62), (0.45, 0.5), (0, 0.5)],
          [(0.25, 0.5), (0.6, 0)]],
    'S': [[(0.6, 0.9), (0.45, 1), (0.15, 1), (0, 0.85), (0, 0.65), (0.15, 0.52), (0.45, 0.48),
           (0.6, 0.35), (0.6, 0.15), (0.45, 0), (0.15, 0), (0, 0.1)]],
    'T': [[(0, 1), (0.6, 1)], [(0.3, 1), (0.3, 0)]],
    'U': [[(0, 1), (0, 0.2), (0.1, 0.03), (0.3, 0), (0.5, 0.03), (0.6, 0.2), (0.6, 1)]],
    'V': [[(0, 1), (0.3, 0), (0.6, 1)]],
    'W': [[(0, 1), (0.15, 0), (0.3, 0.6), (0.45, 0), (0.6, 1)]],
    'X': [[(0, 0), (0.6, 1)], [(0, 1), (0.6, 0)]],
    'Y': [[(0, 1), (0.3, 0.5), (0.6, 1)], [(0.3, 0.5), (0.3, 0)]],
    'Z': [[(0, 1), (0.6, 1), (0, 0), (0.6, 0)]],
}


def figura(nombre: str, texto: str = '', n_circulo: int = 36) -> List[Trazo]:
    """Trazos centrados en (0, 0) con tamaño característico 1."""
    if nombre == 'triangulo':
        h = math.sqrt(3) / 2
        return [[(-0.5, -h / 3), (0.5, -h / 3), (0.0, 2 * h / 3), (-0.5, -h / 3)]]
    if nombre == 'cuadrado':
        return [[(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5), (-0.5, -0.5)]]
    if nombre == 'circulo':
        return [[(0.5 * math.cos(2 * math.pi * k / n_circulo),
                  0.5 * math.sin(2 * math.pi * k / n_circulo)) for k in range(n_circulo + 1)]]
    if nombre == 'iniciales':
        texto = texto.upper().replace(' ', '')
        faltan = [c for c in texto if c not in LETRAS]
        if not texto or faltan:
            raise ValueError(f'Letras no definidas: {faltan or "(vacío)"}. Agrégalas en LETRAS.')
        ancho, sep = 0.6, 0.25
        total = len(texto) * ancho + (len(texto) - 1) * sep
        trazos = []
        for k, c in enumerate(texto):
            u0 = k * (ancho + sep) - total / 2
            for tr in LETRAS[c]:
                trazos.append([(u0 + u, v - 0.5) for u, v in tr])
        return trazos
    raise ValueError(f'Figura desconocida: {nombre}')

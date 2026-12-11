"""Actividad 12. Cinemática inversa.

Recibe x, y, z [mm] y theta [°] (inclinación de la pinza respecto a la
horizontal, positiva hacia abajo: 0 = horizontal, 90 = apuntando al piso).
Muestra todas las soluciones (codo arriba/abajo, base al frente/atrás),
descarta las que violan límites, avisa si el punto no es alcanzable y ejecuta
la válida más cercana a la configuración actual.

    ros2 run lab5_pincher act12_ik              # interactivo
    ros2 run lab5_pincher act12_ik --prueba     # 5 puntos de prueba
"""

import argparse
import math

import numpy as np

from lab5_pincher._util import confirm, fmt, run_main, tabla_md
from lab5_pincher.kinematics import closest_solution, fk_position, ik

PUNTOS_PRUEBA = [          # x, y, z [mm], theta [°]
    (200, 0, 150, 0),
    (150, 100, 100, 30),
    (180, -80, 60, 60),
    (130, 0, 40, 90),
    (100, 150, 120, 45),
]


def resolver(io, x, y, z, theta, ejecutar=True, preguntar=True):
    lim = np.radians(np.column_stack([io.lower[:4], io.upper[:4]]))
    sols = ik(x / 1000, y / 1000, z / 1000, math.radians(theta), limits_rad=lim)
    print(f'\nObjetivo: x={x} y={y} z={z} mm, theta={theta}°')
    if not sols:
        print('  El punto NO es alcanzable con esta orientación.')
        return False
    filas = [[s.base, s.codo, fmt(np.degrees(s.q)), 'sí' if s.dentro_limites else 'no',
              s.motivo or '-'] for s in sols]
    print(tabla_md(['Base', 'Codo', 'q1..q4 [°]', 'Dentro de límites', 'Motivo'], filas))
    actual = io.measured()
    mejor = closest_solution(sols, np.radians(actual[:4]))
    if mejor is None:
        print('  Todas las soluciones violan los límites: no se ejecuta.')
        return False
    q = np.append(np.degrees(mejor.q), actual[4])
    print(f'  Elegida: base {mejor.base}, codo {mejor.codo} -> {fmt(q)}')
    if ejecutar and (not preguntar or confirm('  ¿Ejecutar?')):
        io.move_to(q)
        med = io.settle(0.8, 0.3)
        p = fk_position(np.radians(med)) * 1000
        print(f'  TCP alcanzado {fmt(p)} mm | error {np.linalg.norm(p - [x, y, z]):.1f} mm')
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--prueba', action='store_true')
    args = ap.parse_args()

    def body(io):
        io.go_safe()
        if args.prueba:
            for p in PUNTOS_PRUEBA:
                resolver(io, *p, preguntar=False)
        else:
            print('Escribe: x y z theta   (mm y grados)   | q = salir')
            while True:
                txt = input('> ').strip()
                if txt in ('q', 'salir'):
                    break
                try:
                    x, y, z, th = [float(v) for v in txt.replace(',', ' ').split()]
                except ValueError:
                    print('  Formato: 150 0 100 45')
                    continue
                resolver(io, x, y, z, th)
        io.go_safe()

    run_main(body, 'lab5_act12')


if __name__ == '__main__':
    main()

"""Actividad 2. Mueve cada articulación un poco para identificarla.

Por cada articulación: va +15° desde la referencia, espera y vuelve. Observa
qué motor se mueve y hacia dónde gira en sentido positivo, y llena la tabla.
Los IDs DYNAMIXEL están en el parámetro dxl_ids del controlador:
    ros2 param get /pincher_controller dxl_ids
"""

import argparse

import numpy as np

from lab5_pincher._util import fmt, run_main, tabla_md
from lab5_pincher.config import JOINTS, NOMBRES


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--delta', type=float, default=15.0, help='grados a mover (defecto 15)')
    args = ap.parse_args()

    def body(io):
        io.move_to(io.ref_pose)
        filas = []
        for i in range(5):
            input(f'\nEnter para mover {NOMBRES[i]} ({JOINTS[i]}) +{args.delta:.0f}°...')
            q = io.ref_pose.copy()
            q[i] = np.clip(q[i] + args.delta, io.lower[i], io.upper[i])
            io.move_to(q, 1.5)
            medido = io.settle(0.8, 0.3)
            print(f'  medido: {fmt(medido)}')
            sentido = input('  ¿Hacia dónde giró? (ej. "antihorario visto desde arriba"): ')
            io.move_to(io.ref_pose, 1.5)
            filas.append([NOMBRES[i], f'(ver dxl_ids, posición {i + 1})',
                          f'{io.ref_pose[i]:.0f}°', sentido, ''])
        print('\nTabla para el informe (completa ID y función):\n')
        print(tabla_md(['Articulación', 'ID', 'Referencia', 'Sentido positivo', 'Función'],
                       filas))

    run_main(body, 'lab5_act02')


if __name__ == '__main__':
    main()

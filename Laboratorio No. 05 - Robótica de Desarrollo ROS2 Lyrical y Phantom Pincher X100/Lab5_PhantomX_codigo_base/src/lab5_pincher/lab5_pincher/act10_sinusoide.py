"""Actividad 10. Trayectoria sinusoidal de una articulación.

q(t) = q0 + A sin(2 pi f t). Hace cuatro pruebas (2 amplitudes x 2
frecuencias), grafica deseada vs medida y calcula error máximo y RMSE.
"""

import argparse
import itertools

import numpy as np

from lab5_pincher import config, plotting
from lab5_pincher._util import joint_index, run_main, tabla_md
from lab5_pincher.config import NOMBRES
from lab5_pincher import trajectories as tr


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--articulacion', default='1', help='1-5 o nombre (defecto: base)')
    ap.add_argument('--q0', type=float, default=None, help='centro [°] (defecto: referencia)')
    ap.add_argument('--amplitudes', type=float, nargs=2, default=[10.0, 25.0])
    ap.add_argument('--frecuencias', type=float, nargs=2, default=[0.2, 0.5])
    ap.add_argument('--ciclos', type=float, default=3.0)
    args = ap.parse_args()
    i = joint_index(args.articulacion)

    def body(io):
        out = config.results_dir('act10')
        q0 = io.ref_pose[i] if args.q0 is None else args.q0
        filas = []
        for A, f in itertools.product(args.amplitudes, args.frecuencias):
            if q0 - A < io.lower[i] or q0 + A > io.upper[i]:
                print(f'A={A}° se sale de los límites de {NOMBRES[i]}: se omite.')
                continue
            print(f'\n{NOMBRES[i]}: q0={q0}°, A={A}°, f={f} Hz')
            base = io.ref_pose.copy()
            base[i] = q0
            io.move_to(base)
            io.settle(0.5, 0.1)
            t, qi, _, _ = tr.sinusoid(q0, A, f, args.ciclos / f, io.rate)
            Q = np.repeat(base[None, :], len(t), axis=0)
            Q[:, i] = qi
            log = io.run(t, Q)
            tl, qd, qm = log.arrays()
            e = qd[:, i] - qm[:, i]
            emax, rmse = float(np.max(np.abs(e))), float(np.sqrt(np.mean(e ** 2)))
            nombre = f'A{A:g}_f{f:g}'
            log.save_csv(out / f'{nombre}.csv')
            plotting.deseado_vs_medido(tl, qd, qm, out / f'{nombre}.png',
                                       f'{NOMBRES[i]}: A={A:g}°, f={f:g} Hz', [i])
            filas.append([f'{A:g}', f'{f:g}', f'{emax:.2f}', f'{rmse:.2f}'])
            print(f'  error máx {emax:.2f}° | RMSE {rmse:.2f}°')
        io.move_to(io.ref_pose)
        tabla = tabla_md(['A [°]', 'f [Hz]', 'Error máx [°]', 'RMSE [°]'], filas)
        (out / 'tabla.md').write_text(tabla + '\n', encoding='utf-8')
        print('\n' + tabla + f'\n\nResultados en {out}')

    run_main(body, 'lab5_act10')


if __name__ == '__main__':
    main()

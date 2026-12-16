"""Actividad 9. Interpolación lineal, cúbica y quíntica.

Mueve el robot entre dos configuraciones alejadas A y B con cada método y la
misma duración. Grafica posición, velocidad y aceleración planeadas, y la
posición medida, para comparar la suavidad.
"""

import argparse

import numpy as np

from lab5_pincher import config, plotting
from lab5_pincher._util import fmt, run_main, tabla_md
from lab5_pincher.robot_io import parse_q
from lab5_pincher import trajectories as tr


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--A', default='-60 20 -20 20 0', help='configuración inicial [°]')
    ap.add_argument('--B', default='60 -20 40 -30 20', help='configuración final [°]')
    ap.add_argument('--T', type=float, default=3.0, help='duración [s]')
    args = ap.parse_args()
    A, B = parse_q(args.A), parse_q(args.B)

    def body(io):
        out = config.results_dir('act09')
        for nombre, q in (('A', A), ('B', B)):
            if io.violations(q):
                raise ValueError(f'{nombre} fuera de límites: ' + '; '.join(io.violations(q)))
        j = int(np.argmax(np.abs(B - A)))       # articulación con mayor recorrido
        planeado, filas = {}, []
        for metodo in ('lineal', 'cubica', 'quintica'):
            print(f'\n{metodo}: {fmt(A, 0)} -> {fmt(B, 0)}')
            io.move_to(A, max(args.T, io.default_duration(io.last_command(), A)))
            io.settle(0.8, 0.2)
            t, Q, Qd, Qdd = tr.interpolate(A, B, args.T, metodo, io.rate)
            log = io.run(t, Q)
            io.settle(0.5, 0.2)
            planeado[metodo] = {'t': t, 'q': Q, 'qd': Qd, 'qdd': Qdd}
            tl, qd, qm = log.arrays()
            log.save_csv(out / f'{metodo}.csv')
            plotting.deseado_vs_medido(tl, qd, qm, out / f'{metodo}_medido.png',
                                       f'Interpolación {metodo}: deseada vs medida')
            # Se agrega reposo antes y después: así aparece el salto de velocidad
            # de la interpolación lineal al arrancar y al frenar.
            dt = t[1] - t[0]
            reposo = 10
            tp = np.concatenate([t[0] - dt * np.arange(reposo, 0, -1), t,
                                 t[-1] + dt * np.arange(1, reposo + 1)])
            Qp = np.vstack([np.repeat(Q[:1], reposo, 0), Q, np.repeat(Q[-1:], reposo, 0)])
            s_plan = tr.smoothness(tp, Qp)
            s_med = tr.smoothness(tl, qm) if len(tl) > 3 else {'jerk_rms': float('nan')}
            filas.append([metodo, f'{s_plan["vel_max"]:.1f}', f'{s_plan["acc_max"]:.1f}',
                          f'{s_plan["jerk_rms"]:.0f}', f'{s_med["jerk_rms"]:.0f}'])
        io.go_safe()
        plotting.interpolacion(planeado, j, out / 'comparacion_metodos.png')
        tabla = tabla_md(['Método', 'Vel. máx [°/s]', 'Acel. máx [°/s²]',
                          'Jerk RMS planeado', 'Jerk RMS medido'], filas)
        (out / 'tabla.md').write_text(tabla + '\n', encoding='utf-8')
        print('\n' + tabla + f'\n\nResultados en {out}')

    run_main(body, 'lab5_act09')


if __name__ == '__main__':
    main()

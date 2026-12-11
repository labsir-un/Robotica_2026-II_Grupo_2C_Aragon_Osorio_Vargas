"""Actividad 8. Movimiento secuencial y comparación con el simultáneo.

Lleva el robot a una configuración de la Actividad 7 de dos formas, partiendo
siempre de la pose segura:
  1. simultáneo: las cinco articulaciones a la vez en T segundos;
  2. secuencial: base, hombro, codo, muñeca y pinza, una tras otra.
Compara tiempo de ejecución, recorrido del TCP (cinemática directa sobre la
posición medida) y suavidad (jerk del TCP).
"""

import argparse

import numpy as np

from lab5_pincher import config, plotting
from lab5_pincher._util import run_main, tabla_md
from lab5_pincher.act07_simultaneo import CONFIGS
from lab5_pincher.config import NOMBRES
from lab5_pincher.robot_io import Log
from lab5_pincher.trajectories import smoothness


def metricas(log: Log) -> dict:
    t = np.array(log.t)
    P = log.tcp('medido')
    largo = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1))) * 1000
    recta = float(np.linalg.norm(P[-1] - P[0])) * 1000
    s = smoothness(t, P * 1000)
    return {'tiempo': t[-1], 'largo': largo, 'recta': recta, 'jerk': s['jerk_rms'], 'P': P}


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', type=int, default=2, help='configuración 1-5 de la Actividad 7')
    ap.add_argument('--T', type=float, default=3.0, help='duración del movimiento simultáneo [s]')
    ap.add_argument('--Tj', type=float, default=1.5, help='duración de cada articulación [s]')
    args = ap.parse_args()

    def body(io):
        out = config.results_dir('act08')
        objetivo = np.array(CONFIGS[args.config - 1], dtype=float)
        if io.violations(objetivo):
            raise ValueError(f'La configuración {args.config} no es segura: '
                             + '; '.join(io.violations(objetivo)))

        print('Simultáneo...')
        io.go_safe()
        sim = Log()
        io.move_to(objetivo, args.T, log=sim)
        io.settle(0.5, 0.2)

        print('Secuencial...')
        io.go_safe()
        seq = Log()
        q = io.safe_pose.copy()
        for i in range(5):
            if abs(objetivo[i] - q[i]) < 1e-6:
                continue
            q[i] = objetivo[i]
            print(f'  {NOMBRES[i]}')
            io.move_to(q, args.Tj, log=seq, t_offset=seq.t[-1] if seq.t else 0.0)
        io.settle(0.5, 0.2)
        io.go_safe()

        ms, mq = metricas(sim), metricas(seq)
        sim.save_csv(out / 'simultaneo.csv')
        seq.save_csv(out / 'secuencial.csv')
        for nombre, log in (('simultaneo', sim), ('secuencial', seq)):
            t, qd, qm = log.arrays()
            plotting.deseado_vs_medido(t, qd, qm, out / f'{nombre}.png',
                                       f'Actividad 8: {nombre}')
        plotting.tcp_3d({'simultáneo': ms['P'], 'secuencial': mq['P']},
                        out / 'tcp_comparacion.png', 'Recorrido del TCP')
        tabla = tabla_md(
            ['Métrica', 'Simultáneo', 'Secuencial'],
            [['Tiempo de ejecución [s]', f'{ms["tiempo"]:.2f}', f'{mq["tiempo"]:.2f}'],
             ['Largo del recorrido del TCP [mm]', f'{ms["largo"]:.1f}', f'{mq["largo"]:.1f}'],
             ['Distancia en línea recta [mm]', f'{ms["recta"]:.1f}', f'{mq["recta"]:.1f}'],
             ['Jerk RMS del TCP [mm/s³]', f'{ms["jerk"]:.0f}', f'{mq["jerk"]:.0f}']])
        (out / 'tabla.md').write_text(tabla + '\n', encoding='utf-8')
        print('\n' + tabla + f'\n\nResultados en {out}')

    run_main(body, 'lab5_act08')


if __name__ == '__main__':
    main()

"""Actividad 7. Movimiento simultáneo de todas las articulaciones.

Ejecuta las cinco configuraciones de la guía (grados: base, hombro, codo,
muñeca, pinza). Todas las articulaciones arrancan y llegan a la vez porque se
usa la misma trayectoria quíntica de duración T para las cinco.

Si una configuración se sale de los límites seguros no se ejecuta; con
--ajustar se recorta al límite y se reporta el cambio para justificarlo.
"""

import argparse
import json

import numpy as np

from lab5_pincher import config, plotting
from lab5_pincher._util import fmt, run_main, tabla_md
from lab5_pincher.kinematics import fk_position
from lab5_pincher.robot_io import Log

CONFIGS = [
    [0, 0, 0, 0, 0],
    [25, 25, 20, -20, 0],
    [-35, 35, -30, 30, 0],
    [85, -20, 55, 25, 0],
    [80, -35, 55, -45, 0],
]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--T', type=float, default=3.0, help='duración de cada movimiento [s]')
    ap.add_argument('--ajustar', action='store_true', help='recortar configuraciones inseguras')
    args = ap.parse_args()

    def body(io):
        out = config.results_dir('act07')
        io.go_safe()
        filas, resumen, log_total = [], [], Log()
        for k, c in enumerate(CONFIGS, start=1):
            q = np.array(c, dtype=float)
            problemas = io.violations(q)
            nota = ''
            if problemas:
                print(f'\nConfiguración {k} {fmt(q, 0)} NO es segura: {"; ".join(problemas)}')
                if not args.ajustar:
                    print('  Se omite. Usa --ajustar para recortarla al límite.')
                    filas.append([k, fmt(c, 0), 'omitida', '; '.join(problemas), '', ''])
                    continue
                q = io.clamp(q)
                nota = 'recortada: ' + '; '.join(problemas)
                print(f'  Ajustada a {fmt(q)}')
            print(f'\nConfiguración {k}: {fmt(q, 0)}')
            log = Log()
            io.move_to(q, args.T, log=log)
            medido = io.settle(0.8, 0.3)
            tcp = fk_position(np.radians(medido)) * 1000
            print(f'  medido {fmt(medido)} | TCP [mm] {fmt(tcp)}')
            log.save_csv(out / f'config_{k}.csv')
            t0 = log_total.t[-1] if log_total.t else 0.0
            for t, d, m in zip(log.t, log.deseado, log.medido):
                log_total.add(t0 + t, d, m)
            filas.append([k, fmt(c, 0), fmt(q, 0), nota or '-', fmt(medido), fmt(tcp)])
            resumen.append({'config': k, 'q_deg': q.tolist(), 'T_s': args.T,
                            'duracion_real_s': log.t[-1]})
        io.go_safe()
        t, qd, qm = log_total.arrays()
        if len(t):
            plotting.deseado_vs_medido(t, qd, qm, out / 'simultaneo.png',
                                       'Actividad 7: movimiento simultáneo')
        tabla = tabla_md(['#', 'Pedida [°]', 'Ejecutada [°]', 'Nota', 'Medida [°]',
                          'TCP medido [mm]'], filas)
        (out / 'tabla.md').write_text(tabla + '\n', encoding='utf-8')
        (out / 'resumen.json').write_text(json.dumps(resumen, indent=2), encoding='utf-8')
        print('\n' + tabla + f'\n\nResultados en {out}')

    run_main(body, 'lab5_act07')


if __name__ == '__main__':
    main()

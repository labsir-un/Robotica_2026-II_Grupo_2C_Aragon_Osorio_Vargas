"""Actividad 4. Movimiento individual de articulaciones.

Modo interactivo (por defecto): eliges articulación y ángulo.
Modo --auto: cada articulación visita tres posiciones dentro de sus límites
y vuelve a la referencia; guarda CSV y gráfica para el informe.
"""

import argparse


from lab5_pincher import config, plotting
from lab5_pincher._util import fmt, joint_index, run_main
from lab5_pincher.config import NOMBRES
from lab5_pincher.robot_io import LimitError, Log


def interactivo(io):
    print('Escribe: <articulación> <ángulo°>  (ej. "2 30" o "codo -20")')
    print('         r = volver a la referencia | q = salir')
    while True:
        txt = input('> ').strip()
        if txt in ('q', 'salir'):
            break
        if txt == 'r':
            io.move_to(io.ref_pose)
            continue
        try:
            nombre, ang = txt.rsplit(maxsplit=1)
            i = joint_index(nombre)
            q = io.last_command()
            q[i] = float(ang)
            io.move_to(q)
            print(f'  {NOMBRES[i]} -> {float(ang):.1f}° | medido {fmt(io.settle(0.5, 0.2))}')
        except (ValueError, LimitError) as exc:
            print(f'  {exc}')
    io.move_to(io.ref_pose)


def automatico(io, T: float):
    out = config.results_dir('act04')
    log = Log()
    io.move_to(io.ref_pose)
    for i in range(5):
        lo, hi, ref = io.lower[i], io.upper[i], io.ref_pose[i]
        objetivos = [ref + 0.5 * (lo - ref), ref + 0.5 * (hi - ref), ref + 0.8 * (hi - ref)]
        print(f'\n{NOMBRES[i]}: posiciones {fmt(objetivos)}')
        for obj in objetivos:
            q = io.ref_pose.copy()
            q[i] = obj
            io.move_to(q, T, log=log, t_offset=log.t[-1] if log.t else 0.0)
            print(f'  objetivo {obj:6.1f}° | medido {io.settle(0.5, 0.2)[i]:6.1f}°')
        io.move_to(io.ref_pose, T, log=log, t_offset=log.t[-1])
    t, qd, qm = log.arrays()
    log.save_csv(out / 'movimiento_individual.csv')
    plotting.deseado_vs_medido(t, qd, qm, out / 'movimiento_individual.png',
                               'Actividad 4: movimiento individual')
    print(f'\nResultados en {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--auto', action='store_true', help='secuencia automática de 3 posiciones')
    ap.add_argument('--T', type=float, default=2.0, help='duración de cada movimiento [s]')
    args = ap.parse_args()
    run_main(lambda io: automatico(io, args.T) if args.auto else interactivo(io), 'lab5_act04')


if __name__ == '__main__':
    main()

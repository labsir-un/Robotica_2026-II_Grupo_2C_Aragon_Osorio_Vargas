"""Actividad 5. Calibración de cero y error articular.

Para cada articulación envía 5 posiciones repartidas en su rango seguro,
registra deseada y medida, y calcula e = q_deseado - q_medido:
error máximo, error promedio y desplazamiento de cero (offset).

    ros2 run lab5_pincher act05_calibracion              # mide, sin corregir
    ros2 run lab5_pincher act05_calibracion --guardar    # escribe los offsets
    ros2 run lab5_pincher act05_calibracion --verificar  # repite usando los offsets

Hazlo con el robot real (use_hardware:=true): en modo simulado el valor
medido es igual al enviado y el error siempre da cero.
"""

import argparse
import csv

import numpy as np

from lab5_pincher import config, plotting
from lab5_pincher._util import joint_index, run_main, tabla_md
from lab5_pincher.config import JOINTS, NOMBRES


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--articulaciones', nargs='*', default=['1', '2', '3', '4', '5'])
    ap.add_argument('--puntos', type=int, default=5)
    ap.add_argument('--fraccion', type=float, default=0.8,
                    help='fracción del rango seguro a recorrer (defecto 0.8)')
    ap.add_argument('--T', type=float, default=2.0, help='duración de cada movimiento [s] (defecto 2)')
    ap.add_argument('--guardar', action='store_true', help='escribir offsets en calibracion.yaml')
    ap.add_argument('--verificar', action='store_true', help='medir con la corrección aplicada')
    args = ap.parse_args()
    idx = [joint_index(a) for a in args.articulaciones]

    def body(io):
        out = config.results_dir('act05_verificacion' if args.verificar else 'act05')
        datos, filas = {}, []
        io.move_to(io.ref_pose)
        for i in idx:
            ref, lo, hi = io.ref_pose[i], io.lower[i], io.upper[i]
            objetivos = np.linspace(ref + args.fraccion * (lo - ref),
                                    ref + args.fraccion * (hi - ref), args.puntos)
            medidos = []
            print(f'\n{NOMBRES[i]}')
            for obj in objetivos:
                q = io.ref_pose.copy()
                q[i] = obj
                io.move_to(q, args.T)
                m = io.settle(1.5, 0.5)[i]
                medidos.append(m)
                print(f'  deseado {obj:7.2f}°  medido {m:7.2f}°  error {obj - m:+6.2f}°')
            io.move_to(io.ref_pose, args.T)
            d, m = np.array(objetivos), np.array(medidos)
            e = d - m
            pendiente, corte = np.polyfit(d, m, 1)
            datos[i] = {'deseado': d, 'medido': m, 'error': e,
                        'max': float(np.max(np.abs(e))), 'prom': float(np.mean(e)),
                        'prom_abs': float(np.mean(np.abs(e))), 'offset': float(np.mean(e)),
                        'pendiente': float(pendiente)}
            filas.append([NOMBRES[i], f'{datos[i]["max"]:.2f}', f'{datos[i]["prom"]:+.2f}',
                          f'{datos[i]["prom_abs"]:.2f}', f'{datos[i]["offset"]:+.2f}',
                          f'{pendiente:.3f}'])

        with open(out / 'calibracion.csv', 'w', newline='', encoding='utf-8') as fh:
            w = csv.writer(fh)
            w.writerow(['articulacion', 'deseado_deg', 'medido_deg', 'error_deg'])
            for i, d in datos.items():
                for a, b, c in zip(d['deseado'], d['medido'], d['error']):
                    w.writerow([JOINTS[i], f'{a:.3f}', f'{b:.3f}', f'{c:.3f}'])
        plotting.calibracion(datos, out / 'calibracion.png')
        tabla = tabla_md(['Articulación', 'Error máx [°]', 'Error prom [°]',
                          'Error abs prom [°]', 'Offset de cero [°]', 'Pendiente medida/deseada'],
                         filas)
        (out / 'tabla.md').write_text(tabla + '\n', encoding='utf-8')
        print('\n' + tabla + f'\n\nResultados en {out}')

        if args.guardar and not args.verificar:
            cal = config.load('calibracion.yaml')
            offs = list(cal.get('offset_deg', [0.0] * 5))
            for i, d in datos.items():
                offs[i] = round(d['offset'], 3)
            cal['offset_deg'] = offs
            path = config.save('calibracion.yaml', cal,
                               'Corrección de cero (Actividad 5): q_comando = q_deseado + offset')
            print(f'Offsets guardados en {path}. Corre con --verificar para comprobarlos.')

    # Para medir el error real se desactiva la corrección, salvo al verificar.
    run_main(body, 'lab5_act05', use_offsets=args.verificar)


if __name__ == '__main__':
    main()

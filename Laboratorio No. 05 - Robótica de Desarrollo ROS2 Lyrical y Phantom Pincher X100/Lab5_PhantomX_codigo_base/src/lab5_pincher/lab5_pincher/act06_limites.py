"""Actividad 6. Determinación experimental de límites seguros.

Mueves una articulación en pasos pequeños hasta acercarte (SIN tocar) al tope
mecánico y marcas el valor. Al final se resta un margen y se escriben los
límites en limites.yaml; desde ahí todos los programas rechazan valores fuera
de ellos.

Comandos:  +  /  -        un paso en sentido positivo / negativo
           paso <grados>  cambia el tamaño del paso (defecto 2°)
           inf / sup      marca la posición actual como límite inferior / superior
           sig            siguiente articulación
           q              terminar y guardar
"""

import argparse

import numpy as np

from lab5_pincher import config
from lab5_pincher._util import confirm, run_main, tabla_md
from lab5_pincher.config import NOMBRES

# Límites del modelo URDF del curso: nunca se pasan durante la exploración.
DUROS = np.array([[-150, 150], [-150, 150], [-150, 150], [-150, 150], [-150, 150]], dtype=float)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--margen', type=float, default=5.0, help='margen de seguridad [°]')
    args = ap.parse_args()

    def body(io):
        print(__doc__)
        print('ACÉRCATE DESPACIO. Si un motor suena forzado, retrocede de inmediato.\n')
        io.move_to(io.safe_pose)
        encontrados = np.column_stack([io.lower, io.upper]).astype(float)
        paso = 2.0
        for i in range(5):
            print(f'\n=== {NOMBRES[i]} === (actual: inf {encontrados[i, 0]:.1f}°, '
                  f'sup {encontrados[i, 1]:.1f}°)')
            q = io.safe_pose.copy()
            io.move_to(q)
            while True:
                cmd = input(f'[{NOMBRES[i]} {q[i]:6.1f}°] > ').strip().lower()
                if cmd in ('+', '-'):
                    nuevo = q[i] + (paso if cmd == '+' else -paso)
                    if not DUROS[i, 0] <= nuevo <= DUROS[i, 1]:
                        print('  Límite del modelo alcanzado.')
                        continue
                    q[i] = nuevo
                    io.move_to(q, max(0.4, paso / 20.0))
                    print(f'  medido {io.settle(0.3, 0.1)[i]:.1f}°')
                elif cmd.startswith('paso'):
                    paso = abs(float(cmd.split()[1]))
                elif cmd == 'inf':
                    encontrados[i, 0] = q[i]
                    print(f'  límite inferior encontrado: {q[i]:.1f}°')
                elif cmd == 'sup':
                    encontrados[i, 1] = q[i]
                    print(f'  límite superior encontrado: {q[i]:.1f}°')
                elif cmd == 'sig':
                    break
                elif cmd == 'q':
                    io.move_to(io.safe_pose)
                    return guardar(io, encontrados, args.margen)
                else:
                    print('  Comandos: + - paso <n> inf sup sig q')
            io.move_to(io.safe_pose)
        guardar(io, encontrados, args.margen)

    # Durante la exploración se usan los límites del modelo, no los provisionales.
    run_main(body, 'lab5_act06', enforce_limits=False)


def guardar(io, encontrados, margen):
    seguros = encontrados + np.array([margen, -margen])
    malos = [NOMBRES[i] for i in range(5) if seguros[i, 0] >= seguros[i, 1]]
    if malos:
        print(f'Rango inválido después del margen en {malos}: revisa inf/sup o reduce --margen.')
        return
    filas = [[NOMBRES[i], f'{seguros[i, 0]:.1f}°', f'{seguros[i, 1]:.1f}°', f'{margen:.1f}°']
             for i in range(5)]
    tabla = tabla_md(['Articulación', 'Límite inferior', 'Límite superior',
                      'Margen de seguridad'], filas)
    print('\n' + tabla)
    if confirm('\n¿Guardar estos límites en limites.yaml?'):
        lim = config.load('limites.yaml')
        lim['limite_inferior_deg'] = [round(float(v), 1) for v in seguros[:, 0]]
        lim['limite_superior_deg'] = [round(float(v), 1) for v in seguros[:, 1]]
        lim['margen_deg'] = [float(margen)] * 5
        path = config.save('limites.yaml', lim, 'Límites seguros medidos en la Actividad 6 [grados]')
        out = config.results_dir('act06')
        (out / 'tabla_limites.md').write_text(tabla + '\n', encoding='utf-8')
        print(f'Guardado en {path}')


if __name__ == '__main__':
    main()

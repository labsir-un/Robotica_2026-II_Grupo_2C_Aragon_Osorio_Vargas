"""Actividad 14. Trazado de una figura con puntos cartesianos + IK.

    ros2 run lab5_pincher act14_trazado --figura cuadrado
    ros2 run lab5_pincher act14_trazado --figura circulo --tamano 50
    ros2 run lab5_pincher act14_trazado --figura iniciales --texto JC
    ros2 run lab5_pincher act14_trazado --figura triangulo --solo-plan   # valida sin mover

Trazado virtual: en RViz agrega un display "Marker" con el tópico /lab5/trazo
(línea roja = lo que dibujó el robot, gris = plan). Con marcador real, mide el
largo extra de la punta y pásalo con --herramienta (mm).
"""

import argparse
import time

import numpy as np
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker

from lab5_pincher import config, plotting
from lab5_pincher._util import run_main
from lab5_pincher.figuras import figura
from lab5_pincher.kinematics import Robot, fk_position
from lab5_pincher.trazado import Plano, a_3d, recorrido, resolver, tiempos


def marcador(io, ident, puntos, color, ancho=0.003):
    m = Marker()
    # La FK usa la mesa como origen; en el modelo del KIT el hombro está 54 mm sobre
    # arm_base_link y en el robot real 127 mm sobre la mesa: se baja la línea 73 mm
    # para que el trazo quede a la altura correcta respecto al hombro.
    m.header.frame_id = 'phantomx_pincher_arm_base_link'
    m.header.stamp = io.node.get_clock().now().to_msg()
    m.ns, m.id, m.type, m.action = 'lab5', ident, Marker.LINE_LIST, Marker.ADD
    m.scale.x = ancho
    m.color.r, m.color.g, m.color.b, m.color.a = color
    m.pose.orientation.w = 1.0
    m.pose.position.z = -(0.127 - 0.054)
    m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in puntos]
    return m


def pares_abajo(P, pluma):
    """Segmentos con la pluma abajo, como pares para LINE_LIST."""
    out = []
    for k in range(1, len(P)):
        if pluma[k] and pluma[k - 1]:
            out += [P[k - 1], P[k]]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--figura', choices=['triangulo', 'cuadrado', 'circulo', 'iniciales'],
                    default='cuadrado')
    ap.add_argument('--texto', default='', help='iniciales, ej. JC')
    ap.add_argument('--centro', type=float, nargs=2, default=[180.0, 0.0], help='x y [mm]')
    ap.add_argument('--tamano', type=float, default=60.0, help='[mm]')
    ap.add_argument('--z', type=float, default=150.0, help='altura del plano de dibujo [mm]')
    ap.add_argument('--theta', type=float, default=60.0, help='inclinación de la herramienta [°]')
    ap.add_argument('--herramienta', type=float, default=0.0,
                    help='largo extra de la punta más allá del TCP [mm]')
    ap.add_argument('--velocidad', type=float, default=10.0, help='velocidad de trazo [mm/s]')
    ap.add_argument('--levantar', type=float, default=20.0, help='altura de la pluma arriba [mm]')
    ap.add_argument('--rotacion', type=float, default=0.0, help='girar la figura [°]')
    ap.add_argument('--solo-plan', action='store_true', help='planear y graficar sin mover')
    args = ap.parse_args()

    plano = Plano(tuple(args.centro), args.tamano, args.z, args.levantar, args.rotacion,
                  args.theta)
    robot = Robot(tool_extra=args.herramienta / 1000)
    trazos = a_3d(figura(args.figura, args.texto), plano)
    P, pluma = recorrido(trazos, plano)

    def body(io):
        out = config.results_dir('act14')
        limites = np.column_stack([io.lower, io.upper])
        actual = io.measured()
        Q4 = resolver(P, args.theta, robot, limites, actual)
        t = tiempos(P, args.velocidad)
        Q = np.column_stack([Q4, np.full(len(Q4), actual[4])])
        print(f'Plan: {len(P)} puntos, {t[-1]:.1f} s. Todos alcanzables y dentro de límites.')
        plotting.tcp_3d({'plan': P}, out / 'plan.png', f'Plan: {args.figura}')

        pub = io.node.create_publisher(Marker, '/lab5/trazo', 10)
        plan_m = marcador(io, 0, pares_abajo(P, pluma), (0.6, 0.6, 0.6, 0.6), 0.002)
        for _ in range(5):          # RViz tarda en suscribirse: se repite unas veces
            pub.publish(plan_m)
            time.sleep(0.3)
        if args.solo_plan:
            print(f'Solo plan. Gráfica en {out}')
            return

        io.move_to(Q[0], 6.0)
        dibujado = []

        def cada_paso(i, qd, qm):
            dibujado.append(fk_position(np.radians(qm), robot))
            if i % 5 == 0 or i == len(Q) - 1:
                pub.publish(plan_m)
                pub.publish(marcador(io, 1, pares_abajo(np.array(dibujado), pluma[:len(dibujado)]),
                                     (0.9, 0.1, 0.1, 1.0)))

        log = io.run(t, Q, callback=cada_paso)
        io.settle(0.5, 0.2)
        io.go_safe(6.0)
        log.save_csv(out / 'trazado.csv')
        real = np.array(dibujado)
        plotting.tcp_3d({'plan': P, 'medido': real}, out / 'trazado.png',
                        f'Trazado: {args.figura}')
        err = np.linalg.norm(real - P[:len(real)], axis=1) * 1000
        print(f'Error de seguimiento: máx {err.max():.1f} mm, prom {err.mean():.1f} mm. '
              f'Resultados en {out}')

    run_main(body, 'lab5_act14')


if __name__ == '__main__':
    main()

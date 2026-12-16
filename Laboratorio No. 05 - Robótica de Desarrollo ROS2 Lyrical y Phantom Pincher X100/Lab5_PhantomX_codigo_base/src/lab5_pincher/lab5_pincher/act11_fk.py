"""Actividad 11. Cinemática directa con parámetros Denavit-Hartenberg.

    ros2 run lab5_pincher act11_fk 25 25 20 -20        # una configuración (grados)
    ros2 run lab5_pincher act11_fk --tabla             # las 5 de la Actividad 7
    ros2 run lab5_pincher act11_fk --tabla --robot     # además mueve el robot y
                                                       # compara con TF (lo que muestra RViz)
"""

import argparse
import math
import time

import numpy as np

from lab5_pincher._util import fmt, run_main, tabla_md
from lab5_pincher.act07_simultaneo import CONFIGS
from lab5_pincher.kinematics import Robot, fk

# Frames del modelo phantomx_pincher_description (KIT) que dibuja RViz.
TCP_FRAME = 'phantomx_pincher_end_effector'
BASE_FRAME = 'phantomx_pincher_arm_base_link'
# Medidas del URDF del KIT entre esos frames [m]: base -> hombro, hombro -> codo,
# codo -> muñeca, muñeca -> end_effector. Sirven para validar la FK contra TF.
ROBOT_KIT = Robot(d1=0.054, l2=0.0995, l3=0.0995, l4=0.0835)


def imprimir_dh():
    r = Robot()
    print('Tabla DH estándar (theta, d, a, alpha). Brazo recto: en q = 0 está vertical.')
    filas = [
        ['1', 'q1', f'{r.d1 * 1000:.2f}', '0', '-90°'],
        ['2', 'q2 - 90°', '0', f'{r.l2 * 1000:.2f}', '0'],
        ['3', 'q3', '0', f'{r.l3 * 1000:.2f}', '0'],
        ['4', 'q4', '0', f'{r.tool * 1000:.2f}', '0'],
    ]
    print(tabla_md(['i', 'theta_i', 'd_i [mm]', 'a_i [mm]', 'alpha_i'], filas))


def fila_fk(q_deg):
    x, y, z, ro, pi_, ya = fk(np.radians(q_deg))
    return [x * 1000, y * 1000, z * 1000, math.degrees(ro), math.degrees(pi_), math.degrees(ya)]


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('q', nargs='*', type=float, help='q1 q2 q3 q4 en grados')
    ap.add_argument('--tabla', action='store_true')
    ap.add_argument('--robot', action='store_true', help='comparar con TF/RViz')
    ap.add_argument('--T', type=float, default=6.0, help='duración de cada movimiento [s]')
    args = ap.parse_args()

    imprimir_dh()
    configs = [c[:4] for c in CONFIGS] if args.tabla or not args.q else [args.q[:4]]
    filas = []
    for c in configs:
        v = fila_fk(c)
        filas.append([fmt(c, 0)] + [f'{a:.1f}' for a in v])
    print('\nCinemática directa (TCP en la punta de la pinza; roll, pitch, yaw del frame "pinza": pitch = inclinación, yaw = base):')
    print(tabla_md(['q [°]', 'x [mm]', 'y [mm]', 'z [mm]', 'roll [°]', 'pitch [°]', 'yaw [°]'],
                   filas))
    if not args.robot:
        return

    def body(io):
        from tf2_ros import Buffer, TransformListener
        buf = Buffer()
        TransformListener(buf, io.node)
        comp = []
        for c in configs:
            q = np.array(list(c) + [0.0])
            io.move_to(q, args.T)
            medido = io.settle(1.0, 0.3)
            time.sleep(0.3)
            tf = buf.lookup_transform(BASE_FRAME, TCP_FRAME, rclpy_time_zero())
            p_tf = np.array([tf.transform.translation.x, tf.transform.translation.y,
                             tf.transform.translation.z]) * 1000
            p_fk = np.array(fila_fk(medido[:4])[:3])
            x, y, z, *_ = fk(np.radians(medido[:4]), ROBOT_KIT)
            p_kit = np.array([x, y, z]) * 1000
            comp.append([fmt(c, 0), fmt(medido[:4]), fmt(p_fk), fmt(p_kit), fmt(p_tf),
                         f'{np.linalg.norm(p_kit - p_tf):.2f}'])
        io.go_safe()
        print('\nComparación con TF (posición que dibuja RViz):')
        print(tabla_md(['q [°]', 'q medido [°]', 'FK medidas reales [mm]', 'FK medidas KIT [mm]',
                        'TF RViz [mm]', '|FK KIT - TF| [mm]'], comp))

    run_main(body, 'lab5_act11')


def rclpy_time_zero():
    from rclpy.time import Time
    return Time()


if __name__ == '__main__':
    main()

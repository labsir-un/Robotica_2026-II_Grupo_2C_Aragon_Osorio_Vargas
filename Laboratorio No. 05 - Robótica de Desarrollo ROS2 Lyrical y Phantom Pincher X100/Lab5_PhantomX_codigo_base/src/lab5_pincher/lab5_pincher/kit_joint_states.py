"""Traduce /joint_states del controlador del curso al modelo del repo KIT.

El controlador publica waist, shoulder, elbow, wrist y gripper (rad). El URDF de
phantomx_pincher_description usa otros nombres y mueve la pinza con dos dedos
prismáticos. Este nodo publica /kit/joint_states con esos nombres para que su
robot_state_publisher dibuje el robot real en RViz.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

BRAZO = ['waist', 'shoulder', 'elbow', 'wrist']
KIT = [
    'phantomx_pincher_arm_shoulder_pan_joint',
    'phantomx_pincher_arm_shoulder_lift_joint',
    'phantomx_pincher_arm_elbow_flex_joint',
    'phantomx_pincher_arm_wrist_flex_joint',
]
DEDOS = ['phantomx_pincher_gripper_finger1_joint', 'phantomx_pincher_gripper_finger2_joint']


class KitJointStates(Node):
    def __init__(self):
        super().__init__('kit_joint_states')
        # Signo y desfase de cada articulación del brazo respecto al modelo del KIT.
        self.signos = list(self.declare_parameter('signos', [1.0, 1.0, 1.0, 1.0]).value)
        self.offsets = [math.radians(v) for v in
                        self.declare_parameter('offsets_deg', [0.0, 0.0, 0.0, 0.0]).value]
        # Pinza: separación entre dedos [mm] medida en el robot según |ángulo| [°].
        # Se cierra al alejarse de 0° hacia cualquier lado; entre puntos se interpola.
        self.pinza_deg = list(self.declare_parameter('pinza_angulos_deg', [0.0, 90.0, 150.0]).value)
        self.pinza_mm = list(self.declare_parameter('pinza_separacion_mm', [45.0, 20.0, 8.0]).value)
        self.pub = self.create_publisher(JointState, '/kit/joint_states', 10)
        self.create_subscription(JointState, '/joint_states', self.recibir, 10)

    def recibir(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in BRAZO):
            return
        posiciones = [self.signos[i] * pos[n] + self.offsets[i] for i, n in enumerate(BRAZO)]
        a = min(abs(math.degrees(pos.get('gripper', 0.0))), self.pinza_deg[-1])
        sep = self.pinza_mm[-1]
        for k in range(len(self.pinza_deg) - 1):
            a0, a1 = self.pinza_deg[k], self.pinza_deg[k + 1]
            if a0 <= a <= a1:
                m0, m1 = self.pinza_mm[k], self.pinza_mm[k + 1]
                sep = m0 + (m1 - m0) * (a - a0) / (a1 - a0)
                break
        dedo = sep / 2000.0   # cada dedo se mueve la mitad de la separación [m]
        salida = JointState()
        salida.header = msg.header
        salida.name = KIT + DEDOS
        salida.position = posiciones + [dedo, dedo]
        self.pub.publish(salida)


def main(args=None):
    rclpy.init(args=args)
    nodo = KitJointStates()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

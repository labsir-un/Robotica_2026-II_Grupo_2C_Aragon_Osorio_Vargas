import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim_msgs.msg import Pose
from turtlesim_msgs.srv import Spawn

class FollowTurtle(Node):
    def __init__(self):
        super().__init__("follow_turtle")
        self.pose1 = None
        self.pose2 = None

        #cliente pa crear a turtle2 apenas arranque
        self.spawn_client = self.create_client(Spawn, '/spawn')
        self.crear_turtle2()

        #suscripciones a las dos tortugas y publicador de turtle2
        self.create_subscription(Pose, '/turtle1/pose', self.pose1_cb, 10)
        self.create_subscription(Pose, '/turtle2/pose', self.pose2_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, '/turtle2/cmd_vel', 10)
        self.create_timer(0.05, self.seguir)

    def crear_turtle2(self):
        #espera el servicio /spawn y crea turtle2
        while not self.spawn_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('esperando servicio /spawn...')
        req = Spawn.Request(x=2.0, y=2.0, theta=0.0, name='turtle2')
        self.spawn_client.call_async(req)

    def pose1_cb(self, msg):
        #guarda pose de turtle1
        self.pose1 = msg

    def pose2_cb(self, msg):
        #guarda pose de turtle2
        self.pose2 = msg

    def seguir(self):
        #si todavia no llegan ambas poses no hace nada
        if self.pose1 is None or self.pose2 is None:
            return

        #calcula distancia y angulo hacia turtle1
        dx = self.pose1.x - self.pose2.x
        dy = self.pose1.y - self.pose2.y
        dist = math.hypot(dx, dy)
        ang_obj = math.atan2(dy, dx)
        err_ang = math.atan2(math.sin(ang_obj - self.pose2.theta), math.cos(ang_obj - self.pose2.theta))

        msg = Twist()
        #se acerca hasta quedar a 0.5 de distancia
        if dist > 0.5:
            msg.linear.x = min(1.5 * dist, 2.0)
            msg.angular.z = 4.0 * err_ang
        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = FollowTurtle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

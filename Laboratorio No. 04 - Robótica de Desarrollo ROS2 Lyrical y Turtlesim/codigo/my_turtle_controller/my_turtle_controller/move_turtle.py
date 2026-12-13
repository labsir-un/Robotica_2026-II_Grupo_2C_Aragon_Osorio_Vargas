import rclpy
from rclpy.node import Node
import turtlesim_msgs
from std_srvs.srv import Empty
from turtlesim_msgs.srv import SetPen

from std_msgs.msg import String

from geometry_msgs.msg import Twist
from turtlesim_msgs.msg import Pose

import sys
import tty
import termios
import select
import os
import random

import numpy

class MoveTurtle(Node):
    def __init__(self):
        super().__init__("move_turtle")
        #frecuencia del timer y clientes de servicios
        self.timer_freq= 0.05
        self.reset_client = self.create_client(Empty, '/reset')
        self.pen_client = self.create_client(SetPen, '/turtle1/set_pen')
        self.lapiz_apagado = False
        self.vel_lin=1.0
        self.vel_ang=1.0

        #suscripciones y publicador
        self.CmdVelSub = self.create_subscription(
            Twist,
            "/turtle1/cmd_vel",
            self.CmdCallback,
            10
        )

        self.PoseSub = self.create_subscription(
            Pose,
            "/turtle1/pose",
            self.PoseCallback,
            10)
        self.LeerTeclatimer= self.create_timer(
            self.timer_freq,
            self.leerTecla

        )
        self.cmdVelPublisher= self.create_publisher(
            Twist,"/turtle1/cmd_vel",10
        )
        self.PoseSub
        self.CmdVelSub
        self.TwistMsg=Twist()

        #variables para figuras, pose y modo automatico
        self.pasos=[]
        self.pose = None
        self.modo_auto = False
        self.auto_ticks = 0
        self.auto_w = 0.0
    def leerTecla(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            #leer tecla del sistema operativo
            key=os.read(sys.stdin.fileno(),3).decode('utf-8',errors='ignore')
            self.get_logger().info('tecleaste: %s' % repr(key))
            #flechas pa mover manual
            if('\x1b[D' in key):
                self.modo_auto = False
                self.TwistMsg.linear.x=0.0
                self.TwistMsg.linear.y=0.0
                self.TwistMsg.angular.z=self.vel_ang
                self.cmdVelPublisher.publish(self.TwistMsg)
            elif(key=='\x1b[B'):
                self.modo_auto = False
                self.TwistMsg.linear.x=-self.vel_lin
                self.TwistMsg.linear.y=0.0
                self.TwistMsg.angular.z=0.0
                self.cmdVelPublisher.publish(self.TwistMsg)
            elif(key=='\x1b[C'):
                self.modo_auto = False
                self.TwistMsg.linear.x=0.0
                self.TwistMsg.linear.y=0.0
                self.TwistMsg.angular.z=-self.vel_ang
                self.cmdVelPublisher.publish(self.TwistMsg)
            elif(key=='\x1b[A'):
                self.modo_auto = False
                self.TwistMsg.linear.x=self.vel_lin
                self.TwistMsg.linear.y=0.0
                self.TwistMsg.angular.z=0.0
                self.cmdVelPublisher.publish(self.TwistMsg)
            elif('q' in key):
                self.detener()

            #teclas para figuras y servicios
            elif('S' in key):
                self.modo_auto = False
                self.generarForma('cuadrado',2)

            elif('T' in key):
                self.modo_auto = False
                self.generarForma('triangulo',2)
            elif('R' in key):
                self.detener()
                if self.reset_client.service_is_ready():
                    self.reset_client.call_async(Empty.Request())
            elif('P' in key):
                if self.pen_client.service_is_ready():
                    self.lapiz_apagado = not self.lapiz_apagado
                    req = SetPen.Request(r=179, g=184, b=255, width=3, off=int(self.lapiz_apagado))
                    self.pen_client.call_async(req)
            #prender o apagar modo automatico
            elif(key in ('a', 'A')):
                self.pasos = []
                self.modo_auto = not self.modo_auto
                self.auto_ticks = 0
                if not self.modo_auto:
                    self.detener()
                else:
                    self.get_logger().info('Modo automatico ACTIVADO')
            #letras de las iniciales
            elif('m' in key.lower()):
                    self.modo_auto = False
                    self.dibujar_M()
            elif('f' in key.lower()):
                self.modo_auto = False
                self.dibujar_F()
            elif('c' in key.lower()):
                self.modo_auto = False
                self.dibujar_C()

        #si esta en modo automatico navega solo
        elif self.modo_auto:
            self.navegar_auto()

        #si hay pasos pendientes los ejecuta uno por uno
        elif len(self.pasos)>0:
            if self.pasos[0][3]>0:
                self.TwistMsg.linear.x=self.pasos[0][0]
                self.TwistMsg.linear.y=self.pasos[0][1]
                self.TwistMsg.angular.z=self.pasos[0][2]
                self.pasos[0][3]-=1
                self.cmdVelPublisher.publish(self.TwistMsg)
            else:
                self.pasos.pop(0)
                self.TwistMsg.linear.x=0.0
                self.TwistMsg.linear.y=0.0
                self.TwistMsg.angular.z=0.0
                self.cmdVelPublisher.publish(self.TwistMsg)


        else:
            self.detener()

    def detener(self):
        #para la tortuga y limpia la cola
        self.modo_auto = False
        self.TwistMsg.linear.x=0.0
        self.TwistMsg.linear.y=0.0
        self.TwistMsg.angular.z=0.0
        self.pasos=[]
        self.cmdVelPublisher.publish(self.TwistMsg)

    def navegar_auto(self):
        #revisa si esta cerca de alguna pared
        margen = 1.2
        cerca_pared = (
            self.pose is not None and (
                self.pose.x < margen or self.pose.x > 11.08 - margen or
                self.pose.y < margen or self.pose.y > 11.08 - margen
            )
        )

        if cerca_pared:
            #si esta cerca gira apuntando al centro
            angulo_centro = numpy.arctan2(5.54 - self.pose.y, 5.54 - self.pose.x)
            error_ang = numpy.arctan2(
                numpy.sin(angulo_centro - self.pose.theta),
                numpy.cos(angulo_centro - self.pose.theta)
            )
            if abs(error_ang) > 0.5:
                self.TwistMsg.linear.x = 0.0
                self.TwistMsg.angular.z = 3.0 if error_ang > 0 else -3.0
            else:
                self.TwistMsg.linear.x = self.vel_lin
                self.TwistMsg.angular.z = float(2.0 * error_ang)
            self.auto_ticks = 0
        else:
            #cada segundo cambia el giro al azar
            if self.auto_ticks <= 0:
                self.auto_w = random.uniform(-2.5, 2.5)
                self.auto_ticks = round(1.0 / self.timer_freq)
            self.auto_ticks -= 1
            self.TwistMsg.linear.x = self.vel_lin
            self.TwistMsg.angular.z = self.auto_w

        self.TwistMsg.linear.y = 0.0
        self.cmdVelPublisher.publish(self.TwistMsg)
    def generarForma(self,forma,a):
        #arma la lista de pasos pa cuadrado o triangulo
        self.pasos=[]
        n=0
        pasosAng=22
        if forma=='triangulo':
            n=6
            pasosCateto=round(a/(self.vel_lin*self.timer_freq))
            w=numpy.deg2rad(120)/(self.timer_freq*pasosAng)
        elif forma=='cuadrado':
            n=8
            pasosCateto = round((a/(self.vel_lin*self.timer_freq)))
            w=numpy.deg2rad(90)/(self.timer_freq*pasosAng)
        for i in range(n):
            if i%2!=0:
                self.pasos.append([self.vel_lin,0.0,0.0,pasosCateto])
            elif i%2==0:
                self.pasos.append([0.0,0.0,w,pasosAng])
        pass

    def avanzar(self, dist):
        #agrega ticks pa avanzar una distancia
        ticks = round(dist / (self.vel_lin * self.timer_freq))
        self.pasos.append([self.vel_lin, 0.0, 0.0, ticks])

    def girar(self, grados):
        #agrega ticks pa girar unos grados
        ticks = 20
        w = float(numpy.deg2rad(grados) / (self.timer_freq * ticks))
        self.pasos.append([0.0, 0.0, w, ticks])

    #secuencias pa dibujar cada letra
    def dibujar_M(self):
        self.pasos = []
        self.girar(90)
        self.avanzar(2.0)
        self.girar(-135)
        self.avanzar(1.41)
        self.girar(90)
        self.avanzar(1.41)
        self.girar(-135)
        self.avanzar(2.0)

    def dibujar_F(self):
        self.pasos = []
        self.girar(90)
        self.avanzar(2.0)
        self.girar(-90)
        self.avanzar(1.2)
        self.girar(180)
        self.avanzar(1.2)
        self.girar(90)
        self.avanzar(1.0)
        self.girar(90)
        self.avanzar(0.9)

    def dibujar_C(self):
        self.pasos = []
        self.avanzar(1.2)
        self.girar(180)
        self.avanzar(1.2)
        self.girar(-90)
        self.avanzar(2.0)
        self.girar(-90)
        self.avanzar(1.2)
                            
    def CmdCallback(self,msg):
        pass
    def PoseCallback(self,msg):
        #guarda la posicion actual de la tortuga
        self.pose = msg

def main(args=None):
    #guardar config actual de terminal
    old_settings = termios.tcgetattr(sys.stdin)
    #envolver rclpy
    tty.setcbreak(sys.stdin.fileno())
    rclpy.init(args=args)
    move_turtle=MoveTurtle()
    try:
        rclpy.spin(move_turtle)
    except KeyboardInterrupt:
        pass
    finally:
        #devuelve la terminal a como estaba y cierra ros
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN,old_settings)
        move_turtle.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':
    main()
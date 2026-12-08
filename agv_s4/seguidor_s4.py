#!/usr/bin/env python3
"""Sigue una ruta de la salida S4 (E1..E4) usando solo la odometria de encoders (/odom).

Colocar el AGV con su CENTRO en S4 (x=-2.04, y=1.85) y el frente hacia +X (hacia E4).
Por defecto NO mueve el robot: usar  -p mover:=true
Requiere rutas_s4.yaml en la misma carpeta que este archivo.
"""
import math, os, yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan

MEDIO_LARGO, MEDIO_ANCHO = 0.155, 0.115      # AGV 31 x 23 cm

def envolver(a): return math.atan2(math.sin(a), math.cos(a))
def yaw_de(q):   return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
def poner_yaw(q, yaw): q.z, q.w = math.sin(yaw/2), math.cos(yaw/2)


class SeguidorS4(Node):
    def __init__(self):
        super().__init__('seguidor_s4')
        defaults = dict(
            ruta='E4', mover=False,
            signo_v=-1.0,           # en este AGV: linear.x NEGATIVO = adelante
            signo_odom=1.0,         # -1.0 si al ir adelante /odom marca hacia atras
            factor_giro=1.0,        # angulo REAL / angulo que marca /odom
            usar_lidar=False,       # False: NO hay deteccion de obstaculos
            topic_odom='/odom', topic_scan='/scan', topic_cmd='/cmd_vel',
            v_max=0.10, w_max=0.5, w_min=0.0,      # w_min: subir si los motores no giran
            x_inicio=-2.04, y_inicio=1.85, yaw_inicio_deg=0.0,
            lidar_x=0.0, lidar_y=0.0, lidar_yaw_deg=0.0,   # montaje del LiDAR vs centro del AGV
            dist_paro=0.235,        # desde el CENTRO (frente = 0.155)
            radio_giro=0.20,        # zona que debe estar libre para girar
            desvio_max=0.08, girar_al_final=True)
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in defaults}

        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'rutas_s4.yaml')) as f:
            datos = yaml.safe_load(f)
        nombre = str(self.p['ruta']).upper()
        if nombre not in datos['rutas']:
            raise SystemExit(f'Ruta {nombre} no existe. Usa E1, E2, E3 o E4.')
        self.puntos = [tuple(q) for q in datos['rutas'][nombre]['puntos']]
        self.yaw_final = math.radians(datos['rutas'][nombre]['yaw_final_deg'])
        # el primer tramo empieza en la posicion real de la salida
        self.puntos[0] = (self.p['x_inicio'], self.p['y_inicio'])

        self.i = 1                  # punto objetivo
        self.estado = 'ALINEAR'
        self.pose = None
        self.odom0 = None
        self.t_odom = self.t_scan = None
        self.scan = []              # puntos del LiDAR en el marco del robot
        self.ultimo_msg = ''

        self.pub_cmd = self.create_publisher(Twist, self.p['topic_cmd'], 10)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_ruta = self.create_publisher(Path, '/ruta_s4', latch)
        self.pub_pose = self.create_publisher(PoseStamped, '/pose_estimada', 10)
        self.create_subscription(Odometry, self.p['topic_odom'], self.cb_odom, qos_profile_sensor_data)
        if self.p['usar_lidar']:
            self.create_subscription(LaserScan, self.p['topic_scan'], self.cb_scan, qos_profile_sensor_data)
        else:
            self.get_logger().info('LiDAR DESACTIVADO: el AGV no se detiene ante obstaculos.')
        self.publicar_ruta()
        self.create_timer(0.05, self.control)
        modo = 'MOVIMIENTO ACTIVADO' if self.p['mover'] else 'PRUEBA (no se mueve)'
        self.get_logger().info(f'Ruta S4 -> {nombre}, {len(self.puntos)} puntos. {modo}')

    def ahora(self): return self.get_clock().now().nanoseconds * 1e-9

    def publicar_ruta(self):
        path = Path()
        path.header.frame_id = 'map'
        for x, y in self.puntos:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            path.poses.append(ps)
        self.pub_ruta.publish(path)

    def cb_odom(self, m):
        x, y = m.pose.pose.position.x, m.pose.pose.position.y
        th = yaw_de(m.pose.pose.orientation)
        if self.odom0 is None:      # primera lectura = AGV colocado en S4
            self.pose = (self.p['x_inicio'], self.p['y_inicio'],
                         math.radians(self.p['yaw_inicio_deg']))
        else:
            x0, y0, th0 = self.odom0     # lectura anterior
            giro = envolver(th - th0)
            medio = th0 + giro/2
            # distancia avanzada (con signo) segun la odometria
            ds = (x - x0)*math.cos(medio) + (y - y0)*math.sin(medio)
            ds *= self.p['signo_odom']
            giro *= self.p['factor_giro']
            px, py, pth = self.pose
            # se reconstruye la posicion con el angulo ya corregido
            self.pose = (px + ds*math.cos(pth + giro/2),
                         py + ds*math.sin(pth + giro/2),
                         envolver(pth + giro))
        self.odom0 = (x, y, th)
        self.t_odom = self.ahora()
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x, ps.pose.position.y = self.pose[0], self.pose[1]
        poner_yaw(ps.pose.orientation, self.pose[2])
        self.pub_pose.publish(ps)

    def cb_scan(self, m):
        pts = []
        base = math.radians(self.p['lidar_yaw_deg'])
        for k, r in enumerate(m.ranges):
            if not math.isfinite(r) or r < m.range_min or r > min(m.range_max, 1.0):
                continue
            a = m.angle_min + k*m.angle_increment + base
            x = self.p['lidar_x'] + r*math.cos(a)
            y = self.p['lidar_y'] + r*math.sin(a)
            if abs(x) <= MEDIO_LARGO and abs(y) <= MEDIO_ANCHO:
                continue            # el propio chasis
            pts.append((x, y))
        self.scan = pts
        self.t_scan = self.ahora()

    def bloqueado(self, avanzando):
        if not self.p['usar_lidar']:
            return False
        if avanzando:
            n = sum(1 for x, y in self.scan
                    if 0 < x < self.p['dist_paro'] and abs(y) < MEDIO_ANCHO + 0.02)
        else:
            n = sum(1 for x, y in self.scan if math.hypot(x, y) < self.p['radio_giro'])
        return n >= 2

    def aviso(self, texto):
        if texto != self.ultimo_msg:
            self.get_logger().info(texto)
            self.ultimo_msg = texto

    def enviar(self, v=0.0, w=0.0):
        t = Twist()
        if self.p['mover']:
            # v > 0 significa adelante en el control; aqui se adapta a los motores
            t.linear.x, t.angular.z = float(self.p['signo_v'] * v), float(w)
            self.pub_cmd.publish(t)
        # en modo prueba no se publica nada en cmd_vel

    def vel_giro(self, err):
        w = max(-self.p['w_max'], min(self.p['w_max'], 1.5*err))
        if abs(w) < self.p['w_min']:
            w = math.copysign(self.p['w_min'], w)
        return w

    def control(self):
        if self.estado in ('FIN', 'ABORTADO'):
            self.enviar()
            return
        t = self.ahora()
        if self.t_odom is None or t - self.t_odom > 0.5:
            self.enviar(); self.aviso('Esperando odometria...'); return
        if self.p['usar_lidar'] and (self.t_scan is None or t - self.t_scan > 0.5):
            self.enviar(); self.aviso('Esperando LiDAR...'); return
        x, y, th = self.pose

        if self.estado == 'FINAL':
            err = envolver(self.yaw_final - th)
            if abs(err) < math.radians(3):
                self.estado = 'FIN'; self.enviar(); self.aviso('LLEGADA completada.'); return
            if self.bloqueado(False):
                self.enviar(); self.aviso('PAUSA: sin espacio para girar'); return
            self.enviar(0.0, self.vel_giro(err)); return

        (ax, ay), (bx, by) = self.puntos[self.i-1], self.puntos[self.i]
        L = math.hypot(bx-ax, by-ay)
        ux, uy = (bx-ax)/L, (by-ay)/L
        s = (x-ax)*ux + (y-ay)*uy              # avance sobre el tramo
        lateral = -(x-ax)*uy + (y-ay)*ux       # desvio del tramo
        if math.hypot(bx-x, by-y) < 0.03 or s >= L - 0.02:
            self.aviso(f'Punto {self.i}/{len(self.puntos)-1} alcanzado')
            self.i += 1
            self.enviar()
            if self.i >= len(self.puntos):
                if self.p['girar_al_final']:
                    self.estado = 'FINAL'
                else:
                    self.estado = 'FIN'; self.aviso('LLEGADA completada.')
            else:
                self.estado = 'ALINEAR'
            return
        if abs(lateral) > self.p['desvio_max']:
            self.estado = 'ABORTADO'; self.enviar()
            self.aviso(f'ABORTADO: desvio de {abs(lateral)*100:.0f} cm'); return

        # apunta 20 cm adelante sobre el tramo (o al final, si falta menos)
        d = min(L, max(s, 0.0) + 0.20)
        err = envolver(math.atan2(ay+uy*d-y, ax+ux*d-x) - th)

        if self.estado == 'ALINEAR':
            if abs(err) < math.radians(4):
                self.estado = 'AVANZAR'
            else:
                if self.bloqueado(False):
                    self.enviar(); self.aviso('PAUSA: sin espacio para girar'); return
                self.enviar(0.0, self.vel_giro(err)); return
        if abs(err) > math.radians(30):
            self.estado = 'ALINEAR'; self.enviar(); return
        if self.bloqueado(True):
            self.enviar(); self.aviso('PAUSA: obstaculo al frente'); return
        v = min(self.p['v_max'], max(0.04, 0.8*math.hypot(bx-x, by-y)))
        w = max(-self.p['w_max'], min(self.p['w_max'], 1.5*err))
        self.aviso(f'Avanzando al punto {self.i}')
        self.enviar(v, w)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # para poder frenar con Ctrl+C
    nodo = SeguidorS4()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            nodo.enviar()
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

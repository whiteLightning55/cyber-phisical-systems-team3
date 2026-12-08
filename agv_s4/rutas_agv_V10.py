#!/usr/bin/env python3
"""Rutas desde S1, S2, S3 o S4 usando los controles del ESP32: /agv/turn_deg y /agv/distance_cm.
No usa /cmd_vel ni /odom, y no cambia el firmware.

Colocar el CENTRO del AGV en la salida, con el frente hacia su tag de referencia:
  S1 -> mira a +Y | S2 -> mira a -Y | S3 -> mira a -Y | S4 -> mira a +X
Ejemplo:  python3 rutas_agv.py --ros-args -p salida:=S4 -p ruta:=E3 -p mover:=true
Sin  -p mover:=true  solo imprime los movimientos.

Calibracion (valores medidos en el robot):
  escala_giro      = grados REALES / grados mandados. Si mandar 60 gira 90 -> 1.5
  escala_distancia = cm REALES / cm mandados. Si pides 100 y avanza 95 -> 0.95
"""
import json, math, time
import select, sys
import threading
from rclpy.executors import SingleThreadedExecutor
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float32, Float32MultiArray, String

# Vertices (x, y) en cm del mapa final y rumbo final de frente al tag (grados del mapa:
# 0 = +X, 90 = +Y, -90 = -Y). Margen de 35 cm a los obstaculos; la meta deja el FRENTE
# del AGV a 30 cm del tag (centro a 45.5 cm). A* con distancia Manhattan: solo rectas
# en X o Y y giros de 90 grados. Cada ruta empieza avanzando recto hacia donde mira el AGV.
RUTAS = {
    'S1': {
        'E1': ([(355.0,-259.2), (357.5,-5.5)], 90),
        'E2': ([(355.0,-259.2), (355.0,2.5), (412.5,2.5), (412.5,380.5), (357.5,380.5)], -90),
        'E3': ([(355.0,-259.2), (355.0,-42.5), (-37.5,-42.5), (-37.5,282.5), (-7.5,282.5), (-7.5,310.5), (30.5,310.5)], -90),
        'E4': ([(355.0,-259.2), (355.0,-42.5), (-37.5,-42.5), (-37.5,187.8), (-25.5,187.8)], 0),
    },
    'S2': {
        'E1': ([(355.0,538.0), (355.0,372.5), (412.5,372.5), (412.5,-5.5), (357.5,-5.5)], 90),
        'E2': ([(355.0,538.0), (357.5,380.5)], -90),
        'E3': ([(355.0,538.0), (355.0,407.5), (30.5,407.5), (30.5,310.5)], -90),
        'E4': ([(355.0,538.0), (355.0,407.5), (-25.5,407.5), (-25.5,187.8)], 0),
    },
    'S3': {
        'E1': ([(42.0,591.0), (42.0,407.5), (412.5,407.5), (412.5,-5.5), (357.5,-5.5)], 90),
        'E2': ([(42.0,591.0), (42.0,407.5), (357.5,407.5), (357.5,380.5)], -90),
        'E3': ([(42.0,591.0), (42.0,372.5), (30.5,372.5), (30.5,310.5)], -90),
        'E4': ([(42.0,591.0), (42.0,372.5), (-25.5,372.5), (-25.5,187.8)], 0),
    },
    'S4': {
        'E1': ([(-204.0,185.0), (-37.5,185.0), (-37.5,-42.5), (357.5,-42.5), (357.5,-5.5)], 90),
        'E2': ([(-204.0,185.0), (-17.5,185.0), (-17.5,407.5), (357.5,407.5), (357.5,380.5)], -90),
        'E3': ([(-204.0,185.0), (-17.5,185.0), (-17.5,310.5), (30.5,310.5)], -90),
        'E4': ([(-204.0,185.0), (-25.5,187.8)], 0),
    },
}

# Rumbo del AGV al empezar en cada salida (grados del mapa): mira hacia su tag de referencia
INICIO_DEG = {'S1': 90, 'S2': -90, 'S3': -90, 'S4': 0}

# ---------------------------------------------------------------------------
# PASOS MANUALES (para afinar a mano). Si una ruta esta aqui, se usa en lugar de
# la calculada con los puntos de arriba. Si la borras o la dejas vacia, se usa la calculada.
#   ('giro',   grados)  -> positivo = IZQUIERDA, negativo = DERECHA
#   ('avance', cm)      -> hacia el frente del AGV (positivo; el signo se corrige solo)
# Regla: la SUMA de todos los giros debe ser igual al rumbo final de la ruta
# (E1: 90, E2: -90, E3: -90, E4: 0), contando desde el rumbo inicial de la salida.
# Clave: 'salida-ruta', por ejemplo 'S4-E3'. Los valores son REALES (la escala se aplica despues).
# ---------------------------------------------------------------------------
PASOS_MANUALES = {
    # ejemplo: 'S4-E3': [('avance', 186.5), ('giro', 90.0), ('avance', 125.5), ('giro', -90.0), ('avance', 48.0), ('giro', -90.0)],
    'S1-E1': [('avance', 220.0)],
    'S1-E2': [('avance', 220.0), ('giro', -95.0), ('avance', 70.0)],
    'S4-E1': [('avance', 166.5), ('giro', -62.5), ('avance', 227.5), ('giro', 60.0), ('avance', 345.0), ('giro', 90.0), ('avance', 30.0)],
    'S4-E3': [('avance', 186.5), ('giro', 85.0), ('avance', 125.98), ('giro', -85.0), ('avance', 37.02), ('giro', -90.0)],
    'S4-E2': [('avance', 186.5), ('giro', 60.0), ('avance', 200.0), ('giro', -64.0), ('avance', 325.0), ('giro', -65.0), ('avance', 30.0)]
}

# ---------------------------------------------------------------------------
# DESPUES DE LLEGAR A LA ESTACION (solo con  -p completo:=true)
#   1) Lee el AprilTag de la estacion (E1->tag 1, E2->tag 2, ...) a ~30 cm (tag_dist_cm).
#   2) Hace PASOS_RFID para acercarse al lector y espera la tarjeta RFID. Esa lectura es el
#      dato "llego a la estacion" que se manda a AWS.
#   3) Se va a la salida mas cercana (SALIDA_DE) con PASOS_SALIDA.
# Mismo formato que PASOS_MANUALES: ('giro', grados) o ('avance', cm), valores REALES.
# PASOS_RFID: desde donde queda frente al tag hasta el lector. Vacio = no se mueve.
# PASOS_SALIDA: desde el lector hasta la salida. Si la estacion no esta aqui, se calcula
#   con las mismas vertices de la ruta de ida, al reves (estacion -> SALIDA_DE[estacion]).
# RFID_ESPERADO: {'E1': 'A1B2C3D4'} para exigir la tarjeta de esa estacion (opcional).
# ---------------------------------------------------------------------------
PASOS_RFID = {
    'E1': [],
    'E2': [('')],
    'E3': [('giro', -90.0), ('avance', 30.0), ('giro', 90.0), ('avance', 60.0), ('giro', 90.0)],
}
PASOS_SALIDA = {
    # ejemplo: 'E3': [('giro', 180.0), ('avance', 60.0), ('giro', 90.0)],
}
SALIDA_DE = {'E1': 'S1', 'E2': 'S2', 'E3': 'S3', 'E4': 'S4'}   # salida mas cercana a cada estacion
RFID_ESPERADO = {}


def envolver_deg(a): return (a + 180) % 360 - 180


def _auto_pasos(pts, rumbo, final):
    """Giros y avances para recorrer pts empezando con el rumbo dado (misma logica que movimientos)."""
    res = []
    def girar(destino):
        nonlocal rumbo
        d = envolver_deg(destino - rumbo)
        if abs(d) >= 2.0:
            d = round(d, 1); res.append(('giro', d)); rumbo += d
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        girar(math.degrees(math.atan2(by-ay, bx-ax)))
        res.append(('avance', round(math.hypot(bx-ax, by-ay), 1)))
    girar(final)
    return res


def pasos_a_salida(estacion, rumbo_actual):
    """(salida, pasos) para ir de la estacion a su salida mas cercana."""
    salida = SALIDA_DE[estacion]
    if PASOS_SALIDA.get(estacion):
        return salida, [(t, float(v)) for t, v in PASOS_SALIDA[estacion]]
    pts = list(reversed(RUTAS[salida][estacion][0]))
    return salida, _auto_pasos(pts, float(rumbo_actual), float(INICIO_DEG[salida]))

def movimientos(salida, nombre, usar_manual=True):
    """[('giro', grados (+ izquierda)), ('avance', cm hacia el frente fisico)]"""
    pts, final = RUTAS[salida][nombre]
    clave = f'{salida}-{nombre}'
    if usar_manual and PASOS_MANUALES.get(clave):
        pasos = [(t, float(v)) for t, v in PASOS_MANUALES[clave]]
        suma = sum(v for t, v in pasos if t == 'giro')
        if abs(envolver_deg(suma - (final - INICIO_DEG[salida]))) > 0.5:
            print(f'AVISO: los giros suman {suma:.1f} grados y se esperaban {envolver_deg(final - INICIO_DEG[salida])}')
        return pasos
    rumbo, res = float(INICIO_DEG[salida]), []
    def girar(destino):
        nonlocal rumbo
        d = envolver_deg(destino - rumbo)
        if abs(d) >= 2.0:          # giros menores se omiten (el error se compensa en el siguiente)
            d = round(d, 1); res.append(('giro', d)); rumbo += d
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        girar(math.degrees(math.atan2(by-ay, bx-ax)))
        res.append(('avance', round(math.hypot(bx-ax, by-ay), 1)))
    girar(final)
    return res


class RutasAGV(Node):
    def __init__(self):
        super().__init__('rutas_agv')
        for k, v in dict(salida='S4', ruta='E4', mover=False, signo_distancia=-1.0, signo_giro=1.0,
                         escala_giro=1.0, escala_distancia=1.0, usar_manual=False,
                         pausa=1.0, confirmar=False,
                         # --- fase en la estacion (AprilTag, RFID, salida) ---
                         completo=False, usar_tag=True, tag_size=0.10, calib='', camara=-1,
                         camara_nombre='C920', camara_espera=15.0,
                         tag_dist_cm=60.0, tag_tol_cm=6.0, tag_timeout=8.0,
                         rfid_topic='/agv/rfid', rfid_simulado=False, rfid_timeout=20.0,
                         rfid_paso_cm=10.0, rfid_pausa=0.8).items():
            self.declare_parameter(k, v)
        self.p = {k: self.get_parameter(k).value for k in
                  ('salida', 'ruta', 'mover', 'signo_distancia', 'signo_giro',
                   'escala_giro', 'escala_distancia', 'usar_manual', 'pausa', 'confirmar',
                   'completo', 'usar_tag', 'tag_size', 'calib', 'camara', 'camara_nombre', 'camara_espera',
                   'tag_dist_cm', 'tag_tol_cm', 'tag_timeout',
                   'rfid_topic', 'rfid_simulado', 'rfid_timeout', 'rfid_paso_cm', 'rfid_pausa')}
        self.pub_giro = self.create_publisher(Float32, '/agv/turn_deg', 10)
        self.pub_dist = self.create_publisher(Float32, '/agv/distance_cm', 10)
        self.create_subscription(Float32MultiArray, '/agv/debug', self.cb_debug, qos_profile_sensor_data)
        self.safety_state = 2
        self.t_safety = None
        self.safety_latched = False
        self.route_armed = False

        self.yaw_deg = None
        self.imu_ok = False
        self.rpm_left = 0.0
        self.rpm_right = 0.0

        self.create_subscription(
            Float32,
            '/agv/safety_state',
            self.cb_safety,
            10
        )

        self.stop_events = 0
        self.safety_reason = None
        self.t_reason = None

        self.create_subscription(
            String,
            '/agv/safety_reason',
            self.cb_reason,
            10
        )

        self.activo = False
        self.t_debug = None
        self.recorrido = 0.0       # debug[8] (solo valido en rectas)
        # --- estado para AWS: lo lee agv_publicador_ros.py en /agv/ruta_estado ---
        self.pub_estado = self.create_publisher(String, '/agv/ruta_estado', 10)
        self.pos = None            # [x_cm, y_cm, rumbo_deg] estimado, en el mapa
        self.salida = self.ruta = ''
        self.paso = self.total = 0
        self.paso_tipo = ''
        self._t_prev, self._d_prev, self._t_pub = None, 0.0, 0.0
        self.fase = 'ruta'         # ruta | tag | rfid | salida
        self.salida_destino = ''   # salida por la que se va despues de la estacion
        self.tag = None            # lectura del AprilTag de la estacion
        self.rfid = ''             # UID de la tarjeta leida
        self._rfid, self._espera_rfid = None, False
        self.create_subscription(String, self.p['rfid_topic'], self.cb_rfid, 10)

    def publicar_estado(self, estado, parcial_cm=0.0, detalle=''):
        """Publica la posicion estimada y el estado. NUNCA debe afectar el movimiento."""
        try:
            if self.pos is None:
                return
            ahora = time.monotonic()
            v = 0.0
            if estado == 'en_movimiento' and self.paso_tipo == 'avance' and self._t_prev is not None:
                dt = ahora - self._t_prev
                if dt > 0:
                    v = max(0.0, (parcial_cm - self._d_prev) / dt)
            self._t_prev, self._d_prev = ahora, parcial_cm
            x, y, rumbo = self.pos
            x += parcial_cm * math.cos(math.radians(rumbo))
            y += parcial_cm * math.sin(math.radians(rumbo))
            self.pub_estado.publish(String(data=json.dumps({
                'salida': self.salida, 'ruta': self.ruta, 'estado': estado,
                'paso': self.paso, 'total': self.total,
                'x_cm': round(x, 1), 'y_cm': round(y, 1), 'rumbo_deg': round(rumbo, 1),
                'v_cm_s': round(v, 1), 'detalle': detalle,
                'fase': self.fase, 'salida_destino': self.salida_destino, 'rfid': self.rfid,
                'tag_id': self.tag['id'] if self.tag else None,
                'tag_dist_cm': round(self.tag['z_cm'], 1) if self.tag else None,
                'tag_x_cm': round(self.tag['x_cm'], 1) if self.tag else None})))
        except Exception:
            pass

    def terminar_paso(self, tipo, valor):
        """Actualiza la posicion estimada con el paso REAL que ya se ejecuto."""
        if self.pos is None:
            return
        if tipo == 'giro':
            self.pos[2] = envolver_deg(self.pos[2] + valor)
        else:
            self.pos[0] += valor * math.cos(math.radians(self.pos[2]))
            self.pos[1] += valor * math.sin(math.radians(self.pos[2]))
        self.paso_tipo = ''
        self._t_prev = None
        self.publicar_estado('detenido')

    def cb_safety(self, m):
        self.safety_state = (
            int(m.data) if m.data in (0.0, 1.0, 2.0)
            else 2
        )

        self.t_safety = time.monotonic()

        if self.safety_state == 2:
            self.stop_events += 1



    def comprobar_seguridad(self):

        if self.safety_latched:
            raise RuntimeError(
                'STOP durante la ruta. Continuacion bloqueada'
            )

        if (
            self.t_safety is None or
            time.monotonic() - self.t_safety > 0.5
        ):
            self.safety_latched = True
            raise RuntimeError(
                'Sin comunicacion de seguridad'
            )

        if self.safety_state == 2:
            self.safety_latched = True
            raise RuntimeError('STOP activo')

    def cb_debug(self, m):

        if len(m.data) < 16:
            return

        if not all(math.isfinite(v) for v in m.data):
            return

        self.activo = (
            abs(m.data[1]) > 0.5 or
            abs(m.data[4]) > 0.5
        )

        self.rpm_left = m.data[2]
        self.rpm_right = m.data[5]
        self.recorrido = m.data[8]

        self.yaw_deg = math.degrees(m.data[12])
        self.imu_ok = m.data[15] == 1.0
        self.t_debug = time.monotonic()

    def girar_ruedas(self, seg):
        fin = time.monotonic() + seg
        while time.monotonic() < fin:
            time.sleep(0.02)

    def esperar_conexion(self):
        fin = time.monotonic() + 5
        while time.monotonic() < fin:
            self.girar_ruedas(0.1)
            now = time.monotonic()

            if (
                self.t_debug is not None and
                now - self.t_debug < 0.5 and
                self.t_safety is not None and
                now - self.t_safety < 0.5 and
                self.t_reason is not None and
                now - self.t_reason < 0.5 and
                self.pub_giro.get_subscription_count() > 0 and
                self.pub_dist.get_subscription_count() > 0
            ):
                return
        raise RuntimeError('No hay conexion con el ESP32 (/agv/debug o suscriptores)')

    def cb_reason(self, msg):
        self.safety_reason = msg.data
        self.t_reason = time.monotonic()

        if self.route_armed and msg.data == 'SENSOR_FAULT':
            self.safety_latched = True

    def verificar_sensores(self):
        now = time.monotonic()

        if self.safety_latched:
            raise RuntimeError('Mision bloqueada')

        if self.t_safety is None or now - self.t_safety > 0.5:
            edad = (
                time.monotonic() - self.t_safety
                if self.t_safety is not None
                else float('inf')
            )
            raise RuntimeError(
                f'Sin comunicacion de seguridad '
                f'(ultimo mensaje hace {edad:.3f} s)'
            )

        if self.t_reason is None or now - self.t_reason > 0.5:
            raise RuntimeError('Sin diagnostico del LiDAR')

        if self.safety_reason == 'SENSOR_FAULT':
            raise RuntimeError('Fallo del LiDAR')

        if self.t_debug is None or now - self.t_debug > 0.5:
            raise RuntimeError('Sin telemetria ESP32')

        if not self.imu_ok or self.yaw_deg is None:
            raise RuntimeError('Fallo de IMU')


    def esperar_liberacion(self, parcial,
                           tipo='giro', yaw_original=None):

        import termios

        print('PAUSA: esperando camino libre', flush=True)

        if not sys.stdin.isatty():
            raise RuntimeError('Se requiere terminal interactiva')

        fin = time.monotonic() + 120.0
        libre_desde = None
        aviso = False
        eventos = self.stop_events

        def permitido():
            if self.activo or max(
                abs(self.rpm_left),
                abs(self.rpm_right)
            ) > 2.0:
                return False

            if (self.safety_state == 0 and
                    self.safety_reason == 'CLEAR'):
                return True

            if (tipo == 'avance' and
                    yaw_original is not None and
                    self.safety_state == 1 and
                    self.safety_reason == 'NEAR_OBSTACLE'):

                error = abs(envolver_deg(
                    self.yaw_deg - yaw_original
                ))

                return error <= 2.0

            return False

        while time.monotonic() < fin:

            time.sleep(0.02)
            self.verificar_sensores()

            now = time.monotonic()

            if self.stop_events != eventos:
                eventos = self.stop_events
                libre_desde = None
                aviso = False

            if not permitido():
                libre_desde = None
                aviso = False
                continue

            libre_desde = libre_desde or now

            if now - libre_desde < 2.0:
                continue

            if not aviso:
                termios.tcflush(
                    sys.stdin.fileno(),
                    termios.TCIFLUSH
                )

                estado = (
                    'FREE' if self.safety_state == 0
                    else 'CAUTION'
                )

                print(
                    f'{estado} estable. '
                    'Verifica trayectoria. Enter para continuar.',
                    flush=True
                )

                aviso = True

            if select.select([sys.stdin], [], [], 0)[0]:

                line = sys.stdin.readline()

                if line == '':
                    raise RuntimeError('Entrada cerrada')

                self.verificar_sensores()

                if (permitido() and
                        self.stop_events == eventos):
                    return

                libre_desde = None
                aviso = False

        raise RuntimeError(
            'Tiempo maximo de espera agotado'
        )


    def realinear_rumbo(self, yaw_original):

        self.verificar_sensores()

        error = envolver_deg(
            yaw_original - self.yaw_deg
        )

        if abs(error) <= 2.0:
            return

        if abs(error) > 5.0:
            raise RuntimeError(
                'Desviacion superior a 5 grados. '
                'Requiere revision manual'
            )

        if (self.safety_state != 0 or
                self.safety_reason != 'CLEAR'):
            raise RuntimeError(
                'Realineacion requiere FREE'
            )

        if self.activo or max(
            abs(self.rpm_left),
            abs(self.rpm_right)
        ) > 2.0:
            raise RuntimeError('AGV no detenido')

        print(
            f'REALINEACION: {error:+.2f} grados',
            flush=True
        )

        eventos = self.stop_events
        inicio = time.monotonic()
        quieto = None

        self.pub_giro.publish(
            Float32(data=float(error))
        )

        while time.monotonic() - inicio < 8.0:

            time.sleep(0.02)
            self.verificar_sensores()

            if (
                self.safety_state != 0 or
                self.safety_reason != 'CLEAR' or
                self.stop_events != eventos
            ):
                raise RuntimeError(
                    'Realineacion interrumpida '
                    'por seguridad'
                )

            error_actual = abs(
                envolver_deg(
                    yaw_original - self.yaw_deg
                )
            )

            detenido = (
                not self.activo and
                max(abs(self.rpm_left),
                    abs(self.rpm_right)) <= 2.0
            )

            ahora = time.monotonic()

            if detenido and error_actual <= 1.5:
                quieto = quieto or ahora

                if ahora - quieto >= 0.4:
                    print(
                        f'RUMBO RECUPERADO: '
                        f'error {error_actual:.2f} grados',
                        flush=True
                    )
                    return
            else:
                quieto = None

        raise RuntimeError(
            'No se recupero el rumbo original'
        )

    def ejecutar(self, tipo, valor,
                 rumbo_referencia=None):

        self.girar_ruedas(0.4)
        self.verificar_sensores()

        if self.activo or max(
            abs(self.rpm_left),
            abs(self.rpm_right)
        ) > 2.0:
            raise RuntimeError('AGV no detenido')

        pub = self.pub_giro if tipo == 'giro' else self.pub_dist

        signo = (
            self.p['signo_giro'] if tipo == 'giro'
            else self.p['signo_distancia']
        )

        escala = (
            self.p['escala_giro'] if tipo == 'giro'
            else self.p['escala_distancia']
        )

        objetivo = float(signo * valor / escala)
        total = abs(objetivo)
        acumulado = 0.0

        direccion = 1.0 if objetivo >= 0 else -1.0

        yaw_original = self.yaw_deg
        yaw_objetivo = yaw_original + objetivo

        # V9: referencia angular acumulada de la ruta.
        if rumbo_referencia is not None:

            if tipo == 'giro':

                yaw_objetivo = rumbo_referencia

                objetivo = yaw_objetivo - self.yaw_deg

                total = abs(objetivo)

                direccion = (
                    1.0 if objetivo >= 0 else -1.0
                )

                print(
                    f'GIRO COMPENSADO: {objetivo:+.2f} grados | '
                    f'Yaw objetivo: {yaw_objetivo:.2f}',
                    flush=True
                )

            else:

                yaw_original = rumbo_referencia

                error = envolver_deg(
                    self.yaw_deg - yaw_original
                )

                print(
                    f'RUMBO OBJETIVO: {yaw_original:.2f} | '
                    f'Error inicial: {error:+.2f} grados',
                    flush=True
                )

        tolerancia = 2.0 if tipo == 'giro' else 0.5

        self.route_armed = True
        self.paso_tipo = tipo
        self._t_prev = None

        try:

            while True:

                self.verificar_sensores()

                parcial_real = (
                    acumulado * escala
                    if tipo == 'avance' else 0.0
                )

                if self.safety_state == 2:

                    if self.safety_reason not in (
                        'OBSTACLE', 'CLEAR', 'NEAR_OBSTACLE'
                    ):
                        raise RuntimeError('STOP por fallo')

                    self.publicar_estado(
                        'detenido',
                        parcial_real,
                        detalle='STOP: esperando obstaculo'
                    )

                    self.esperar_liberacion(
                        parcial_real, tipo, yaw_original
                    )

                if tipo == 'giro':
                    pendiente = yaw_objetivo - self.yaw_deg
                    restante = abs(pendiente)

                else:
                    restante = max(0.0, total - acumulado)
                    pendiente = direccion * restante

                    error_rumbo = abs(
                        envolver_deg(
                            self.yaw_deg - yaw_original
                        )
                    )

                    if error_rumbo > 2.0:
                        if restante <= tolerancia:
                            raise RuntimeError(
                                'Distancia completa, rumbo incorrecto'
                            )

                        self.realinear_rumbo(yaw_original)

                if restante <= tolerancia:
                    print('TRAMO COMPLETADO', flush=True)
                    return

                self.verificar_sensores()

                if self.safety_state == 2:
                    continue

                print(
                    f'Acumulado: {acumulado:.2f} | '
                    f'Pendiente: {restante:.2f}',
                    flush=True
                )

                self.publicar_estado(
                    'en_movimiento',
                    parcial_real
                )

                inicio = time.monotonic()
                arranco = False
                interrumpido = False
                quieto_desde = None
                progreso = 0.0

                stop_inicio = self.stop_events

                pub.publish(Float32(data=float(pendiente)))

                limite = inicio + (
                    6.0 + restante * 0.08
                    if tipo == 'giro'
                    else 8.0 + restante / 5.0
                )

                while True:

                    time.sleep(0.02)
                    self.verificar_sensores()

                    now = time.monotonic()

                    if (
                        self.safety_state == 2 or
                        self.stop_events != stop_inicio
                    ) and not interrumpido:

                        interrumpido = True

                        print(
                            'STOP detectado: guardando progreso',
                            flush=True
                        )

                        self.pub_dist.publish(Float32(data=0.0))
                        self.pub_giro.publish(Float32(data=0.0))

                    if self.activo:
                        arranco = True
                        quieto_desde = None

                    if arranco and tipo == 'avance':
                        progreso = max(
                            progreso,
                            self.recorrido
                        )

                    detenido = (
                        not self.activo and
                        max(
                            abs(self.rpm_left),
                            abs(self.rpm_right)
                        ) <= 2.0
                    )

                    if detenido and (
                        arranco or interrumpido
                    ):
                        quieto_desde = quieto_desde or now

                        if now - quieto_desde > 0.4:
                            break

                    elif not detenido:
                        quieto_desde = None

                    if (
                        not arranco and
                        not interrumpido and
                        now - inicio > 2.0
                    ):
                        raise RuntimeError(
                            'Movimiento no iniciado'
                        )

                    if now - self._t_pub > 0.5:
                        self._t_pub = now

                        self.publicar_estado(
                            'detenido' if interrumpido
                            else 'en_movimiento',
                            min(
                                total,
                                acumulado + progreso
                            ) * escala
                            if tipo == 'avance' else 0.0
                        )

                    if now > limite:
                        raise RuntimeError(
                            'Tiempo de movimiento agotado'
                        )

                if tipo == 'avance':

                    if arranco:
                        progreso = max(
                            progreso,
                            self.recorrido
                        )

                    acumulado += progreso

                    if acumulado > total + 3.0:
                        raise RuntimeError(
                            'Avance excede objetivo'
                        )

                    restante = max(
                        0.0, total - acumulado
                    )

                else:
                    restante = abs(
                        yaw_objetivo - self.yaw_deg
                    )

                    acumulado = abs(
                        self.yaw_deg - yaw_original
                    )

                print(
                    f'Avance acumulado: {acumulado:.2f} | '
                    f'Pendiente: {restante:.2f}',
                    flush=True
                )

                if interrumpido:

                    self.esperar_liberacion(
                        acumulado * escala
                        if tipo == 'avance' else 0.0,
                        tipo, yaw_original
                    )

                    continue

                if restante > tolerancia:
                    raise RuntimeError(
                        'Movimiento incompleto sin STOP'
                    )

                print('TRAMO COMPLETADO', flush=True)
                return

        except BaseException:

            self.safety_latched = True
            self.cancelar()

            self.publicar_estado(
                'interrumpido',
                parcial_cm=(
                    acumulado * escala
                    if tipo == 'avance' else 0.0
                ),
                detalle='Mision cancelada'
            )

            raise

    def correr_pasos(self, pasos, titulo, fraccion_cm=0.0, pausa=None):
        """Ejecuta una lista de pasos (giro/avance) y mantiene la posicion estimada.
        fraccion_cm > 0: cada avance se parte en trozos de ese largo con una pausa entre
        ellos (avanza "a tirones", mas lento en promedio). No cambia la velocidad del ESP32."""
        pausa = self.p['pausa'] if pausa is None else float(pausa)
        if fraccion_cm and fraccion_cm > 0:
            trozos = []
            for tipo, v in pasos:
                if tipo == 'avance' and v > fraccion_cm:
                    k = int(math.ceil(v / fraccion_cm))
                    trozos += [('avance', round(v / k, 2))] * k
                else:
                    trozos.append((tipo, v))
            pasos = trozos
        print(f'\n{titulo}')
        for i, (tipo, v) in enumerate(pasos, 1):
            txt = (f'girar {abs(v)} grados a la {"IZQUIERDA" if v > 0 else "DERECHA"}'
                   if tipo == 'giro' else f'avanzar {v} cm')
            print(f'  {i}. {txt}')
        rumbo_referencia = None

        for i, (tipo, v) in enumerate(pasos, 1):
            if self.p['confirmar']:
                input(f'Enter para el paso {i}...')
                self.girar_ruedas(0.3)
            self.paso, self.total = i, len(pasos)
            print(f'Paso {i}/{len(pasos)}: {tipo} {v}')
            self.verificar_sensores()

            if rumbo_referencia is None:
                rumbo_referencia = self.yaw_deg

                print(
                    f'REFERENCIA INICIAL: {rumbo_referencia:.2f}',
                    flush=True
                )

            if tipo == 'giro':
                rumbo_referencia += (
                    self.p['signo_giro'] * v /
                    self.p['escala_giro']
                )

            self.ejecutar(tipo, v, rumbo_referencia)

            error_final = envolver_deg(
                self.yaw_deg - rumbo_referencia
            )

            print(
                f'RUMBO FINAL: {self.yaw_deg:.2f} | '
                f'OBJETIVO: {rumbo_referencia:.2f} | '
                f'ERROR: {error_final:+.2f} grados',
                flush=True
            )

            self.terminar_paso(tipo, v)
            self.girar_ruedas(pausa)

    def buscar_camara(self, base='/sys/class/video4linux'):
        """Indice de /dev/videoN de la camara por NOMBRE (el numero cambia si el USB se reinicia).
        Espera hasta camara_espera s a que aparezca. camara>=0 fuerza ese indice."""
        import glob, os
        if int(self.p['camara']) >= 0:
            return int(self.p['camara'])
        nombre = str(self.p['camara_nombre']).lower()
        fin = time.monotonic() + float(self.p['camara_espera'])
        while True:
            for d in sorted(glob.glob(os.path.join(base, 'video*'))):
                try:
                    with open(os.path.join(d, 'name')) as f:
                        n = f.read().strip()
                    with open(os.path.join(d, 'index')) as f:
                        idx = f.read().strip()
                except OSError:
                    continue
                if nombre in n.lower() and idx == '0':        # nodo de imagen, no de metadatos
                    return int(os.path.basename(d)[5:])
            if time.monotonic() >= fin:
                raise RuntimeError(f'No aparece la camara "{self.p["camara_nombre"]}" '
                                   f'(revisa el USB con lsusb y v4l2-ctl --list-devices)')
            self.girar_ruedas(0.5)

    def verificar_tag(self, id_esperado):
        """Abre la camara, lee el AprilTag de la estacion y revisa que este a ~tag_dist_cm."""
        try:
            import cv2
            import numpy as np
            import apriltag_scan as at      # apriltag_scan.py debe estar junto a este archivo
        except ImportError as e:
            raise RuntimeError(f'Falta una libreria para leer el AprilTag: {e}')
        cam = self.buscar_camara()
        print(f'Camara: /dev/video{cam}')
        cap = cv2.VideoCapture(cam, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        if not cap.isOpened():
            raise RuntimeError('No se pudo abrir la camara (otro programa la esta usando?)')
        det = at.make_detector()
        K = dist = None
        lecturas, descartados = [], 0
        fin = time.monotonic() + float(self.p['tag_timeout'])
        try:
            while time.monotonic() < fin and len(lecturas) < 5:
                ok, frame = cap.read()
                if not ok:
                    continue
                if descartados < 5:             # primeros cuadros: la camara se esta ajustando
                    descartados += 1
                    continue
                if K is None:
                    h, w = frame.shape[:2]
                    K, dist = at.load_intrinsics(self.p['calib'] or None, w, h)
                tags, _, _ = at.process(frame, det, float(self.p['tag_size']), K, dist)
                lecturas += [t for t in tags if t['id'] == id_esperado]
        finally:
            cap.release()
        if len(lecturas) < 3:
            raise RuntimeError(f'No se vio el AprilTag {id_esperado} en {self.p["tag_timeout"]} s')
        med = lambda k: float(np.median([t[k] for t in lecturas]))
        r = {'id': id_esperado, 'x_cm': med('x') * 100, 'z_cm': med('z') * 100,
             'yaw_deg': float(np.degrees(med('yaw')))}
        esperado, tol = float(self.p['tag_dist_cm']), float(self.p['tag_tol_cm'])
        if abs(r['z_cm'] - esperado) > tol:
            raise RuntimeError(f'AprilTag {id_esperado} visto a {r["z_cm"]:.1f} cm; '
                               f'se esperaban {esperado:.0f} +/- {tol:.0f} cm')
        return r

    def cb_rfid(self, m):
        if self._espera_rfid and str(m.data).strip():
            self._rfid = str(m.data).strip()

    def leer_rfid(self, estacion):
        """Espera una tarjeta en el topic RFID (o Enter si rfid_simulado). Regresa el UID."""
        if self.p['rfid_simulado']:
            input('RFID simulado: presiona Enter como si leyeras la tarjeta...')
            uid = 'SIMULADO'
        else:
            self._rfid, self._espera_rfid = None, True
            fin = time.monotonic() + float(self.p['rfid_timeout'])
            while time.monotonic() < fin and self._rfid is None:
                time.sleep(0.05)
            self._espera_rfid = False
            if self._rfid is None:
                raise RuntimeError(f'No se leyo ninguna tarjeta RFID en {self.p["rfid_timeout"]} s '
                                   f'(topic {self.p["rfid_topic"]})')
            uid = self._rfid
        esperado = RFID_ESPERADO.get(estacion)
        if esperado and uid.upper() != str(esperado).upper():
            raise RuntimeError(f'Tarjeta {uid} no es la de {estacion} (se esperaba {esperado})')
        return uid

    def cancelar(self):
        for _ in range(5):
            self.pub_giro.publish(Float32(data=0.0))
            self.pub_dist.publish(Float32(data=0.0))
            time.sleep(0.05)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = RutasAGV()

    executor = SingleThreadedExecutor()
    executor.add_node(n)

    ros_thread = threading.Thread(
        target=executor.spin,
        daemon=True
    )
    ros_thread.start()
    nombre = str(n.p['ruta']).upper()
    salida = str(n.p['salida']).upper()
    movio = False
    try:
        if salida not in RUTAS or nombre not in RUTAS[salida]:
            print('Usa salida S1, S2, S3 o S4 y ruta E1, E2, E3 o E4'); return
        pasos = movimientos(salida, nombre, n.p['usar_manual'])
        print(f'\nRuta {salida} -> {nombre}   (el AGV debe mirar a {INICIO_DEG[salida]} grados del mapa)')
        for i, (tipo, v) in enumerate(pasos, 1):
            txt = (f'girar {abs(v)} grados a la {"IZQUIERDA" if v > 0 else "DERECHA"}'
                   if tipo == 'giro' else f'avanzar {v} cm')
            print(f'  {i}. {txt}')
        if not n.p['mover']:
            print('\nModo PRUEBA: no se envio nada. Agrega -p mover:=true'); return
        n.esperar_conexion()
        x0, y0 = RUTAS[salida][nombre][0][0]
        n.pos = [x0, y0, float(INICIO_DEG[salida])]
        n.salida, n.ruta, n.total = salida, nombre, len(pasos)
        n.publicar_estado('listo')

        rumbo_referencia = None

        for i, (tipo, v) in enumerate(pasos, 1):
            n.paso = i
            if n.p['confirmar']:
                input(f'Enter para el paso {i}...')
                n.girar_ruedas(0.3)
            esc = n.p['escala_giro'] if tipo == 'giro' else n.p['escala_distancia']
            unidad = 'grados' if tipo == 'giro' else 'cm'
            print(f'Paso {i}/{len(pasos)}: {tipo} {v} {unidad} reales (se manda {round(v / esc, 2)})')
            n.verificar_sensores()

            if rumbo_referencia is None:
                rumbo_referencia = n.yaw_deg

                print(
                    f'REFERENCIA INICIAL: {rumbo_referencia:.2f}',
                    flush=True
                )

            if tipo == 'giro':
                rumbo_referencia += (
                    n.p['signo_giro'] * v /
                    n.p['escala_giro']
                )

            movio = True

            n.ejecutar(tipo, v, rumbo_referencia)

            error_final = envolver_deg(
                n.yaw_deg - rumbo_referencia
            )

            print(
                f'RUMBO FINAL: {n.yaw_deg:.2f} | '
                f'OBJETIVO: {rumbo_referencia:.2f} | '
                f'ERROR: {error_final:+.2f} grados',
                flush=True
            )

            n.terminar_paso(tipo, v)
            n.girar_ruedas(n.p['pausa'])
        movio = False
        print('RUTA TERMINADA: el AGV debe estar frente al tag de la estacion.')
        if not n.p['completo']:
            for _ in range(3):
                n.publicar_estado('ruta_terminada')
                n.girar_ruedas(0.2)
            print('Agrega -p completo:=true para leer el AprilTag, el RFID y salir.')
            return

        n.salida_destino = SALIDA_DE.get(nombre, '')
        xf, yf = RUTAS[salida][nombre][0][-1]
        rumbo_f = float(RUTAS[salida][nombre][1])

        # 1) AprilTag de la estacion (E3 -> tag 3) a ~tag_dist_cm (30 cm por defecto)
        n.fase = 'tag'
        if n.p['usar_tag']:
            n.publicar_estado('verificando_tag')
            n.tag = n.verificar_tag(int(nombre[1:]))
            n.girar_ruedas(0.3)          # refresca /agv/debug despues de usar la camara
            print(f'AprilTag {n.tag["id"]} OK: a {n.tag["z_cm"]:.1f} cm, '
                  f'lateral {n.tag["x_cm"]:+.1f} cm, yaw {n.tag["yaw_deg"]:+.1f} grados')
        else:
            print('AprilTag omitido (usar_tag:=false).')
        # Las rutas terminan con el FRENTE a 30 cm del tag. Si el tag se lee mas lejos
        # (tag_dist_cm), el AGV esta esa diferencia mas atras en la misma linea.
        atras = (float(n.p['tag_dist_cm']) - 30.0) if n.p['usar_tag'] else 0.0
        n.pos = [xf - atras * math.cos(math.radians(rumbo_f)),
                 yf - atras * math.sin(math.radians(rumbo_f)), rumbo_f]
        n.publicar_estado('tag_ok' if n.p['usar_tag'] else 'detenido')

        # 2) Acercarse al lector y leer la tarjeta RFID  ->  "llego a la estacion"
        n.fase = 'rfid'
        pasos_rfid = [(t, float(v)) for t, v in PASOS_RFID.get(nombre, [])]
        if pasos_rfid:
            movio = True
            n.correr_pasos(pasos_rfid, 'Acercarse al lector RFID (lento, por tramos)',
                           fraccion_cm=float(n.p['rfid_paso_cm']), pausa=float(n.p['rfid_pausa']))
            movio = False
        n.publicar_estado('buscando_rfid')
        n.rfid = n.leer_rfid(nombre)
        print(f'RFID leido: {n.rfid}  ->  LLEGO a la estacion {nombre}')
        n.pos[0], n.pos[1] = xf, yf
        for _ in range(5):               # se sostiene ~2.5 s para que el publicador lo mande a AWS
            n.publicar_estado('llego')
            n.girar_ruedas(0.5)

        # 3) Irse a la salida mas cercana
        n.fase = 'salida'
        salida_f, pasos_sal = pasos_a_salida(nombre, n.pos[2])
        movio = True
        n.correr_pasos(pasos_sal, f'Ir a la salida {salida_f}')
        movio = False
        xs, ys = RUTAS[salida_f][nombre][0][0]
        n.pos = [xs, ys, float(INICIO_DEG[salida_f])]
        for _ in range(3):
            n.publicar_estado('en_salida')
            n.girar_ruedas(0.2)
        print(f'LISTO: el AGV esta en la salida {salida_f}.')
    except KeyboardInterrupt:
        print('\nInterrumpido.')
        n.publicar_estado('interrumpido')
    except RuntimeError as e:
        print('DETENIDO:', e)
        n.publicar_estado('error', detalle=str(e))
    finally:
        if movio:
            n.cancelar()
        executor.shutdown()
        ros_thread.join(timeout=2.0)
        n.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

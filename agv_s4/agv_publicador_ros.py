#!/usr/bin/env python3
"""
Se corre EN LA RUBIK PI 3. Manda la posición y el estado del AGV
DIRECTO a AWS IoT Core por internet (no pasa por la Raspberry).

Lee la posición REAL del AGV desde ROS 2:
  --pose ruta  (por defecto) -> /agv/ruta_estado, lo publica rutas_agv.py (salida, ruta,
                                posición estimada en el mapa y estado)
  --pose amcl                -> /amcl_pose, coordenadas en el mapa (usar con Nav2)
  --pose odom                -> /odom, coordenadas desde donde arrancó el robot
  --simulado                 -> datos inventados, para probar solo la conexión a AWS

Uso (dentro de la carpeta con los certificados):
    source /opt/ros/jazzy/setup.bash
    cd ~/agv-01
    python3 ~/agv_publicador_ros.py
Si la red bloquea el puerto 8883:
    python3 ~/agv_publicador_ros.py --puerto 443

Dependencia: sudo apt install python3-paho-mqtt
"""
import argparse
import json
import random
import ssl
import threading
import time
import urllib.request
from pathlib import Path

import paho.mqtt.client as mqtt

ap = argparse.ArgumentParser()
ap.add_argument("--puerto", type=int, default=8883, choices=[8883, 443])
ap.add_argument("--periodo", type=float, default=1.0, help="Segundos entre envíos")
ap.add_argument("--pose", choices=["ruta", "amcl", "odom"], default="ruta")
ap.add_argument("--origen", default="S1", help="(solo amcl/odom/simulado) salida de donde sale: S1...S4")
ap.add_argument("--objetivo", default="E1", help="(solo amcl/odom/simulado) estación a la que va: E1...E4")
ap.add_argument("--salida", default=None,
                help="Forzar la salida por la que se va (si no, se saca de SALIDAS)")
ap.add_argument("--topic-seguridad", default="fabrica/seguridad/personas",
                help="Topic MQTT donde el sistema de deteccion de personas manda ALL_CLEAR / CAUTION / STOP")
ap.add_argument("--simulado", action="store_true", help="Datos falsos, sin ROS")
args = ap.parse_args()

# Salida por la que se va el AGV según la estación a la que va (la más cercana).
# EDITA esta tabla con tus nombres reales.
SALIDAS = {
    "E1": "S1",
    "E2": "S2",
    "E3": "S3",
    "E4": "S4",
}


def salida_de(estacion):
    return args.salida or SALIDAS.get(estacion, "")


SALIDA = salida_de(args.objetivo)

cfg = json.loads((Path.home() / "agv-01/agv.json").read_text())
THING = cfg["thing"]          # agv-01 (también es el client ID)
ENDPOINT = cfg["endpoint"]    # xxxxxxxx-ats.iot.us-east-1.amazonaws.com
TOPIC = f"fabrica/agv/{THING}/posicion"

ROOT_CA = Path.home() / "agv-01/A1/AmazonRootCA1.pem"
if not ROOT_CA.exists():
    with urllib.request.urlopen("https://www.amazontrust.com/repository/AmazonRootCA1.pem") as r:
        ROOT_CA.write_bytes(r.read())

# ---------------------------------------------------------------- lectura ROS
_seg = {"valor": "", "pub": None}   # ultimo nivel de seguridad recibido y publicador ROS
NIVELES = ("ALL_CLEAR", "CAUTION", "STOP")


def normalizar_nivel(payload):
    """Acepta 'STOP', '"STOP"' o JSON {"estado"/"state"/"status"/"nivel"/"level": "STOP"}.
    Cualquier cosa desconocida se trata como STOP (a prueba de fallos)."""
    txt = payload.decode("utf-8", "replace") if isinstance(payload, (bytes, bytearray)) else str(payload)
    txt = txt.strip()
    try:
        obj = json.loads(txt)
        if isinstance(obj, dict):
            for k in ("estado", "state", "status", "nivel", "level", "seguridad"):
                if k in obj:
                    txt = str(obj[k])
                    break
        else:
            txt = str(obj)
    except ValueError:
        pass
    txt = txt.strip().strip('"').upper().replace(" ", "_")
    return txt if txt in NIVELES else "STOP"


_ultima = {"x": None, "y": None, "v": 0.0, "vx": 0.0, "wz": 0.0, "ruta": None}


def _hilo_ros():
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry

    rclpy.init()
    nodo = rclpy.create_node("agv_publicador")

    def cb_amcl(m):
        _ultima["x"] = m.pose.pose.position.x
        _ultima["y"] = m.pose.pose.position.y

    def cb_odom(m):
        if args.pose == "odom":
            _ultima["x"] = m.pose.pose.position.x
            _ultima["y"] = m.pose.pose.position.y
        t = m.twist.twist
        _ultima["vx"] = t.linear.x      # m/s, con signo (+ = adelante)
        _ultima["wz"] = t.angular.z     # rad/s, con signo (+ = giro a la izquierda)
        _ultima["v"] = abs(t.linear.x) + abs(t.angular.z) * 0.1

    def cb_ruta(m):
        try:
            _ultima["ruta"] = json.loads(m.data)
        except ValueError:
            pass

    from std_msgs.msg import String
    _seg["pub"] = nodo.create_publisher(String, "/agv/seguridad", 10)
    if args.pose == "ruta":
        nodo.create_subscription(String, "/agv/ruta_estado", cb_ruta, 10)
    if args.pose == "amcl":
        nodo.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", cb_amcl, 10)
    nodo.create_subscription(Odometry, "/odom", cb_odom, 10)
    rclpy.spin(nodo)


def leer_agv():
    """Devuelve x, y, estación objetivo y estado; None si aún no hay pose."""
    if args.simulado:
        return {
            "x": round(2.0 + random.uniform(-0.2, 0.2), 3),
            "y": round(3.5 + random.uniform(-0.2, 0.2), 3),
            "origen": args.origen,
            "estacion_objetivo": args.objetivo,
            "salida": SALIDA,
            "velocidad_lineal": round(random.uniform(0, 0.2), 3),
            "velocidad_angular": round(random.uniform(-0.3, 0.3), 3),
            "estado": random.choice(["en_movimiento", "detenido"]),
        }
    if args.pose == "ruta":
        r = _ultima["ruta"]
        if r is None:
            return None
        return {
            "x": round(r["x_cm"] / 100.0, 3),          # cm del mapa -> metros
            "y": round(r["y_cm"] / 100.0, 3),
            "origen": r["salida"],                     # S1...S4
            "estacion_objetivo": r["ruta"],            # E1...E4 (destino)
            "salida": r.get("salida_destino") or salida_de(r["ruta"]),   # salida por la que se va después
            "fase": r.get("fase", ""),                 # ruta | tag | rfid | salida
            "rfid": bool(r.get("rfid")),               # True cuando se leyó la tarjeta en la estación
            "rfid_uid": r.get("rfid", ""),             # UID de la tarjeta (texto)
            "tag_id": r.get("tag_id"),                 # AprilTag leído en la estación
            "tag_dist_cm": r.get("tag_dist_cm"),
            "velocidad_lineal": round(r.get("v_cm_s", 0.0) / 100.0, 3),   # m/s
            "velocidad_angular": 0.0,                  # el ESP32 no la reporta
            "estado": r["estado"],   # listo|en_movimiento|detenido|verificando_tag|tag_ok|buscando_rfid|llego|en_salida|error
        }
    if _ultima["x"] is None:
        return None
    return {
        "x": round(_ultima["x"], 3),
        "y": round(_ultima["y"], 3),
        "origen": args.origen,
        "estacion_objetivo": args.objetivo,
        "salida": SALIDA,
        "velocidad_lineal": round(_ultima["vx"], 3),
        "velocidad_angular": round(_ultima["wz"], 3),
        "estado": "en_movimiento" if _ultima["v"] > 0.02 else "detenido",
    }


if not args.simulado:
    threading.Thread(target=_hilo_ros, daemon=True).start()

# ---------------------------------------------------------------- MQTT / AWS


def al_conectar(client, userdata, flags, rc, *extra):
    print("Conectado a AWS IoT Core" if rc == 0 else f"Error al conectar: rc={rc}", flush=True)
    if rc == 0:   # (re)suscribirse en cada conexion
        client.subscribe(args.topic_seguridad, qos=1)
        print("Escuchando seguridad en", args.topic_seguridad, flush=True)


def al_mensaje(client, userdata, msg):
    nivel = normalizar_nivel(msg.payload)
    if nivel != _seg["valor"]:
        print(f"SEGURIDAD: {nivel}", flush=True)
    _seg["valor"] = nivel
    if _seg["pub"] is not None:   # reenviar al nodo de rutas por ROS (se repite cada mensaje = latido)
        from std_msgs.msg import String
        _seg["pub"].publish(String(data=nivel))


def al_desconectar(client, userdata, *extra):
    print("Desconectado; reintentando...", flush=True)


try:  # paho-mqtt 2.x
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=THING)
except AttributeError:  # paho-mqtt 1.x (el de apt en Ubuntu 24.04)
    c = mqtt.Client(client_id=THING)

c.on_connect = al_conectar
c.on_disconnect = al_desconectar
c.on_message = al_mensaje

ctx = ssl.create_default_context(cafile=str(ROOT_CA))
ctx.load_cert_chain(str(Path.home() / "agv-01/A1/device.pem.crt"), str(Path.home() / "agv-01/A1/private.pem.key"))
if args.puerto == 443:
    ctx.set_alpn_protocols(["x-amzn-mqtt-ca"])
c.tls_set_context(ctx)
c.reconnect_delay_set(min_delay=1, max_delay=30)

c.connect(ENDPOINT, args.puerto, keepalive=60)
c.loop_start()

try:
    while True:
        datos = leer_agv()
        if datos is None:
            fuente = {"ruta": "/agv/ruta_estado (corre rutas_agv.py con mover:=true)",
                      "amcl": "/amcl_pose", "odom": "/odom"}[args.pose]
            print(f"Esperando datos de ROS en {fuente}...", flush=True)
        else:
            datos["seguridad"] = _seg["valor"]
            datos["ts"] = int(time.time() * 1000)
            c.publish(TOPIC, json.dumps(datos), qos=1)
            print(TOPIC, datos, flush=True)
        time.sleep(args.periodo)
except KeyboardInterrupt:
    pass
finally:
    c.loop_stop()
    c.disconnect()

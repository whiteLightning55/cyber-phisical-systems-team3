#!/usr/bin/env python3
"""RFID -> AWS IoT (cuenta 2) + ROS, usando los códigos validados main.py y MFRC522.py.

Bloque 33 = contador (formato value block). Por cada tarjeta:
  leer -> +1 -> reseleccionar -> escribir -> verificar -> publicar (cuenta 2 y ROS).
Si algo falla en la tarjeta, NO se publica.

Ejecutar:
    cd ~/agv-01
    source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=3
    python3 ana.py
No ejecutar al mismo tiempo que main.py (ambos usan el SPI).
"""
import json
import sys
import threading
import time
from pathlib import Path

import paho.mqtt.client as mqtt

import main as rfid          # código validado: crea rfid.reader (bus 12, 1 MHz)

try:
    import rclpy
    from std_msgs.msg import String
except ImportError:          # sin ROS: solo AWS
    rclpy = None

CARPETA = Path(__file__).resolve().parent
A2 = CARPETA / "A2"          # certificados cuenta 2
BLOQUE = 33

# ---- AWS cuenta 2 ----
BROKER2 = "a1rb17e8n5bixf-ats.iot.us-east-1.amazonaws.com"
PUERTO2 = 8883
TOPICO2 = "obstruction/AGV"
CLIENT_ID2 = "rubik-agv-rfid"
PREFIJO2 = "b5b109dcbb1c5082e55731d32a0a270ff20a57afe94b1bbe2b1848d0dd6a8f7c"
CA2 = A2 / "AmazonRootCA1_2.pem"
CERT2 = A2 / f"{PREFIJO2}-certificate.pem.crt"
KEY2 = A2 / f"{PREFIJO2}-private.pem.key"

conectado = threading.Event()      # se activa cuando AWS está conectado


# ---------- Lector ----------
def reiniciar_campo():
    """Apaga la antena 0.5 s para que cualquier tarjeta en el lector se reinicie."""
    rfid.reader.MFRC522_StopCrypto1()
    rfid.reader._clear_bits(rfid.reader.TxControlReg, 0x03)   # antena OFF
    time.sleep(0.5)
    rfid.reader._antenna_on()                                  # antena ON
    time.sleep(0.1)


# ---------- AWS IoT ----------
def nuevo_cliente(client_id):
    """Cliente MQTT compatible con paho 1.x y 2.x."""
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    except AttributeError:                      # paho-mqtt 1.x
        c = mqtt.Client(client_id=client_id)

    def on_connect(client, userdata, *args):
        conectado.set()

    def on_disconnect(client, userdata, *args):
        conectado.clear()
        print(f"[aws] desconectado: {args}", flush=True)

    c.on_connect = on_connect
    c.on_disconnect = on_disconnect
    return c


def conectar_aws2():
    try:
        c = nuevo_cliente(CLIENT_ID2)
        c.tls_set(ca_certs=str(CA2), certfile=str(CERT2), keyfile=str(KEY2))
        c.connect_async(BROKER2, PUERTO2, keepalive=30)   # reconecta solo si se cae
        c.loop_start()
        if not conectado.wait(10):
            print("AVISO: AWS no conectó en 10 s; se sigue intentando en segundo plano.", flush=True)
        return c
    except Exception as e:
        print("AVISO: no se pudo iniciar AWS:", e, flush=True)
        return None


def publicar(c, topico, msg):
    """Publica; si no hay conexión espera hasta 5 s y reintenta una vez."""
    for intento in range(2):
        if not conectado.wait(5):
            print("ERROR al publicar: AWS sin conexión", flush=True)
            return
        try:
            info = c.publish(topico, msg, qos=1)
            info.wait_for_publish(5)
            if info.is_published():
                print("Publicado " + msg, flush=True)
                return
        except Exception as e:
            print(f"Reintentando publicación ({e})", flush=True)
            time.sleep(0.5)
    print("ERROR al publicar: " + msg, flush=True)


# ---------- ROS ----------
def iniciar_ros():
    if rclpy is None:
        print("AVISO: rclpy no disponible (haz source de ROS). Solo AWS.", flush=True)
        return None, None
    rclpy.init()
    nodo = rclpy.create_node("rfid_lector")
    return nodo, nodo.create_publisher(String, "/agv/rfid", 10)


# ---------- Tarjeta (todo con funciones de main.py) ----------
def contador_en_tarjeta(uid):
    """Lee el bloque 33. Regresa el contador actual, o None si no se puede usar."""
    data = rfid.read_block_with_retry(uid, BLOQUE)
    if data is None:
        print("Bloque 33 no legible: no se publica", flush=True)
        return None
    if all(b == 0 for b in data):
        return 0                                   # bloque vacío: empieza en 0
    valor = rfid.decode_value_block(data, BLOQUE)
    if valor is None:
        print("Bloque 33 tiene datos que no son un contador: no se sobrescribe", flush=True)
    return valor


def esperar_retiro():
    """Espera a que la tarjeta se retire, para no contarla varias veces."""
    while True:
        uid = rfid.select_card(timeout=0.3, quiet=True)
        if uid is None:
            return
        rfid.reader.MFRC522_StopCrypto1()
        rfid.reader.MFRC522_HaltA()
        time.sleep(0.2)


def main():
    print(f"Lector RC522 VersionReg: 0x{rfid.reader.get_version():02X}", flush=True)
    reiniciar_campo()

    cliente = conectar_aws2()
    nodo, pub_ros = iniciar_ros()
    print(f"Listo. Topic AWS: {TOPICO2}. Acerca la tarjeta.", flush=True)
    try:
        while True:
            uid = rfid.select_card(timeout=0.3, quiet=True)
            if uid is None:
                time.sleep(0.1)
                continue

            actual = contador_en_tarjeta(uid)
            if actual is not None:
                n = actual + 1
                datos = rfid.make_value_block(n, BLOQUE)

                uid_w = rfid.reselect_card(uid)      # tarjeta fresca antes de escribir
                if uid_w is None:
                    print("No se pudo reseleccionar la tarjeta: no se publica", flush=True)
                elif rfid.write_block(uid_w, BLOQUE, datos) and rfid.verify_write(uid_w, BLOQUE, datos):
                    uid_txt = "".join(f"{b:02X}" for b in uid[:4])

                    # ROS
                    if pub_ros is not None:
                        pub_ros.publish(String(data=uid_txt))
                        print("ROS /agv/rfid ->", uid_txt, flush=True)

                    # AWS cuenta 2
                    if cliente is not None:
                        msg = json.dumps({
                            "device_id": "rubik_agv_rfid",
                            "timestamp": int(time.time()),
                            "rfid": True,
                            "n": n,
                        })
                        publicar(cliente, TOPICO2, msg)
                else:
                    print("No se pudo escribir/verificar el contador: no se publica", flush=True)

            rfid.reader.MFRC522_StopCrypto1()
            rfid.reader.MFRC522_HaltA()
            esperar_retiro()
    except KeyboardInterrupt:
        pass
    finally:
        rfid.reader.MFRC522_StopCrypto1()
        rfid.reader.close()
        if nodo is not None:
            nodo.destroy_node()
            rclpy.shutdown()
        if cliente is not None:
            cliente.loop_stop()
            cliente.disconnect()


if __name__ == "__main__":
    sys.exit(main())

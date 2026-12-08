#!/usr/bin/env python3
"""RFID MFRC522 (SPI) -> AWS IoT Core, para la Rubik Pi.

Lee el BLOQUE 33. Si la lectura es correcta, suma 1 al contador (guardado en un archivo,
no se pierde al reiniciar) y publica en  fabrica/agv/agv-01/rfid :
    {"rfid": true, "n": <contador>, "uid": "<UID>"}
Si el bloque 33 no se puede leer, NO publica.
Además publica el UID (std_msgs/String) en el topic ROS /agv/rfid, que es lo que esperan
rutas_agv.py (llegada a estación) y agv_publicador_ros.py (estado rfid/llego en AWS).

Ejecutar en la carpeta que tiene agv.json, device.pem.crt, private.pem.key y AmazonRootCA1.pem:
    source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=3
    python3 rfid_aws.py
Dependencias: spidev, paho-mqtt   (sudo apt install python3-spidev python3-paho-mqtt)
ROS 2 (rclpy) viene con el source de arriba; si no está, el script sigue y solo publica a AWS.
"""
import json
import ssl
import sys
import time
from pathlib import Path

import paho.mqtt.client as mqtt
import spidev

try:
    import rclpy
    from std_msgs.msg import String
except ImportError:  # sin ROS: solo AWS
    rclpy = None

# ================= CAMBIA SOLO ESTO =================
SPI_BUS = 12            # /dev/spidev<SPI_BUS>.<SPI_DEV>   (revisa con: ls /dev/spidev*)
SPI_DEV = 0
SPI_HZ = 1_000_000
CARPETA = Path(__file__).resolve().parent     # carpeta con agv.json y certificados
PUERTO = 8883          # 443 si la red bloquea 8883
# El pin RST del lector va a 3.3 V (o a un GPIO en alto). No hace falta controlarlo aquí.
# ====================================================

BLOQUE = 33
LLAVE_A = [0xFF] * 6   # llave de fábrica; cámbiala si tu tarjeta usa otra
ARCHIVO_CONTADOR = CARPETA / "rfid_contador.txt"

# ---------- driver mínimo MFRC522 sobre spidev ----------
CommandReg, CommIEnReg, CommIrqReg, DivIrqReg = 0x01, 0x02, 0x04, 0x05
ErrorReg, Status2Reg, FIFODataReg, FIFOLevelReg = 0x06, 0x08, 0x09, 0x0A
ControlReg, BitFramingReg, ModeReg, TxControlReg, TxASKReg = 0x0C, 0x0D, 0x11, 0x14, 0x15
CRCResultRegH, CRCResultRegL = 0x21, 0x22
TModeReg, TPrescalerReg, TReloadRegH, TReloadRegL = 0x2A, 0x2B, 0x2C, 0x2D
IDLE, CALCCRC, TRANSCEIVE, MFAUTHENT, SOFTRESET = 0x00, 0x03, 0x0C, 0x0E, 0x0F


class MFRC522:
    def __init__(self, bus, dev, hz):
        self.spi = spidev.SpiDev()
        self.spi.open(bus, dev)
        self.spi.max_speed_hz = hz
        self.spi.mode = 0
        self.w(CommandReg, SOFTRESET)
        time.sleep(0.05)
        self.w(TModeReg, 0x8D); self.w(TPrescalerReg, 0x3E)
        self.w(TReloadRegL, 30); self.w(TReloadRegH, 0)
        self.w(TxASKReg, 0x40); self.w(ModeReg, 0x3D)
        self.set_bits(TxControlReg, 0x03)  # antena ON

    def w(self, reg, val):
        self.spi.xfer2([(reg << 1) & 0x7E, val])

    def r(self, reg):
        return self.spi.xfer2([((reg << 1) & 0x7E) | 0x80, 0])[1]

    def set_bits(self, reg, mask):
        self.w(reg, self.r(reg) | mask)

    def clear_bits(self, reg, mask):
        self.w(reg, self.r(reg) & (~mask & 0xFF))

    def _a_tarjeta(self, cmd, data):
        irq_en, wait_irq = (0x12, 0x10) if cmd == MFAUTHENT else (0x77, 0x30)
        self.w(CommIEnReg, irq_en | 0x80)
        self.clear_bits(CommIrqReg, 0x80)
        self.set_bits(FIFOLevelReg, 0x80)
        self.w(CommandReg, IDLE)
        for b in data:
            self.w(FIFODataReg, b)
        self.w(CommandReg, cmd)
        if cmd == TRANSCEIVE:
            self.set_bits(BitFramingReg, 0x80)
        t0 = time.time()
        while True:
            n = self.r(CommIrqReg)
            if n & 0x01 or n & wait_irq or time.time() - t0 > 0.05:
                break
        self.clear_bits(BitFramingReg, 0x80)
        if time.time() - t0 > 0.05 or self.r(ErrorReg) & 0x1B or n & irq_en & 0x01:
            return False, [], 0
        datos, bits = [], 0
        if cmd == TRANSCEIVE:
            n = self.r(FIFOLevelReg)
            ultimos = self.r(ControlReg) & 0x07
            bits = (n - 1) * 8 + ultimos if ultimos else n * 8
            n = max(1, min(n, 16))
            datos = [self.r(FIFODataReg) for _ in range(n)]
        return True, datos, bits

    def crc(self, datos):
        self.clear_bits(DivIrqReg, 0x04)
        self.set_bits(FIFOLevelReg, 0x80)
        for b in datos:
            self.w(FIFODataReg, b)
        self.w(CommandReg, CALCCRC)
        t0 = time.time()
        while not self.r(DivIrqReg) & 0x04 and time.time() - t0 < 0.05:
            pass
        return [self.r(CRCResultRegL), self.r(CRCResultRegH)]

    def detectar(self):
        """Regresa el UID (lista de 4 bytes) si hay tarjeta, o None."""
        self.w(BitFramingReg, 0x07)
        ok, _, bits = self._a_tarjeta(TRANSCEIVE, [0x26])
        if not ok or bits != 0x10:
            return None
        self.w(BitFramingReg, 0x00)
        ok, d, _ = self._a_tarjeta(TRANSCEIVE, [0x93, 0x20])
        if not ok or len(d) != 5 or (d[0] ^ d[1] ^ d[2] ^ d[3]) != d[4]:
            return None
        buf = [0x93, 0x70] + d
        ok, _, bits = self._a_tarjeta(TRANSCEIVE, buf + self.crc(buf))
        return d[:4] if ok and bits == 0x18 else None

    def autenticar(self, bloque, llave, uid):
        ok, _, _ = self._a_tarjeta(MFAUTHENT, [0x60, bloque] + llave + uid)
        return ok and bool(self.r(Status2Reg) & 0x08)

    def leer(self, bloque):
        buf = [0x30, bloque]
        ok, d, _ = self._a_tarjeta(TRANSCEIVE, buf + self.crc(buf))
        return d if ok and len(d) == 16 else None

    def terminar(self):
        buf = [0x50, 0x00]
        self._a_tarjeta(TRANSCEIVE, buf + self.crc(buf))
        self.clear_bits(Status2Reg, 0x08)  # apaga cifrado


# ---------- AWS IoT ----------
def conectar_aws():
    cfg = json.loads((CARPETA / "agv.json").read_text())
    thing, endpoint = cfg["thing"], cfg["endpoint"]
    client_id = f"{thing}-rfid"            # distinto de "agv-01" (lo usa el publicador de posición)
    try:
        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
    except AttributeError:
        c = mqtt.Client(client_id=client_id)
    ctx = ssl.create_default_context(cafile=str(CARPETA / "AmazonRootCA1.pem"))
    ctx.load_cert_chain(str(CARPETA / "device.pem.crt"), str(CARPETA / "private.pem.key"))
    if PUERTO == 443:
        ctx.set_alpn_protocols(["x-amzn-mqtt-ca"])
    c.tls_set_context(ctx)
    c.connect(endpoint, PUERTO, keepalive=30)
    c.loop_start()
    return c, f"fabrica/agv/{thing}/rfid"


def iniciar_ros():
    """Crea el publicador de /agv/rfid. Regresa (nodo, publicador) o (None, None)."""
    if rclpy is None:
        print("AVISO: rclpy no disponible (haz source de ROS). Solo se publica a AWS.", flush=True)
        return None, None
    rclpy.init()
    nodo = rclpy.create_node("rfid_lector")
    return nodo, nodo.create_publisher(String, "/agv/rfid", 10)


def leer_contador():
    try:
        return int(ARCHIVO_CONTADOR.read_text().strip())
    except (OSError, ValueError):
        return 0


def main():
    lector = MFRC522(SPI_BUS, SPI_DEV, SPI_HZ)
    cliente, topico = conectar_aws()
    nodo, pub_ros = iniciar_ros()
    n = leer_contador()
    print(f"Listo. Topic: {topico}  contador actual: {n}. Acerca la tarjeta.", flush=True)
    try:
        while True:
            uid = lector.detectar()
            if uid is None:
                time.sleep(0.1)
                continue
            if lector.autenticar(BLOQUE, LLAVE_A, uid) and lector.leer(BLOQUE) is not None:
                n += 1
                ARCHIVO_CONTADOR.write_text(str(n))
                uid_txt = "".join(f"{b:02X}" for b in uid)
                if pub_ros is not None:
                    pub_ros.publish(String(data=uid_txt))   # ROS: /agv/rfid
                    print("ROS /agv/rfid ->", uid_txt, flush=True)
                msg = json.dumps({"rfid": True, "n": n, "uid": uid_txt})
                info = cliente.publish(topico, msg, qos=1)
                info.wait_for_publish(5)
                print(("Publicado " if info.is_published() else "ERROR al publicar "), msg, flush=True)
            else:
                print("Bloque 33 no legible: no se publica", flush=True)
            lector.terminar()
            time.sleep(1.0)      # evita doble lectura de la misma tarjeta
    except KeyboardInterrupt:
        pass
    finally:
        if nodo is not None:
            nodo.destroy_node()
            rclpy.shutdown()
        cliente.loop_stop()
        cliente.disconnect()


if __name__ == "__main__":
    sys.exit(main())

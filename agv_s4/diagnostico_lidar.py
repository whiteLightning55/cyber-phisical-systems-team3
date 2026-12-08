import math
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class Diagnostico(Node):

    def __init__(self):
        super().__init__('diagnostico_lidar')
        self.create_subscription(
            LaserScan, '/scan',
            self.callback,
            qos_profile_sensor_data
        )

    def callback(self, msg):
        r = np.asarray(msg.ranges, dtype=float)

        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment

        valid = (
            np.isfinite(r) &
            (r >= msg.range_min) &
            (r <= msg.range_max)
        )

        if not np.any(valid):
            return

        r = r[valid]
        a = a[valid] + math.pi

        x = 0.10 + r * np.cos(a)
        y = r * np.sin(a)

        dx = np.maximum(np.abs(x) - 0.155, 0)
        dy = np.maximum(np.abs(y) - 0.115, 0)

        d = np.hypot(dx, dy)

        ang = np.degrees(np.arctan2(y, x))

        sectores = {
            'FRENTE': np.abs(ang) <= 45,
            'IZQ': (ang > 45) & (ang < 135),
            'DER': (ang < -45) & (ang > -135),
            'ATRAS': np.abs(ang) >= 135
        }

        resultados = []

        for nombre, mask in sectores.items():
            if np.any(mask):
                distancia = np.min(d[mask]) * 100
                resultados.append(
                    f'{nombre}: {distancia:6.1f} cm'
                )
            else:
                resultados.append(f'{nombre}: SIN DATOS')

        i = np.argmin(d)

        print(
            ' | '.join(resultados) +
            f' | MIN: {d[i]*100:.1f} cm' +
            f' | ANG: {ang[i]:+.1f}°',
            flush=True
        )


rclpy.init()
node = Diagnostico()

try:
    rclpy.spin(node)
except KeyboardInterrupt:
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()

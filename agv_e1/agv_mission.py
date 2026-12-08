#!/usr/bin/env python3
"""
Mision del AGV en la Rubik Pi 3  (ROS 2 + rclpy)

  Publica : /cmd_vel  (geometry_msgs/Twist)
  Lee     : /odom     (nav_msgs/Odometry)   <- lo publica la ESP32 por micro-ROS

Modos (parametro `mode`):
  line    avanza `distance` metros en linea recta y se detiene            (default 2.0 m)
  square  recorre un cuadrado de lado `side` metros (4 lados + 4 giros de 90 grados)

Uso:
  source /opt/ros/jazzy/setup.bash
  python3 agv_mission.py --ros-args -p mode:=line   -p distance:=2.0
  python3 agv_mission.py --ros-args -p mode:=square -p side:=2.0 -p turn_dir:=left

La clase `Mission` es logica pura (no importa ROS) para poder probarla en simulacion.
"""
import math
from dataclasses import dataclass


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


@dataclass
class OdomSample:
    x: float
    y: float
    yaw: float
    v: float = 0.0
    w: float = 0.0


class Mission:
    """update(odom, now) -> (v, w, finished). Se llama ~20 Hz."""

    SETTLE, MOVE, TURN, PAUSE, DONE, ABORT = "SETTLE", "MOVE", "TURN", "PAUSE", "DONE", "ABORT"

    def __init__(self, mode="square", distance=2.0, side=2.0, speed=0.12, v_min=0.05,
                 turn_speed=0.7, turn_min=0.30, turn_dir="left",
                 stop_margin=0.01, turn_tol=0.035, turn_lead_s=0.25, settle_s=2.0, pause_s=0.8):
        self.mode = mode
        self.speed, self.v_min = speed, v_min
        self.turn_speed, self.turn_min = turn_speed, turn_min
        self.stop_margin, self.turn_tol, self.turn_lead_s = stop_margin, turn_tol, turn_lead_s
        self.settle_s, self.pause_s = settle_s, pause_s
        sign = 1.0 if turn_dir == "left" else -1.0          # +yaw = antihorario = izquierda
        if mode == "line":
            self.steps = [("move", distance)]
        elif mode == "square":
            self.steps = [("move", side), ("turn", sign * math.pi / 2.0)] * 4
        else:
            raise ValueError("mode debe ser 'line' o 'square'")
        self.state = self.SETTLE
        self.idx = -1
        self.t_state = None
        self.heading = None          # rumbo nominal del tramo actual (rad)
        self.start = None            # (x, y) al iniciar el tramo
        self.turn_retries = 0
        self.message = ""

    # ------------------------------------------------------------------
    def _enter(self, state, now):
        self.state, self.t_state = state, now

    def _next_step(self, odom, now):
        self.idx += 1
        if self.idx >= len(self.steps):
            self._enter(self.DONE, now)
            return
        kind, val = self.steps[self.idx]
        if kind == "move":
            self.start = (odom.x, odom.y)
            self._enter(self.MOVE, now)
        else:
            self.heading = wrap_pi(self.heading + val)
            self.turn_retries = 0
            self._enter(self.TURN, now)

    def _abort(self, msg, now):
        self.message = msg
        self._enter(self.ABORT, now)

    # ------------------------------------------------------------------
    def update(self, odom: OdomSample, now: float):
        if self.t_state is None:
            self.t_state = now
        el = now - self.t_state

        if self.state == self.SETTLE:
            # robot quieto unos segundos: la ESP32 calibra el giroscopio y el odom se estabiliza
            if el >= self.settle_s:
                self.heading = odom.yaw          # el rumbo inicial es el "frente" del cuadrado
                self._next_step(odom, now)
            return 0.0, 0.0, False

        if self.state == self.MOVE:
            dist = self.steps[self.idx][1]
            hx, hy = math.cos(self.heading), math.sin(self.heading)
            traveled = (odom.x - self.start[0]) * hx + (odom.y - self.start[1]) * hy
            remaining = dist - traveled
            if remaining <= self.stop_margin:
                self._enter(self.PAUSE, now)
                return 0.0, 0.0, False
            if el > dist / self.speed * 2.5 + 8.0:
                self._abort(f"tiempo agotado en tramo {self.idx}: avance {traveled:.2f} de {dist:.2f} m "
                            "(motores no se mueven? revisa /agv/debug)", now)
                return 0.0, 0.0, False
            v = clamp(1.2 * remaining, self.v_min, self.speed)     # frena suave los ultimos ~10 cm
            return v, 0.0, False                                    # w=0 -> la ESP32 mantiene el rumbo con la IMU

        if self.state == self.TURN:
            err = wrap_pi(self.heading - odom.yaw)
            lead = self.turn_lead_s * abs(odom.w) if math.copysign(1.0, odom.w) == math.copysign(1.0, err) else 0.0
            if abs(err) <= self.turn_tol + lead:      # anticipa la inercia: corta antes de llegar
                self._enter(self.PAUSE, now)
                return 0.0, 0.0, False
            if el > 25.0:
                self._abort(f"tiempo agotado girando: error {math.degrees(err):.1f} grados", now)
                return 0.0, 0.0, False
            w = clamp(1.5 * abs(err), self.turn_min, self.turn_speed)
            return 0.0, math.copysign(w, err), False

        if self.state == self.PAUSE:
            if el < self.pause_s:
                return 0.0, 0.0, False
            kind = self.steps[self.idx][0]
            if kind == "turn":
                err = wrap_pi(self.heading - odom.yaw)
                if abs(err) > 2.0 * self.turn_tol and self.turn_retries < 3:   # se quedo corto/largo: corrige
                    self.turn_retries += 1
                    self._enter(self.TURN, now)
                    return 0.0, 0.0, False
            self._next_step(odom, now)
            return 0.0, 0.0, self.state == self.DONE

        return 0.0, 0.0, self.state in (self.DONE, self.ABORT)


# ======================================================================
#  Nodo ROS 2
# ======================================================================
def main():
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    class MissionNode(Node):
        def __init__(self):
            super().__init__("agv_mission")
            p = self.declare_parameter
            p("mode", "square"); p("distance", 2.0); p("side", 2.0); p("speed", 0.12)
            p("turn_dir", "left"); p("turn_speed", 0.7); p("rate_hz", 20.0)
            g = lambda n: self.get_parameter(n).value
            self.mission = Mission(mode=g("mode"), distance=g("distance"), side=g("side"),
                                   speed=g("speed"), turn_speed=g("turn_speed"), turn_dir=g("turn_dir"))
            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
            self.odom = None
            self.t_odom = None
            self.t_report = 0.0
            self.finished = False
            self.timer = self.create_timer(1.0 / g("rate_hz"), self.tick)
            self.get_logger().info(f"Mision '{g('mode')}' lista. Esperando /odom de la ESP32...")

        def now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def on_odom(self, m):
            q = m.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.odom = OdomSample(m.pose.pose.position.x, m.pose.pose.position.y, yaw,
                                   m.twist.twist.linear.x, m.twist.twist.angular.z)
            self.t_odom = self.now()

        def send(self, v, w):
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.pub.publish(t)

        def tick(self):
            now = self.now()
            if self.finished:
                self.send(0.0, 0.0)
                return
            if self.odom is None or now - self.t_odom > 0.5:
                self.send(0.0, 0.0)                     # sin odometria fresca: no se mueve
                if self.odom is not None and now - self.t_odom > 3.0:
                    self.get_logger().error("Se perdio /odom (revisa el agente micro-ROS). Abortando.")
                    self.finished = True
                return
            v, w, done = self.mission.update(self.odom, now)
            self.send(v, w)
            if now - self.t_report > 1.0 and self.mission.state not in (Mission.DONE, Mission.ABORT):
                self.t_report = now
                o = self.odom
                self.get_logger().info(f"{self.mission.state:6s} paso {self.mission.idx} | x={o.x:.2f} y={o.y:.2f} "
                                       f"yaw={math.degrees(o.yaw):.1f} deg | cmd v={v:.2f} w={w:.2f}")
            if self.mission.state == Mission.ABORT:
                self.get_logger().error(self.mission.message)
                self.finished = True
            elif done:
                o = self.odom
                self.get_logger().info(f"Mision terminada. Pose final: x={o.x:.3f} y={o.y:.3f} "
                                       f"yaw={math.degrees(o.yaw):.1f} deg")
                self.finished = True

    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):                               # frena siempre al salir
            node.send(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

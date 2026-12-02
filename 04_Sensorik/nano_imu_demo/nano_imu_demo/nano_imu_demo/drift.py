"""Verarbeitung für die Demo VL 04: vom Drehraten-Bias zur Drift.

1. Kalibrieren: Das Board liegt still. Mittelwert (Bias) und Standardabweichung
   der Drehrate um z werden aus den ersten `kalibrierzeit` Sekunden geschätzt.
2. Integrieren: Aus der Drehrate wird der Gierwinkel aufsummiert – einmal roh,
   einmal mit abgezogenem Bias.

Veröffentlicht (std_msgs/Float64, in Grad, für rqt_plot oder PlotJuggler):
  /drift/winkel_roh
  /drift/winkel_korrigiert

Dienst /drift/neu (std_srvs/Trigger): Winkel auf 0 setzen und neu kalibrieren.

Autoren: Sebastian Zug, Claude (Anthropic)
"""

import math
import statistics

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from std_srvs.srv import Trigger


class Drift(Node):

    def __init__(self):
        super().__init__('drift')
        self.kalibrierzeit = self.declare_parameter('kalibrierzeit', 10.0).value  # s
        self.create_subscription(Imu, 'imu', self.empfangen, qos_profile_sensor_data)
        self.pub_roh = self.create_publisher(Float64, 'drift/winkel_roh', 10)
        self.pub_korr = self.create_publisher(Float64, 'drift/winkel_korrigiert', 10)
        self.create_service(Trigger, 'drift/neu', self.neu_starten)
        self.create_timer(5.0, self.bericht)
        self.zuruecksetzen()

    def zuruecksetzen(self):
        self.proben = []            # Drehraten während der Kalibrierung [rad/s]
        self.bias = None
        self.t_start = None
        self.t_letzt = None
        self.winkel_roh = 0.0       # rad
        self.winkel_korr = 0.0      # rad
        self.dt_liste = []
        self.get_logger().info(
            f'Kalibriere {self.kalibrierzeit:.0f} s – Board bitte nicht bewegen')

    def neu_starten(self, request, response):
        self.zuruecksetzen()
        response.success = True
        response.message = 'Winkel auf 0, Kalibrierung läuft'
        return response

    def empfangen(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        w = msg.angular_velocity.z
        if self.t_start is None:
            self.t_start = t

        if self.bias is None:                       # Phase 1: Kalibrieren
            self.proben.append(w)
            if t - self.t_start >= self.kalibrierzeit and len(self.proben) > 1:
                self.bias = statistics.fmean(self.proben)
                sigma = statistics.stdev(self.proben)
                self.get_logger().info(
                    f'Bias = {math.degrees(self.bias):+.3f} °/s, '
                    f'σ = {math.degrees(sigma):.3f} °/s aus {len(self.proben)} Werten')
                self.t_start = t
                self.t_letzt = t
            return

        dt = t - self.t_letzt                       # Phase 2: Integrieren
        self.t_letzt = t
        if dt <= 0.0:
            return
        self.dt_liste.append(dt)
        self.winkel_roh += w * dt
        self.winkel_korr += (w - self.bias) * dt
        self.pub_roh.publish(Float64(data=math.degrees(self.winkel_roh)))
        self.pub_korr.publish(Float64(data=math.degrees(self.winkel_korr)))

    def bericht(self):
        if self.bias is None or not self.dt_liste:
            return
        dauer = self.t_letzt - self.t_start
        rate = len(self.dt_liste) / sum(self.dt_liste)
        luecke = max(self.dt_liste)
        self.dt_liste = []
        self.get_logger().info(
            f't = {dauer:6.1f} s | roh {math.degrees(self.winkel_roh):+7.2f}° | '
            f'korrigiert {math.degrees(self.winkel_korr):+7.2f}° | '
            f'{rate:5.1f} Hz, größte Lücke {luecke * 1000:.0f} ms')


def main():
    rclpy.init()
    node = Drift()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

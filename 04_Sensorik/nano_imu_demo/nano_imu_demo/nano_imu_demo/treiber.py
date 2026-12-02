"""ROS-2-Treiber für den Arduino Nano 33 BLE Sense Rev2 (Demo VL 04 Sensorik).

Liest die Textzeilen der Firmware (firmware/nano_imu) und veröffentlicht

  /imu      sensor_msgs/Imu            Beschleunigung [m/s²], Drehrate [rad/s]
  /imu/mag  sensor_msgs/MagneticField  Magnetfeld [T]

Alles, was eine ROS-Nachricht über die Rohwerte hinaus braucht, entsteht hier:
Einheiten, Zeitstempel, frame_id und die (angenommene) Kovarianz.

Autoren: Sebastian Zug, Claude (Anthropic)
"""

import math
import threading

import rclpy
import serial
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField

G = 9.80665                 # 1 g in m/s²
DEG = math.pi / 180.0       # 1 °/s in rad/s
MICRO_TESLA = 1e-6          # 1 µT in T


class NanoImuTreiber(Node):

    def __init__(self):
        super().__init__('nano_imu_treiber')
        self.port = self.declare_parameter('port', '/dev/ttyACM0').value
        self.frame_id = self.declare_parameter('frame_id', 'imu_link').value
        # Standardabweichungen sind Annahmen des Treibers, keine Messwerte.
        # 0.0 heißt nach REP 145 „Kovarianz unbekannt“.
        self.gyro_std = self.declare_parameter('gyro_std', 0.0).value    # rad/s
        self.accel_std = self.declare_parameter('accel_std', 0.0).value  # m/s²

        self.pub_imu = self.create_publisher(Imu, 'imu', qos_profile_sensor_data)
        self.pub_mag = self.create_publisher(MagneticField, 'imu/mag', qos_profile_sensor_data)

        self.ser = serial.Serial(self.port, 115200, timeout=0.5)
        self.ser.write(b'i')        # Firmware nennt ihre Abtastraten
        self.get_logger().info(f'Lese {self.port}, frame_id = {self.frame_id}')

        self.laeuft = True
        self.thread = threading.Thread(target=self.lesen, daemon=True)
        self.thread.start()

    def lesen(self):
        while self.laeuft and rclpy.ok():
            try:
                zeile = self.ser.readline().decode('ascii', errors='replace').strip()
            except serial.SerialException as e:
                self.get_logger().error(f'Serielle Verbindung verloren: {e}')
                return
            if not zeile:
                continue
            # Zeitstempel = Empfangszeit auf dem Rechner. Die millis() des Boards
            # laufen auf einer anderen Uhr und werden nur zur Kontrolle gelesen.
            jetzt = self.get_clock().now().to_msg()
            if zeile.startswith('#'):
                self.get_logger().info(f'Board: {zeile[1:].strip()}')
            elif zeile.startswith('I,'):
                self.imu_senden(zeile, jetzt)
            elif zeile.startswith('M,'):
                self.mag_senden(zeile, jetzt)

    def imu_senden(self, zeile, stamp):
        try:
            _, _, ax, ay, az, gx, gy, gz = zeile.split(',')
            ax, ay, az, gx, gy, gz = map(float, (ax, ay, az, gx, gy, gz))
        except ValueError:
            self.get_logger().warn(f'Zeile verworfen: {zeile!r}')
            return
        msg = Imu()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        # Der Nano schätzt keine Orientierung: -1 heißt „Feld nicht vorhanden“
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = gx * DEG
        msg.angular_velocity.y = gy * DEG
        msg.angular_velocity.z = gz * DEG
        msg.linear_acceleration.x = ax * G
        msg.linear_acceleration.y = ay * G
        msg.linear_acceleration.z = az * G
        for i in (0, 4, 8):         # Diagonale der 3×3-Matrix
            msg.angular_velocity_covariance[i] = self.gyro_std ** 2
            msg.linear_acceleration_covariance[i] = self.accel_std ** 2
        self.pub_imu.publish(msg)

    def mag_senden(self, zeile, stamp):
        try:
            _, _, mx, my, mz = zeile.split(',')
            mx, my, mz = map(float, (mx, my, mz))
        except ValueError:
            self.get_logger().warn(f'Zeile verworfen: {zeile!r}')
            return
        msg = MagneticField()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.magnetic_field.x = mx * MICRO_TESLA
        msg.magnetic_field.y = my * MICRO_TESLA
        msg.magnetic_field.z = mz * MICRO_TESLA
        self.pub_mag.publish(msg)

    def destroy_node(self):
        self.laeuft = False
        self.ser.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = NanoImuTreiber()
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

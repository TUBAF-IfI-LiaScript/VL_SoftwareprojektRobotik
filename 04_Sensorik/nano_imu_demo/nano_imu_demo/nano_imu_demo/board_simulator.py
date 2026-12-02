"""Simuliertes Board zum Testen des Treibers ohne Hardware.

Öffnet ein Pseudo-Terminal und schreibt dort Zeilen im Format der Firmware:
IMU mit 100 Hz (Bias der Drehrate um z plus Rauschen), Magnetometer mit 25 Hz.
Die Werte sind ERFUNDEN – nur für Tests, nie als Messung zeigen.

Aufruf: ros2 run nano_imu_demo board_simulator   (gibt den Port aus)

Autoren: Sebastian Zug, Claude (Anthropic)
"""

import os
import pty
import random
import time


def main(bias_dps=0.3, sigma_dps=0.1, rate_hz=100.0):
    master, slave = pty.openpty()
    print(f'SIMULIERTES Board an {os.ttyname(slave)} '
          f'(Bias z = {bias_dps} °/s, σ = {sigma_dps} °/s)', flush=True)
    t0 = time.monotonic()
    n = 0
    os.write(master, b'# SIMULIERT, Raten [Hz]: acc=100 gyro=100 mag=25\n')
    while True:
        n += 1
        ms = int((time.monotonic() - t0) * 1000)
        g = [random.gauss(0, sigma_dps) for _ in range(3)]
        g[2] += bias_dps
        a = [random.gauss(0, 0.002), random.gauss(0, 0.002), 1.0 + random.gauss(0, 0.002)]
        line = f'I,{ms},{a[0]:.5f},{a[1]:.5f},{a[2]:.5f},{g[0]:.4f},{g[1]:.4f},{g[2]:.4f}\n'
        if n % 4 == 0:
            line += f'M,{ms},{22 + random.gauss(0, 0.3):.2f},{-4 + random.gauss(0, 0.3):.2f},{-40 + random.gauss(0, 0.3):.2f}\n'
        try:
            os.write(master, line.encode())
        except OSError:
            pass
        time.sleep(max(0.0, t0 + n / rate_hz - time.monotonic()))


if __name__ == '__main__':
    main()

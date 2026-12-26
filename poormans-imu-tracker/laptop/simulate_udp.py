#!/usr/bin/env python3
"""Simulate 2 battery-powered trackers over localhost UDP, without hardware.

Terminal 1: python laptop/arm3d.py --udp
Terminal 2: python laptop/simulate_udp.py
Press C after >1s to calibrate. Stop with Ctrl+C.
"""
import math
import socket
import time


def main():
    start = time.monotonic()
    seq = 0
    print('Sending mock IMU_UPPER:5001 and IMU_FOREARM:5002 over localhost')
    print('Run arm3d.py --udp in another terminal and press C to calibrate.')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        try:
            while True:
                target = start + (seq + 1) / 100.0
                time.sleep(max(0.0, target - time.monotonic()))
                seq += 1
                t = time.monotonic() - start
                # Stay at rest for first two seconds to allow calibration.
                move = max(0.0, t - 2.0)
                for label, port, base in (
                    ('IMU_UPPER', 5001, 0.32),
                    ('IMU_FOREARM', 5002, 0.95)):
                    if t < 2.0:
                        angle = speed = 0.0
                    else:
                        angle = base * math.sin(1.0 * move)
                        speed = base * math.cos(1.0 * move)
                    # For a +Y-down sensor, gravity-induced specific force is
                    # (0,-1,0) at zero angle. Rotate it into sensor coordinates.
                    ax = -math.sin(angle)
                    ay = -math.cos(angle)
                    gz = math.degrees(speed)
                    ms = int(t*1000)
                    payload = (f'{label},{seq},{ms},{ax:.5f},{ay:.5f},0,'
                               f'0,0,{gz:.4f}').encode('ascii')
                    sock.sendto(payload, ('127.0.0.1', port))
        except KeyboardInterrupt:
            print('\nStopped.')


if __name__ == '__main__':
    main()

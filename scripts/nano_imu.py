#!/usr/bin/env python3
"""Run ON THE NANO: read the BNO055 IMU over I2C and publish it.

The BNO055 sits on the expansion board header, Jetson I2C bus 0 (40-pin 27/28),
address 0x29 (ADR high). No smbus on the Nano, so this talks to /dev/i2c-N
directly.

Mode IMUPLUS (accelerometer + gyroscope fusion, no magnetometer: the motors
disturb it) by default; --mode accgyro gives raw readings without fusion.

Published at --rate Hz (default 50):
  /nano/imu         sensor_msgs/Imu, frame imu_link, sensor axes. angular_velocity
                    rad/s, linear_acceleration m/s^2 including gravity, orientation
                    from the fusion quaternion (covariance[0] = -1 in accgyro mode).
  /nano/imu_status  std_msgs/String JSON once a second: calibration (sys, gyro,
                    accel, mag 0-3), temperature, system status/error, read errors.

Self-contained (rclpy only). Never drives.
"""

import argparse
import fcntl
import json
import math
import os
import struct
import time

I2C_SLAVE = 0x0703
CHIP_ID = 0xA0
REG_CHIP_ID, REG_PAGE, REG_DATA, REG_CALIB, REG_TEMP = 0x00, 0x07, 0x08, 0x35, 0x34
REG_SYS_STATUS, REG_SYS_ERR, REG_UNIT_SEL, REG_OPR_MODE, REG_PWR_MODE = 0x39, 0x3A, 0x3B, 0x3D, 0x3E
MODES = dict(config=0x00, accgyro=0x05, imuplus=0x08)
DATA_LEN = 0x34 - REG_DATA      # acc, mag, gyr, euler, quaternion, linear acc, gravity


class Bno055:
    def __init__(self, bus=0, address=0x29):
        self.fd = os.open('/dev/i2c-%d' % bus, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, address)

    def read(self, reg, n):
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, n)

    def write(self, reg, value):
        os.write(self.fd, bytes([reg, value]))

    def start(self, mode):
        if self.read(REG_CHIP_ID, 1)[0] != CHIP_ID:
            raise IOError('no BNO055 (chip id)')
        self.write(REG_OPR_MODE, MODES['config'])
        time.sleep(.03)
        self.write(REG_PAGE, 0)
        self.write(REG_PWR_MODE, 0)          # normal
        self.write(REG_UNIT_SEL, 0)          # m/s^2, dps, degrees, Celsius
        time.sleep(.01)
        self.write(REG_OPR_MODE, MODES[mode])
        time.sleep(.03)
        return self.read(REG_OPR_MODE, 1)[0]

    def close(self):
        os.close(self.fd)


def decode(data):
    """Block from REG_DATA -> dict in SI units (gyro rad/s, sensor axes)."""
    v = struct.unpack('<22h', bytes(data[:44]))
    acc = tuple(x / 100. for x in v[0:3])
    gyro = tuple(math.radians(x / 16.) for x in v[6:9])
    w, x, y, z = (q / 16384. for q in v[12:16])
    return dict(accel=acc, gyro=gyro, quat=(x, y, z, w))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--bus', type=int, default=0)
    parser.add_argument('--address', type=lambda s: int(s, 0), default=0x29)
    parser.add_argument('--mode', choices=('imuplus', 'accgyro'), default='imuplus')
    parser.add_argument('--rate', type=float, default=50.)
    parser.add_argument('--frame', default='imu_link')
    parser.add_argument('--once', action='store_true', help='print a few readings and exit (no ROS)')
    args = parser.parse_args()

    imu = Bno055(args.bus, args.address)
    mode = imu.start(args.mode)
    print(json.dumps(dict(event='start', bus=args.bus, address=hex(args.address), mode=args.mode,
                          opr_mode=mode)), flush=True)
    if args.once:
        for _ in range(5):
            time.sleep(.2)
            print(json.dumps({k: [round(x, 4) for x in v] for k, v in decode(imu.read(REG_DATA, DATA_LEN)).items()}))
        imu.close()
        return

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('nano_imu')
    imu_pub = node.create_publisher(Imu, '/nano/imu', qos_profile_sensor_data)
    status_pub = node.create_publisher(String, '/nano/imu_status', 10)
    state = dict(errors=0, restarts=0)

    def sample():
        try:
            reading = decode(imu.read(REG_DATA, DATA_LEN))
        except OSError:
            state['errors'] += 1
            return
        msg = Imu()
        msg.header.frame_id = args.frame
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = reading['gyro']
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = reading['accel']
        if args.mode == 'imuplus':
            q = msg.orientation
            q.x, q.y, q.z, q.w = reading['quat']
        else:
            msg.orientation_covariance[0] = -1.
        msg.angular_velocity_covariance[0] = msg.angular_velocity_covariance[4] = \
            msg.angular_velocity_covariance[8] = math.radians(.1) ** 2
        imu_pub.publish(msg)

    def status():
        try:
            calib, temp = imu.read(REG_CALIB, 1)[0], struct.unpack('b', imu.read(REG_TEMP, 1))[0]
            sys_status, sys_err = imu.read(REG_SYS_STATUS, 2)
            opr = imu.read(REG_OPR_MODE, 1)[0]
            if opr != MODES[args.mode]:            # chip reset (brown-out): set the mode again
                imu.start(args.mode)
                state['restarts'] += 1
        except OSError:
            state['errors'] += 1
            return
        report = dict(calib=dict(sys=calib >> 6 & 3, gyro=calib >> 4 & 3, accel=calib >> 2 & 3, mag=calib & 3),
                      temp_c=temp, sys_status=sys_status, sys_error=sys_err, mode=args.mode,
                      read_errors=state['errors'], restarts=state['restarts'])
        status_pub.publish(String(data=json.dumps(report)))

    node.create_timer(1. / args.rate, sample)
    node.create_timer(1., status)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        imu.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

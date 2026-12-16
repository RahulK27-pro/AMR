#!/usr/bin/env python3
"""
AMR 6-Axis IMU Node (GY-91 / MPU-6500) for Raspberry Pi 5
=========================================================
Target Sensor:
  - MPU-6500 / MPU-9250 6-Axis Accelerometer + Gyroscope
  - Bus: I2C Bus 1 (/dev/i2c-1)
  - Address: 0x68 (AD0 -> GND)
  - Strictly 6-DOF (No magnetometer polling or I2C bypass, optimal for indoor EKF)

Outputs:
  - Publishes: /imu/data (sensor_msgs/Imu) at 50 Hz
"""

import json
import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion, PoseStamped, AccelStamped
from std_msgs.msg import String

# MPU-6500 Register Map
MPU_ADDR           = 0x68
REG_PWR_MGMT_1     = 0x6B
REG_ACCEL_CONFIG   = 0x1C
REG_GYRO_CONFIG    = 0x1B
REG_ACCEL_XOUT_H   = 0x3B
REG_GYRO_XOUT_H    = 0x43
REG_WHO_AM_I       = 0x75

GRAVITY_MSS        = 9.80665
ACCEL_SCALE_2G     = 16384.0   # LSB / g
GYRO_SCALE_250DPS  = 131.0     # LSB / (deg/s)
DEG_TO_RAD         = math.pi / 180.0


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class AMRIMUNode(Node):
    def __init__(self):
        super().__init__('amr_imu_node')

        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('i2c_address', 0x68)
        self.declare_parameter('frame_id', 'imu_link')
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('calibrate_gyro', True)
        self.declare_parameter('invert_gyro_z', True)
        self.declare_parameter('gyro_deadband', 0.005)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('enable_online_bias_tracking', True)
        self.declare_parameter('stationary_vel_thresh', 0.005)
        self.declare_parameter('stationary_dwell_sec', 1.5)
        self.declare_parameter('bias_ema_alpha', 0.005)
        self.declare_parameter('max_bias_update_delta', 0.03)
        self.declare_parameter('odom_stale_sec', 0.5)
        self.declare_parameter('allow_mock', True)

        self.bus_num = self.get_parameter('i2c_bus').value
        self.addr = self.get_parameter('i2c_address').value
        self.frame_id = self.get_parameter('frame_id').value
        self.rate = self.get_parameter('rate').value
        self.do_calib = self.get_parameter('calibrate_gyro').value
        self.invert_gyro_z = self.get_parameter('invert_gyro_z').value
        self.gyro_deadband = float(self.get_parameter('gyro_deadband').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.enable_online_bias_tracking = bool(
            self.get_parameter('enable_online_bias_tracking').value
        )
        self.stationary_vel_thresh = float(
            self.get_parameter('stationary_vel_thresh').value
        )
        self.stationary_dwell_sec = float(
            self.get_parameter('stationary_dwell_sec').value
        )
        self.bias_ema_alpha = float(self.get_parameter('bias_ema_alpha').value)
        self.max_bias_update_delta = float(
            self.get_parameter('max_bias_update_delta').value
        )
        self.odom_stale_sec = float(self.get_parameter('odom_stale_sec').value)
        self.allow_mock = bool(self.get_parameter('allow_mock').value)

        self.bus = None
        self.mock_mode = False
        self._calibrated = not self.do_calib
        self._calib_pending = False
        self._calib_target_samples = 100
        self._calib_valid = 0
        self._calib_sum = [0.0, 0.0, 0.0]
        self._last_reopen_mono = 0.0
        self._fault_active = False
        self._last_fault_pub_mono = 0.0

        # Gyro zero-rate bias
        self.bias_gx = 0.0
        self.bias_gy = 0.0
        self.bias_gz = 0.0

        # Online stationary gyro bias tracking state
        self._odom_vx = 0.0
        self._odom_wz = 0.0
        self._last_odom_time = None
        self._stationary_since = None

        # Orientation state (yaw integration)
        self.yaw = 0.0
        self._i2c_err_count = 0

        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/imu/pose', 10)
        self.accel_pub = self.create_publisher(AccelStamped, '/imu/accel', 10)
        self.fault_pub = self.create_publisher(String, '/sensor_fault', 10)

        self._init_i2c()
        self.last_time = self.get_clock().now()

        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self.odom_callback, 10
        )
        timer_period = 1.0 / self.rate
        self.timer = self.create_timer(timer_period, self.read_and_publish)

        self.get_logger().info(f"AMR IMU Node online (Publishing /imu/data, /imu/pose, /imu/accel @ {self.rate} Hz)")

    def _publish_fault(self, fault: str, ok: bool, message: str, force: bool = False):
        if not hasattr(self, 'fault_pub') or self.fault_pub is None:
            return
        now_mono = time.monotonic()
        if not force and ok and not self._fault_active:
            return
        if not force and not ok and self._fault_active and (now_mono - self._last_fault_pub_mono) < 2.0:
            return
        self._fault_active = not ok
        self._last_fault_pub_mono = now_mono
        msg = String()
        msg.data = json.dumps({
            'sensor': 'imu',
            'fault': fault,
            'ok': bool(ok),
            'message': str(message),
            'ts': round(time.time(), 3),
        })
        self.fault_pub.publish(msg)

    def _start_nonblocking_calib(self):
        self._calibrated = False
        self._calib_pending = True
        self._calib_valid = 0
        self._calib_sum = [0.0, 0.0, 0.0]
        self.get_logger().info(
            "Starting non-blocking gyroscope zero-rate calibration (keep robot stationary)..."
        )

    def _close_bus(self):
        if self.bus is not None:
            try:
                self.bus.close()
            except Exception:
                pass
            self.bus = None

    def _open_and_init_bus(self):
        self._close_bus()
        try:
            from smbus2 import SMBus
        except ImportError:
            from smbus import SMBus

        self.bus = SMBus(self.bus_num)

        # Wake up chip (clear SLEEP bit in PWR_MGMT_1)
        self.bus.write_byte_data(self.addr, REG_PWR_MGMT_1, 0x00)
        time.sleep(0.05)

        # Check WHO_AM_I (0x68/0x70 for MPU6500, 0x71/0x73/0x74/0x75 for MPU9250/9255)
        wai = self.bus.read_byte_data(self.addr, REG_WHO_AM_I)
        if wai in (0x00, 0xFF):
            raise RuntimeError(f"Invalid IMU WHO_AM_I=0x{wai:02X} at 0x{self.addr:02X}")
        if wai not in (0x68, 0x70, 0x71, 0x73, 0x74, 0x75):
            self.get_logger().warn(f"Unexpected IMU WHO_AM_I=0x{wai:02X} at 0x{self.addr:02X}")
        self.get_logger().info(f"IMU detected at 0x{self.addr:02X} (WHO_AM_I = 0x{wai:02X})")

        # Configure ±2g and ±250°/s
        self.bus.write_byte_data(self.addr, REG_ACCEL_CONFIG, 0x00)
        self.bus.write_byte_data(self.addr, REG_GYRO_CONFIG, 0x00)
        time.sleep(0.02)

    def _reopen_i2c(self, calibrate: bool = False) -> bool:
        try:
            self._open_and_init_bus()
            if calibrate:
                self._start_nonblocking_calib()
            self._i2c_err_count = 0
            self._publish_fault(None, True, "IMU I2C bus connected", force=True)
            return True
        except Exception as e:
            self._close_bus()
            self.get_logger().warn(f"IMU SMBus reopen failed on bus {self.bus_num}: {e}")
            self._publish_fault('IMU_DISCONNECTED', False, f"IMU I2C reopen failed on bus {self.bus_num}: {e}")
            return False

    def _init_i2c(self):
        max_attempts = 1 if self.allow_mock else 3
        last_err = None
        for attempt in range(1, max_attempts + 1):
            try:
                self._open_and_init_bus()
                if self.do_calib:
                    self._start_nonblocking_calib()
                self._i2c_err_count = 0
                return
            except Exception as e:
                last_err = e
                self._close_bus()
                if attempt < max_attempts:
                    self.get_logger().warn(
                        f"IMU I2C init attempt {attempt}/{max_attempts} failed ({e}); retrying..."
                    )
                    time.sleep(0.1)

        if self.allow_mock:
            self.get_logger().warn(f"Failed to open I2C bus {self.bus_num} ({last_err}). Running in MOCK mode.")
            self.mock_mode = True
        else:
            self.get_logger().error(
                f"Failed to open I2C bus {self.bus_num} ({last_err}) with allow_mock=False; "
                "refusing mock mode and will retry SMBus reopen."
            )
            self.mock_mode = False
            self._publish_fault('IMU_DISCONNECTED', False, f"IMU I2C init failed on bus {self.bus_num}: {last_err}", force=True)

    def _calibrate_gyro(self):
        self.get_logger().info("Calibrating gyroscope zero-rate bias (keep robot stationary)...")
        samples = 200
        valid_samples = 0
        sum_gx, sum_gy, sum_gz = 0.0, 0.0, 0.0

        for _ in range(samples):
            try:
                gx, gy, gz = self._read_raw_gyro()
                sum_gx += gx
                sum_gy += gy
                sum_gz += gz
                valid_samples += 1
                time.sleep(0.01)
            except Exception:
                pass

        if valid_samples > 0:
            self.bias_gx = sum_gx / valid_samples
            self.bias_gy = sum_gy / valid_samples
            self.bias_gz = sum_gz / valid_samples
        if valid_samples < 50:
            self.get_logger().warn(f"IMU calibration only captured {valid_samples}/{samples} valid I2C samples.")

        self.get_logger().info(
            f"Gyroscope calibration complete ({valid_samples}/{samples} samples): bias_z = {self.bias_gz:.4f} rad/s"
        )
        self._calibrated = True

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def odom_callback(self, msg: Odometry):
        vx = float(msg.twist.twist.linear.x)
        wz = float(msg.twist.twist.angular.z)
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return
        self._odom_vx = vx
        self._odom_wz = wz
        self._last_odom_time = self._now_sec()

    def _update_online_gyro_bias(
        self, gx_raw: float, gy_raw: float, gz_raw: float, now_sec: float
    ) -> bool:
        if not self.enable_online_bias_tracking:
            self._stationary_since = None
            return False
        if self._last_odom_time is None or (now_sec - self._last_odom_time) > self.odom_stale_sec:
            self._stationary_since = None
            return False
        if not (math.isfinite(gx_raw) and math.isfinite(gy_raw) and math.isfinite(gz_raw)):
            return False

        is_stationary = (
            abs(self._odom_vx) < self.stationary_vel_thresh
            and abs(self._odom_wz) < self.stationary_vel_thresh
        )
        if not is_stationary:
            self._stationary_since = None
            return False

        if self._stationary_since is None:
            self._stationary_since = now_sec
            return False

        if (now_sec - self._stationary_since) < self.stationary_dwell_sec:
            return False

        if (
            max(
                abs(gx_raw - self.bias_gx),
                abs(gy_raw - self.bias_gy),
                abs(gz_raw - self.bias_gz),
            )
            >= self.max_bias_update_delta
        ):
            self._stationary_since = now_sec
            return False

        a = self.bias_ema_alpha
        self.bias_gx = (1.0 - a) * self.bias_gx + a * gx_raw
        self.bias_gy = (1.0 - a) * self.bias_gy + a * gy_raw
        self.bias_gz = (1.0 - a) * self.bias_gz + a * gz_raw
        return True

    def _read_raw_16(self, reg, count=3):
        data = self.bus.read_i2c_block_data(self.addr, reg, count * 2)
        vals = []
        for i in range(count):
            h = data[i * 2]
            l = data[i * 2 + 1]
            val = (h << 8) | l
            if val > 32767:
                val -= 65536
            vals.append(val)
        return vals

    def _read_raw_gyro(self):
        raw = self._read_raw_16(REG_GYRO_XOUT_H, 3)
        # Convert to rad/s
        gx = (raw[0] / GYRO_SCALE_250DPS) * DEG_TO_RAD
        gy = (raw[1] / GYRO_SCALE_250DPS) * DEG_TO_RAD
        gz = (raw[2] / GYRO_SCALE_250DPS) * DEG_TO_RAD
        return gx, gy, gz

    def read_and_publish(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt <= 0.0:
            return
        dt_integ = min(dt, 0.1)

        if self.mock_mode:
            ax, ay, az = 0.0, 0.0, GRAVITY_MSS
            gx, gy, gz = 0.0, 0.0, 0.0
        else:
            if not self.allow_mock and self.bus is None:
                self._publish_fault('IMU_DISCONNECTED', False, f"IMU disconnected on I2C bus {self.bus_num}")
                now_mono = time.monotonic()
                if (now_mono - self._last_reopen_mono) >= 1.0:
                    self._last_reopen_mono = now_mono
                    self._reopen_i2c(calibrate=(self.do_calib and not self._calibrated))
                self.last_time = current_time
                return
            try:
                # Read Accel (XYZ)
                raw_acc = self._read_raw_16(REG_ACCEL_XOUT_H, 3)
                ax = (raw_acc[0] / ACCEL_SCALE_2G) * GRAVITY_MSS
                ay = (raw_acc[1] / ACCEL_SCALE_2G) * GRAVITY_MSS
                az = (raw_acc[2] / ACCEL_SCALE_2G) * GRAVITY_MSS

                # Read Gyro (XYZ)
                gx_raw, gy_raw, gz_raw = self._read_raw_gyro()
                if self._calib_pending:
                    if math.isfinite(gx_raw) and math.isfinite(gy_raw) and math.isfinite(gz_raw):
                        self._calib_sum[0] += gx_raw
                        self._calib_sum[1] += gy_raw
                        self._calib_sum[2] += gz_raw
                        self._calib_valid += 1
                    if self._calib_valid >= self._calib_target_samples:
                        self.bias_gx = self._calib_sum[0] / self._calib_valid
                        self.bias_gy = self._calib_sum[1] / self._calib_valid
                        self.bias_gz = self._calib_sum[2] / self._calib_valid
                        self._calib_pending = False
                        self._calibrated = True
                        self.get_logger().info(
                            f"Gyroscope calibration complete ({self._calib_valid} samples): bias_z = {self.bias_gz:.4f} rad/s"
                        )
                    else:
                        self._i2c_err_count = 0
                        self.last_time = current_time
                        return

                self._update_online_gyro_bias(
                    gx_raw, gy_raw, gz_raw, current_time.nanoseconds / 1e9
                )
                gx = gx_raw - self.bias_gx
                gy = gy_raw - self.bias_gy
                gz = gz_raw - self.bias_gz

                # Invert Gyro Z if sensor is mounted upside down
                if self.invert_gyro_z:
                    gz = -gz

                # Deadband filter to eliminate stationary zero-rate drift
                if abs(gz) < self.gyro_deadband:
                    gz = 0.0
                if abs(gx) < self.gyro_deadband:
                    gx = 0.0
                if abs(gy) < self.gyro_deadband:
                    gy = 0.0
                self._i2c_err_count = 0
                if self._fault_active:
                    self._publish_fault(None, True, "IMU data stream healthy", force=True)

            except OSError as e:
                # Occasional I2C bus noise/transient NACK — skip sample, close & reopen SMBus if sustained
                self._i2c_err_count += 1
                if self._i2c_err_count >= 3:
                    self._publish_fault(
                        'IMU_I2C_ERROR',
                        False,
                        f"IMU I2C read error streak ({self._i2c_err_count}): {e}",
                    )
                if self._i2c_err_count == 3 or (self._i2c_err_count > 3 and self._i2c_err_count % 25 == 0):
                    self.get_logger().warn(
                        f"IMU I2C read error streak ({self._i2c_err_count}): {e}. Closing & reopening SMBus..."
                    )
                    self._last_reopen_mono = time.monotonic()
                    self._reopen_i2c(calibrate=False)
                self.last_time = current_time
                return

        # Simple yaw integration for planar orientation estimate
        self.yaw += gz * dt_integ
        self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))

        # Planar yaw orientation (roll=0, pitch=0 prevents upside-down vector flip in RViz)
        q = euler_to_quaternion(0.0, 0.0, self.yaw)

        # Build sensor_msgs/Imu
        msg = Imu()
        msg.header.stamp = current_time.to_msg()
        msg.header.frame_id = self.frame_id

        msg.orientation = q
        msg.orientation_covariance = [
            1e-4, 0.0,  0.0,
            0.0,  1e-4, 0.0,
            0.0,  0.0,  1e-2
        ]

        msg.angular_velocity.x = gx
        msg.angular_velocity.y = gy
        msg.angular_velocity.z = gz
        msg.angular_velocity_covariance = [
            0.01, 0.0,  0.0,
            0.0,  0.01, 0.0,
            0.0,  0.0,  0.003
        ]

        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        msg.linear_acceleration_covariance = [
            1e-2, 0.0,  0.0,
            0.0,  1e-2, 0.0,
            0.0,  0.0,  1e-2
        ]

        self.imu_pub.publish(msg)

        # Build geometry_msgs/PoseStamped for native RViz orientation visualization
        pose_msg = PoseStamped()
        pose_msg.header = msg.header
        pose_msg.pose.orientation = q
        self.pose_pub.publish(pose_msg)

        # Build geometry_msgs/AccelStamped for native RViz acceleration vector visualization
        accel_msg = AccelStamped()
        accel_msg.header = msg.header
        accel_msg.accel.linear.x = ax
        accel_msg.accel.linear.y = ay
        accel_msg.accel.linear.z = az
        self.accel_pub.publish(accel_msg)

        self.last_time = current_time

    def destroy_node(self):
        if self.bus:
            try:
                self.bus.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AMRIMUNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down AMR IMU Node...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()


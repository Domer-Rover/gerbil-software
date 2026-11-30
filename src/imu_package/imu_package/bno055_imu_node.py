#!/usr/bin/env python3
import math
import os

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Header

# Must be set before the Adafruit/Blinka libraries are imported in setup_i2c_imu()
os.environ['BLINKA_FORCEGENERIC'] = '1'

# Indices of the x, y, z variances in a row-major 3x3 covariance matrix
DIAGONAL = (0, 4, 8)

# A unit quaternion has norm 1. Before the BNO055's fusion has started it
# reports (0, 0, 0, 0), which is not a rotation at all.
MIN_QUATERNION_NORM = 0.5


class BNO055IMUNode(Node):

    def __init__(self):
        super().__init__('bno055_imu_node')

        # Declare parameters
        self.declare_parameter('i2c_bus', 7)          # Default to the bus we found
        self.declare_parameter('i2c_address', 0x28)   # Default to the address we found
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('frame_id', 'imu_link')
        # 'ndof' fuses the magnetometer for absolute heading; 'imuplus' leaves
        # it out, so heading drifts slowly but motor currents cannot yank it.
        self.declare_parameter('fusion_mode', 'ndof')
        # Diagonal variances. Placeholders until measured on the rover.
        self.declare_parameter('orientation_variance', 0.01)
        self.declare_parameter('angular_velocity_variance', 0.01)
        self.declare_parameter('linear_acceleration_variance', 0.01)

        # Get parameters
        self.i2c_bus_id = self.get_parameter('i2c_bus').value
        self.i2c_addr = self.get_parameter('i2c_address').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.fusion_mode = self.get_parameter('fusion_mode').value.lower()
        self.orientation_var = self.get_parameter('orientation_variance').value
        self.angular_velocity_var = self.get_parameter('angular_velocity_variance').value
        self.linear_acceleration_var = self.get_parameter('linear_acceleration_variance').value

        if self.fusion_mode not in ('ndof', 'imuplus'):
            raise RuntimeError(
                f"fusion_mode must be 'ndof' or 'imuplus', got '{self.fusion_mode}'")

        # Create publisher
        self.publisher_ = self.create_publisher(Imu, '/imu/data', 10)

        # Setup IMU connection
        self.imu = None
        self.setup_i2c_imu()
        if self.imu is None:
            raise RuntimeError('Could not start IMU node.')

        self.last_calibration = None
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_imu_data)
        self.calibration_timer = self.create_timer(1.0, self.log_calibration)
        self.get_logger().info(
            f'BNO055 IMU Node started on Bus {self.i2c_bus_id} at {self.publish_rate} Hz '
            f'({self.fusion_mode} mode)')

    def setup_i2c_imu(self):
        """Set up the IMU using the Adafruit CircuitPython library with Extended Bus."""
        try:
            # Dynamic imports to ensure libraries are installed
            from adafruit_extended_bus import ExtendedI2C as I2C
            import adafruit_bno055

            self.get_logger().info(f'Attempting to connect to I2C Bus {self.i2c_bus_id}...')

            # Initialize the specific I2C Bus (e.g., /dev/i2c-7)
            i2c = I2C(self.i2c_bus_id)

            # Initialize the sensor
            self.imu = adafruit_bno055.BNO055_I2C(i2c, address=self.i2c_addr)
            if self.fusion_mode == 'imuplus':
                self.imu.mode = adafruit_bno055.IMUPLUS_MODE
            else:
                self.imu.mode = adafruit_bno055.NDOF_MODE
            self.get_logger().info('BNO055 initialized successfully.')

        except ImportError:
            self.get_logger().error(
                'Missing libraries! Run: pip3 install adafruit-circuitpython-bno055 '
                'adafruit-extended-bus')
        except Exception as e:
            self.get_logger().error(f'Failed to initialize BNO055: {e}')
            self.imu = None

    def log_calibration(self):
        """Log the BNO055's self-calibration levels (0-3) whenever they change."""
        try:
            status = self.imu.calibration_status
        except OSError:
            return
        if status == self.last_calibration:
            return
        self.last_calibration = status
        sys_cal, gyro_cal, accel_cal, mag_cal = status
        self.get_logger().info(
            f'Calibration (0-3): system={sys_cal} gyro={gyro_cal} '
            f'accel={accel_cal} mag={mag_cal}')

    def publish_imu_data(self):
        """Read and publish IMU data."""
        try:
            msg = Imu()
            msg.header = Header()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id

            # --- QUATERNION FIX ---
            # Adafruit library returns (w, x, y, z)
            # ROS message expects x, y, z, w
            quaternion = self.imu.quaternion
            if quaternion is None or None in quaternion:
                return  # Skip publishing if data is bad
            if math.sqrt(sum(q * q for q in quaternion)) < MIN_QUATERNION_NORM:
                self.get_logger().warning(
                    'BNO055 fusion not ready yet (zero quaternion), skipping frame',
                    throttle_duration_sec=5.0)
                return
            msg.orientation.w = quaternion[0]   # W is index 0 in Adafruit
            msg.orientation.x = quaternion[1]
            msg.orientation.y = quaternion[2]
            msg.orientation.z = quaternion[3]
            for i in DIAGONAL:
                msg.orientation_covariance[i] = self.orientation_var

            # Get angular velocity (rad/s)
            gyro = self.imu.gyro
            if gyro is not None and None not in gyro:
                msg.angular_velocity.x = gyro[0]
                msg.angular_velocity.y = gyro[1]
                msg.angular_velocity.z = gyro[2]
                for i in DIAGONAL:
                    msg.angular_velocity_covariance[i] = self.angular_velocity_var
            else:
                msg.angular_velocity_covariance[0] = -1.0  # REP-145: field not provided

            # Get acceleration (m/s^2). REP-145 wants gravity included, so use
            # `acceleration`, not `linear_acceleration` (gravity removed).
            accel = self.imu.acceleration
            if accel is not None and None not in accel:
                msg.linear_acceleration.x = accel[0]
                msg.linear_acceleration.y = accel[1]
                msg.linear_acceleration.z = accel[2]
                for i in DIAGONAL:
                    msg.linear_acceleration_covariance[i] = self.linear_acceleration_var
            else:
                msg.linear_acceleration_covariance[0] = -1.0  # REP-145: field not provided

            self.publisher_.publish(msg)

        except OSError:
            # I2C read errors happen occasionally, just log a warning and skip this frame
            self.get_logger().warning('I2C Read Error (skipping frame)')
        except Exception as e:
            self.get_logger().error(f'Error reading IMU data: {e}')


def main(args=None):
    rclpy.init(args=args)
    exit_code = 0
    imu_node = None
    try:
        imu_node = BNO055IMUNode()
        rclpy.spin(imu_node)
    except KeyboardInterrupt:
        pass
    except RuntimeError as e:
        # A non-zero exit lets launch report the failure instead of a clean exit
        rclpy.logging.get_logger('bno055_imu_node').fatal(str(e))
        exit_code = 1
    finally:
        if imu_node is not None:
            imu_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == '__main__':
    raise SystemExit(main())

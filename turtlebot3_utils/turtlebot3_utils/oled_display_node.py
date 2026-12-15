#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped
from turtlebot3_msgs.srv import Sound
import board
import busio
from PIL import Image
from PIL import ImageDraw
import adafruit_ssd1306

from rclpy.executors import ExternalShutdownException

# 3S LiPo (Burger stock pack is 11.1 V nominal)
BATT_LOW_V = 11.35     # about 28%, warns before the OpenCR red light (~20%)
BATT_RECOVER_V = 11.55  # must climb back above this to clear warning (hysteresis)
BEEP_REPEAT_SEC = 60.0  # repeat the low-battery tune this often while low


# Pack voltage -> percent, from Don's battery checker readings
# (12.54=98, 12.30=94, 11.39=32, 11.32=25) with a typical 3S LiPo curve
# filling the gaps. Add new checker readings here to make it more accurate.
BATT_CURVE = [
    (10.80, 0), (11.07, 10), (11.20, 20), (11.32, 25), (11.39, 32),
    (11.52, 50), (11.61, 60), (11.85, 70), (12.06, 80), (12.30, 94),
    (12.54, 98), (12.60, 100),
]
# The OpenCR reads a little lower than the checker (12.24 vs 12.30)
VOLTAGE_OFFSET = 0.06


def curve_percent(volts):
    """Interpolate percent from BATT_CURVE."""
    if volts <= BATT_CURVE[0][0]:
        return 0
    if volts >= BATT_CURVE[-1][0]:
        return 100
    for (v1, p1), (v2, p2) in zip(BATT_CURVE, BATT_CURVE[1:]):
        if v1 <= volts <= v2:
            return round(p1 + (p2 - p1) * (volts - v1) / (v2 - v1))
    return 0


class OLEDDisplayNode(Node):
    def __init__(self):
        super().__init__('oled_display_node')

        # Initialize I2C and OLED
        i2c = busio.I2C(board.SCL, board.SDA)
        self.oled = adafruit_ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3c)

        # Clear display
        self.oled.fill(0)
        self.oled.show()

        # Create image for drawing
        self.image = Image.new("1", (128, 64))
        self.draw = ImageDraw.Draw(self.image)

        # Data storage
        self.battery_voltage = 0.0
        self.battery_received = False
        self.battery_low = False
        self.last_beep_time = None
        self.blink = False
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0

        # Subscribers
        self.create_subscription(BatteryState, '/battery_state', self.battery_callback, 10)
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        # wheel_speed_limiter publishes TwistStamped on /cmd_vel
        self.create_subscription(TwistStamped, '/cmd_vel', self.cmd_vel_callback, 10)

        # OpenCR beeper (service provided by turtlebot3_node)
        self.sound_client = self.create_client(Sound, '/sound')

        # Update timer (5 Hz)
        self.timer = self.create_timer(0.2, self.update_display)

        self.get_logger().info('OLED Display Node started')

    def battery_callback(self, msg):
        self.battery_voltage = msg.voltage + VOLTAGE_OFFSET
        self.battery_received = True

        # Low-battery state with hysteresis so it doesn't flicker on/off
        if not self.battery_low and self.battery_voltage < BATT_LOW_V:
            self.battery_low = True
            self.get_logger().warn(f'Battery low: {self.battery_voltage:.2f} V')
        elif self.battery_low and self.battery_voltage > BATT_RECOVER_V:
            self.battery_low = False
            self.last_beep_time = None
            self.get_logger().info(f'Battery OK: {self.battery_voltage:.2f} V')

        if self.battery_low:
            self.maybe_beep()

    def maybe_beep(self):
        now = self.get_clock().now()
        if self.last_beep_time is not None:
            if (now - self.last_beep_time).nanoseconds / 1e9 < BEEP_REPEAT_SEC:
                return
        if not self.sound_client.service_is_ready():
            return
        req = Sound.Request()
        req.value = Sound.Request.LOW_BATTERY
        self.sound_client.call_async(req)
        self.last_beep_time = now

    def odom_callback(self, msg):
        self.linear_vel = msg.twist.twist.linear.x
        self.angular_vel = msg.twist.twist.angular.z

    def cmd_vel_callback(self, msg):
        self.cmd_linear = msg.twist.linear.x
        self.cmd_angular = msg.twist.angular.z

    def battery_fraction(self):
        return curve_percent(self.battery_voltage) / 100.0

    def draw_battery_icon(self, x, y, w=30, h=10):
        # Outline and terminal nub
        self.draw.rectangle((x, y, x + w, y + h), outline=255, fill=0)
        self.draw.rectangle((x + w + 1, y + 3, x + w + 2, y + h - 3), outline=255, fill=255)
        # Fill level
        fill_w = int((w - 3) * self.battery_fraction())
        if fill_w > 0:
            self.draw.rectangle((x + 2, y + 2, x + 2 + fill_w, y + h - 2), outline=255, fill=255)

    def update_display(self):
        self.blink = not self.blink

        # Clear image
        self.draw.rectangle((0, 0, 128, 64), outline=0, fill=0)

        if not self.battery_received:
            batt_text = "Batt: --.--V"
        else:
            batt_text = f"{self.battery_voltage:.2f}V {self.battery_fraction() * 100:.0f}%"

        if self.battery_low and self.blink:
            # Flash an inverted low-battery banner across the top
            self.draw.rectangle((0, 0, 127, 11), outline=255, fill=255)
            self.draw.text((14, 0), "LOW BATTERY!", fill=0)
        else:
            self.draw.text((0, 0), "Don's TurtleBot3", fill=255)

        # Battery icon plus voltage on line 2
        self.draw_battery_icon(0, 13)
        self.draw.text((38, 12), batt_text, fill=255)

        self.draw.text((0, 26), f"Vel: {self.linear_vel:.2f} m/s", fill=255)
        self.draw.text((0, 38), f"Ang: {self.angular_vel:.2f} r/s", fill=255)
        self.draw.text((0, 50), f"Cmd: {self.cmd_linear:.2f} m/s", fill=255)

        # Display image
        self.oled.image(self.image)
        self.oled.show()


def main(args=None):
    rclpy.init(args=args)
    node = OLEDDisplayNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.oled.fill(0)
        node.oled.show()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
    main()

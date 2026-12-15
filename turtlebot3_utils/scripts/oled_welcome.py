#!/usr/bin/env python3

import board
import busio
from PIL import Image, ImageDraw, ImageFont
from adafruit_ssd1306 import SSD1306_I2C
import socket
import subprocess
import sys
import time
from datetime import datetime

# systemd doesn't source ROS, so point Python at the ROS copy of dynamixel_sdk
ROS_PY_PATH = '/opt/ros/jazzy/lib/python3.12/site-packages'
if ROS_PY_PATH not in sys.path:
    sys.path.append(ROS_PY_PATH)


def log(msg):
    """Print to the systemd journal (view with: journalctl -u oled-welcome.service)."""
    print(msg, flush=True)


try:
    from dynamixel_sdk import PortHandler, PacketHandler
    HAVE_DXL = True
except ImportError as e:
    HAVE_DXL = False
    log(f"Battery disabled, cannot import dynamixel_sdk: {e}")

IP_REFRESH_SEC = 5        # how often to re-check the IP address
BATT_REFRESH_SEC = 30     # how often to re-read the battery
BATT_RETRY_SEC = 2        # retry interval until the first good reading
STATUS_SWAP_SEC = 3       # bottom line alternates between "Ready" and battery

# OpenCR connection (same values turtlebot3_node uses)
OPENCR_PORT = '/dev/ttyACM0'
OPENCR_ID = 200
OPENCR_BAUD = 1000000
ADDR_BATTERY_VOLTAGE = 42  # 4 bytes, units of 0.01 V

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

# Initialize I2C and OLED
i2c = busio.I2C(board.SCL, board.SDA)
oled = SSD1306_I2C(128, 64, i2c, addr=0x3C)

# Clear display
oled.fill(0)
oled.show()

# Create blank image for drawing
image = Image.new("1", (oled.width, oled.height))
draw = ImageDraw.Draw(image)

# Load font (you can adjust size)
try:
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 12)
    font_small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 10)
except OSError:
    font = ImageFont.load_default()
    font_small = ImageFont.load_default()


def get_ip():
    """Return the robot's IPv4 address, or 'No Network'.

    First asks the system for the addresses assigned to its interfaces
    (`hostname -I`), which works as soon as DHCP hands out an address -
    no internet or default route needed. Falls back to the old UDP trick.
    """
    try:
        out = subprocess.run(["hostname", "-I"], capture_output=True,
                             text=True, timeout=2).stdout.split()
        ipv4 = [a for a in out if "." in a and not a.startswith("127.")]
        if ipv4:
            return ipv4[0]
    except (OSError, subprocess.SubprocessError):
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "No Network"


def bringup_running():
    """True if turtlebot3_node (turtlebot3_ros) owns the OpenCR port."""
    try:
        return subprocess.run(["pgrep", "-f", "turtlebot3_ros"],
                              capture_output=True, timeout=2).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return True  # if unsure, stay off the port


def display_node_running():
    """True if the bringup OLED node (oled_display_node) owns the screen."""
    try:
        return subprocess.run(["pgrep", "-f", "oled_display_node"],
                              capture_output=True, timeout=2).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def read_battery_voltage():
    """Read battery voltage straight from the OpenCR. Returns volts or None.

    Opens the port, reads once and closes it again so turtlebot3_node
    can have the port when bringup starts.
    """
    if not HAVE_DXL:
        return None
    if bringup_running():
        log("Bringup running, leaving OpenCR port alone")
        return None
    ph = PortHandler(OPENCR_PORT)
    pk = PacketHandler(2.0)
    opened = False
    try:
        if not ph.openPort():
            log(f"Battery read: cannot open {OPENCR_PORT}")
            return None
        opened = True
        if not ph.setBaudRate(OPENCR_BAUD):
            log("Battery read: cannot set baud rate")
            return None
        raw, result, error = pk.read4ByteTxRx(ph, OPENCR_ID, ADDR_BATTERY_VOLTAGE)
        if result != 0 or error != 0:
            log(f"Battery read failed: {pk.getTxRxResult(result)} (error {error})")
            return None
        volts = raw * 0.01 + VOLTAGE_OFFSET
        if not 5.0 < volts < 20.0:  # ignore garbage reads
            log(f"Battery read: ignoring odd value {volts:.2f} V")
            return None
        return volts
    except Exception as e:
        log(f"Battery read error: {e}")
        return None
    finally:
        if opened:
            try:
                ph.closePort()
            except Exception:
                pass


def battery_percent(volts):
    return curve_percent(volts)


def draw_ip(ip):
    draw.rectangle((0, 20, 128, 34), outline=0, fill=0)
    draw.text((0, 20), f"IP: {ip}", font=font_small, fill=255)


def draw_time():
    draw.rectangle((0, 35, 128, 49), outline=0, fill=0)
    current_time = datetime.now().strftime("%m/%d %H:%M:%S")
    draw.text((0, 35), f"Time: {current_time}", font=font_small, fill=255)


def draw_status(show_battery, volts):
    draw.rectangle((0, 50, 128, 64), outline=0, fill=0)
    if show_battery and volts is not None:
        text = f"Batt: {volts:.2f}V  {battery_percent(volts)}%"
    else:
        text = "Turtlebot Ready!!"
    draw.text((0, 50), text, font=font_small, fill=255)


# Draw welcome screen
draw.rectangle((0, 0, oled.width, oled.height), outline=0, fill=0)
draw.text((15, 0), "Don's Turtlebot 3", font=font, fill=255)   # Title
draw.line((0, 15, 128, 15), fill=255)                          # Separator

ip_address = get_ip()
battery_v = read_battery_voltage()
if battery_v is not None:
    log(f"Battery: {battery_v:.2f} V ({battery_percent(battery_v)}%)")
show_battery = False
draw_ip(ip_address)
draw_time()
draw_status(show_battery, battery_v)
oled.image(image)
oled.show()

now = time.monotonic()
last_ip_check = now
last_batt_check = now
last_status_swap = now

# Keep updating the time every second (and the IP/battery every so often).
# While bringup's oled_display_node is running, it owns the screen, so this
# script stops drawing and picks up again when bringup is shut down.
paused = False
try:
    while True:
        now = time.monotonic()

        if display_node_running():
            if not paused:
                log("Bringup OLED node running, welcome screen paused")
                paused = True
            time.sleep(1)
            continue
        if paused:
            log("Bringup OLED node stopped, welcome screen resumed")
            paused = False
            time.sleep(1)  # let the node finish clearing the screen first

        if now - last_ip_check >= IP_REFRESH_SEC:
            new_ip = get_ip()
            if new_ip != ip_address:
                ip_address = new_ip
                draw_ip(ip_address)
            last_ip_check = now

        # Retry quickly until the first good reading, then every 30 s.
        # Once bringup is running, stop reading (the port belongs to it).
        batt_interval = BATT_RETRY_SEC if battery_v is None else BATT_REFRESH_SEC
        if now - last_batt_check >= batt_interval:
            new_v = read_battery_voltage()
            if new_v is not None:
                if battery_v is None:
                    log(f"Battery: {new_v:.2f} V ({battery_percent(new_v)}%)")
                battery_v = new_v
            last_batt_check = now

        if now - last_status_swap >= STATUS_SWAP_SEC:
            show_battery = not show_battery
            last_status_swap = now

        draw_time()
        draw_status(show_battery, battery_v)
        oled.image(image)
        oled.show()
        time.sleep(1)

except KeyboardInterrupt:
    pass
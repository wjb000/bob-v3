"""Every wire in Bob v3, the humanoid. One source for the wiring diagram, the wire table and the viewer's wiring layer.

NODES: id -> (label, sub, column, row, cad item for the 3D overlay or None)
WIRES: (from, to, kind, what, wire, connector, fuse)
kind: power24 | power12 | power5 | usb | can | ttl | signal | estop

The drives follow the Berkeley Humanoid Lite: XT60 main, XT30 to each drive, 14 AWG power, 30 AWG CAN
pairs, four CAN 2.0 buses at 1 Mbps through USB-CAN adapters, 250 Hz.
"""

NODES = {
    "batt": ("6S LiPo", "22.2 V · 5000 mAh", 0, 5, "battery"),
    "estop": ("E-stop", "NC, 22 mm, back", 0, 8, "estop"),
    "fuse": ("Power board", "XT60 in, fuses", 1, 5, "power_board"),
    "b5": ("5 V regulator", "Pololu D36V50F5", 2, 3, "buck_5v"),
    "b12": ("12 V regulator", "Pololu D36V50F12", 2, 7, "buck_12v"),
    "pi": ("Raspberry Pi 5", "robot computer", 3, 3, "pi5"),
    "hub": ("USB 3 hub", "bus-powered", 4, 2, "pi5_ports"),
    "can0": ("USB-CAN 0", "left leg", 4, 4, "can_0"),
    "can1": ("USB-CAN 1", "right leg", 4, 5, "can_1"),
    "can2": ("USB-CAN 2", "left arm + waist", 4, 6, "can_2"),
    "can3": ("USB-CAN 3", "right arm", 4, 7, "can_3"),
    "bus": ("Servo bus adapter", "Feetech TTL", 3, 8, "servo_bus"),
    "legl": ("Left leg drives ×6", "c65 ×3, c80 ×2, c50", 5, 4, "act_l_knee_esc"),
    "legr": ("Right leg drives ×6", "c65 ×3, c80 ×2, c50", 5, 5, "act_r_knee_esc"),
    "arml": ("Left arm ×4 + waist", "c65 ×3, c50 ×2", 5, 6, "act_l_shoulder_roll_esc"),
    "armr": ("Right arm drives ×4", "c65 ×2, c50 ×2", 5, 7, "act_r_shoulder_roll_esc"),
    "sts": ("Wrists, grippers, neck", "STS IDs 1–8", 5, 8, "pan_servo"),
    "cam": ("Head camera", "USB RGB, wide", 5, 0, "head_cam"),
    "wcam": ("Wrist cameras ×2", "USB 2", 5, 1, "wrist_cam_l"),
    "s3": ("XIAO ESP32-S3 eyes", "SPI to 2 × GC9A01", 5, 2, "esp32s3_head"),
    "audio": ("Mic + speaker", "USB", 5, 3, "mic_array"),
    "imu": ("BNO085 IMU", "pelvis", 3, 10, "imu"),
}

WIRES = [
    ("batt", "fuse", "power24", "Main battery feed", "12 AWG", "XT60", "40 A"),
    ("fuse", "b5", "power24", "Pi rail, always on", "20 AWG", "ferrules", "3 A"),
    ("estop", "fuse", "estop", "Breaks the drives' 24 V through the power board's relay", "22 AWG", "spade 4.8", "1 A"),
    ("fuse", "legl", "power24", "Left leg drives, daisy-chained", "14 AWG", "XT30 per drive", "15 A"),
    ("fuse", "legr", "power24", "Right leg drives, daisy-chained", "14 AWG", "XT30 per drive", "15 A"),
    ("fuse", "arml", "power24", "Left arm and waist drives", "14 AWG", "XT30 per drive", "10 A"),
    ("fuse", "armr", "power24", "Right arm drives", "14 AWG", "XT30 per drive", "10 A"),
    ("fuse", "b12", "power24", "Servo rail converter", "18 AWG", "ferrules", "5 A"),
    ("b5", "pi", "power5", "Pi 5 power, 5.1 V 5 A", "18 AWG", "GPIO 5V pins", ""),
    ("b12", "bus", "power12", "Wrists, grippers, neck", "16 AWG", "5.5/2.1 → bus", "5 A"),
    ("pi", "hub", "usb", "USB 3", "", "USB-A to USB-C", ""),
    ("pi", "can0", "usb", "USB", "", "USB-A", ""),
    ("pi", "can1", "usb", "USB", "", "USB-A", ""),
    ("hub", "can2", "usb", "USB", "", "USB-A", ""),
    ("hub", "can3", "usb", "USB", "", "USB-A", ""),
    ("pi", "bus", "usb", "USB", "", "USB-C", ""),
    ("hub", "cam", "usb", "USB", "", "USB-A", ""),
    ("hub", "wcam", "usb", "USB 2 ×2", "", "USB-A, down the arms", ""),
    ("hub", "s3", "usb", "USB serial", "", "USB-C", ""),
    ("hub", "audio", "usb", "USB audio", "", "USB-A", ""),
    ("can0", "legl", "can", "CAN 2.0, 1 Mbps, 120 Ω at the ankle roll", "30 AWG twisted pair", "JST-GH 2-pin", ""),
    ("can1", "legr", "can", "CAN 2.0, 1 Mbps", "30 AWG twisted pair", "JST-GH 2-pin", ""),
    ("can2", "arml", "can", "CAN 2.0, 1 Mbps", "30 AWG twisted pair", "JST-GH 2-pin", ""),
    ("can3", "armr", "can", "CAN 2.0, 1 Mbps", "30 AWG twisted pair", "JST-GH 2-pin", ""),
    ("bus", "sts", "ttl", "Half-duplex TTL, 1 Mbit/s", "18 AWG", "Molex 5264 3-pin", ""),
    ("pi", "imu", "signal", "I2C, up through the waist", "26 AWG", "Qwiic", ""),
]

COLORS = {
    "power24": "#ff5a4f", "power12": "#ffd43b", "power5": "#c8f542",
    "usb": "#4da3ff", "can": "#ff9f40", "ttl": "#63e6be", "signal": "#b197fc", "estop": "#ff2d2d",
}
LABELS = {
    "power24": "24 V", "power12": "12 V", "power5": "5 V", "usb": "USB",
    "can": "CAN", "ttl": "Servo TTL", "signal": "Logic", "estop": "E-stop loop",
}

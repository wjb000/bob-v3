"""Bill of materials for Bob v3, the humanoid. One source for BOM.md and the website.

Lines carried over from the wheeled Bob v3 keep their checked listing and price (US dollars, 2026-11-18,
before shipping and tax). Lines for the cycloid drives and the new power and structure parts are ESTIMATES:
the per-actuator totals in the Berkeley Humanoid Lite paper (arXiv 2504.17249, Table II: 6512 actuator
$188, 5010 actuator $136, US prices) split across their parts, or a typical price. Their links point at the
BHL repository and its live BOM sheet, not at a store. Check them before you order.
Fastener and insert counts come from the CAD build (cad/reports/manifest.json) plus 10%.
"""

# make_docs.py prints this under the actuator section.
ACTUATOR_DECISION = """\
**Actuator decision.** The legs, the waist and the big arm joints use the Berkeley Humanoid Lite's printed cycloidal drive: a drone outrunner, a 15:1 cycloid with two discs on 16 steel ring pins, an AS5600 encoder and a B-G431B-ESC1 on CAN. BHL ships two sizes (6512 and 5010); Bob adds an 8108 size for hip roll, hip pitch and knee: he is 1.3 m and about 1.2x BHL's mass, and the sim's one-leg stance needs 19 N·m at the stance hip roll, 90% of a 6512 drive's estimated peak. Torques in the README are estimates from motor constants and BHL's ~90% efficiency, not measurements: VERIFY.md has the bench test for each size. The wrists, gripper and neck stay on Feetech bus servos.\
"""

BOM = [
    # section, item, qty, each, link, note, have
    ('Cycloid drives (21)', 'MAD M6C12 150KV outrunner (6512)', 7, 110.0, 'https://www.madcomponents.co/', "c65 drives: ankle pitch, waist, shoulder pitch and roll. BHL's motor. Price estimated from BHL Table II ($188 per finished 6512 actuator); not checked at a store.", False),
    ('Cycloid drives (21)', '5010 outrunner, ~300 KV, 24 V', 8, 45.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'c50 drives: hip yaw, arm yaw, elbow, ankle roll. BHL names a 5010 without a model; buy one whose bell has 4 x M3 on the rotor face. Price estimated from BHL Table II ($136 per finished 5010 actuator).', False),
    ('Cycloid drives (21)', '8108 outrunner, ~100 KV, 24 V', 6, 150.0, 'https://www.madcomponents.co/', "c80 drives: hip roll, hip pitch and knee. Bob's addition to the BHL pair: on one leg the hip roll needs 19 N·m, 90% of a c65's peak. Estimate; check Ø89 x 27 mm (VERIFY).", False),
    ('Cycloid drives (21)', 'ST B-G431B-ESC1 motor driver board', 21, 19.0, 'https://www.st.com/en/evaluation-tools/b-g431b-esc1.html', "One per drive, Recoil firmware (MIT, github.com/T-K-233/Recoil-Motor-Controller-BESC), CAN 1 Mbps. BHL's driver.", False),
    ('Cycloid drives (21)', 'AS5600 magnetic encoder board with diametric magnet', 21, 3.5, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', "One per drive behind the rear cap's window. BHL modifies resistors on the board: follow their actuator guide.", False),
    ('Cycloid drives (21)', '6811-2RS bearing, 55 x 72 x 9', 7, 9.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'c65 output bearing. Estimate.', False),
    ('Cycloid drives (21)', '6808-2RS bearing, 40 x 52 x 7', 8, 6.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'c50 output bearing. Estimate.', False),
    ('Cycloid drives (21)', '6814-2RS bearing, 70 x 90 x 10', 6, 14.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'c80 output bearing. Estimate.', False),
    ('Cycloid drives (21)', 'Small bearings: 6803 x 14, 688 x 7, 6800 x 22, 685 x 8, 6805 x 12', 1, 95.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'Two eccentric bearings and one nose bearing per drive. Estimate for the lot.', False),
    ('Cycloid drives (21)', 'Steel dowel pins, Ø3/Ø4/Ø5, assorted lengths (ring pins)', 1, 30.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', '16 per drive, 336 in all. Counts per size are in the CAD hardware tally below.', False),
    ('Cycloid drives (21)', 'USB-CAN adapter (CANable 2.0 class)', 4, 30.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'Four buses like BHL: each leg, left arm + waist, right arm. Estimate.', False),
    ('Servos', 'Feetech STS3250-C001, 12 V, 50 kg·cm (45.22 x 24.72 x 35 mm, 25T)', 2, 99.0, 'https://openelab.com/products/feetech-sts3250-c001-ttl-servo', 'Wrist pitch. 50 kg·cm is stall, not a continuous torque.', False),
    ('Servos', 'Feetech STS3215-C018, 12 V, 30 kg·cm (45.2 x 24.7 x 35 mm, 25T)', 6, 27.99, 'https://openelab.com/products/feetech-sts3215-c018-servo-12v', 'Wrist roll, gripper, head pan and tilt. 30 kg·cm is stall.', False),
    ('Servos', 'Waveshare Bus Servo Adapter (A), 42 x 33 mm', 1, 4.99, 'https://www.waveshare.com/bus-servo-adapter-a.htm', 'One TTL bus for both wrists, grippers and the neck.', False),
    ('Compute and sensors', 'Raspberry Pi 5, 8 GB', 1, 200.0, 'https://www.adafruit.com/product/5813', 'From Bob v2. Big models run on your desktop GPU over Wi-Fi.', True),
    ('Compute and sensors', 'Raspberry Pi Active Cooler', 1, 13.5, 'https://www.adafruit.com/product/5815', '', False),
    ('Compute and sensors', 'Raspberry Pi SD card, 64 GB', 1, 12.79, 'https://www.adafruit.com/product/6011', 'Out of stock at Adafruit on 2026-11-18; Waveshare sells the same card.', False),
    ('Compute and sensors', '1080p USB wide-angle camera, OV2710, 38 x 38 mm board, 120°', 1, 44.99, 'https://openelab.com/products/1080p-usb-wide-angle-camera', 'Head camera behind the visor window.', False),
    ('Compute and sensors', 'Arducam UB0234 1080p USB camera, 32 x 32 mm board, M12 105°', 2, 45.0, 'https://www.arducam.com/blog/product/arducam-2mp-wide-angle-usb2-0-camera-board-with-m12-lens-1-2-7-cmos-ov2710-uvc-usb-webcam-without-microphone-for-computer-laptop-android-device-and-raspberry-pi/', 'Wrist cameras: 32 x 32 mm, 28 x 28 hole pitch. Price is an estimate (EUR 41.90 at Welectron, sold out).', False),
    ('Compute and sensors', 'Adafruit BNO085 IMU, 25.6 x 22.7 mm', 1, 29.5, 'https://www.adafruit.com/product/4754', 'On the pelvis spine, behind the waist drum. BHL uses a BNO085 too.', False),
    ('Compute and sensors', 'Waveshare 1.28 in round LCD module (GC9A01, Ø37.5)', 2, 14.99, 'https://www.waveshare.com/1.28inch-lcd-module.htm', 'The eyes.', False),
    ('Compute and sensors', 'Seeed XIAO ESP32-S3', 1, 7.49, 'https://www.seeedstudio.com/XIAO-ESP32S3-p-5627.html', 'Drives the eyes.', False),
    ('Compute and sensors', 'Seeed ReSpeaker Lite (USB 2-mic)', 1, 24.9, 'https://www.seeedstudio.com/ReSpeaker-Lite-p-5928.html', '', False),
    ('Compute and sensors', 'Adafruit Mini External USB Stereo Speaker', 1, 12.5, 'https://www.adafruit.com/product/3369', '', False),
    ('Compute and sensors', 'Waveshare USB 3.2 Gen1 hub, 4 port', 1, 21.99, 'https://www.waveshare.com/usb3.2-gen1-hub-2in-4out.htm', 'Bus-powered from the Pi: CAN adapters and cameras.', False),
    ('Power', '6S 22.2 V 5000 mAh LiPo, about 48 x 52 x 145 mm, XT60', 1, 70.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'Stands in the chest. BHL runs a 6S 4000 for about 30 minutes. MEASURE yours: the cage is drawn for 48 x 52 x 145. Estimate.', False),
    ('Power', '6S LiPo balance charger, 100 W class', 1, 60.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'The pack comes out to charge, or tether on a 24 V supply as BHL does. Estimate.', False),
    ('Power', 'Pololu D36V50F5, 5 V 5.5 A, 25.4 x 25.4 mm', 1, 44.95, 'https://www.pololu.com/product/4091', 'Pi, always on. 5.5-50 V input.', False),
    ('Power', 'Pololu D36V50F12, 12 V 4.5 A, 25.4 x 25.4 mm', 1, 44.95, 'https://www.pololu.com/product/4095', '12 V servo rail: wrists, grippers, neck.', False),
    ('Power', 'Fuji AR22Q2R-01R 22 mm e-stop, 1 NC, 35 mm mushroom', 1, 30.5, 'https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/emergency_stop_pushbuttons/ar22q2r-01r', "On the back of the chest. Breaks the drives' 24 V rail through the power board.", False),
    ('Power', 'Mini blade fuse block, 4 way, with XT60 in and XT30 out', 1, 15.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'BHL wires XT60 main and XT30 per drive. Estimate.', False),
    ('Structure', '6063 aluminium square tube 20 x 20 x 1.5, 1 m', 1, 18.0, 'https://github.com/HybridRobotics/Berkeley-Humanoid-Lite', 'Cut 2 x 145 mm for the shanks; the thighs are printed brackets round the hip drives. Estimate.', False),
    ('Fasteners', 'CNC Kitchen M3 x 5.7 heat-set inserts, 100 pack', 6, 10.25, 'https://cnckitchen.store/products/heat-set-insert-m3-x-5-7-100-pieces', 'EUR 9.40 each; ships from the EU.', False),
    ('Fasteners', 'M3 screw and nut kit, 750 pieces, M3 x 6-30', 2, 49.93, 'https://vxb.com/products/ultimate-m3-screws-and-nuts-kit-for-3d-printing-75', 'Includes the planet pins (M3 x 20).', False),
    ('Fasteners', 'Metric socket cap screw kit, M2-M8, 441 pieces', 1, 67.55, 'https://www.albanycountyfasteners.com/metric-socket-cap-screw-assortment-kit-p/1060-090.htm', "M4 and M5 x 20-30 for the drives' output pins; M2 for horns and cameras.", False),
    ('Filament', 'PLA or PETG, 1 kg (BHL prints PLA)', 10, 23.99, 'https://www.prusa3d.com/product/prusament-petg-anthracite-grey-1kg-nfc/', 'White covers, grey structure and drums, black trim. The cycloid discs and hubs print at 100%.', False),
    ('Filament', 'Bambu Lab PETG-CF, 1 kg', 1, 31.99, 'https://us.store.bambulab.com/products/petg-cf', 'Optional: cycloid discs and housings. Needs a hardened nozzle.', False),
    ('Filament', 'Bambu Lab TPU 95A HF, 1 kg', 1, 25.19, 'https://us.store.bambulab.com/products/tpu-95a-hf', 'Foot treads, finger pads.', False),
]

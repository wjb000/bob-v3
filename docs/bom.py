"""Bill of materials for Bob v3. One source for BOM.md and the website.

Prices are US dollars from the linked product page on 2026-11-18, before shipping and tax. Every line links to
a specific product, not a search. Where a page could not be checked (the seller blocks automated fetches)
the note says so. 'have' marks parts Bob v2 already owns.
Fastener and insert counts come from the CAD build (cad/reports/manifest.json) plus 10%.
"""

BOM = [
    # section, item, qty, each, link, note, have
    ("Actuators", "A1-B L actuator, our build: in-house BLDC (24-slot stator, 24 mm stack) + 50:1 two-disc cycloid, our driver PCB, Ø80 x 68.5 mm, 817 g", 4, 133.00,
     "https://www.wyat.dev/bob-v3/#actuator",
     "J1 shoulder pitch and J2 shoulder roll, both arms. 24.4 N·m continuous, 51.8 peak (design estimate, not built yet). "
     "Price is our parts + labour per unit at a 10-robot run, from the actuator page's cost table.", False),
    ("Actuators", "A1-B M actuator, our build: same parts, 12 mm stack, Ø80 x 50.5 mm, 534 g", 4, 102.00,
     "https://www.wyat.dev/bob-v3/#actuator",
     "J3 upper-arm yaw and J4 elbow, both arms. 12.0 N·m continuous, 25.9 peak (estimate). 10-robot unit cost.", False),
    ("Actuators", "A1-B S actuator, our build: same PCB and encoder, 6 mm stack, Ø68 x 42.5 mm, 332 g", 8, 80.00,
     "https://www.wyat.dev/bob-v3/#actuator",
     "Wrist pitch, wrist roll and gripper on both arms, head pan and tilt. 6.0 N·m continuous, 13.1 peak (estimate). "
     "The gripper is current-limited to 60 N per finger. 10-robot unit cost.", False),
    ("Actuators", "Waveshare DDSM115 direct-drive hub motor (tire 100.7 x 43 mm, from Waveshare's STEP)", 2, 64.99,
     "https://www.waveshare.com/ddsm115.htm", "Drive wheels. 12-24 V, RS485, 0.96 N·m rated. Bolts to the printed bracket with 3 x M2.5.", False),
    ("Actuators", "StepperOnline 17HS19-2004S1 NEMA 17, 42 x 42 x 48 mm, 5 mm shaft", 1, 14.00,
     "https://www.omc-stepperonline.com/nema-17-bipolar-59ncm-84oz-in-2a-42x48mm-4-wires-w-1m-cable-and-connector.html",
     "Lift. Price is an estimate: the store blocks automated checks.", False),

    ("Motor drivers", "Openlight Labs CANable 2.0, USB to CAN FD", 1, 35.00,
     "https://openlightlabs.com/products/canable-2-0",
     "Pi to the A1-B CAN-FD chain (left arm + head, then right arm; 120 ohm at each end). Replaces both Feetech bus adapters. "
     "CAN FD is beta (slcan) on this adapter; classic CAN at 1 Mbit/s works today.", False),
    ("Motor drivers", "Waveshare DDSM Driver HAT (A), 85 x 57 mm, ESP32 + RS485", 1, 21.99,
     "https://www.waveshare.com/ddsm-driver-hat-a.htm", "Base controller: both wheels, the lift driver, IMU, e-stop sense.", False),
    ("Motor drivers", "BIGTREETECH TMC2209 V1.3", 1, 7.89,
     "https://us.biqu.equipment/products/bigtreetech-tmc2209-stepper-motor-driver-for-3d-printer-board-vs-tmc2208",
     "Lift. UART StealthChop2 (silent voltage-PWM; leave spreadCycle off at the 25 mm/s lift speed). StallGuard as a backup home.", False),

    ("Compute and sensors", "Raspberry Pi 5, 8 GB", 1, 200.00, "https://www.adafruit.com/product/5813",
     "From Bob v2. Big models run on your desktop GPU over Wi-Fi.", True),
    ("Compute and sensors", "Raspberry Pi Active Cooler", 1, 13.50, "https://www.adafruit.com/product/5815", "", False),
    ("Compute and sensors", "Raspberry Pi SD card, 64 GB", 1, 12.79, "https://www.adafruit.com/product/6011",
     "Out of stock at Adafruit on 2026-11-18; Waveshare sells the same card.", False),
    ("Compute and sensors", "1080p USB wide-angle camera, OV2710, 38 x 38 mm board, 120°", 1, 44.99,
     "https://openelab.com/products/1080p-usb-wide-angle-camera", "Head camera behind the visor window.", False),
    ("Compute and sensors", "Arducam UB0234 1080p USB camera, 32 x 32 mm board, M12 105°", 2, 45.00,
     "https://www.arducam.com/blog/product/arducam-2mp-wide-angle-usb2-0-camera-board-with-m12-lens-1-2-7-cmos-ov2710-uvc-usb-webcam-without-microphone-for-computer-laptop-android-device-and-raspberry-pi/",
     "Wrist cameras: 32 x 32 mm, 28 x 28 hole pitch. Price is an estimate (EUR 41.90 at Welectron, sold out).", False),
    ("Compute and sensors", "Slamtec RPLIDAR C1, 55.6 x 55.6 x 41.3 mm", 1, 79.99, "https://www.waveshare.com/rplidar-c1.htm", "", False),
    ("Compute and sensors", "Adafruit BNO085 IMU, 25.6 x 22.7 mm", 1, 29.50, "https://www.adafruit.com/product/4754", "", False),
    ("Compute and sensors", "Waveshare 1.28 in round LCD module (GC9A01, Ø37.5)", 2, 14.99,
     "https://www.waveshare.com/1.28inch-lcd-module.htm", "The eyes.", False),
    ("Compute and sensors", "Seeed XIAO ESP32-S3", 1, 7.49, "https://www.seeedstudio.com/XIAO-ESP32S3-p-5627.html", "Drives the eyes.", False),
    ("Compute and sensors", "Seeed ReSpeaker Lite (USB 2-mic)", 1, 24.90, "https://www.seeedstudio.com/ReSpeaker-Lite-p-5928.html", "", False),
    ("Compute and sensors", "Adafruit Mini External USB Stereo Speaker", 1, 12.50, "https://www.adafruit.com/product/3369", "", False),
    ("Compute and sensors", "Waveshare USB 3.2 Gen1 hub, 4 port", 1, 21.99,
     "https://www.waveshare.com/usb3.2-gen1-hub-2in-4out.htm",
     "Powered from the always-on 12 V on its DC terminal (7-36 V): 2 A per port, 5 A total. Head and wrist cameras, lidar.", False),

    ("Power", "36 V 10S2P hoverboard battery, 4.4 Ah, 158 Wh", 1, 60.00, "https://www.wyat.dev/bob-v2/",
     "From Bob v2. Measure it: the cradle is drawn for 80 x 200 x 70 mm.", True),
    ("Power", "42 V 2 A hoverboard charger, GX16 3-pin plug", 1, 15.00, "https://www.wyat.dev/bob-v2/",
     "From Bob v2. Bob plugs it into the socket on top of his base himself.", True),
    ("Power", "GX16 3-pin panel-mount socket and plug pair, 16 mm hole", 1, 2.95,
     "https://www.elecbee.com/en/product-detail/gx16-aviation-connector-male-and-female-one-pair-3pin-straightpanel-mount-solder-type-connector_48546",
     "Charge socket, base top. Matches the hoverboard charger plug. 7 A rating.", False),
    ("Power", "Pololu D36V50F5, 5 V 5.5 A, 25.4 x 25.4 mm", 1, 44.95, "https://www.pololu.com/product/4091",
     "Pi, always on. Sits in the torso beside the Pi, fed 36 V up the column, so the 5 A run is short. 5.5-50 V input. "
     "Set PSU_MAX_CURRENT=5000 in the Pi EEPROM so USB gets 1.6 A from GPIO power.", False),
    ("Power", "Pololu D36V50F12, 12 V 4.5 A, 25.4 x 25.4 mm", 1, 44.95, "https://www.pololu.com/product/4095",
     "Always on, ahead of the contactor: the contactor coil through the e-stop, the e-stop and contactor read-back loops, "
     "and the USB hub. 13.3-50 V input.", False),
    ("Power", "Pololu D42V55F18, 18 V 4 A, 25.4 x 25.4 mm", 1, 47.95, "https://www.pololu.com/product/5578",
     "Wheels and the lift stepper, after the contactor. The DDSM115 is rated 18 V; the TMC2209 takes 4.75-28 V. 18-60 V input.", False),
    ("Power", "TE Connectivity 2071584-1 relay, 50 A, 12 V coil", 1, 57.00,
     "https://www.te.com/en/product-2071584-1.html", "E-stop contactor, ECK50B series. Coil 12 V DC, 5.5 W, fed from the always-on 12 V through the e-stop. TE's page says not currently available; DigiKey lists it at about $57.", False),
    ("Power", "Fuji AR22Q2R-01R 22 mm e-stop, 1 NC, 35 mm mushroom", 1, 30.50,
     "https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/emergency_stop_pushbuttons/ar22q2r-01r",
     "Rear of the base top. Its one NC block breaks the contactor coil.", False),
    ("Power", "Fuji AR9B291 contact block, 1 NC, for the AR22 e-stop", 1, 7.75,
     "https://www.automationdirect.com/adc/shopping/catalog/pushbuttons_-z-_switches_-z-_indicators/pushbutton_-z-_switch_-z-_indicator_accessories/contact_blocks_-z-_mounting_flanges/ar9b291",
     "Second NC contact on the e-stop, so the ESP32 can read it. 5 mA minimum current.", False),
    ("Power", "Blue Sea Systems 5025 ST blade fuse block, 6 circuits", 1, 59.99,
     "https://thornebros.com/products/blue-sea-systems-st-blade-fuse-block-6-circuits-with-negative-bus-and-cover-5025",
     "12 V side only: it is rated 32 V DC. The e-stop coil loop and the arm servo feeds.", False),
    ("Power", "Blue Sea Systems 6006 m-Series mini ON-OFF battery switch, 48 V DC, 300 A", 1, 25.99,
     "https://www.deanelectronics.com/blue-sea-6006-m-series-mini-battery-switch-single-circuit-on-off-red-6006/",
     "Main switch, after the main fuse. Switching rating 25 A: press the e-stop before switching off. 3/8 in studs, 0.29 kg.", False),
    ("Power", "OptiFuse LPR-05B-12OR in-line ATO fuse holder, 58 V DC, 30 A, 12 AWG leads", 6, 15.44,
     "https://www.chiefenterprises.com/optifuse-lpr-05b-12or-fuse-holder-lpr-05-series-inline-ato-atc-blade-12awg-30a-ip67-58v",
     "Every fuse on the 36 V side: main, Pi, always-on 12 V, motor feed, arm converters, base converter. 1.08 x 1.17 x 0.46 in.", False),
    ("Power", "OptiFuse APR58-30A blade fuse, 58 V DC", 1, 1.90, "https://www.circuitspecialists.com/apr58-30a", "Main fuse.", False),
    ("Power", "OptiFuse APR58-25A blade fuse, 58 V DC", 1, 1.90, "https://www.circuitspecialists.com/apr58-25a", "Motor feed into the contactor.", False),
    ("Power", "OptiFuse APR58-20A blade fuse, 58 V DC", 1, 1.90, "https://www.circuitspecialists.com/apr58-20a", "Actuator feed: the A1-B boards run straight off the 36 V pack (60 V FETs), so the two 12 V arm converters are gone.", False),
    ("Power", "OptiFuse APR58-5A blade fuse, 58 V DC", 1, 1.90, "https://www.circuitspecialists.com/apr58-5a", "Base converter.", False),
    ("Power", "OptiFuse APR58-3A blade fuse, 58 V DC", 2, 1.98, "https://www.circuitspecialists.com/apr58-3a", "Pi and the always-on 12 V.", False),

    ("Lift hardware", "TR8x2 leadscrew 500 mm with brass nut (Ø22 flange)", 1, 24.99,
     "https://www.omc-stepperonline.com/tr8-trapezoidal-lead-screw-8mm-2mm-lead-500mm-length-with-copper-nut.html",
     "Cut to 266 mm. Drives the middle tube only. The tubes above it are belted. Check the nut's 4 x M3 on Ø16.", False),
    ("Lift hardware", "5 to 8 mm flexible coupler, 25 x Ø19 mm, 2 pack", 1, 39.99,
     "https://vxb.com/products/two-pack-5mm-to-8mm-aluminum-shaft-coupling-flexib", "", False),
    ("Lift hardware", "GT2 20T pulley, 6 mm belt, 5 mm bore, 2 pack", 2, 8.99,
     "https://www.omc-stepperonline.com/gt2-pulley-20-teeth-bore-5mm-for-6mm-belt.html",
     "Four pulleys. Two on the middle tube (belt A, upper tube at 2×) and two on the upper tube (belt B, inner tube at 3×).", False),
    ("Lift hardware", "GT2 open timing belt, 6 mm wide, 2 m", 1, 7.99,
     "https://www.omc-stepperonline.com/gt2-open-ended-timing-belt-width-6mm-2meters.html",
     "Two loops, about 1.2 m together. Belt A anchors on the outer tube. Belt B anchors on the middle tube.", False),
    ("Lift hardware", "1/4 in PET expandable sleeving, 10 ft", 1, 7.99,
     "https://www.amazon.com/Alex-Tech-Expandable-Braided-Sleeving/dp/B07BQ9GZN4",
     "One sleeve for the column umbilical. About 1.2 m is in the bore; the rest folds in the base trough. Price not checked by hand.", False),

    ("Fasteners", "CNC Kitchen M3 x 5.7 heat-set inserts, 100 pack", 3, 10.25,
     "https://cnckitchen.store/products/heat-set-insert-m3-x-5-7-100-pieces", "EUR 9.40 each; ships from the EU.", False),
    ("Fasteners", "M3 screw and nut kit, 750 pieces, M3 x 6-30", 1, 49.93,
     "https://vxb.com/products/ultimate-m3-screws-and-nuts-kit-for-3d-printing-75", "Clamshell bolts, servo-tab screws.", False),
    ("Fasteners", "M3 x 50 socket head cap screws, 12.9 black oxide, 25 pack", 1, 9.29,
     "https://www.amazon.com/Socket-Screws-Metric-Machine-Threaded/dp/B09682LBD7",
     "Four for the elbow-cover collars (they pass through the upper arm). Price from the listing, November 2026.", False),
    ("Fasteners", "Metric socket cap screw kit, M2-M8, 441 pieces", 1, 67.55,
     "https://www.albanycountyfasteners.com/metric-socket-cap-screw-assortment-kit-p/1060-090.htm",
     "M2 for horns and cameras. Buy M2.5 x 10 separately for the DDSM115 stubs.", False),
    ("Fasteners", "igus xiros BB-515-B180-POM-ES polymer ball transfer, 15 mm POM ball", 4, 16.94,
     "https://www.igus.com/product/xiros_BB_515_522_B180_ES",
     "The four casters, pressed into the feet under the pan, no screws. POM ball in a xirodur B180 housing on stainless support balls: no metal ball on the floor. 24 mm body, 31 mm flange, 21 mm tall, 180 N static each (catalogue). Price from the igus listing at 1 piece, November 2026; volume price lower.", False),

    ("Filament", "Prusament PETG, 1 kg", 6, 23.99, "https://www.prusa3d.com/product/prusament-petg-anthracite-grey-1kg-nfc/",
     "Pick colours: white shells, grey structure, black trim.", False),
    ("Filament", "Bambu Lab TPU 95A HF, 1 kg", 1, 25.19, "https://us.store.bambulab.com/products/tpu-95a-hf",
     "Compliant TPU 95A fingers: 34 mm curved pads, fingernail, optional FSR pocket.", False),
    ("Sensing", "Interlink FSR 402, 18 mm (optional, 4 pack)", 1, 0, "",
     "Optional pad force sensor, one per finger. Default grasp and payload signal is the STS3215 present-current. Price not checked this turn.", True),
    ("Gripper", "16T module 1.5 metal pinion, ~8 mm face (optional)", 2, 0, "",
     "Drop-in for the printed involute 16T module-1.5 pinion so the servo can run at rated 0.98 N·m (40.8 N per finger). Price not checked this turn.", True),
]

# Parts the wiring needs but whose part number or value is not checked against a datasheet yet.
# Kept off the site and out of BOM.md: publish.py and make_docs.py read BOM only.
# `python docs/wiring.py` prints this list with the wire budget.
TBD = [
    # section, what, qty, why it is open
    ("Power", "Flyback diode across the contactor coil", 1, "part number and rating not checked yet"),
    ("Power", "Precharge resistor across the contactor's main contacts", 1,
     "value needs the input capacitance of the arm converters and the 18 V regulator"),
    ("Power", "Isolated inputs for the e-stop and contactor read-back loops (optocoupler + resistor)", 2,
     "part not chosen; the TE aux contact wants 10 mA minimum, the Fuji block 5 mA"),
    ("Power", "Star-ground stud and ring lugs", 1, "hardware not chosen"),
    ("Compute and sensors", "Lift limit switches (KW12 in the CAD)", 2,
     "no part number checked; the CAD has only the top switch (limit_top)"),
    ("Compute and sensors", "LED strips light_base and light_chest", 2,
     "drawn in the CAD, no part number, voltage or current yet, so they are not wired"),
    ("Compute and sensors", "USB port for the Adafruit 3369 speaker", 1,
     "all 8 ports are used (Pi: hub, HAT, XIAO, mic; hub: 3 cameras, lidar). Use the ReSpeaker Lite's speaker output "
     "or a second hub; decide with Bob head"),
]

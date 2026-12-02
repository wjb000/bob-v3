"""Parts list for the legged Bob. Upper body is the same as the wheeled robot;
the wheeled base, column, wheels and lift motor come out, and the waist, legs
and a chest battery pack go in.

    from bom_legged import BOM, rows, total, have
"""

from __future__ import annotations

from bom import BOM as WHEELED

# Rows we drop: drive base, lift, column, wheel-only power.
DROP_KEYS = (
    "DDSM115", "DDSM Driver", "NEMA 17", "TMC2209", "leadscrew", "TR8",
    "ball transfer", "caster", "wheel_", "column", "mast", "lift stepper",
    "D42V55F18",  # 18 V was for wheels and the lift
    "hoverboard battery",  # replaced by the chest pack
    "2071584", "Blue Sea Systems 6006",  # contactor and big rotary switch -> in-house power board + rocker
)

# Keep upper-body and shared electronics/power, then add lower-body rows.
KEEP = []
for row in WHEELED:
    item = row[1]
    if any(k.lower() in item.lower() for k in DROP_KEYS):
        continue
    KEEP.append(row)

# Actuator counts: wheeled has 4 L, 4 M, 8 S. Legs add 4 L and 8 M.
EXTRA = [
    ("Actuators", "A1-B L actuator, our build: in-house BLDC + 50:1 cycloid, Ø80 x 68.5 mm, 817 g", 4, 133.00,
     "", "Hip pitch (2), inside the thigh's hip hub, and knee (2), high in the thigh (an M knee overheats when walking). Same unit as the shoulders.", False),
    ("Actuators", "A1-B M actuator, our build: 12 mm stack, Ø80 x 50.5 mm, 534 g", 8, 102.00,
     "", "Hip yaw, hip roll and the two ankle drives, both legs (8). The ankle drives sit high in the calf and drive through rods. Same unit as the elbows.", False),
    ("Power", "36 V 10S2P pack, 20 x 21700 5 Ah cells (Molicel P50B class), 360 Wh, our build", 1, 120.00, "",
     "Inside the chest, between the side boards, flush. 10 Ah, about 1.55 kg with holder and nickel strip. About 55–60 minutes of walking at about 330 W, about 7 h standing (sim/check_dynamics.py).", False),
    ("Power", "10S 40 A smart BMS with balance leads and a 12 V enable input", 1, 25.00, "",
     "On top of the pack. Its enable line is the master on/off.", False),
    ("Power", "In-house power board: e-stop MOSFET cut-off, 25 A fuses, 12 V and 5 V buck stages, current sense", 1, 35.00, "",
     "In the waist floor. The e-stop loop drops the actuator bus in under 5 ms; replaces the contactor.", False),
    ("Power", "Panel rocker switch, 20 A, 18 x 22 mm", 1, 4.00, "", "Left flank of the waist, flush.", False),
    ("Structure", "Printed waist, glute, thigh, shin and foot shells, PETG", 1, 70.00, "",
     "Single lofted shells, 2.4 mm walls. Heat-set M3 inserts. Hubs, yaw collars and plates in PETG-CF.", False),
    ("Structure", "TPU 95A toe and heel pads, 4 pieces", 1, 10.00, "", "Glued into the 200 x 84 mm feet.", False),
    ("Hardware", "Knee and ankle drive rods: 8 mm and 6 mm steel, rod ends, 6808 and 6704 bearings", 1, 38.00, "",
     "Knee rod in each thigh; two ankle rods per calf to the 2-DOF cross joint.", False),
    ("Hardware", "M3 / M4 fasteners for the waist and legs (assortment)", 1, 16.00, "",
     "Seam screws, chest-to-waist M4, plates and brackets.", False),
]

BOM = KEEP + EXTRA


def rows():
    out, total, have = [], 0.0, 0.0
    for sec, item, qty, each, link, note, owned in BOM:
        line = qty * each
        total += line
        if owned:
            have += line
        out.append(dict(section=sec, item=item, qty=qty, each=each, line=round(line, 2),
                        link=link, note=note, have=owned))
    return out, round(total, 2), round(have, 2)

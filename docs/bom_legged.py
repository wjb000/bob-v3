"""Parts list for the legged Bob. Upper body is the same as the wheeled robot;
the wheeled base, column, wheels and lift motor come out, and the pelvis, legs
and a second battery pack go in.

    from bom_legged import BOM, rows, total, have
"""

from __future__ import annotations

from bom import BOM as WHEELED

# Rows we drop: drive base, lift, column, wheel-only power.
DROP_KEYS = (
    "DDSM115", "DDSM Driver", "NEMA 17", "TMC2209", "leadscrew", "TR8",
    "ball transfer", "caster", "wheel_", "column", "mast", "lift stepper",
    "D42V55F18",  # 18 V was for wheels and the lift
)

# Keep upper-body and shared electronics/power, then add lower-body rows.
KEEP = []
for row in WHEELED:
    item = row[1]
    if any(k.lower() in item.lower() for k in DROP_KEYS):
        continue
    KEEP.append(row)

# Actuator counts: wheeled has 4 L, 4 M, 8 S. Legs add 8 L and 4 M.
EXTRA = [
    ("Actuators", "A1-B L actuator, our build: in-house BLDC + 50:1 cycloid, Ø80 x 68.5 mm, 817 g", 8, 133.00,
     "", "Hip roll, hip pitch, knee and ankle pitch, both legs (8). Same unit as the shoulders.", False),
    ("Actuators", "A1-B M actuator, our build: 12 mm stack, Ø80 x 50.5 mm, 534 g", 4, 102.00,
     "", "Hip yaw and ankle roll, both legs (4). Same unit as the elbows.", False),
    ("Power", "36 V 10S2P hoverboard battery, 4.4 Ah, 158 Wh (second pack)", 1, 60.00, "https://www.wyat.dev/bob-v2/",
     "Two packs in the pelvis, in parallel: 316 Wh, 8.8 Ah, 2.4 kg. About 55–75 minutes of walking at a rough 250–300 W, or around two hours of mixed stand / walk / chore duty. Same pack as the wheeled Bob.", False),
    ("Structure", "Printed pelvis, thigh, shin and foot shells, PETG", 1, 80.00, "",
     "Integrated limb clamshells and the pelvis monocoque. Heat-set M3 inserts, 5 walls, 30% on structural halves, 3 walls / 15% on the pelvis skin.", False),
    ("Structure", "TPU 95A toe and heel pads, 4 pieces", 1, 12.00, "",
     "Glued into the 220 x 100 mm feet.", False),
    ("Hardware", "M3 / M5 fasteners for the pelvis and legs (assortment)", 1, 18.00, "",
     "Seam screws, torso-to-pelvis M5, hatch and shelf.", False),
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

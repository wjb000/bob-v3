# Bob v3 Legged

Same upper body as the wheeled Bob (torso, A1-B arms and head). A printed pelvis and two 6-DOF legs replace the wheeled base and the telescoping column.

The torso sits on the pelvis at 470 mm of wheeled-column lift, so the shoulder is at 880 mm — counters and shelves stay in reach without a lift.

## Joints and A1-B sizes (each leg)

| Joint | Size | Continuous / peak |
|---|---|---|
| Hip yaw | M | 12 / 26 N·m |
| Hip roll | L | 24 / 52 N·m |
| Hip pitch | L | 24 / 52 N·m |
| Knee | L | 24 / 52 N·m |
| Ankle pitch | L | 24 / 52 N·m |
| Ankle roll | M | 12 / 26 N·m |

No XL size. `sim/check_legged.py` stand, gravity-torque (1 kg in each hand) and a 10 N / 15 N shove all pass; the worst leg joint is ankle roll at 34 % of continuous. Single-leg stance is tighter (L continuous is about 1.0× at a 12 cm CoM offset) and is not yet a walking controller.

## How to build and check

```
BOB_VARIANT=legged  python3 cad/export.py --fast   # optional full CAD; do not overwrite the wheeled scene
python3 sim/build_legged.py
python3 sim/check_legged.py
```

The default (`BOB_VARIANT` unset) is still the wheeled robot. `cad/actuators.py` uses the same housing bolt circle, output boss and CAN-FD daisy-chain on the leg units.

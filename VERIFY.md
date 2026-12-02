# Verify before you print

These numbers came from datasheets, store listings and the Berkeley Humanoid Lite paper, not from parts on a bench. Most of them only affect one printed part, so a wrong number costs a reprint of that part, not of the robot. Measure each part when it arrives, change `cad/cycloid.py` or `cad/params.py`, and rerun `cad/export.py`.

## Bought parts

| What | Value in the CAD | Where | Reprint if wrong |
| --- | --- | --- | --- |
| MAD M6C12 150KV (c65 motor) | Ø72 × 26 mm, stator 4 × M3 on Ø30, rotor 4 × M3 on Ø20, 195 g | `cycloid.SIZES["c65"]` | c65 housing, rear cap, eccentric hub |
| 5010 outrunner (c50 motor) | Ø57 × 25 mm, stator 4 × M3 on Ø25, rotor 4 × M3 on Ø16, 95 g | `cycloid.SIZES["c50"]` | c50 housing, rear cap, eccentric hub |
| 8108 outrunner (c80 motor) | Ø89 × 27 mm, stator 4 × M3 on Ø40, rotor 4 × M3 on Ø25, 300 g | `cycloid.SIZES["c80"]` | c80 housing, rear cap, eccentric hub |
| Output bearings | 6808 40 × 52 × 7, 6811 55 × 72 × 9, 6814 70 × 90 × 10 | `out_brg` | housing, carrier |
| Eccentric and nose bearings | 6800, 6803, 6805; 685, 688, 6800 | `ecc_brg`, `front_brg` | discs, eccentric hub, carrier |
| Ring pins | Ø3 / Ø4 / Ø5 steel dowels, 16 per drive | `pin_d` | housing (press fit is 0.05 mm over) |
| B-G431B-ESC1 envelope | 40 × 32 × 8 mm | `cycloid.ESC` | rear caps |
| 6S pack | 48 × 52 × 145 mm, 760 g | `params.BATT` | battery cage |
| Aluminium square tube | 20 × 20 × 1.5 | `params.TUBE` | thigh and shank clamps |
| STS3215 shaft offset from the case end | 11.5 mm | `STS_SHAFT_FROM_END` | forearm halves, wrist, palm, neck parts |
| STS3215 horn screw circle | 4 × M2 on Ø14 | `STS_HORN_PCD` | wrist, palm, pinion, neck yoke, head frame |
| Head camera board | 38 × 38 mm, M12 lens | `vendor.rgb_cam` | head_frame post |
| GC9A01 module | Ø39 PCB, Ø32.4 glass | `EYE_PCB`, `EYE_GLASS` | eye_plate, visor |

## Cycloid drive bench test (one of each size, before printing the rest)

BHL measured their 6512 drive on a bench: about 90% efficiency over most of the range, about 319 N·m/rad stiffness, and up to 0.023 rad of backlash (paper Sec. IV). They do not publish peak or continuous torque, and Bob's drives are not their CAD, so every torque in `cycloid.SIZES` is an estimate from the motor's KV and the driver's current. Measure:

| Check | How | Constant it can change |
| --- | --- | --- |
| Turns by hand, no binding | Output free, turn the rotor through ten output turns. Note any tight spot. | `e`, `R`, `pin_d`. A tight spot every 1/16 turn is the ring pins; once per turn is the eccentric. |
| Backlash | Lock the rotor, rock the output with a lever, dial gauge at 100 mm. | None: if it is more than 0.03 rad, reprint the discs at 0.12 mm layers and check the pin fit. |
| Peak torque | Lever and scale on the output, rotor locked by current at the driver's limit, 2 s. | `tau_peak`. The sim's force limits come from it. |
| Continuous torque | Hold 40–50% of `tau_peak` for 5 minutes. Probe the motor case and the housing next to the discs. | `tau_rated`, the highest torque that stays under 65 °C on the case and 50 °C on the housing (PETG and PLA soften well above that, PLA first). |
| Efficiency | Drive the output against a known load, compare motor current. | Nothing in the CAD; the README's torque numbers assume 0.90 (`cycloid.EFF`). |

## Robot checks (after assembly)

None of these have been measured. The robot has not been built. Each row says which constant a bad result should change. Do not invent a new parameter for a result the CAD does not have.

| Check | How | Constant it can change |
| --- | --- | --- |
| Mass and centre of mass | Weigh the robot and each leg. Hang it from two points to find the CoM at `home`. | Masses come from the CAD plus `MISC_G` in `sim/build_mjcf.py`. Update those, not the balance margin in `cad/export.py`. |
| Standing | Strap slack, `home` pose, 60 s. Watch the knees and hips for sag and heat. | `tau_rated` of c80 and c65 if a joint heats up holding the robot's own weight. |
| One leg | The `one_leg` sequence from `sim/check.py`, strap slack. | The stance hip roll is the joint closest to its rating in that sequence: if it overheats, hip roll moves to a c80. |
| Foot grip | Push the standing robot sideways on wood and on carpet. | Tread material only. |
| Grip force | Spring scale on one finger, jaws nearly closed. | Pinion pitch radius 12 mm in `cad/arm.py`; the sim caps gripper torque near 0.5 N·m. |

## Hold 500 g for 5 minutes

The sim's hold is 3 seconds and has no heat or creep. Pose, matching `test_hold` in `sim/check.py`: standing at `home`, both arms straight forward (`shoulder_pitch` −90°, elbow and wrist pitch at 0), 500 g in each hand, gantry strap attached. Hold for 5 minutes, then check the shoulder pitch drums' case temperature and the angle the arms have dropped.

# Bob v3

**STATUS: CAD + simulation only — not yet built**

*A 1.3 m printable humanoid: Berkeley Humanoid Lite legs and actuators, an Optimus / Figure / Unitree R1 style body*

Bob v3 stands on two 6-DoF legs, turns at the waist, and has two seven-axis arms with parallel grippers and a pan-tilt head with a camera and two round "eye" displays. Every big joint is a printed cycloidal drive on a drone motor, the design the UC Berkeley [Berkeley Humanoid Lite](https://github.com/HybridRobotics/Berkeley-Humanoid-Lite) uses. Everything structural and everything you see is printed. You buy the motors, driver boards, bearings, steel pins, two aluminium tubes, a 6S pack, the electronics and screws.

[Page: wyat.dev/bob-v3](https://www.wyat.dev/bob-v3/#legged)

Earlier versions of Bob v3 were a wheeled base with a 650 mm lift. That design is in git history (`git log -- cad/base.py`).

## Important Status Notice

**This project is currently in the design phase only.**

- CAD models and physics simulations are complete
- No physical prototype has been built yet
- All specifications and performance data are theoretical; the drive torques are estimates (see [VERIFY.md](VERIFY.md))
- **It does not walk yet.** Standing, squatting, one-leg stance and a scripted pick are checked in sim with joint position control. Walking needs a trained policy, as on the Berkeley Humanoid Lite. That work is not in this repo.

## Design Overview

### Key Specifications

| | |
| --- | --- |
| **Size** | 1.31 m tall, 0.46 m across the shoulders. Legs 144 mm apart, thigh 320 mm, shank 280 mm. Feet 240 × 100 mm. |
| **Joints** | 29 driven: 12 in the legs, waist yaw, 7 per arm (six joints plus the gripper), head pan and tilt. |
| **Actuators** | 21 printed 15:1 cycloidal drives (legs, waist, arm J1–J4) and 8 Feetech bus servos (wrists, grippers, neck). |
| **Reach** | Hand to 1.66 m up and 0.83 m to the side; a 0.91 m counter and a 1.45 m shelf standing. Not the floor: the lowest balanced hand position is 0.13 m, so a floor pick needs kneeling. |
| **Payload** | 0.5 kg per hand held with both arms straight out (sim). |
| **Mass** | 18.2 kg in the CAD. The sim adds 1.8 kg for wiring and screws. |
| **Prints** | 255 prints from 108 files, about 8.8 kg of filament, all inside 200 × 200 × 200 mm. |
| **Cost** | About $4,750 for every part. The cycloid-drive lines are estimates from BHL's published per-actuator costs. See [BOM.md](BOM.md). |
| **Compute** | Raspberry Pi 5, four USB-CAN buses (BHL's layout), a wide RGB camera in the head and a USB camera on each wrist, BNO085 IMU in the pelvis. |
| **Power** | 6S 22.2 V 5000 mAh LiPo in the chest (BHL runs a 6S 4000 for about 30 minutes), e-stop on the back. |

## Where the design comes from

**Berkeley Humanoid Lite** (Chi, Liao, Long, Huang, Shao, Nikolic, Li, Sreenath, RSS 2025, [arXiv 2504.17249](https://arxiv.org/abs/2504.17249); code MIT, hardware CC BY-SA 4.0). From BHL Bob takes the 6-DoF direct-drive leg (every joint driven by its own printed actuator), the actuator architecture (drone outrunner, 3D-printed cycloid at 15:1, AS5600 magnetic encoder, ST B-G431B-ESC1 with the Recoil firmware on CAN at 1 Mbps), the four CAN buses, the 6S pack, and the 200 mm print cube. The CAD here is a new parametric model at that layout, not BHL's Onshape files: BHL does not publish pin counts, eccentricity or torque ratings, so those are Bob's numbers.

**Unitree G1 / H1 and Booster T1** for the hip order: hip pitch, then roll, then yaw (BHL goes roll, yaw, pitch). With pitch first its drum sits in the side of the pelvis, the roll drum lies under the hip and the yaw drum stands inside the thigh, so nothing sticks out behind the hips and the pelvis stays compact. The joint set and the sizes are the same as BHL's; only the order changes.

**Optimus, Figure, Unitree R1** for the look: a rounded white helmet with a dark wrap-around visor (the round eye screens show through two narrow slits, so the face reads as dark glass with two light strips), white caps over the shoulder, hip and knee drives, smooth lofted covers over the thighs, calves, chest and upper arms, a chest that flares from a dark tapered abdomen to the shoulders, and dark exposed joint drums. Bob reproduces none of those robots' parts or proportions.

## Cycloidal drives

`cad/cycloid.py`. A two-disc cycloid (15 lobes on 16 steel ring pins, discs 180° apart on two eccentric bearings) between the motor and a carrier that runs in a thin-section output bearing. The parent link bolts through the rear cap, the child to the output flange. The disc outline is generated from the epitrochoid equations and checked against every pin to 0.02 mm.

| Size | Motor | Output bearing | Ø × length | Mass | Rated / peak (estimate) | Joints |
| --- | --- | --- | --- | --- | --- | --- |
| c50 | 5010 outrunner (BHL) | 6808 | 74 × 76 mm | 0.38 kg | 3.5 / 9 N·m | hip yaw, upper-arm yaw, elbow, ankle roll |
| c65 | MAD M6C12 150KV (BHL "6512") | 6811 | 90 × 80 mm | 0.65 kg | 7.5 / 21 N·m | ankle pitch, waist, shoulder pitch and roll |
| c80 | 8108 outrunner (Bob's) | 6814 | 106 × 88 mm | 1.02 kg | 15 / 38 N·m | hip roll, hip pitch, knee |

The torques come from each motor's KV, the driver's current and BHL's measured ~90% efficiency. None is measured: [VERIFY.md](VERIFY.md) has the bench test. The c80 exists because the sim showed a c65 hip roll at 90% of its peak holding the robot on one leg.

### Worst holding torque in the sim

From `sim/check.py torque`: the largest torque each joint holds across standing, a deep squat, standing on one leg, and both arms straight out with 0.5 kg in each hand.

| Joint | Drive | Worst | Pose | Of rated | Of peak |
| --- | --- | ---: | --- | ---: | ---: |
| Hip roll (stance) | c80 | 13.0 N·m | one leg | 87% | 34% |
| Knee | c80 | 12.7 N·m | deep squat | 84% | 33% |
| Shoulder pitch | c65 | 6.6 N·m | arms out, 0.5 kg | 88% | 31% |
| Hip pitch | c80 | 6.5 N·m | arms out, 0.5 kg | 43% | 17% |
| Hip yaw (stance) | c50 | 3.2 N·m | one leg | 92% | 36% |
| Elbow | c50 | 2.1 N·m | arms out, 0.5 kg | 59% | 23% |
| Wrist pitch | STS3250 | 1.1 N·m | arms out, 0.5 kg | 71% | 23% |

Every joint is under its estimated continuous rating in every held pose; the stance hip yaw (92%) and hip roll (87%) are the closest, so they go through the thermal test first.

## Interlocks

The joint ranges alone allow these collisions, so the controller must keep them out:

- Hip roll inward past −0.08 rad, or hip yaw toe-in past −0.3 rad, while the other leg stands straight: the legs meet.
- Hip roll outward past 0.15 rad with the arm hanging: the thigh reaches the hand.
- Waist yaw past ±0.4 rad with the arms hanging: the elbow reaches the pelvis cover.
- The head pans ±0.9 rad and tilts −0.35 to +0.55 rad.

`cad/export.py` checks every named pose plus joint-limit poses for these (`robot.CHECK_POSES`).

## What's in Here

```
cad/          CadQuery source. params.py holds the layout; export.py builds and checks everything
  cycloid.py  the drive (three sizes)     leg.py   legs and feet     body.py  pelvis, waist, torso, chest
  arm.py      arms and gripper            head.py  neck and head     robot.py joints, poses, check poses
  stl/ step/  print-ready STLs and STEP files (generated)
  scene.json  links, joints, poses, masses: the viewer and the sim both read this (generated)
sim/          MuJoCo model, checks, gym environments, scripted expert, training
docs/         bom.py (the BOM data), wiring.py, renders
tools/        make_docs.py (BOM.md, PRINT.md), publish.py (website files)
PRINT.md      what to print, colours, settings, support
BOM.md        what to buy
ASSEMBLY.md   build order
VERIFY.md     measure these before printing the parts that depend on them
```

## Build It From Source

```bash
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt -r requirements-sim.txt
.venv/bin/python cad/export.py          # CAD -> STL, STEP, scene.json; fails on any fit, collision or balance error
.venv/bin/python sim/build_mjcf.py      # scene.json -> sim/bob_v3.xml
.venv/bin/python sim/check.py           # physics checks
.venv/bin/python tools/make_docs.py     # BOM.md, PRINT.md
```

`export.py` fails the build if:

- a part doesn't fit the 200 mm cube, or isn't one solid
- any two parts or bought envelopes intersect at any named pose or check pose (the parts inside one drive, and the gripper pinion and racks, mesh by design)
- the centre of mass comes within 15 mm of the edge of the feet on the floor at any named pose

## Simulation

`sim/bob_v3.xml` is generated from the CAD: the meshes, masses, joint axes and limits are the ones you print. The pelvis floats; the feet are box contacts under each tread. The legs run joint position targets with a slow integral term. Two CoM stabilizers sit on top, the simplest balance controller a real robot runs: fore-aft CoM drift moves both ankle pitches (push test), and on one leg the leg lean follows the sideways CoM offset.

| Check | Result |
| --- | --- |
| Stands at home | 0.05 mm drift, 0.08° tilt |
| Squat to the floor pose and back, 3 s each way | pelvis 277 mm lower, 1.3° worst tilt, 1.3 mm foot slip |
| Stands on one leg, other foot lifted | foot 70 mm up, all weight on the stance foot, 3.1° worst tilt |
| Holds both arms straight out with 0.5 kg each | 0.05° worst sag, no actuator saturated |
| Holding torque, all poses | worst 36% of peak (stance hip yaw) |
| Steady shove at the chest, CoM stabilizer on | 20.5 N backward, 24.6 N forward, 17.0 N sideways (bar 15 N) |
| Steepest ramp, home pose | 7.7° nose down, 7.1° sideways |
| Workspace and IK tasks, balanced | 0.91 m counter and 1.45 m shelf reached (legs straight). Reported, not reached: the wheeled robot's 1.55 m shelf (4 cm short) and a floor object (hand bottoms out at 0.13 m even with a hip hinge) |
| Scripted pick off a 0.75 m table | 35/40 random placements |

To train your own policy, see [sim/README.md](sim/README.md).

## Safety

The e-stop on the back of the chest cuts the drives' 24 V rail; the Pi stays up. With the power off the cycloid drives are back-drivable and the robot falls: keep it on a gantry strap whenever the feet are on the floor until a walking policy has been tested. Set every drive's current limit to its rated torque, not its peak, until the thermal test in VERIFY.md is done.

## Older Versions

The wheeled Bob v3 (round base, 650 mm lift, GM-5 planetary arm joints) is in git history (`git log -- cad/base.py cad/torso.py cad/gearbox.py`). The single-arm cart before it is there too (`git log -- cad/model.py`).

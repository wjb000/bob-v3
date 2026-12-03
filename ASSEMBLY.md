# Assembly

**STATUS: CAD + simulation only — not yet built**

Build the drives first, test one of each size on the bench, then build up from the feet. Some steps can't be done later: each actuator's output bearing goes in from behind before its discs, every parent link's rear-cap screws must go in before the child link covers them, and the shell lugs are screwed from under the torso base plate before the waist drum goes on.

## Operating envelope

Until the measurements in [VERIFY.md](VERIFY.md) are done on hardware, use the sim limits:

- 400–500 g per hand, continuous. `sim/check.py` holds 0.5 kg in each hand while standing.
- The robot does not walk on position control alone. Standing, squatting and standing on one leg are checked in sim with joint position targets; walking needs a trained policy (BHL trains one in Isaac Lab). Until you have one, keep a gantry strap on the robot whenever its feet are on the floor.
- Interlocks the software must keep, because the joint ranges alone allow these collisions:
  - Hip roll inward past −0.08 rad, or hip yaw toe-in past −0.3 rad, while the other leg stands straight: the feet or shanks meet.
  - Hip roll outward past 0.15 rad with the arm hanging: the thigh reaches the hand. Lift the arm first.
  - Waist yaw past ±0.4 rad with the arms hanging: the elbow reaches the back of the pelvis cover. Bring the elbows forward first.
- First power-up of every drive is on a current-limited bench supply, output disconnected.

Tools you need:

- soldering iron with a heat-set insert tip, and a fine tip for the AS5600 resistor change
- hex keys 1.5, 2, 2.5, 3 and 4 mm
- an arbor press or a vice with soft jaws for the bearings and ring pins
- crimpers for XT30/XT60, a multimeter, and a 24 V bench supply with a current limit
- a USB-CAN adapter for flashing and testing drives one at a time

## 0. Before printing

1. Measure everything in [VERIFY.md](VERIFY.md) (motors, bearings, the pack), update `cad/cycloid.py` and `cad/params.py`, and run `cad/export.py`.
2. Print one drive of each size first (`c50_*`, `c65_*`, `c80_*`). Check the ring pin press fit, the bearing seats and the disc mesh, and run the bench test in VERIFY.md before you print the other 18.

## 1. Cycloid drives (21: c50 × 8, c65 × 7, c80 × 6)

Every size goes together the same way. The layout follows the Berkeley Humanoid Lite actuator; their build guide (berkeley-humanoid-lite.gitbook.io) has photos of the same steps.

1. **Housing.** Press the 16 steel ring pins in from the front, flush with the disc chamber. Press the output bearing in from behind until it seats on the lip. Melt the rear-cap inserts into the back face.
2. **Carrier.** Melt the output-flange inserts into the `carrier`. Press the nose bearing into its centre pocket. Push the carrier through the output bearing from the front.
3. **Discs.** Fit an eccentric bearing into each `disc`. Push the `ecc_hub` through both discs so disc 1 sits on the front cam and disc 2 (the same print, turned 180°) on the rear cam. Slide the stack into the housing until the hub's nose enters the nose bearing.
4. **Output pins.** Put the `spacer` behind the bearing, then run the output screws (M3/M4/M5 by size) from the flange face through the carrier, spacer and disc holes into the nuts in the `carrier_back`. Snug, not tight: the carrier must turn freely by hand with the discs orbiting. Grease the pins and discs.
5. **Motor.** Screw the rotor bell to the `ecc_hub` (4 × M3). Screw the stator to the `rear_cap` (4 × M3). Fit the diametric magnet in the shaft end.
6. **Electronics.** Change the AS5600's resistors as BHL describes and mount it behind the cap's window, 0.5–1 mm from the magnet. Mount the B-G431B-ESC1 in the cap's bay. Solder the three phases, the encoder and the CAN pair; XT30 out of the cable notch.
7. Close the cap onto the housing with two screws for the bench test. The parent link's screws replace them later.
8. Flash the Recoil firmware, set the CAN ID (table in `docs/wiring.py`), calibrate the encoder offset, and run the bench test in VERIFY.md.

## 2. Feet and ankles (left, then the mirrored right)

1. Melt inserts into `sole_heel` and `sole_toe`. Glue the TPU `tread_heel` and `tread_toe` underneath.
2. Bolt `foot_frame` onto both sole pieces (4 × M3×12).
3. Screw the foot frame to the ankle-roll drive's output flange (6 × M3×9).
4. `ankle_link`: screw it to the ankle-roll rear cap first (through-screws into the housing inserts), then to the ankle-pitch output flange.

## 3. Shanks and knees

1. `shank_lower` onto the ankle-pitch rear cap. `shank_upper` onto the knee output flange.
2. Slide the 145 mm square tube into both clamps and pin it with the M3×30 cross screws.
3. Screw the two `shank_cover` halves (the calf) to the clamps from the front and back, and the `knee_cap` to the shank's output disc.
4. `thigh_bracket` onto the knee rear cap (outboard).

## 4. Hips and pelvis (hip pitch, then roll, then yaw)

1. `thigh_bracket` onto the hip-yaw output flange. The yaw drive's rear cap goes on the `yaw_bracket` shelf.
2. `yaw_bracket` onto the hip-roll output flange (in front of the roll drive). The roll drive's rear cap goes on the `roll_bracket`'s back plate.
3. Close the two `thigh_shell` halves round the roll and yaw drives: two seam bolts, and two screws into the yaw bracket's front plate.
4. `roll_bracket` onto the hip-pitch output flange (outboard).
5. Both hip-pitch rear caps onto the `pelvis_block`. Bolt the `pelvis_column` on top (4 × M3×10); the BNO085 sits on the block inside the column.
6. Waist drive onto the column's deck, output up.
7. Run each leg's CAN pair and XT30 chain up the inboard side of the leg, through the block and up the column. Leave a loop at every joint for its full range.
8. Screw the two `shorts` halves to the column.

## 5. Torso

1. Screw the chest lugs' inserts in place, then lay `torso_base` on the waist output flange (8 × M3).
2. Shoulder pitch drives onto `side_frame_l` and `side_frame_r`. Screw the frames' feet to the base plate from below.
3. Pan servo into the `neck_plate` cradle, then the neck plate across the frames.
4. `battery_cage` and `electronics_plate` onto the base plate from below. Pi 5, the four USB-CAN adapters, the servo bus adapter, the two Pololu regulators and the power board as in `docs/wiring.py`.
5. Fit the four `chest_*` pieces round the frame. Bolt the seams (8 × M3×16 with nuts) and screw the lugs up from under the base plate. The shoulder drums' front rings show through the round side openings.
6. E-stop into the back of the chest.

## 6. Arms (left, then mirror for the right)

1. `shoulder` onto the J1 output flange. Screw the J2 drive's rear cap to the shoulder's front plate.
2. `clevis` onto the J2 output. J3 rear cap onto the clevis shelf, output down.
3. `upper_arm` onto the J3 output. J4 rear cap onto the upper arm's inboard cheek.
4. `elbow` onto the J4 output. Put J5 between the `forearm` halves, close them, and bolt the forearm flange to the elbow (4 × M3×16 with nuts).
5. `wrist` clevis onto the J5 horn, with the idler screw on the other side. Put J6 in the wrist sleeve.
6. `palm` onto the J6 horn, with J7 inside it. The hand is turned 90° about the forearm, so the jaws open front to back. Centre J7 at mid-travel, press the `pinion` onto the horn, slide `finger_a` and `finger_b` in, and screw on the TPU `pad`s.
7. CAN and XT30 run down the hollow upper arm to J4; the Feetech bus runs down the forearm.

## 6b. Caps and abdomen

1. `shoulder_cap` onto each shoulder bracket's front plate (2 thread-forming screws), over the shoulder-roll drive.
2. `hip_cap` onto each hip-roll link's top plate (2 screws), round the hip-yaw drive.
3. `knee_cap` onto each shank's knee output disc (2 screws, from the inboard side).
4. `abdomen` up into the torso base plate (3 screws) last, after every screw in the base plate is in.

## 7. Head

1. `neck_yoke` onto the pan horn. Put the tilt STS3215 in its cradle.
2. On the bench, fit the `eye_plate` with both GC9A01 and the ESP32-S3, bolt the camera to the post, and screw the `visor` to the front of the camera post (4 × M3×10 from the back of the post into the visor's inserts). Slide frame and visor together into the `head_shell` through the face, tilt cheeks down through the floor groove, and screw the floor up into the frame (4 × M3×10). Press the ears in from the sides.
3. Lower the head onto the tilt horn and the idler.

## 8. Bring-up

1. Hang the robot from a gantry strap, feet just off the floor.
2. Check every joint's direction and zero against the viewer (`sim/bob_v3.xml` uses the same conventions). Set every drive's current limit to its rated torque, not its peak, until the thermal test in VERIFY.md is done.
3. Lower the robot to the floor in the `home` pose and run the stand, squat and one-leg sequences from `sim/check.py` on hardware, strap slack but attached.
4. Walking: train a policy in sim (BHL's Isaac Lab setup is the reference) and deploy it with the strap on. That work is not in this repo yet.

# Bob v3 Legged

Same upper body as the wheeled Bob, on a sculpted pelvis (narrower than the
torso, no front battery box) and two tapered 6-DOF legs. The two packs sit in a
rear backpack. The pelvis bolts to the torso on the column-cap M5 pattern. The A1-B actuators (the ones we build) sit inside smooth capsule
limb shells on both the arms and the legs, so each limb is a complete unit, not
a can on a stick.

## Size

- Shoulder at 880 mm (the wheeled column at 470 mm of lift).
- Head top about 1.12 m.
- Hip pitch at 570 mm (about 51% of height), knee at 322 mm, ankle at 92 mm.
- Feet 220 x 100 mm, TPU toe and heel pads.

## Power

Two 36 V 10S2P hoverboard packs in the pelvis, in parallel: **316 Wh**, 8.8 Ah,
2.4 kg, low and centred. A rough 250–300 W walking draw is **about 55–75
minutes of walking**, or around two hours of mixed stand / walk / chore duty.
The pelvis also holds the e-stop, Blue Sea 6006 main switch, contactor, fuse
block, always-on 12 V converter, charge port, RPLIDAR C1 and BNO085. A CAN-FD
daisy-chain runs down each leg inside the shell wall.

The 18 V wheel/lift supply, the hub motors and the lift stepper are not used.

## Joints (each leg)

| Joint | Size | Axis |
|---|---|---|
| Hip yaw | M | Z |
| Hip roll | L | X |
| Hip pitch | L | Y |
| Knee | L | Y |
| Ankle pitch | L | Y |
| Ankle roll | M | X |

## What is not done

There is no walking controller yet. The simulator checks a stand, a 1 kg hold
and shoves, and that the centre of mass stays in the support of the feet.

# Legged Bob (revision D)

Same upper body as the wheeled Bob (arms, head, chest). The wheeled base, lift column and wheels
come out; a waist and two 6-DOF legs go in. Build it with `BOB_VARIANT=legged`.

## Layout

- **Hip:** yaw (A1-B M) stands upright inside the waist; roll (M) lies fore-aft behind the hip
  inside a rounded glute shell; pitch (L) sits inside the thigh's hip hub. The yaw axis crosses
  both the roll and the pitch axes. The leg roots are under the body (hip joints 152 mm apart,
  waist 244 mm wide), nothing sticks out at the sides.
- **Knee and ankle:** the knee drive (L, upsized from M after the walking heat check) sits high in the thigh and the two ankle drives (M) sit in
  the calf. Rods inside the shells drive the knee and a 2-DOF parallel ankle (cross joint). The
  knee and ankle are slim bearing hubs, so the limbs taper from the hip to the ankle.
- **Shells:** single lofted solids (superellipse sections), 2.4 mm PETG walls, matte light grey.
  Hubs, collars and brackets are dark (PETG-CF). One thin lime ring on each hip and knee hub.
- **Feet:** 200 x 84 mm egg-shaped feet with a dome into the ankle, TPU heel and toe pads.
- **Power:** one 36 V 10S2P pack of 20 x 21700 cells (360 Wh, ~1.55 kg) inside the chest, between
  the side boards, flush. No battery in the waist or on the back. The waist holds the in-house
  power board (e-stop MOSFET cut-off, fuses, 12 V / 5 V), lidar, IMU; the e-stop sits in a pocket on
  the back of the waist; rocker switch on the left flank, charge port on the right.

## Numbers

Hip pitch at 592 mm, thigh 262 mm, shin 250 mm, ankle at 80 mm. Chest at the wheeled column's
500 mm standing height. About 22.7 kg in the sim model.

## Checks

`python3 sim/build_legged.py && python3 sim/check_legged.py` (stand, 1 kg hold, shoves, CoM).
`tools/leg_sweep.py` (needs trimesh + manifold3d) checks leg self-intersection at the joint limits and through
a walk cycle, squats and the full -1.6 rad hip flexion (mesh booleans).

`python3 sim/check_dynamics.py` sizes the leg drives for walking (~0.5 m/s, 1 s stride) and squatting
with a 1 kg load, on the sim model's kinematics and masses:

- Stance: the ground force acts at the centre of pressure and points at the CoM, with vertical peaks of
  1.0-1.35 x body weight across heel strike, loading, mid-stance, terminal stance and push-off.
- Swing: inverse dynamics, including the drives' reflected rotor inertia (armature).
- Pass: peak <= 80 % of the drive's peak rating, and walking RMS <= continuous x 0.85 (inside the shells).
- Heat: winding rise ~ 70 K x (RMS / continuous)^2, assuming the rating means 100 C in 30 C air.
- Runtime: mech power / 0.65 + copper loss + 35 W electronics, from 90 % of 360 Wh.

Results (rev D): knee upsized M -> L (as an M it reached 75 % of peak, and its walking RMS was 120 % of
continuous, about 130 C). Now every joint passes. The knee is the hottest at ~84 % of continuous (~80 C);
the ankle pair is ~74 % (~70 C). Peaks: ankle pitch 34 N·m of 52, knee 30 of 52. Walking takes ~330 W,
about 58 min a charge; standing about 7 h.

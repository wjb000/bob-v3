# Print list

108 unique files, 255 prints, about 8.8 kg of filament at the settings below.
Every part fits a 200 x 200 x 200 mm volume (Prusa MK4, Ender-3, Bambu A1/P1/X1, Core One).
The STLs in `cad/stl/` are already oriented: flat face down, no rotating. Grams are at 4 walls and 20% gyroid.

## Settings

- PETG, 0.4 mm nozzle, 0.2 mm layers, 4 walls, 5 top/bottom layers, 20% gyroid unless the table says otherwise.
- Covers (`chest_*`, `thigh_cover_*`, `shank_cover_*`, `pelvis_cover_*`, `head_shell`): 3 walls, 15%.
- Cycloid drives (`c50_*`, `c65_*`, `c80_*`): 5 walls. Discs and eccentric hubs 100% infill at 0.12 mm layers;
  housings, carriers and caps 40%. BHL prints these in PLA; PETG-CF is stiffer if you have a hardened nozzle.
- Structural parts (`pelvis_*`, `side_frame_*`, `*_link_*`, `thigh_*`, `shank_*`, `foot_frame_*`, `sole_*`, `shoulder_*`, `clevis_*`): 5 walls, 40%.
- `pinion_*`: 100% infill. `pad_*` and `tread_*`: TPU 95A, 100%.
- Heat-set inserts: M3 x 5.7. Every Ø4.0 hole is an insert. Ø3.4 is clearance, Ø2.6 is thread-forming.
- Supports: the Support column is measured from each oriented STL (faces steeper than 45° not on the bed).
  'none' means under 5 cm². Use tree supports, touching the build plate only where you can.

## Pelvis and waist (2.18 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `pelvis_block.stl` | 1 | black PETG | 106 x 115 x 91 | 309 | 85 cm² | Holds both hip pitch drums by their rear caps. The column bolts on top. |
| `pelvis_column.stl` | 1 | grey PETG | 90 x 90 x 111 | 114 | 36 cm² | Hollow column up to the waist drum's deck. The IMU sits inside, on the hip centre. |
| `shorts_l.stl` | 1 | black PETG | 117 x 192 x 129 | 75 | 112 cm² | Black pelvis shell, left half. Two screws into the column. |
| `shorts_r.stl` | 1 | black PETG | 117 x 192 x 129 | 75 | 112 cm² |  |
| `c65_housing.stl` | 7 | grey PETG | 90 x 90 x 58 | 127 | 19 cm² | Ring pins press in from the front, then the output bearing from behind. PETG-CF or PLA; BHL prints PLA. |
| `c65_carrier.stl` | 7 | black PETG | 66 x 66 x 16 | 30 | none | Output flange. Inserts take the child link. Screw heads sit below the face. |
| `c65_spacer.stl` | 7 | black PETG | 59 x 59 x 2 | 3 | none | Clamps the bearing's inner race. Output screws pass through. |
| `c65_carrier_back.stl` | 7 | black PETG | 54 x 54 x 4 | 5 | none | Nuts for the output screws, behind disc 2. |
| `c65_disc.stl` | 14 | TPU 95A | 58 x 58 x 5 | 11 | none | Cycloid disc, 15 lobes. Print 2 per actuator, 100% infill, 0.12 mm layers. |
| `c65_ecc_hub.stl` | 7 | TPU 95A | 28 x 28 x 26 | 6 | none | Eccentric input. Screws to the rotor bell. 100% infill. |
| `c65_rear_cap.stl` | 7 | grey PETG | 90 x 90 x 17 | 36 | none | Stator screws, magnet window, AS5600 and ESC bay. The parent link bolts through it. |

## Legs (4.73 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `roll_bracket_l.stl` | 1 | grey PETG | 91 x 198 x 120 | 56 | 8 cm² | Hip pitch output, down the outside and round the back to the roll drum's cap. 5 walls, 40%. |
| `yaw_bracket_l.stl` | 1 | grey PETG | 99 x 76 x 86 | 35 | none | Roll output plate and the shelf over the yaw drum. |
| `thigh_bracket_l.stl` | 1 | grey PETG | 106 x 126 x 88 | 46 | none | Yaw output to the knee drum's rear cap. |
| `thigh_shell_f_l.stl` | 1 | white PETG | 144 x 120 x 62 | 50 | 142 cm² | Front half of the upper-thigh shell. Two screws into the yaw bracket, two seam bolts to the back half. |
| `thigh_shell_b_l.stl` | 1 | white PETG | 144 x 120 x 58 | 48 | 141 cm² | Back half of the upper-thigh shell. |
| `shank_upper_l.stl` | 1 | grey PETG | 106 x 134 x 34 | 45 | 9 cm² | Knee output and the top tube clamp. |
| `shank_lower_l.stl` | 1 | grey PETG | 90 x 149 x 34 | 37 | 8 cm² | Ankle pitch rear cap and the bottom tube clamp. |
| `ankle_link_l.stl` | 1 | grey PETG | 179 x 90 x 80 | 50 | none | Ankle pitch output forward to the roll drum on the instep. |
| `foot_frame_l.stl` | 1 | black PETG | 66 x 80 x 82 | 35 | none | Roll output plate; the flange bolts the two sole pieces together. |
| `sole_heel_l.stl` | 1 | black PETG | 173 x 100 x 14 | 58 | none | 5 walls, 30%. |
| `sole_toe_l.stl` | 1 | black PETG | 82 x 100 x 14 | 27 | none | 5 walls, 30%. |
| `tread_heel_l.stl` | 1 | rubber | 172 x 98 x 6 | 64 | none | TPU 95A, glued under the sole. |
| `tread_toe_l.stl` | 1 | rubber | 80 x 98 x 6 | 28 | none | TPU 95A. |
| `shoe_heel_l.stl` | 1 | white PETG | 173 x 100 x 18 | 16 | 6 cm² | White shoe upper, glued round the heel. |
| `shoe_toe_l.stl` | 1 | white PETG | 82 x 100 x 18 | 12 | none | White shoe upper, glued round the toe. |
| `knee_cap_l.stl` | 1 | white PETG | 42 x 97 x 96 | 32 | none | White cover in front of the knee drum. Two screws into the shank's output disc. |
| `shank_cover_f_l.stl` | 1 | white PETG | 140 x 92 x 36 | 32 | 105 cm² | Calf shell. Two screws into the tube clamps. |
| `shank_cover_b_l.stl` | 1 | white PETG | 140 x 92 x 54 | 38 | 108 cm² | Calf shell. Two screws into the tube clamps. |
| `c80_housing.stl` | 6 | grey PETG | 106 x 106 x 66 | 168 | 28 cm² | Ring pins press in from the front, then the output bearing from behind. PETG-CF or PLA; BHL prints PLA. |
| `c80_carrier.stl` | 6 | black PETG | 82 x 82 x 18 | 56 | none | Output flange. Inserts take the child link. Screw heads sit below the face. |
| `c80_spacer.stl` | 6 | black PETG | 74 x 74 x 2 | 5 | none | Clamps the bearing's inner race. Output screws pass through. |
| `c80_carrier_back.stl` | 6 | black PETG | 69 x 69 x 5 | 11 | none | Nuts for the output screws, behind disc 2. |
| `c80_disc.stl` | 12 | TPU 95A | 73 x 74 x 7 | 23 | none | Cycloid disc, 15 lobes. Print 2 per actuator, 100% infill, 0.12 mm layers. |
| `c80_ecc_hub.stl` | 6 | TPU 95A | 33 x 33 x 32 | 14 | none | Eccentric input. Screws to the rotor bell. 100% infill. |
| `c80_rear_cap.stl` | 6 | grey PETG | 106 x 106 x 17 | 46 | none | Stator screws, magnet window, AS5600 and ESC bay. The parent link bolts through it. |
| `c50_housing.stl` | 8 | grey PETG | 74 x 74 x 55 | 96 | 10 cm² | Ring pins press in from the front, then the output bearing from behind. PETG-CF or PLA; BHL prints PLA. |
| `c50_carrier.stl` | 8 | black PETG | 48 x 48 x 13 | 14 | none | Output flange. Inserts take the child link. Screw heads sit below the face. |
| `c50_spacer.stl` | 8 | black PETG | 44 x 44 x 2 | 2 | none | Clamps the bearing's inner race. Output screws pass through. |
| `c50_carrier_back.stl` | 8 | black PETG | 39 x 39 x 4 | 3 | none | Nuts for the output screws, behind disc 2. |
| `c50_disc.stl` | 16 | TPU 95A | 42 x 42 x 5 | 6 | none | Cycloid disc, 15 lobes. Print 2 per actuator, 100% infill, 0.12 mm layers. |
| `c50_ecc_hub.stl` | 8 | TPU 95A | 24 x 24 x 26 | 3 | none | Eccentric input. Screws to the rotor bell. 100% infill. |
| `c50_rear_cap.stl` | 8 | grey PETG | 74 x 74 x 17 | 27 | none | Stator screws, magnet window, AS5600 and ESC bay. The parent link bolts through it. |
| `roll_bracket_r.stl` | 1 | grey PETG | 91 x 198 x 120 | 56 | 8 cm² | Hip pitch output, down the outside and round the back to the roll drum's cap. 5 walls, 40%. |
| `yaw_bracket_r.stl` | 1 | grey PETG | 99 x 76 x 86 | 35 | none | Roll output plate and the shelf over the yaw drum. |
| `thigh_bracket_r.stl` | 1 | grey PETG | 106 x 126 x 88 | 46 | none | Yaw output to the knee drum's rear cap. |
| `thigh_shell_f_r.stl` | 1 | white PETG | 144 x 120 x 62 | 50 | 142 cm² | Front half of the upper-thigh shell. Two screws into the yaw bracket, two seam bolts to the back half. |
| `thigh_shell_b_r.stl` | 1 | white PETG | 144 x 120 x 58 | 48 | 141 cm² | Back half of the upper-thigh shell. |
| `shank_upper_r.stl` | 1 | grey PETG | 106 x 134 x 34 | 45 | 9 cm² | Knee output and the top tube clamp. |
| `shank_lower_r.stl` | 1 | grey PETG | 90 x 149 x 34 | 37 | 8 cm² | Ankle pitch rear cap and the bottom tube clamp. |
| `ankle_link_r.stl` | 1 | grey PETG | 179 x 90 x 80 | 50 | none | Ankle pitch output forward to the roll drum on the instep. |
| `foot_frame_r.stl` | 1 | black PETG | 66 x 80 x 82 | 35 | none | Roll output plate; the flange bolts the two sole pieces together. |
| `sole_heel_r.stl` | 1 | black PETG | 173 x 100 x 14 | 58 | none | 5 walls, 30%. |
| `sole_toe_r.stl` | 1 | black PETG | 82 x 100 x 14 | 27 | none | 5 walls, 30%. |
| `tread_heel_r.stl` | 1 | rubber | 172 x 98 x 6 | 64 | none | TPU 95A, glued under the sole. |
| `tread_toe_r.stl` | 1 | rubber | 80 x 98 x 6 | 28 | none | TPU 95A. |
| `shoe_heel_r.stl` | 1 | white PETG | 173 x 100 x 18 | 16 | 6 cm² | White shoe upper, glued round the heel. |
| `shoe_toe_r.stl` | 1 | white PETG | 82 x 100 x 18 | 12 | none | White shoe upper, glued round the toe. |
| `knee_cap_r.stl` | 1 | white PETG | 42 x 97 x 96 | 32 | none | White cover in front of the knee drum. Two screws into the shank's output disc. |
| `shank_cover_f_r.stl` | 1 | white PETG | 140 x 92 x 36 | 32 | 105 cm² | Calf shell. Two screws into the tube clamps. |
| `shank_cover_b_r.stl` | 1 | white PETG | 140 x 92 x 54 | 38 | 108 cm² | Calf shell. Two screws into the tube clamps. |

## Torso (0.71 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `abdomen.stl` | 1 | white PETG | 136 x 168 x 68 | 69 | none | White abdomen shell over the waist drum, continuing the chest down to the black shorts. Three screws up into the torso base plate. |
| `torso_base.stl` | 1 | grey PETG | 136 x 174 x 5 | 93 | none | Waist output plate and the chest floor. |
| `side_frame_l.stl` | 1 | grey PETG | 96 x 174 x 19 | 62 | 60 cm² | Left shoulder pitch drum's cap. |
| `side_frame_r.stl` | 1 | grey PETG | 96 x 174 x 19 | 62 | 60 cm² |  |
| `neck_plate.stl` | 1 | grey PETG | 120 x 112 x 28 | 75 | 8 cm² | Pan servo cradle; ties the frames. |
| `battery_cage.stl` | 1 | grey PETG | 127 x 83 x 54 | 35 | 5 cm² | The pack stands in it; a strap closes the front. |
| `electronics_plate.stl` | 1 | grey PETG | 80 x 112 x 18 | 30 | none | Pi 5 in front, CAN adapters and the power board behind. |
| `chest_front_l.stl` | 1 | white PETG | 143 x 139 x 184 | 91 | 15 cm² | Chest shell. Seam bolts inside; lugs screw up from under the base plate. |
| `chest_front_r.stl` | 1 | white PETG | 143 x 139 x 184 | 91 | 15 cm² | Chest shell. Seam bolts inside; lugs screw up from under the base plate. |
| `chest_back_l.stl` | 1 | white PETG | 38 x 138 x 184 | 53 | 8 cm² | Chest shell. Seam bolts inside; lugs screw up from under the base plate. |
| `chest_back_r.stl` | 1 | white PETG | 38 x 138 x 184 | 52 | 9 cm² | Chest shell. Seam bolts inside; lugs screw up from under the base plate. |

## Head (0.31 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `ear_l.stl` | 1 | black PETG | 50 x 50 x 12 | 6 | 17 cm² | Press-fits into the head's left side. Speaker grille. |
| `ear_r.stl` | 1 | black PETG | 50 x 50 x 12 | 6 | 17 cm² | Mic grille. |
| `neck_collar.stl` | 1 | black PETG | 70 x 58 x 21 | 7 | none | Clips around the neck yoke and hides the pan servo. |
| `neck_yoke.stl` | 1 | black PETG | 54 x 42 x 64 | 28 | 20 cm² | Pan horn below, tilt servo cradle above. |
| `head_frame.stl` | 1 | grey PETG | 92 x 128 x 124 | 69 | 83 cm² | Tilt horn and idler, camera post, eye plate. |
| `eye_plate.stl` | 1 | grey PETG | 46 x 110 x 25 | 15 | 17 cm² | Two GC9A01 round TFTs. |
| `visor.stl` | 1 | black PETG | 42 x 180 x 118 | 58 | 19 cm² | Wrap-around face. Screws to the camera post first; frame and visor slide into the helmet together. |
| `head_shell.stl` | 1 | white PETG | 128 x 180 x 156 | 120 | 141 cm² | Lofted helmet, open at the face. Four screws up through the floor into the frame. |

## Arms (0.83 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `shoulder_l.stl` | 1 | grey PETG | 90 x 99 x 78 | 37 | none | J1 output to the J2 cap. Screw it to J1 before J2 goes on. |
| `clevis_l.stl` | 1 | grey PETG | 87 x 74 x 82 | 29 | none | J2 output, holds the J3 cap. |
| `shoulder_cap_l.stl` | 1 | white PETG | 38 x 71 x 86 | 19 | none | White cover over the roll drum. Two screws into the shoulder bracket's front plate. |
| `upper_arm_l.stl` | 1 | white PETG | 74 x 156 x 78 | 66 | 91 cm² | J3 output, tube, J4 cap on the inboard cheek. |
| `elbow_l.stl` | 1 | grey PETG | 54 x 88 x 72 | 32 | none | J4 output to the forearm flange. |
| `forearm_a_l.stl` | 1 | white PETG | 162 x 54 x 27 | 51 | 54 cm² |  |
| `forearm_b_l.stl` | 1 | white PETG | 162 x 54 x 27 | 51 | 52 cm² |  |
| `wrist_l.stl` | 1 | black PETG | 57 x 98 x 64 | 49 | 43 cm² | J5 horn and idler, holds J6. Rounded neck clears the forearm sweep. |
| `palm_l.stl` | 1 | black PETG | 110 x 69 x 73 | 55 | 71 cm² | J6 horn on top, J7 inside, rack channels underneath, camera hood on the back. |
| `pinion_l.stl` | 1 | grey PETG | 27 x 27 x 8 | 2 | none | 16T module 1.5 on the J7 horn. 100% infill. |
| `finger_a_l.stl` | 1 | black PETG | 70 x 68 x 31 | 10 | none | Rack, drop and rounded finger. Slides in from the +y end. |
| `finger_b_l.stl` | 1 | black PETG | 70 x 68 x 31 | 10 | none | Rack, drop and rounded finger. Slides in from the -y end. |
| `pad_a_l.stl` | 1 | rubber | 44 x 24 x 3 | 2 | none | TPU 95A. |
| `pad_b_l.stl` | 1 | rubber | 44 x 24 x 3 | 2 | none | TPU 95A. |
| `shoulder_r.stl` | 1 | grey PETG | 90 x 99 x 78 | 37 | none | J1 output to the J2 cap. Screw it to J1 before J2 goes on. |
| `clevis_r.stl` | 1 | grey PETG | 87 x 74 x 82 | 29 | none | J2 output, holds the J3 cap. |
| `shoulder_cap_r.stl` | 1 | white PETG | 38 x 71 x 86 | 19 | none | White cover over the roll drum. Two screws into the shoulder bracket's front plate. |
| `upper_arm_r.stl` | 1 | white PETG | 74 x 156 x 78 | 66 | 91 cm² | J3 output, tube, J4 cap on the inboard cheek. |
| `elbow_r.stl` | 1 | grey PETG | 54 x 88 x 72 | 32 | none | J4 output to the forearm flange. |
| `forearm_a_r.stl` | 1 | white PETG | 162 x 54 x 27 | 51 | 54 cm² |  |
| `forearm_b_r.stl` | 1 | white PETG | 162 x 54 x 27 | 51 | 52 cm² |  |
| `wrist_r.stl` | 1 | black PETG | 57 x 98 x 64 | 49 | 43 cm² | J5 horn and idler, holds J6. Rounded neck clears the forearm sweep. |
| `palm_r.stl` | 1 | black PETG | 110 x 69 x 73 | 55 | 71 cm² | J6 horn on top, J7 inside, rack channels underneath, camera hood on the back. |
| `pinion_r.stl` | 1 | grey PETG | 27 x 27 x 8 | 2 | none | 16T module 1.5 on the J7 horn. 100% infill. |
| `finger_a_r.stl` | 1 | black PETG | 70 x 68 x 31 | 10 | none | Rack, drop and rounded finger. Slides in from the +y end. |
| `finger_b_r.stl` | 1 | black PETG | 70 x 68 x 31 | 10 | none | Rack, drop and rounded finger. Slides in from the -y end. |
| `pad_a_r.stl` | 1 | rubber | 44 x 24 x 3 | 2 | none | TPU 95A. |
| `pad_b_r.stl` | 1 | rubber | 44 x 24 x 3 | 2 | none | TPU 95A. |


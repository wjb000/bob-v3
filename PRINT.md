# Print list

106 unique files, 155 prints, about 4.9 kg of filament at the settings below.
Every part fits a 200 x 200 x 200 mm volume (Prusa MK4, Ender-3, Bambu A1/P1/X1, Core One).
The STLs in `cad/stl/` are already oriented: flat face down, no rotating. Grams are at 4 walls and 20% gyroid.

## Settings

- PETG, 0.4 mm nozzle, 0.2 mm layers, 4 walls, 5 top/bottom layers, 20% gyroid unless the table says otherwise.
- Shell tiles (`base_shell_*`, `torso_*`, `head_*`): 3 walls, 15%. They print top-down; the lugs and the lidar slot want a little support.
- Structural parts (`yoke_*`, `clevis_*`, `elbow_*`, `col_*`): 5 walls, 30%.
- `pinion_*`: 100% infill. `pad_*`: TPU 95A, 100%.
- Heat-set inserts: M3 x 5.7. Every Ø4.0 hole is an insert. Ø3.4 is clearance, Ø2.6 is thread-forming.
- Supports: the Support column is measured from each oriented STL (faces steeper than 45° not on the bed).
  'none' means under 5 cm². Use tree supports, touching the build plate only where you can.

## Base (1.56 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `base_shell_rear_r.stl` | 1 | white PETG | 65 x 81 x 170 | 49 | 14 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_rear_c.stl` | 1 | white PETG | 65 x 197 x 170 | 101 | 24 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_rear_l.stl` | 1 | white PETG | 65 x 81 x 170 | 49 | 15 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_mid_r.stl` | 1 | white PETG | 180 x 82 x 170 | 76 | 6 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_mid_c.stl` | 1 | white PETG | 180 x 156 x 12 | 39 | none | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_mid_l.stl` | 1 | white PETG | 180 x 40 x 170 | 64 | 6 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_front_r.stl` | 1 | white PETG | 115 x 82 x 170 | 71 | 20 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_front_c.stl` | 1 | white PETG | 115 x 197 x 170 | 112 | 24 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_shell_front_l.stl` | 1 | white PETG | 115 x 82 x 170 | 72 | 20 cm² | Print top-down. Heat-set inserts in the seam bosses. |
| `base_pan_rear_r.stl` | 1 | grey PETG | 57 x 73 x 15 | 18 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_rear_c.stl` | 1 | grey PETG | 57 x 197 x 25 | 77 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_rear_l.stl` | 1 | grey PETG | 57 x 73 x 15 | 18 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_mid_r.stl` | 1 | grey PETG | 180 x 74 x 15 | 45 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_mid_c.stl` | 1 | grey PETG | 180 x 197 x 15 | 143 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_mid_l.stl` | 1 | grey PETG | 180 x 74 x 15 | 42 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_front_r.stl` | 1 | grey PETG | 107 x 74 x 15 | 34 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_front_c.stl` | 1 | grey PETG | 107 x 197 x 25 | 112 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `base_pan_front_l.stl` | 1 | grey PETG | 107 x 74 x 15 | 34 | none | Structure. Skin down on the bed, ribs up. 4 walls. |
| `wheel_bracket_l.stl` | 1 | grey PETG | 52 x 30 x 37 | 33 | 5 cm² | Holds a DDSM115 by its stub (3 x M2.5 x 10). 5 walls, 40% infill. |
| `wheel_bracket_r.stl` | 1 | grey PETG | 52 x 30 x 37 | 33 | 5 cm² | Holds a DDSM115 by its stub (3 x M2.5 x 10). 5 walls, 40% infill. |
| `lidar_mount.stl` | 1 | black PETG | 74 x 74 x 71 | 51 | 11 cm² | Lifts the RPLIDAR C1 to the slot in the shell. Three M3 into the pan. |
| `battery_cradle_l.stl` | 1 | grey PETG | 115 x 95 x 94 | 35 | 43 cm² | Two halves meet under the pack; the strap holds them together. |
| `battery_cradle_r.stl` | 1 | grey PETG | 115 x 95 x 94 | 35 | 43 cm² | Two halves meet under the pack; the strap holds them together. |
| `shelf_front_l.stl` | 1 | grey PETG | 70 x 75 x 109 | 28 | none | Driver HAT, TMC2209, IMU, fuse block, Pololus on the 20 mm grid. |
| `shelf_rear_l.stl` | 1 | grey PETG | 47 x 55 x 109 | 20 | none | Contactor and spare grid. |
| `shelf_front_r.stl` | 1 | grey PETG | 60 x 75 x 109 | 26 | none | Driver HAT, TMC2209, IMU, fuse block, Pololus on the 20 mm grid. |
| `shelf_b12c.stl` | 1 | grey PETG | 48 x 32 x 109 | 17 | none | Always-on 12 V Pololu (b12c) at the rear wall, old reg_5v spot. |
| `base_hatch_f.stl` | 1 | white PETG | 118 x 90 x 2 | 17 | none | Battery hatch leaf. Two M3x8 into the lip; lift either leaf to reach the pack. |
| `base_hatch_r.stl` | 1 | white PETG | 108 x 90 x 2 | 16 | none | Battery hatch leaf. Two M3x8 into the lip; lift either leaf to reach the pack. |
| `base_light_rear_r.stl` | 1 | black PETG | 66 x 82 x 5 | 0 | none | Press into the shell light groove. Natural or clear PETG. |
| `base_light_rear_c.stl` | 1 | black PETG | 1 x 197 x 5 | 1 | none | Press into the shell light groove. Natural or clear PETG. |
| `base_light_rear_l.stl` | 1 | black PETG | 66 x 82 x 5 | 0 | none | Press into the shell light groove. Natural or clear PETG. |
| `base_light_mid_r.stl` | 1 | black PETG | 180 x 1 x 5 | 1 | none | Press into the shell light groove. Natural or clear PETG. |
| `base_light_mid_l.stl` | 1 | black PETG | 180 x 1 x 5 | 1 | none | Press into the shell light groove. Natural or clear PETG. |
| `base_light_front_r.stl` | 1 | black PETG | 116 x 82 x 5 | 1 | none | Press into the shell light groove. Natural or clear PETG. |
| `base_light_front_c.stl` | 1 | black PETG | 1 x 197 x 5 | 1 | none | Press into the shell light groove. Natural or clear PETG. |
| `base_light_front_l.stl` | 1 | black PETG | 116 x 82 x 5 | 1 | none | Press into the shell light groove. Natural or clear PETG. |
| `cable_trough.stl` | 1 | grey PETG | 42 x 88 x 51 | 30 | 22 cm² | Service loop for the column umbilical. Zip-tie the sleeve at the closed end. 4 walls. |
| `col_draglink.stl` | 6 | black PETG | 18 x 11 x 8 | 1 | none | Drag-chain link. Six of them fold in the base trough for the column sleeve. |
| `joiner_tab.stl` | 45 | grey PETG | 30 x 14 x 4 | 1 | none | Joins shell and pan tiles from inside. M3x10 into heat-set inserts. |

## Column (0.95 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `col_outer_0.stl` | 1 | white PETG | 124 x 124 x 172 | 219 | none | Foot flange, motor pedestal, homing pad. |
| `col_outer_1.stl` | 1 | white PETG | 101 x 108 x 172 | 164 | 5 cm² | Top of the outer tube. Slide pads and belt anchors. |
| `col_mid_0.stl` | 1 | white PETG | 89 x 89 x 168 | 148 | 27 cm² | T8 nut pocket, cable notch, outer slide pads. |
| `col_mid_1.stl` | 1 | white PETG | 83 x 83 x 168 | 132 | none | Belt A pulleys, belt B anchors, inner slide pads. |
| `col_upper_0.stl` | 1 | white PETG | 71 x 71 x 119 | 76 | none | Belt A clamps and outer slide pads. |
| `col_upper_1.stl` | 1 | white PETG | 65 x 65 x 119 | 75 | none | Belt B pulleys and inner slide pads. |
| `col_inner_0.stl` | 1 | white PETG | 53 x 53 x 119 | 57 | 6 cm² | Belt B clamps, sleeve tie, outer slide pads. |
| `col_inner_1.stl` | 1 | white PETG | 47 x 47 x 119 | 52 | none | Prints standing. Inserts in the top bosses. |
| `col_cap.stl` | 1 | black PETG | 76 x 76 x 8 | 27 | none | Sits on the inner tube. Umbilical exits the Ø18 hole. The torso shelf bolts down, 4 × M5. |

## Torso (1.10 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `torso_back_plate.stl` | 1 | grey PETG | 124 x 140 x 8 | 95 | none | Yokes bolt to the front face. Thread-forming grid for extras; the Pi, hub, b5 and b12a have printed mounts. |
| `yoke_l.stl` | 1 | grey PETG | 125 x 146 x 116 | 198 | 102 cm² | Holds the left J1 STS3095. Prints on its centre face, cup up. 5 walls, 30% infill. |
| `yoke_r.stl` | 1 | grey PETG | 125 x 146 x 116 | 198 | 102 cm² | Mirror of yoke_l. |
| `neck_mount.stl` | 1 | grey PETG | 108 x 70 x 34 | 25 | 16 cm² | Pan servo cradle, bridges the yokes. |
| `torso_lower_l.stl` | 1 | white PETG | 150 x 120 x 90 | 121 | 50 cm² | Lower tier prints floor-down; upper tier prints top-down. |
| `torso_lower_r.stl` | 1 | white PETG | 150 x 120 x 90 | 125 | 17 cm² | Lower tier prints floor-down; upper tier prints top-down. |
| `torso_upper_l.stl` | 1 | white PETG | 150 x 120 x 130 | 193 | 83 cm² | Lower tier prints floor-down; upper tier prints top-down. |
| `torso_upper_r.stl` | 1 | white PETG | 150 x 120 x 130 | 142 | 69 cm² | Lower tier prints floor-down; upper tier prints top-down. |

## Head (0.35 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `ear_l.stl` | 1 | black PETG | 50 x 50 x 12 | 6 | 17 cm² | Press-fits into the head's left side. Speaker grille. |
| `ear_r.stl` | 1 | black PETG | 50 x 50 x 12 | 6 | 17 cm² | Mic grille. |
| `neck_yoke.stl` | 1 | black PETG | 83 x 58 x 83 | 30 | none | Pan horn below, tilt servo cradle above, and the neck collar printed on (hides the pan horn). Prints on the disc and collar rim; support under the cradle. |
| `head_frame.stl` | 1 | black PETG | 132 x 169 x 113 | 86 | 83 cm² | Tilt horn and idler, camera post, eye plate. Its plate is the head's floor, dark so the underside matches the visor, ears and neck. Prints standing on the plate's back edge; use a brim. |
| `eye_plate.stl` | 1 | grey PETG | 46 x 110 x 25 | 15 | 17 cm² | Two GC9A01 round TFTs. |
| `visor.stl` | 1 | black PETG | 88 x 136 x 5 | 27 | none | Black PETG, face down. Eye and camera windows. |
| `head_shell.stl` | 1 | white PETG | 120 x 176 x 143 | 176 | 8 cm² | One piece, top down, open at the bottom. Visor fits from inside. Drops over the frame; 4 M3x10 up through the frame plate into the side-wall inserts. |

## Arms (0.96 kg)

| File | Qty | Colour | Bed mm | g each | Support | Note |
| --- | ---: | --- | --- | ---: | --- | --- |
| `shoulder_l.stl` | 1 | white PETG | 80 x 89 x 72 | 47 | 8 cm² | J1 output to the J2 cup. Screw it to J1 before J2 goes in. |
| `clevis_l.stl` | 1 | grey PETG | 80 x 80 x 136 | 31 | 51 cm² | J2 output, holds J3. |
| `upper_arm_a_l.stl` | 1 | white PETG | 40 x 64 x 175 | 36 | 7 cm² | Clamshell half. Prints on the split face. |
| `upper_arm_b_l.stl` | 1 | white PETG | 40 x 64 x 175 | 36 | 8 cm² | Clamshell half with the nut traps. |
| `elbow_l.stl` | 1 | grey PETG | 54 x 77 x 95 | 38 | 8 cm² | J4 output to the forearm flange. |
| `forearm_a_l.stl` | 1 | white PETG | 34 x 166 x 55 | 33 | 45 cm² |  |
| `forearm_b_l.stl` | 1 | white PETG | 34 x 166 x 55 | 31 | 48 cm² |  |
| `wrist_l.stl` | 1 | black PETG | 88 x 88 x 113 | 41 | 54 cm² | J5 horn and idler, holds J6. Camera cable enters the skirt at the back. |
| `palm_l.stl` | 1 | black PETG | 84 x 144 x 71 | 77 | 99 cm² | J6 horn on top, J7 inside, rack channels, camera shroud (28 mm pitch) and lid inserts. Print with the horn disc down. |
| `pinion_l.stl` | 1 | grey PETG | 27 x 27 x 8 | 2 | none | 16T module-1.5 involute on the J7 horn. 100% PETG, or use a bought metal pinion of the same size. |
| `rack_a_l.stl` | 1 | black PETG | 24 x 87 x 36 | 5 | none | PETG rack and drop. Slides in from the +y end. |
| `rack_b_l.stl` | 1 | black PETG | 24 x 87 x 36 | 5 | none | PETG rack and drop. Slides in from the -y end. |
| `finger_a_l.stl` | 1 | TPU 95A | 34 x 49 x 9 | 10 | none | TPU 95A, 34 mm curved pad, fingernail, FSR 402 pocket. Print pad-up, 100%, no supports. |
| `finger_b_l.stl` | 1 | TPU 95A | 34 x 49 x 9 | 10 | none | TPU 95A, 34 mm curved pad, fingernail, FSR 402 pocket. |
| `palm_lid_l.stl` | 1 | black PETG | 48 x 136 x 3 | 6 | none | Covers the pinion. Print skin-down. Four M3x8 into the palm. No glue. |
| `shoulder_cover_top_l.stl` | 1 | white PETG | 57 x 96 x 63 | 21 | 21 cm² | Shoulder cover half. Two M3x10 into inserts in the shoulder tab. Prints on the split face. |
| `shoulder_cover_bot_l.stl` | 1 | white PETG | 57 x 96 x 63 | 18 | 20 cm² | Shoulder cover half. Two M3x10 into inserts in the shoulder tab. Prints on the split face. |
| `clevis_cover_a_l.stl` | 1 | white PETG | 62 x 36 x 56 | 4 | none | Clevis cover half. Two M3x10 into inserts in the clevis span. Prints on the split face. |
| `clevis_cover_b_l.stl` | 1 | white PETG | 61 x 21 x 3 | 1 | none | Clevis cover half. Two M3x10 into inserts in the clevis span. Prints on the split face. |
| `elbow_cover_a_l.stl` | 1 | white PETG | 43 x 112 x 61 | 16 | 12 cm² | Elbow cover half. Clamped by the two upper-arm collar bolts (M3x50 + nut); snaps shut at the bottom. Prints on the split face. |
| `elbow_cover_b_l.stl` | 1 | white PETG | 36 x 112 x 61 | 15 | 11 cm² | Elbow cover half. Clamped by the two upper-arm collar bolts (M3x50 + nut); snaps shut at the bottom. Prints on the split face. |
| `shoulder_r.stl` | 1 | white PETG | 80 x 89 x 72 | 47 | 8 cm² | J1 output to the J2 cup. Screw it to J1 before J2 goes in. |
| `clevis_r.stl` | 1 | grey PETG | 80 x 80 x 136 | 31 | 51 cm² | J2 output, holds J3. |
| `upper_arm_a_r.stl` | 1 | white PETG | 40 x 64 x 175 | 36 | 7 cm² | Clamshell half. Prints on the split face. |
| `upper_arm_b_r.stl` | 1 | white PETG | 40 x 64 x 175 | 36 | 8 cm² | Clamshell half with the nut traps. |
| `elbow_r.stl` | 1 | grey PETG | 54 x 77 x 95 | 38 | 8 cm² | J4 output to the forearm flange. |
| `forearm_a_r.stl` | 1 | white PETG | 34 x 166 x 55 | 33 | 45 cm² |  |
| `forearm_b_r.stl` | 1 | white PETG | 34 x 166 x 55 | 31 | 48 cm² |  |
| `wrist_r.stl` | 1 | black PETG | 88 x 88 x 113 | 41 | 54 cm² | J5 horn and idler, holds J6. Camera cable enters the skirt at the back. |
| `palm_r.stl` | 1 | black PETG | 84 x 144 x 71 | 77 | 99 cm² | J6 horn on top, J7 inside, rack channels, camera shroud (28 mm pitch) and lid inserts. Print with the horn disc down. |
| `pinion_r.stl` | 1 | grey PETG | 27 x 27 x 8 | 2 | none | 16T module-1.5 involute on the J7 horn. 100% PETG, or use a bought metal pinion of the same size. |
| `rack_a_r.stl` | 1 | black PETG | 24 x 87 x 36 | 5 | none | PETG rack and drop. Slides in from the +y end. |
| `rack_b_r.stl` | 1 | black PETG | 24 x 87 x 36 | 5 | none | PETG rack and drop. Slides in from the -y end. |
| `finger_a_r.stl` | 1 | TPU 95A | 34 x 49 x 9 | 10 | none | TPU 95A, 34 mm curved pad, fingernail, FSR 402 pocket. Print pad-up, 100%, no supports. |
| `finger_b_r.stl` | 1 | TPU 95A | 34 x 49 x 9 | 10 | none | TPU 95A, 34 mm curved pad, fingernail, FSR 402 pocket. |
| `palm_lid_r.stl` | 1 | black PETG | 48 x 136 x 3 | 6 | none | Covers the pinion. Print skin-down. Four M3x8 into the palm. No glue. |
| `shoulder_cover_top_r.stl` | 1 | white PETG | 57 x 96 x 63 | 21 | 21 cm² | Shoulder cover half. Two M3x10 into inserts in the shoulder tab. Prints on the split face. |
| `shoulder_cover_bot_r.stl` | 1 | white PETG | 57 x 96 x 63 | 18 | 20 cm² | Shoulder cover half. Two M3x10 into inserts in the shoulder tab. Prints on the split face. |
| `clevis_cover_a_r.stl` | 1 | white PETG | 62 x 36 x 56 | 4 | none | Clevis cover half. Two M3x10 into inserts in the clevis span. Prints on the split face. |
| `clevis_cover_b_r.stl` | 1 | white PETG | 61 x 21 x 3 | 1 | none | Clevis cover half. Two M3x10 into inserts in the clevis span. Prints on the split face. |
| `elbow_cover_a_r.stl` | 1 | white PETG | 43 x 112 x 61 | 16 | 12 cm² | Elbow cover half. Clamped by the two upper-arm collar bolts (M3x50 + nut); snaps shut at the bottom. Prints on the split face. |
| `elbow_cover_b_r.stl` | 1 | white PETG | 36 x 112 x 61 | 15 | 11 cm² | Elbow cover half. Clamped by the two upper-arm collar bolts (M3x50 + nut); snaps shut at the bottom. Prints on the split face. |


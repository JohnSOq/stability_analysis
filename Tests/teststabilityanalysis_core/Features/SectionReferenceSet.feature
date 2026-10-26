Feature: SectionReferenceSet

Every test part that is an extrusion, against 2D sections of itself. Each is a profile in xz pushed 2mm along y,
so a plane-stress section is the part rather than an approximation of it, and it has none of the 3D FE's mesh in
it - on a free finger the FE values wiggle by up to 8% from one height to the next as the edge climbs across the
element columns, where the section and the model are flat. Wherever a part can be cut into a section this is its
reference; FeReferenceSet keeps the 3D FE for the parts that cannot be (domes, cones), and SectionAgainstFe checks
the two references against each other on the extruded parts the FE was run for. Those 3D parts have their meridian
sections here too (W30w, W20a, Dome, T30m104): what the FE has beyond its section is what the ring does.

	A, B, C, D       the extruded fingers at 15, 20 and 30 degrees: a single finger, two fingers off one stem (L the
	                 left one), two stacked (u the upper one), a finger running into a wall
	A20t1, A20t4     the 20 degree single finger 1 and 4mm thick instead of 2
	W20, W20t1, t4   a wall leaning at 20 degrees, standing on the plate, 2mm thick, and 1 and 4mm
	W30w2 .. w16     walls leaning at 30 degrees, as wide in the top layer as the hollow cones' rings (2 to 16mm), up
	                 to the cones' height, every 1mm: the cones' meridian section, without the ring's curvature
	W20a10, a20      the half cones' meridian section: walls leaning in at 20 degrees, 10 and 20mm thick across
	                 their faces, at the half cones' FE heights, z 5, 15 and 25
	Dome48, Dome96   the half domes' meridian section: one leg of the hollow hemisphere, at the domes' FE middle
	                 points
	K30m2 .. m20     the 30 degree knees of the FE's mid convergence set: a stem as wide as the mid length, 10mm
	                 tall, with a wedge on its face from 2.96mm up to 12.2mm out at the top; from 3.75mm up - at
	                 3.25 the edge is 0.3mm out from the stem, inside the melt track wide window the model reads a
	                 cliff with, and stable either way
	K20m4 .. m20     the 20 degree knees: a wedge growing from the stem's foot on the plate, every 1mm up to 10mm
	K20m28           the 28mm one, the FE's lever part: the free edge walking 82mm out over 30mm of height, every 2mm
	T25m4, T30m4     the 4mm knee again at 25 and 30 degrees: with K20m4 an angle sweep
	T30m104          the 30 degree one on a 104mm core, as wide as the solid hollow cone on the plate: its meridian
	                 section, 30mm tall like the cone, every 1mm up to 10mm and at the cone's FE heights 19.5 and 29.5
	Tube16           a horizontal tube, bore 16mm and wall 2mm, its axis 5mm above the plate: the inner arch
	                 closing over the bore, from where it is flatter than 45 degrees - steeper, the model counts
	                 it self-supporting - every 0.5mm up to the crown on one leg, once on the other (L)
	Arc5 .. Arc30    one side of a hole: a 10mm stem whose face is a circular arc of radius 5 to 30mm, vertical
	                 on the plate and 10 degrees from horizontal at the top; points where the edge overhangs at
	                 40, 30, 25, 20, 15 and 10 degrees, the 10 degree one on the last layer below the top
	name@z           after the @, the point's build height: every 0.5mm along each overhanging edge, unless said

A section is the part up to the top layer, fixed on the plate, linear elastic in plane stress. A sheet
SolidMeltPoolDepths (0.1mm) deep shrinks by totalShrinkage (0.013) along x over the whole top layer, and, as the
model assumes, a melt pool PowderMeltPoolDepth (0.3mm) deep hangs under every down-facing surface, so the free edge
is 0.3mm thick. The reference is the vertical displacement at the top layer's overhanging edge, where the model's
cantilever ends. The cells are 0.01mm wide at every corner of the profile and wherever the top layer begins or
ends, growing to 0.05mm in between, and 0.0125mm tall under the top layer, growing to 0.25mm further down: the edge
reading lies within 1.2% of 0.01mm wide cells throughout, the same scatter as between 0.01 and 0.005mm. The
profiles are the ones the slice files were made from, and agree with them exactly. StandaloneTools/
SectionReferenceTool computes the references - --feature rewrites this table, every row keeping its limit - checks
the profiles against the slice files, and writes the slice file of a new part.

The scenario fits the single scale that best maps computed onto reference, and holds every point to its own
"max off" at that scale, set as in FeReferenceSet: 1.1 times the point's deviation plus 3 points, so a point over
its limit is one a change has made worse. The overall error is held to a ceiling set the same way. Taking each
cantilever's stiffness terms from its own depth profile moved K30m2@3.75 from -7.5 to -9.5%, and its limit was set
anew. Dropping the 100mm cap on a ray's length gave the tall T30m104 points back the mid region behind their levers,
T30m104@19.50 from -5.4 to -4.7% and T30m104@29.49 from -8.3 to -5.1%, and their limits were set anew.
Reading a cliff over a melt track's width (0.15mm) instead of the recorded entries' 0.02mm, where the levels it
enters there go deeper than its own slope could take it, moved 49 points closer, the 30 degree knees by up to 1.5
points and C30u@7.74 from -14.3 to -10.1%; the limits it tightens were set anew. The knees' points at 3.24, 0.3mm out
from the stem and so inside that window, left the set: 0.0153 against 0.0111 there, stable either way.

Background:
	Given the measurement points
		| name          | component                       |         x |         y |      z | reference   | fit | max off |
		| A15@3.24      | A_finger_15deg_y2mm             |     4.896 |     1.000 |   3.24 | 0.0241727   | yes |     42% |
		| A15@3.75      | A_finger_15deg_y2mm             |     6.799 |     1.000 |   3.75 | 0.064676    | yes |     10% |
		| A15@4.26      | A_finger_15deg_y2mm             |     8.702 |     1.000 |   4.26 | 0.0942285   | yes |      6% |
		| A15@4.74      | A_finger_15deg_y2mm             |    10.494 |     1.000 |   4.74 | 0.11596     | yes |     11% |
		| A15@5.25      | A_finger_15deg_y2mm             |    12.397 |     1.000 |   5.25 | 0.11125     | yes |      5% |
		| A15@5.76      | A_finger_15deg_y2mm             |    14.300 |     1.000 |   5.76 | 0.111134    | yes |      5% |
		| A15@6.24      | A_finger_15deg_y2mm             |    16.092 |     1.000 |   6.24 | 0.111137    | yes |      5% |
		| A15@6.75      | A_finger_15deg_y2mm             |    17.995 |     1.000 |   6.75 | 0.111137    | yes |      5% |
		| B15@3.24      | B_double_finger_15deg_y2mm      |     2.896 |     1.000 |   3.24 | 0.0241696   | yes |     42% |
		| B15@3.75      | B_double_finger_15deg_y2mm      |     4.799 |     1.000 |   3.75 | 0.0646479   | yes |     10% |
		| B15@4.26      | B_double_finger_15deg_y2mm      |     6.702 |     1.000 |   4.26 | 0.0941725   | yes |      5% |
		| B15@4.74      | B_double_finger_15deg_y2mm      |     8.494 |     1.000 |   4.74 | 0.11593     | yes |     10% |
		| B15@5.25      | B_double_finger_15deg_y2mm      |    10.397 |     1.000 |   5.25 | 0.111195    | yes |      4% |
		| B15@5.76      | B_double_finger_15deg_y2mm      |    12.300 |     1.000 |   5.76 | 0.111135    | yes |      5% |
		| B15@6.24      | B_double_finger_15deg_y2mm      |    14.092 |     1.000 |   6.24 | 0.111137    | yes |      5% |
		| B15@6.75      | B_double_finger_15deg_y2mm      |    15.995 |     1.000 |   6.75 | 0.111137    | yes |      5% |
		| B15L@4.26     | B_double_finger_15deg_y2mm      |    -6.702 |     1.000 |   4.26 | 0.0941725   | yes |      5% |
		| B15L@5.25     | B_double_finger_15deg_y2mm      |   -10.397 |     1.000 |   5.25 | 0.111195    | yes |      4% |
		| B15L@6.24     | B_double_finger_15deg_y2mm      |   -14.092 |     1.000 |   6.24 | 0.111137    | yes |      5% |
		| C15@3.24      | C_stacked_fingers_15deg_y2mm    |     4.896 |     1.000 |   3.24 | 0.0241727   | yes |     42% |
		| C15@3.75      | C_stacked_fingers_15deg_y2mm    |     6.799 |     1.000 |   3.75 | 0.064676    | yes |     10% |
		| C15@4.26      | C_stacked_fingers_15deg_y2mm    |     8.702 |     1.000 |   4.26 | 0.0942285   | yes |      6% |
		| C15@4.74      | C_stacked_fingers_15deg_y2mm    |    10.494 |     1.000 |   4.74 | 0.11596     | yes |     11% |
		| C15@5.25      | C_stacked_fingers_15deg_y2mm    |    12.397 |     1.000 |   5.25 | 0.120945    | yes |     13% |
		| C15@5.76      | C_stacked_fingers_15deg_y2mm    |    14.300 |     1.000 |   5.76 | 0.115329    | yes |      5% |
		| C15@6.24      | C_stacked_fingers_15deg_y2mm    |    16.092 |     1.000 |   6.24 | 0.112789    | yes |      4% |
		| C15@6.75      | C_stacked_fingers_15deg_y2mm    |    17.995 |     1.000 |   6.75 | 0.111253    | yes |      5% |
		| C15u@7.26     | C_stacked_fingers_15deg_y2mm    |     4.970 |     1.000 |   7.26 | 0.0255395   | yes |      4% |
		| C15u@7.74     | C_stacked_fingers_15deg_y2mm    |     6.762 |     1.000 |   7.74 | 0.0642284   | yes |      5% |
		| C15u@8.25     | C_stacked_fingers_15deg_y2mm    |     8.665 |     1.000 |   8.25 | 0.0935139   | yes |      8% |
		| C15u@8.76     | C_stacked_fingers_15deg_y2mm    |    10.568 |     1.000 |   8.76 | 0.116858    | yes |     10% |
		| C15u@9.24     | C_stacked_fingers_15deg_y2mm    |    12.360 |     1.000 |   9.24 | 0.111244    | yes |      5% |
		| C15u@9.75     | C_stacked_fingers_15deg_y2mm    |    14.263 |     1.000 |   9.75 | 0.111134    | yes |      5% |
		| C15u@10.26    | C_stacked_fingers_15deg_y2mm    |    16.166 |     1.000 |  10.26 | 0.111137    | yes |      6% |
		| C15u@10.74    | C_stacked_fingers_15deg_y2mm    |    17.958 |     1.000 |  10.74 | 0.111137    | yes |      4% |
		| D15@3.24      | D_finger_into_wall_15deg_y2mm   |     4.896 |     1.000 |   3.24 | 0.0241727   | yes |     42% |
		| D15@3.75      | D_finger_into_wall_15deg_y2mm   |     6.799 |     1.000 |   3.75 | 0.064676    | yes |     10% |
		| D15@4.26      | D_finger_into_wall_15deg_y2mm   |     8.702 |     1.000 |   4.26 | 0.0942285   | yes |      6% |
		| D15@4.74      | D_finger_into_wall_15deg_y2mm   |    10.494 |     1.000 |   4.74 | 0.11596     | yes |     11% |
		| D15@5.25      | D_finger_into_wall_15deg_y2mm   |    12.397 |     1.000 |   5.25 | 0.11125     | yes |      5% |
		| D15@5.76      | D_finger_into_wall_15deg_y2mm   |    14.300 |     1.000 |   5.76 | 0.111134    | yes |      5% |
		| D15@6.24      | D_finger_into_wall_15deg_y2mm   |    16.092 |     1.000 |   6.24 | 0.111137    | yes |      5% |
		| D15@6.75      | D_finger_into_wall_15deg_y2mm   |    17.995 |     1.000 |   6.75 | 0.111137    | yes |      5% |
		| A20@3.24      | A_finger_20deg_y2mm             |     4.659 |     1.000 |   3.24 | 0.0163868   | yes |     35% |
		| A20@3.75      | A_finger_20deg_y2mm             |     6.061 |     1.000 |   3.75 | 0.0395294   | yes |     13% |
		| A20@4.26      | A_finger_20deg_y2mm             |     7.462 |     1.000 |   4.26 | 0.0556072   | yes |      5% |
		| A20@4.74      | A_finger_20deg_y2mm             |     8.781 |     1.000 |   4.74 | 0.0672744   | yes |     11% |
		| A20@5.25      | A_finger_20deg_y2mm             |    10.182 |     1.000 |   5.25 | 0.0609416   | yes |      4% |
		| A20@5.76      | A_finger_20deg_y2mm             |    11.583 |     1.000 |   5.76 | 0.060826    | yes |      5% |
		| A20@6.24      | A_finger_20deg_y2mm             |    12.902 |     1.000 |   6.24 | 0.0608349   | yes |      4% |
		| A20@6.75      | A_finger_20deg_y2mm             |    14.303 |     1.000 |   6.75 | 0.0608358   | yes |      5% |
		| A20@7.26      | A_finger_20deg_y2mm             |    15.704 |     1.000 |   7.26 | 0.0608138   | yes |      5% |
		| A20@7.74      | A_finger_20deg_y2mm             |    17.023 |     1.000 |   7.74 | 0.0608357   | yes |      5% |
		| B20@3.24      | B_double_finger_20deg_y2mm      |     2.659 |     1.000 |   3.24 | 0.0163842   | yes |     35% |
		| B20@3.75      | B_double_finger_20deg_y2mm      |     4.061 |     1.000 |   3.75 | 0.0395076   | yes |     12% |
		| B20@4.26      | B_double_finger_20deg_y2mm      |     5.462 |     1.000 |   4.26 | 0.0555719   | yes |      4% |
		| B20@4.74      | B_double_finger_20deg_y2mm      |     6.781 |     1.000 |   4.74 | 0.0672672   | yes |      9% |
		| B20@5.25      | B_double_finger_20deg_y2mm      |     8.182 |     1.000 |   5.25 | 0.0608914   | yes |      4% |
		| B20@5.76      | B_double_finger_20deg_y2mm      |     9.583 |     1.000 |   5.76 | 0.060826    | yes |      5% |
		| B20@6.24      | B_double_finger_20deg_y2mm      |    10.902 |     1.000 |   6.24 | 0.0608351   | yes |      4% |
		| B20@6.75      | B_double_finger_20deg_y2mm      |    12.303 |     1.000 |   6.75 | 0.0608358   | yes |      5% |
		| B20@7.26      | B_double_finger_20deg_y2mm      |    13.704 |     1.000 |   7.26 | 0.0608138   | yes |      5% |
		| B20@7.74      | B_double_finger_20deg_y2mm      |    15.023 |     1.000 |   7.74 | 0.0608357   | yes |      5% |
		| B20L@4.26     | B_double_finger_20deg_y2mm      |    -5.462 |     1.000 |   4.26 | 0.0555719   | yes |      4% |
		| B20L@5.76     | B_double_finger_20deg_y2mm      |    -9.583 |     1.000 |   5.76 | 0.060826    | yes |      5% |
		| B20L@7.26     | B_double_finger_20deg_y2mm      |   -13.704 |     1.000 |   7.26 | 0.0608138   | yes |      5% |
		| C20@3.24      | C_stacked_fingers_20deg_y2mm    |     4.659 |     1.000 |   3.24 | 0.0163868   | yes |     35% |
		| C20@3.75      | C_stacked_fingers_20deg_y2mm    |     6.061 |     1.000 |   3.75 | 0.0395294   | yes |     13% |
		| C20@4.26      | C_stacked_fingers_20deg_y2mm    |     7.462 |     1.000 |   4.26 | 0.0556072   | yes |      5% |
		| C20@4.74      | C_stacked_fingers_20deg_y2mm    |     8.781 |     1.000 |   4.74 | 0.0672744   | yes |     11% |
		| C20@5.25      | C_stacked_fingers_20deg_y2mm    |    10.182 |     1.000 |   5.25 | 0.0683807   | yes |     13% |
		| C20@5.76      | C_stacked_fingers_20deg_y2mm    |    11.583 |     1.000 |   5.76 | 0.0639646   | yes |      6% |
		| C20@6.24      | C_stacked_fingers_20deg_y2mm    |    12.902 |     1.000 |   6.24 | 0.0620478   | yes |      4% |
		| C20@6.75      | C_stacked_fingers_20deg_y2mm    |    14.303 |     1.000 |   6.75 | 0.0608931   | yes |      5% |
		| C20@7.26      | C_stacked_fingers_20deg_y2mm    |    15.704 |     1.000 |   7.26 | 0.0601919   | yes |      6% |
		| C20@7.74      | C_stacked_fingers_20deg_y2mm    |    17.023 |     1.000 |   7.74 | 0.0601568   | yes |      6% |
		| C20u@7.26     | C_stacked_fingers_20deg_y2mm    |     4.714 |     1.000 |   7.26 | 0.0171845   | yes |      7% |
		| C20u@7.74     | C_stacked_fingers_20deg_y2mm    |     6.033 |     1.000 |   7.74 | 0.0392041   | yes |      8% |
		| C20u@8.25     | C_stacked_fingers_20deg_y2mm    |     7.434 |     1.000 |   8.25 | 0.0551814   | yes |     12% |
		| C20u@8.76     | C_stacked_fingers_20deg_y2mm    |     8.836 |     1.000 |   8.76 | 0.0677999   | yes |     10% |
		| C20u@9.24     | C_stacked_fingers_20deg_y2mm    |    10.154 |     1.000 |   9.24 | 0.0609421   | yes |      6% |
		| C20u@9.75     | C_stacked_fingers_20deg_y2mm    |    11.556 |     1.000 |   9.75 | 0.0608283   | yes |      5% |
		| C20u@10.26    | C_stacked_fingers_20deg_y2mm    |    12.957 |     1.000 |  10.26 | 0.0608358   | yes |      5% |
		| C20u@10.74    | C_stacked_fingers_20deg_y2mm    |    14.276 |     1.000 |  10.74 | 0.0608357   | yes |      5% |
		| C20u@11.25    | C_stacked_fingers_20deg_y2mm    |    15.677 |     1.000 |  11.25 | 0.0608358   | yes |      5% |
		| C20u@11.76    | C_stacked_fingers_20deg_y2mm    |    17.078 |     1.000 |  11.76 | 0.0608357   | yes |      5% |
		| D20@3.24      | D_finger_into_wall_20deg_y2mm   |     4.659 |     1.000 |   3.24 | 0.0163868   | yes |     35% |
		| D20@3.75      | D_finger_into_wall_20deg_y2mm   |     6.061 |     1.000 |   3.75 | 0.0395294   | yes |     13% |
		| D20@4.26      | D_finger_into_wall_20deg_y2mm   |     7.462 |     1.000 |   4.26 | 0.0556072   | yes |      5% |
		| D20@4.74      | D_finger_into_wall_20deg_y2mm   |     8.781 |     1.000 |   4.74 | 0.0672744   | yes |     11% |
		| D20@5.25      | D_finger_into_wall_20deg_y2mm   |    10.182 |     1.000 |   5.25 | 0.0609416   | yes |      4% |
		| D20@5.76      | D_finger_into_wall_20deg_y2mm   |    11.583 |     1.000 |   5.76 | 0.060826    | yes |      5% |
		| D20@6.24      | D_finger_into_wall_20deg_y2mm   |    12.902 |     1.000 |   6.24 | 0.0608349   | yes |      4% |
		| D20@6.75      | D_finger_into_wall_20deg_y2mm   |    14.303 |     1.000 |   6.75 | 0.0608358   | yes |      5% |
		| D20@7.26      | D_finger_into_wall_20deg_y2mm   |    15.704 |     1.000 |   7.26 | 0.0608138   | yes |      5% |
		| D20@7.74      | D_finger_into_wall_20deg_y2mm   |    17.023 |     1.000 |   7.74 | 0.0608357   | yes |      5% |
		| A30@3.24      | A_finger_30deg_y2mm             |     4.416 |     1.000 |   3.24 | 0.0101853   | yes |     52% |
		| A30@3.75      | A_finger_30deg_y2mm             |     5.299 |     1.000 |   3.75 | 0.0201512   | yes |     20% |
		| A30@4.26      | A_finger_30deg_y2mm             |     6.182 |     1.000 |   4.26 | 0.0268571   | yes |     18% |
		| A30@4.74      | A_finger_30deg_y2mm             |     7.014 |     1.000 |   4.74 | 0.0316613   | yes |     19% |
		| A30@5.25      | A_finger_30deg_y2mm             |     7.897 |     1.000 |   5.25 | 0.025305    | yes |      8% |
		| A30@5.76      | A_finger_30deg_y2mm             |     8.780 |     1.000 |   5.76 | 0.0251235   | yes |      4% |
		| A30@6.24      | A_finger_30deg_y2mm             |     9.612 |     1.000 |   6.24 | 0.0251405   | yes |      4% |
		| A30@6.75      | A_finger_30deg_y2mm             |    10.495 |     1.000 |   6.75 | 0.0251471   | yes |      4% |
		| A30@7.26      | A_finger_30deg_y2mm             |    11.379 |     1.000 |   7.26 | 0.0251476   | yes |      4% |
		| A30@7.74      | A_finger_30deg_y2mm             |    12.210 |     1.000 |   7.74 | 0.0251477   | yes |      4% |
		| A30@8.25      | A_finger_30deg_y2mm             |    13.093 |     1.000 |   8.25 | 0.0251477   | yes |      4% |
		| A30@8.76      | A_finger_30deg_y2mm             |    13.977 |     1.000 |   8.76 | 0.0251484   | yes |      4% |
		| A30@9.24      | A_finger_30deg_y2mm             |    14.808 |     1.000 |   9.24 | 0.0251476   | yes |      4% |
		| A30@9.75      | A_finger_30deg_y2mm             |    15.691 |     1.000 |   9.75 | 0.0251476   | yes |      4% |
		| A30@10.26     | A_finger_30deg_y2mm             |    16.575 |     1.000 |  10.26 | 0.0251479   | yes |      4% |
		| A30@10.74     | A_finger_30deg_y2mm             |    17.406 |     1.000 |  10.74 | 0.0251476   | yes |      4% |
		| A30@11.25     | A_finger_30deg_y2mm             |    18.289 |     1.000 |  11.25 | 0.0251476   | yes |      4% |
		| B30@3.24      | B_double_finger_30deg_y2mm      |     2.416 |     1.000 |   3.24 | 0.0101832   | yes |     52% |
		| B30@3.75      | B_double_finger_30deg_y2mm      |     3.299 |     1.000 |   3.75 | 0.0201374   | yes |     20% |
		| B30@4.26      | B_double_finger_30deg_y2mm      |     4.182 |     1.000 |   4.26 | 0.0268429   | yes |     16% |
		| B30@4.74      | B_double_finger_30deg_y2mm      |     5.014 |     1.000 |   4.74 | 0.0316788   | yes |     17% |
		| B30@5.25      | B_double_finger_30deg_y2mm      |     5.897 |     1.000 |   5.25 | 0.025271    | yes |      8% |
		| B30@5.76      | B_double_finger_30deg_y2mm      |     6.780 |     1.000 |   5.76 | 0.0251212   | yes |      4% |
		| B30@6.24      | B_double_finger_30deg_y2mm      |     7.612 |     1.000 |   6.24 | 0.0251408   | yes |      4% |
		| B30@6.75      | B_double_finger_30deg_y2mm      |     8.495 |     1.000 |   6.75 | 0.0251472   | yes |      4% |
		| B30@7.26      | B_double_finger_30deg_y2mm      |     9.379 |     1.000 |   7.26 | 0.0251476   | yes |      4% |
		| B30@7.74      | B_double_finger_30deg_y2mm      |    10.210 |     1.000 |   7.74 | 0.0251477   | yes |      4% |
		| B30@8.25      | B_double_finger_30deg_y2mm      |    11.093 |     1.000 |   8.25 | 0.0251477   | yes |      4% |
		| B30@8.76      | B_double_finger_30deg_y2mm      |    11.977 |     1.000 |   8.76 | 0.0251484   | yes |      4% |
		| B30@9.24      | B_double_finger_30deg_y2mm      |    12.808 |     1.000 |   9.24 | 0.0251476   | yes |      4% |
		| B30@9.75      | B_double_finger_30deg_y2mm      |    13.691 |     1.000 |   9.75 | 0.0251476   | yes |      4% |
		| B30@10.26     | B_double_finger_30deg_y2mm      |    14.575 |     1.000 |  10.26 | 0.0251479   | yes |      4% |
		| B30@10.74     | B_double_finger_30deg_y2mm      |    15.406 |     1.000 |  10.74 | 0.0251476   | yes |      4% |
		| B30@11.25     | B_double_finger_30deg_y2mm      |    16.289 |     1.000 |  11.25 | 0.0251476   | yes |      4% |
		| B30L@4.26     | B_double_finger_30deg_y2mm      |    -4.182 |     1.000 |   4.26 | 0.0268429   | yes |     16% |
		| B30L@7.26     | B_double_finger_30deg_y2mm      |    -9.379 |     1.000 |   7.26 | 0.0251476   | yes |      4% |
		| B30L@10.74    | B_double_finger_30deg_y2mm      |   -15.406 |     1.000 |  10.74 | 0.0251476   | yes |      4% |
		| C30@3.24      | C_stacked_fingers_30deg_y2mm    |     4.416 |     1.000 |   3.24 | 0.0101853   | yes |     52% |
		| C30@3.75      | C_stacked_fingers_30deg_y2mm    |     5.299 |     1.000 |   3.75 | 0.0201512   | yes |     20% |
		| C30@4.26      | C_stacked_fingers_30deg_y2mm    |     6.182 |     1.000 |   4.26 | 0.0268571   | yes |     18% |
		| C30@4.74      | C_stacked_fingers_30deg_y2mm    |     7.014 |     1.000 |   4.74 | 0.0316613   | yes |     19% |
		| C30@5.25      | C_stacked_fingers_30deg_y2mm    |     7.897 |     1.000 |   5.25 | 0.030433    | yes |     21% |
		| C30@5.76      | C_stacked_fingers_30deg_y2mm    |     8.780 |     1.000 |   5.76 | 0.027193    | yes |     11% |
		| C30@6.24      | C_stacked_fingers_30deg_y2mm    |     9.612 |     1.000 |   6.24 | 0.0259251   | yes |      5% |
		| C30@6.75      | C_stacked_fingers_30deg_y2mm    |    10.495 |     1.000 |   6.75 | 0.0251528   | yes |      4% |
		| C30@7.26      | C_stacked_fingers_30deg_y2mm    |    11.379 |     1.000 |   7.26 | 0.0246911   | yes |      4% |
		| C30@7.74      | C_stacked_fingers_30deg_y2mm    |    12.210 |     1.000 |   7.74 | 0.0246741   | yes |      4% |
		| C30@8.25      | C_stacked_fingers_30deg_y2mm    |    13.093 |     1.000 |   8.25 | 0.0247114   | yes |      4% |
		| C30@8.76      | C_stacked_fingers_30deg_y2mm    |    13.977 |     1.000 |   8.76 | 0.0247873   | yes |      5% |
		| C30@9.24      | C_stacked_fingers_30deg_y2mm    |    14.808 |     1.000 |   9.24 | 0.0251521   | yes |      4% |
		| C30@9.75      | C_stacked_fingers_30deg_y2mm    |    15.691 |     1.000 |   9.75 | 0.0251482   | yes |      4% |
		| C30@10.26     | C_stacked_fingers_30deg_y2mm    |    16.575 |     1.000 |  10.26 | 0.0251474   | yes |      4% |
		| C30@10.74     | C_stacked_fingers_30deg_y2mm    |    17.406 |     1.000 |  10.74 | 0.0251474   | yes |      4% |
		| C30@11.25     | C_stacked_fingers_30deg_y2mm    |    18.289 |     1.000 |  11.25 | 0.0251474   | yes |      4% |
		| C30u@7.26     | C_stacked_fingers_30deg_y2mm    |     4.450 |     1.000 |   7.26 | 0.0105641   | yes |     38% |
		| C30u@7.74     | C_stacked_fingers_30deg_y2mm    |     5.282 |     1.000 |   7.74 | 0.0200946   | yes |     14% |
		| C30u@8.25     | C_stacked_fingers_30deg_y2mm    |     6.165 |     1.000 |   8.25 | 0.0268042   | yes |     19% |
		| C30u@8.76     | C_stacked_fingers_30deg_y2mm    |     7.048 |     1.000 |   8.76 | 0.0318611   | yes |     18% |
		| C30u@9.24     | C_stacked_fingers_30deg_y2mm    |     7.880 |     1.000 |   9.24 | 0.0253024   | yes |      4% |
		| C30u@9.75     | C_stacked_fingers_30deg_y2mm    |     8.763 |     1.000 |   9.75 | 0.0251231   | yes |      4% |
		| C30u@10.26    | C_stacked_fingers_30deg_y2mm    |     9.646 |     1.000 |  10.26 | 0.0251426   | yes |      4% |
		| C30u@10.74    | C_stacked_fingers_30deg_y2mm    |    10.478 |     1.000 |  10.74 | 0.0251472   | yes |      4% |
		| C30u@11.25    | C_stacked_fingers_30deg_y2mm    |    11.361 |     1.000 |  11.25 | 0.0251476   | yes |      4% |
		| C30u@11.76    | C_stacked_fingers_30deg_y2mm    |    12.245 |     1.000 |  11.76 | 0.0251477   | yes |      4% |
		| C30u@12.24    | C_stacked_fingers_30deg_y2mm    |    13.076 |     1.000 |  12.24 | 0.0251484   | yes |      4% |
		| C30u@12.75    | C_stacked_fingers_30deg_y2mm    |    13.959 |     1.000 |  12.75 | 0.0251476   | yes |      4% |
		| C30u@13.26    | C_stacked_fingers_30deg_y2mm    |    14.843 |     1.000 |  13.26 | 0.0251476   | yes |      4% |
		| C30u@13.74    | C_stacked_fingers_30deg_y2mm    |    15.674 |     1.000 |  13.74 | 0.0251479   | yes |      4% |
		| C30u@14.25    | C_stacked_fingers_30deg_y2mm    |    16.557 |     1.000 |  14.25 | 0.0251476   | yes |      4% |
		| C30u@14.76    | C_stacked_fingers_30deg_y2mm    |    17.441 |     1.000 |  14.76 | 0.0251476   | yes |      4% |
		| C30u@15.24    | C_stacked_fingers_30deg_y2mm    |    18.272 |     1.000 |  15.24 | 0.0251476   | yes |      4% |
		| D30@3.24      | D_finger_into_wall_30deg_y2mm   |     4.416 |     1.000 |   3.24 | 0.0101853   | yes |     52% |
		| D30@3.75      | D_finger_into_wall_30deg_y2mm   |     5.299 |     1.000 |   3.75 | 0.0201512   | yes |     20% |
		| D30@4.26      | D_finger_into_wall_30deg_y2mm   |     6.182 |     1.000 |   4.26 | 0.0268571   | yes |     18% |
		| D30@4.74      | D_finger_into_wall_30deg_y2mm   |     7.014 |     1.000 |   4.74 | 0.0316613   | yes |     19% |
		| D30@5.25      | D_finger_into_wall_30deg_y2mm   |     7.897 |     1.000 |   5.25 | 0.025305    | yes |      8% |
		| D30@5.76      | D_finger_into_wall_30deg_y2mm   |     8.780 |     1.000 |   5.76 | 0.0251235   | yes |      4% |
		| D30@6.24      | D_finger_into_wall_30deg_y2mm   |     9.612 |     1.000 |   6.24 | 0.0251405   | yes |      4% |
		| D30@6.75      | D_finger_into_wall_30deg_y2mm   |    10.495 |     1.000 |   6.75 | 0.0251471   | yes |      4% |
		| D30@7.26      | D_finger_into_wall_30deg_y2mm   |    11.379 |     1.000 |   7.26 | 0.0251476   | yes |      4% |
		| D30@7.74      | D_finger_into_wall_30deg_y2mm   |    12.210 |     1.000 |   7.74 | 0.0251477   | yes |      4% |
		| D30@8.25      | D_finger_into_wall_30deg_y2mm   |    13.093 |     1.000 |   8.25 | 0.0251477   | yes |      4% |
		| D30@8.76      | D_finger_into_wall_30deg_y2mm   |    13.977 |     1.000 |   8.76 | 0.0251484   | yes |      4% |
		| D30@9.24      | D_finger_into_wall_30deg_y2mm   |    14.808 |     1.000 |   9.24 | 0.0251476   | yes |      4% |
		| D30@9.75      | D_finger_into_wall_30deg_y2mm   |    15.691 |     1.000 |   9.75 | 0.0251476   | yes |      4% |
		| D30@10.26     | D_finger_into_wall_30deg_y2mm   |    16.575 |     1.000 |  10.26 | 0.0251479   | yes |      4% |
		| D30@10.74     | D_finger_into_wall_30deg_y2mm   |    17.406 |     1.000 |  10.74 | 0.0251476   | yes |      4% |
		| D30@11.25     | D_finger_into_wall_30deg_y2mm   |    18.289 |     1.000 |  11.25 | 0.0251476   | yes |      4% |
		| A20t1@3.24    | A_finger_20deg_1mm_y2mm         |     4.659 |     1.000 |   3.24 | 0.0163868   | yes |     35% |
		| A20t1@3.75    | A_finger_20deg_1mm_y2mm         |     6.061 |     1.000 |   3.75 | 0.0395294   | yes |     13% |
		| A20t1@4.26    | A_finger_20deg_1mm_y2mm         |     7.462 |     1.000 |   4.26 | 0.0354712   | yes |      5% |
		| A20t1@4.74    | A_finger_20deg_1mm_y2mm         |     8.781 |     1.000 |   4.74 | 0.0354772   | yes |      8% |
		| A20t1@5.25    | A_finger_20deg_1mm_y2mm         |    10.182 |     1.000 |   5.25 | 0.0354771   | yes |      6% |
		| A20t1@5.76    | A_finger_20deg_1mm_y2mm         |    11.583 |     1.000 |   5.76 | 0.0354771   | yes |      3% |
		| A20t1@6.24    | A_finger_20deg_1mm_y2mm         |    12.902 |     1.000 |   6.24 | 0.0354771   | yes |      4% |
		| A20t1@6.75    | A_finger_20deg_1mm_y2mm         |    14.303 |     1.000 |   6.75 | 0.0354771   | yes |      3% |
		| A20t1@7.26    | A_finger_20deg_1mm_y2mm         |    15.704 |     1.000 |   7.26 | 0.0354771   | yes |      4% |
		| A20t1@7.74    | A_finger_20deg_1mm_y2mm         |    17.023 |     1.000 |   7.74 | 0.0354771   | yes |      4% |
		| A20t4@3.24    | A_finger_20deg_4mm_y2mm         |     4.659 |     1.000 |   3.24 | 0.0163868   | yes |     35% |
		| A20t4@3.75    | A_finger_20deg_4mm_y2mm         |     6.061 |     1.000 |   3.75 | 0.0395294   | yes |     13% |
		| A20t4@4.26    | A_finger_20deg_4mm_y2mm         |     7.462 |     1.000 |   4.26 | 0.0556072   | yes |      5% |
		| A20t4@4.74    | A_finger_20deg_4mm_y2mm         |     8.781 |     1.000 |   4.74 | 0.0672744   | yes |     11% |
		| A20t4@5.25    | A_finger_20deg_4mm_y2mm         |    10.182 |     1.000 |   5.25 | 0.0769739   | yes |     12% |
		| A20t4@5.76    | A_finger_20deg_4mm_y2mm         |    11.583 |     1.000 |   5.76 | 0.0853833   | yes |      5% |
		| A20t4@6.24    | A_finger_20deg_4mm_y2mm         |    12.902 |     1.000 |   6.24 | 0.0918448   | yes |      6% |
		| A20t4@6.75    | A_finger_20deg_4mm_y2mm         |    14.303 |     1.000 |   6.75 | 0.0979422   | yes |      5% |
		| A20t4@7.26    | A_finger_20deg_4mm_y2mm         |    15.704 |     1.000 |   7.26 | 0.0932276   | yes |      4% |
		| A20t4@7.74    | A_finger_20deg_4mm_y2mm         |    17.023 |     1.000 |   7.74 | 0.0928965   | yes |      4% |
		| W20@0.75      | W_leaning_wall_20deg_y2mm       |     7.556 |     1.000 |   0.75 | 0.0228084   | yes |     65% |
		| W20@1.26      | W_leaning_wall_20deg_y2mm       |     8.957 |     1.000 |   1.26 | 0.0435717   | yes |     22% |
		| W20@1.74      | W_leaning_wall_20deg_y2mm       |    10.276 |     1.000 |   1.74 | 0.0558775   | yes |      6% |
		| W20@2.25      | W_leaning_wall_20deg_y2mm       |    11.677 |     1.000 |   2.25 | 0.0606932   | yes |      6% |
		| W20@2.76      | W_leaning_wall_20deg_y2mm       |    13.078 |     1.000 |   2.76 | 0.0608844   | yes |      5% |
		| W20@3.24      | W_leaning_wall_20deg_y2mm       |    14.397 |     1.000 |   3.24 | 0.0608364   | yes |      5% |
		| W20@3.75      | W_leaning_wall_20deg_y2mm       |    15.798 |     1.000 |   3.75 | 0.0608355   | yes |      5% |
		| W20@4.26      | W_leaning_wall_20deg_y2mm       |    17.199 |     1.000 |   4.26 | 0.0608138   | yes |      5% |
		| W20@4.74      | W_leaning_wall_20deg_y2mm       |    18.518 |     1.000 |   4.74 | 0.0608357   | yes |      5% |
		| W20@5.25      | W_leaning_wall_20deg_y2mm       |    19.919 |     1.000 |   5.25 | 0.0608357   | yes |      5% |
		| W20@5.76      | W_leaning_wall_20deg_y2mm       |    21.320 |     1.000 |   5.76 | 0.0608357   | yes |      5% |
		| W20@6.24      | W_leaning_wall_20deg_y2mm       |    22.639 |     1.000 |   6.24 | 0.0608357   | yes |      5% |
		| W20t1@0.75    | W_leaning_wall_20deg_1mm_y2mm   |     4.808 |     1.000 |   0.75 | 0.0220961   | yes |     47% |
		| W20t1@1.26    | W_leaning_wall_20deg_1mm_y2mm   |     6.209 |     1.000 |   1.26 | 0.0351722   | yes |      8% |
		| W20t1@1.74    | W_leaning_wall_20deg_1mm_y2mm   |     7.528 |     1.000 |   1.74 | 0.0354856   | yes |      7% |
		| W20t1@2.25    | W_leaning_wall_20deg_1mm_y2mm   |     8.929 |     1.000 |   2.25 | 0.035477    | yes |      8% |
		| W20t1@2.76    | W_leaning_wall_20deg_1mm_y2mm   |    10.331 |     1.000 |   2.76 | 0.0354771   | yes |      4% |
		| W20t1@3.24    | W_leaning_wall_20deg_1mm_y2mm   |    11.649 |     1.000 |   3.24 | 0.0354771   | yes |      4% |
		| W20t1@3.75    | W_leaning_wall_20deg_1mm_y2mm   |    13.051 |     1.000 |   3.75 | 0.0354771   | yes |      4% |
		| W20t1@4.26    | W_leaning_wall_20deg_1mm_y2mm   |    14.452 |     1.000 |   4.26 | 0.0354771   | yes |      4% |
		| W20t1@4.74    | W_leaning_wall_20deg_1mm_y2mm   |    15.771 |     1.000 |   4.74 | 0.0354771   | yes |      4% |
		| W20t1@5.25    | W_leaning_wall_20deg_1mm_y2mm   |    17.172 |     1.000 |   5.25 | 0.0354771   | yes |      4% |
		| W20t1@5.76    | W_leaning_wall_20deg_1mm_y2mm   |    18.573 |     1.000 |   5.76 | 0.0354771   | yes |      3% |
		| W20t1@6.24    | W_leaning_wall_20deg_1mm_y2mm   |    19.892 |     1.000 |   6.24 | 0.0354771   | yes |      4% |
		| W20t1@6.75    | W_leaning_wall_20deg_1mm_y2mm   |    21.293 |     1.000 |   6.75 | 0.0354771   | yes |      3% |
		| W20t1@7.26    | W_leaning_wall_20deg_1mm_y2mm   |    22.694 |     1.000 |   7.26 | 0.0354771   | yes |      4% |
		| W20t4@0.75    | W_leaning_wall_20deg_4mm_y2mm   |    13.051 |     1.000 |   0.75 | 0.0228303   | yes |     66% |
		| W20t4@1.26    | W_leaning_wall_20deg_4mm_y2mm   |    14.452 |     1.000 |   1.26 | 0.0443616   | yes |     29% |
		| W20t4@1.74    | W_leaning_wall_20deg_4mm_y2mm   |    15.771 |     1.000 |   1.74 | 0.0593353   | yes |     12% |
		| W20t4@2.25    | W_leaning_wall_20deg_4mm_y2mm   |    17.172 |     1.000 |   2.25 | 0.0715497   | yes |      3% |
		| W20t4@2.76    | W_leaning_wall_20deg_4mm_y2mm   |    18.573 |     1.000 |   2.76 | 0.081159    | yes |      4% |
		| W20t4@3.24    | W_leaning_wall_20deg_4mm_y2mm   |    19.892 |     1.000 |   3.24 | 0.0878379   | yes |      5% |
		| W20t4@3.75    | W_leaning_wall_20deg_4mm_y2mm   |    21.293 |     1.000 |   3.75 | 0.0915855   | yes |      4% |
		| W20t4@4.26    | W_leaning_wall_20deg_4mm_y2mm   |    22.694 |     1.000 |   4.26 | 0.0928469   | yes |      4% |
		| W30w2@0.99    | W_leaning_wall_30deg_w2mm_y2mm  |     3.715 |     1.000 |   0.99 | 0.0143485   | yes |     14% |
		| W30w2@2.01    | W_leaning_wall_30deg_w2mm_y2mm  |     5.481 |     1.000 |   2.01 | 0.0162687   | yes |      7% |
		| W30w2@3.00    | W_leaning_wall_30deg_w2mm_y2mm  |     7.196 |     1.000 |   3.00 | 0.016263    | yes |      7% |
		| W30w2@3.99    | W_leaning_wall_30deg_w2mm_y2mm  |     8.911 |     1.000 |   3.99 | 0.0162636   | yes |      5% |
		| W30w2@5.01    | W_leaning_wall_30deg_w2mm_y2mm  |    10.678 |     1.000 |   5.01 | 0.0162629   | yes |      5% |
		| W30w2@6.00    | W_leaning_wall_30deg_w2mm_y2mm  |    12.392 |     1.000 |   6.00 | 0.0162629   | yes |      5% |
		| W30w2@6.99    | W_leaning_wall_30deg_w2mm_y2mm  |    14.107 |     1.000 |   6.99 | 0.0162629   | yes |      5% |
		| W30w2@8.01    | W_leaning_wall_30deg_w2mm_y2mm  |    15.874 |     1.000 |   8.01 | 0.0162629   | yes |      5% |
		| W30w2@9.00    | W_leaning_wall_30deg_w2mm_y2mm  |    17.588 |     1.000 |   9.00 | 0.0162629   | yes |      5% |
		| W30w2@9.99    | W_leaning_wall_30deg_w2mm_y2mm  |    19.303 |     1.000 |   9.99 | 0.0162629   | yes |      5% |
		| W30w2@11.01   | W_leaning_wall_30deg_w2mm_y2mm  |    21.070 |     1.000 |  11.01 | 0.0162629   | yes |      5% |
		| W30w2@12.00   | W_leaning_wall_30deg_w2mm_y2mm  |    22.785 |     1.000 |  12.00 | 0.0162629   | yes |      5% |
		| W30w4@0.99    | W_leaning_wall_30deg_w4mm_y2mm  |     5.715 |     1.000 |   0.99 | 0.0163458   | yes |     24% |
		| W30w4@2.01    | W_leaning_wall_30deg_w4mm_y2mm  |     7.481 |     1.000 |   2.01 | 0.0270484   | yes |     10% |
		| W30w4@3.00    | W_leaning_wall_30deg_w4mm_y2mm  |     9.196 |     1.000 |   3.00 | 0.0278624   | yes |      4% |
		| W30w4@3.99    | W_leaning_wall_30deg_w4mm_y2mm  |    10.911 |     1.000 |   3.99 | 0.0278131   | yes |      7% |
		| W30w4@5.01    | W_leaning_wall_30deg_w4mm_y2mm  |    12.678 |     1.000 |   5.01 | 0.0278121   | yes |      4% |
		| W30w4@6.00    | W_leaning_wall_30deg_w4mm_y2mm  |    14.392 |     1.000 |   6.00 | 0.0278119   | yes |      4% |
		| W30w4@6.99    | W_leaning_wall_30deg_w4mm_y2mm  |    16.107 |     1.000 |   6.99 | 0.0278118   | yes |      4% |
		| W30w4@8.01    | W_leaning_wall_30deg_w4mm_y2mm  |    17.874 |     1.000 |   8.01 | 0.0278118   | yes |      4% |
		| W30w4@9.00    | W_leaning_wall_30deg_w4mm_y2mm  |    19.588 |     1.000 |   9.00 | 0.0278118   | yes |      4% |
		| W30w4@9.99    | W_leaning_wall_30deg_w4mm_y2mm  |    21.303 |     1.000 |   9.99 | 0.0278118   | yes |      4% |
		| W30w4@11.01   | W_leaning_wall_30deg_w4mm_y2mm  |    23.070 |     1.000 |  11.01 | 0.0278118   | yes |      4% |
		| W30w4@12.00   | W_leaning_wall_30deg_w4mm_y2mm  |    24.785 |     1.000 |  12.00 | 0.0278118   | yes |      5% |
		| W30w8@0.99    | W_leaning_wall_30deg_w8mm_y2mm  |     9.715 |     1.000 |   0.99 | 0.016652    | yes |     29% |
		| W30w8@2.01    | W_leaning_wall_30deg_w8mm_y2mm  |    11.481 |     1.000 |   2.01 | 0.0310347   | yes |      5% |
		| W30w8@3.00    | W_leaning_wall_30deg_w8mm_y2mm  |    13.196 |     1.000 |   3.00 | 0.0383658   | yes |     15% |
		| W30w8@3.99    | W_leaning_wall_30deg_w8mm_y2mm  |    14.911 |     1.000 |   3.99 | 0.0414443   | yes |     13% |
		| W30w8@5.01    | W_leaning_wall_30deg_w8mm_y2mm  |    16.678 |     1.000 |   5.01 | 0.0418596   | yes |      8% |
		| W30w8@6.00    | W_leaning_wall_30deg_w8mm_y2mm  |    18.392 |     1.000 |   6.00 | 0.0418095   | yes |      7% |
		| W30w8@6.99    | W_leaning_wall_30deg_w8mm_y2mm  |    20.107 |     1.000 |   6.99 | 0.0417877   | yes |      7% |
		| W30w8@8.01    | W_leaning_wall_30deg_w8mm_y2mm  |    21.874 |     1.000 |   8.01 | 0.0417857   | yes |      7% |
		| W30w8@9.00    | W_leaning_wall_30deg_w8mm_y2mm  |    23.588 |     1.000 |   9.00 | 0.0417857   | yes |      7% |
		| W30w8@9.99    | W_leaning_wall_30deg_w8mm_y2mm  |    25.303 |     1.000 |   9.99 | 0.0417859   | yes |      7% |
		| W30w8@11.01   | W_leaning_wall_30deg_w8mm_y2mm  |    27.070 |     1.000 |  11.01 | 0.0417858   | yes |      7% |
		| W30w8@12.00   | W_leaning_wall_30deg_w8mm_y2mm  |    28.785 |     1.000 |  12.00 | 0.0417858   | yes |      7% |
		| W30w16@0.99   | W_leaning_wall_30deg_w16mm_y2mm |    17.715 |     1.000 |   0.99 | 0.0166583   | yes |     29% |
		| W30w16@2.01   | W_leaning_wall_30deg_w16mm_y2mm |    19.481 |     1.000 |   2.01 | 0.0315722   | yes |      5% |
		| W30w16@3.00   | W_leaning_wall_30deg_w16mm_y2mm |    21.196 |     1.000 |   3.00 | 0.0404463   | yes |     15% |
		| W30w16@3.99   | W_leaning_wall_30deg_w16mm_y2mm |    22.911 |     1.000 |   3.99 | 0.0467193   | yes |      7% |
		| W30w16@5.01   | W_leaning_wall_30deg_w16mm_y2mm |    24.678 |     1.000 |   5.01 | 0.0513083   | yes |     12% |
		| W30w16@6.00   | W_leaning_wall_30deg_w16mm_y2mm |    26.392 |     1.000 |   6.00 | 0.054346    | yes |     14% |
		| W30w16@6.99   | W_leaning_wall_30deg_w16mm_y2mm |    28.107 |     1.000 |   6.99 | 0.0562288   | yes |     14% |
		| W30w16@8.01   | W_leaning_wall_30deg_w16mm_y2mm |    29.874 |     1.000 |   8.01 | 0.0571141   | yes |     12% |
		| W30w16@9.00   | W_leaning_wall_30deg_w16mm_y2mm |    31.588 |     1.000 |   9.00 | 0.0573699   | yes |      9% |
		| W30w16@9.99   | W_leaning_wall_30deg_w16mm_y2mm |    33.303 |     1.000 |   9.99 | 0.0573811   | yes |      8% |
		| W30w16@11.01  | W_leaning_wall_30deg_w16mm_y2mm |    35.070 |     1.000 |  11.01 | 0.0573523   | yes |      8% |
		| W30w16@12.00  | W_leaning_wall_30deg_w16mm_y2mm |    36.785 |     1.000 |  12.00 | 0.0573249   | yes |      8% |
		| W20a10@5.01   | W_leaning_wall_20deg_a10mm_y2mm |    43.003 |     1.000 |   5.01 | 0.11504     | yes |      7% |
		| W20a10@15.00  | W_leaning_wall_20deg_a10mm_y2mm |    70.450 |     1.000 |  15.00 | 0.143558    | yes |      5% |
		| W20a10@24.99  | W_leaning_wall_20deg_a10mm_y2mm |    97.898 |     1.000 |  24.99 | 0.143556    | yes |      5% |
		| W20a20@5.01   | W_leaning_wall_20deg_a20mm_y2mm |    72.241 |     1.000 |   5.01 | 0.115461    | yes |      8% |
		| W20a20@15.00  | W_leaning_wall_20deg_a20mm_y2mm |    99.688 |     1.000 |  15.00 | 0.173531    | yes |      4% |
		| W20a20@24.99  | W_leaning_wall_20deg_a20mm_y2mm |   127.136 |     1.000 |  24.99 | 0.181686    | yes |      5% |
		| Dome48@15.75  | dome_leg_48mm_y2mm              |    11.992 |     1.000 |  15.75 | 0.0361443   | yes |     17% |
		| Dome48@17.49  | dome_leg_48mm_y2mm              |     8.287 |     1.000 |  17.49 | 0.0645182   | yes |     10% |
		| Dome96@31.50  | dome_leg_96mm_y2mm              |    23.984 |     1.000 |  31.50 | 0.0490478   | yes |     17% |
		| Dome96@33.99  | dome_leg_96mm_y2mm              |    19.102 |     1.000 |  33.99 | 0.0724623   | yes |     12% |
		| K30m2@3.75    | knee_30deg_mid2mm_y2mm          |     3.369 |     1.000 |   3.75 | 0.018279    | yes |     12% |
		| K30m2@4.26    | knee_30deg_mid2mm_y2mm          |     4.253 |     1.000 |   4.26 | 0.0243094   | yes |     14% |
		| K30m2@4.74    | knee_30deg_mid2mm_y2mm          |     5.085 |     1.000 |   4.74 | 0.0284764   | yes |     14% |
		| K30m2@5.25    | knee_30deg_mid2mm_y2mm          |     5.968 |     1.000 |   5.25 | 0.0320157   | yes |     10% |
		| K30m2@5.76    | knee_30deg_mid2mm_y2mm          |     6.852 |     1.000 |   5.76 | 0.0350358   | yes |      9% |
		| K30m2@6.24    | knee_30deg_mid2mm_y2mm          |     7.684 |     1.000 |   6.24 | 0.0375351   | yes |     10% |
		| K30m2@6.75    | knee_30deg_mid2mm_y2mm          |     8.568 |     1.000 |   6.75 | 0.0398356   | yes |     10% |
		| K30m2@7.26    | knee_30deg_mid2mm_y2mm          |     9.452 |     1.000 |   7.26 | 0.0419205   | yes |      8% |
		| K30m2@7.74    | knee_30deg_mid2mm_y2mm          |    10.284 |     1.000 |   7.74 | 0.0437872   | yes |      7% |
		| K30m2@8.25    | knee_30deg_mid2mm_y2mm          |    11.167 |     1.000 |   8.25 | 0.0455685   | yes |      7% |
		| K30m2@8.76    | knee_30deg_mid2mm_y2mm          |    12.051 |     1.000 |   8.76 | 0.047229    | yes |      6% |
		| K30m2@9.24    | knee_30deg_mid2mm_y2mm          |    12.883 |     1.000 |   9.24 | 0.0487119   | yes |      6% |
		| K30m2@9.75    | knee_30deg_mid2mm_y2mm          |    13.767 |     1.000 |   9.75 | 0.0502028   | yes |      6% |
		| K30m4@3.75    | knee_30deg_mid4mm_y2mm          |     5.369 |     1.000 |   3.75 | 0.0207392   | yes |     20% |
		| K30m4@4.26    | knee_30deg_mid4mm_y2mm          |     6.253 |     1.000 |   4.26 | 0.0274626   | yes |     18% |
		| K30m4@4.74    | knee_30deg_mid4mm_y2mm          |     7.085 |     1.000 |   4.74 | 0.0320491   | yes |     19% |
		| K30m4@5.25    | knee_30deg_mid4mm_y2mm          |     7.968 |     1.000 |   5.25 | 0.0358415   | yes |     16% |
		| K30m4@5.76    | knee_30deg_mid4mm_y2mm          |     8.852 |     1.000 |   5.76 | 0.0390227   | yes |     17% |
		| K30m4@6.24    | knee_30deg_mid4mm_y2mm          |     9.684 |     1.000 |   6.24 | 0.0415384   | yes |     18% |
		| K30m4@6.75    | knee_30deg_mid4mm_y2mm          |    10.568 |     1.000 |   6.75 | 0.0438038   | yes |     17% |
		| K30m4@7.26    | knee_30deg_mid4mm_y2mm          |    11.452 |     1.000 |   7.26 | 0.0458064   | yes |     12% |
		| K30m4@7.74    | knee_30deg_mid4mm_y2mm          |    12.284 |     1.000 |   7.74 | 0.0475538   | yes |     12% |
		| K30m4@8.25    | knee_30deg_mid4mm_y2mm          |    13.167 |     1.000 |   8.25 | 0.0492053   | yes |     11% |
		| K30m4@8.76    | knee_30deg_mid4mm_y2mm          |    14.051 |     1.000 |   8.76 | 0.0507269   | yes |     10% |
		| K30m4@9.24    | knee_30deg_mid4mm_y2mm          |    14.883 |     1.000 |   9.24 | 0.0520668   | yes |     10% |
		| K30m4@9.75    | knee_30deg_mid4mm_y2mm          |    15.767 |     1.000 |   9.75 | 0.0534167   | yes |     9% |
		| K30m8@3.75    | knee_30deg_mid8mm_y2mm          |     9.369 |     1.000 |   3.75 | 0.0221878   | yes |     25% |
		| K30m8@4.26    | knee_30deg_mid8mm_y2mm          |    10.253 |     1.000 |   4.26 | 0.0294739   | yes |     23% |
		| K30m8@4.74    | knee_30deg_mid8mm_y2mm          |    11.085 |     1.000 |   4.74 | 0.0345451   | yes |     24% |
		| K30m8@5.25    | knee_30deg_mid8mm_y2mm          |    11.968 |     1.000 |   5.25 | 0.0387781   | yes |     20% |
		| K30m8@5.76    | knee_30deg_mid8mm_y2mm          |    12.852 |     1.000 |   5.76 | 0.0423357   | yes |     22% |
		| K30m8@6.24    | knee_30deg_mid8mm_y2mm          |    13.684 |     1.000 |   6.24 | 0.0451116   | yes |     23% |
		| K30m8@6.75    | knee_30deg_mid8mm_y2mm          |    14.568 |     1.000 |   6.75 | 0.0475973   | yes |     23% |
		| K30m8@7.26    | knee_30deg_mid8mm_y2mm          |    15.452 |     1.000 |   7.26 | 0.0497631   | yes |     13% |
		| K30m8@7.74    | knee_30deg_mid8mm_y2mm          |    16.284 |     1.000 |   7.74 | 0.051612    | yes |     13% |
		| K30m8@8.25    | knee_30deg_mid8mm_y2mm          |    17.167 |     1.000 |   8.25 | 0.0533416   | yes |     13% |
		| K30m8@8.76    | knee_30deg_mid8mm_y2mm          |    18.051 |     1.000 |   8.76 | 0.0549088   | yes |     13% |
		| K30m8@9.24    | knee_30deg_mid8mm_y2mm          |    18.883 |     1.000 |   9.24 | 0.0562597   | yes |     13% |
		| K30m8@9.75    | knee_30deg_mid8mm_y2mm          |    19.767 |     1.000 |   9.75 | 0.0576078   | yes |     13% |
		| K30m12@3.75   | knee_30deg_mid12mm_y2mm         |    13.369 |     1.000 |   3.75 | 0.0225564   | yes |     27% |
		| K30m12@4.26   | knee_30deg_mid12mm_y2mm         |    14.253 |     1.000 |   4.26 | 0.0300023   | yes |     24% |
		| K30m12@4.74   | knee_30deg_mid12mm_y2mm         |    15.085 |     1.000 |   4.74 | 0.0352418   | yes |     25% |
		| K30m12@5.25   | knee_30deg_mid12mm_y2mm         |    15.968 |     1.000 |   5.25 | 0.0396704   | yes |     21% |
		| K30m12@5.76   | knee_30deg_mid12mm_y2mm         |    16.852 |     1.000 |   5.76 | 0.043433    | yes |     23% |
		| K30m12@6.24   | knee_30deg_mid12mm_y2mm         |    17.684 |     1.000 |   6.24 | 0.0463944   | yes |     24% |
		| K30m12@6.75   | knee_30deg_mid12mm_y2mm         |    18.568 |     1.000 |   6.75 | 0.0490692   | yes |     24% |
		| K30m12@7.26   | knee_30deg_mid12mm_y2mm         |    19.452 |     1.000 |   7.26 | 0.0514084   | yes |     11% |
		| K30m12@7.74   | knee_30deg_mid12mm_y2mm         |    20.284 |     1.000 |   7.74 | 0.0533993   | yes |     11% |
		| K30m12@8.25   | knee_30deg_mid12mm_y2mm         |    21.167 |     1.000 |   8.25 | 0.0552649   | yes |     12% |
		| K30m12@8.76   | knee_30deg_mid12mm_y2mm         |    22.051 |     1.000 |   8.76 | 0.0569497   | yes |     12% |
		| K30m12@9.24   | knee_30deg_mid12mm_y2mm         |    22.883 |     1.000 |   9.24 | 0.058392    | yes |     12% |
		| K30m12@9.75   | knee_30deg_mid12mm_y2mm         |    23.767 |     1.000 |   9.75 | 0.0598255   | yes |     13% |
		| K30m16@3.75   | knee_30deg_mid16mm_y2mm         |    17.369 |     1.000 |   3.75 | 0.0227056   | yes |     28% |
		| K30m16@4.26   | knee_30deg_mid16mm_y2mm         |    18.253 |     1.000 |   4.26 | 0.030231    | yes |     25% |
		| K30m16@4.74   | knee_30deg_mid16mm_y2mm         |    19.085 |     1.000 |   4.74 | 0.0355464   | yes |     25% |
		| K30m16@5.25   | knee_30deg_mid16mm_y2mm         |    19.968 |     1.000 |   5.25 | 0.0400565   | yes |     22% |
		| K30m16@5.76   | knee_30deg_mid16mm_y2mm         |    20.852 |     1.000 |   5.76 | 0.0439025   | yes |     23% |
		| K30m16@6.24   | knee_30deg_mid16mm_y2mm         |    21.684 |     1.000 |   6.24 | 0.0469455   | yes |     24% |
		| K30m16@6.75   | knee_30deg_mid16mm_y2mm         |    22.568 |     1.000 |   6.75 | 0.0497116   | yes |     24% |
		| K30m16@7.26   | knee_30deg_mid16mm_y2mm         |    23.452 |     1.000 |   7.26 | 0.0521455   | yes |     10% |
		| K30m16@7.74   | knee_30deg_mid16mm_y2mm         |    24.284 |     1.000 |   7.74 | 0.0542252   | yes |     10% |
		| K30m16@8.25   | knee_30deg_mid16mm_y2mm         |    25.167 |     1.000 |   8.25 | 0.0561856   | yes |     11% |
		| K30m16@8.76   | knee_30deg_mid16mm_y2mm         |    26.051 |     1.000 |   8.76 | 0.0579627   | yes |     11% |
		| K30m16@9.24   | knee_30deg_mid16mm_y2mm         |    26.883 |     1.000 |   9.24 | 0.059486    | yes |     11% |
		| K30m16@9.75   | knee_30deg_mid16mm_y2mm         |    27.767 |     1.000 |   9.75 | 0.0610023   | yes |     11% |
		| K30m20@3.75   | knee_30deg_mid20mm_y2mm         |    21.369 |     1.000 |   3.75 | 0.0227632   | yes |     28% |
		| K30m20@4.26   | knee_30deg_mid20mm_y2mm         |    22.253 |     1.000 |   4.26 | 0.0303343   | yes |     25% |
		| K30m20@4.74   | knee_30deg_mid20mm_y2mm         |    23.085 |     1.000 |   4.74 | 0.0356994   | yes |     25% |
		| K30m20@5.25   | knee_30deg_mid20mm_y2mm         |    23.968 |     1.000 |   5.25 | 0.0402646   | yes |     22% |
		| K30m20@5.76   | knee_30deg_mid20mm_y2mm         |    24.852 |     1.000 |   5.76 | 0.0441644   | yes |     23% |
		| K30m20@6.24   | knee_30deg_mid20mm_y2mm         |    25.684 |     1.000 |   6.24 | 0.047256    | yes |     24% |
		| K30m20@6.75   | knee_30deg_mid20mm_y2mm         |    26.568 |     1.000 |   6.75 | 0.0500725   | yes |     24% |
		| K30m20@7.26   | knee_30deg_mid20mm_y2mm         |    27.452 |     1.000 |   7.26 | 0.0525564   | yes |      9% |
		| K30m20@7.74   | knee_30deg_mid20mm_y2mm         |    28.284 |     1.000 |   7.74 | 0.054683    | yes |      9% |
		| K30m20@8.25   | knee_30deg_mid20mm_y2mm         |    29.167 |     1.000 |   8.25 | 0.0566946   | yes |     10% |
		| K30m20@8.76   | knee_30deg_mid20mm_y2mm         |    30.051 |     1.000 |   8.76 | 0.0585242   | yes |     10% |
		| K30m20@9.24   | knee_30deg_mid20mm_y2mm         |    30.883 |     1.000 |   9.24 | 0.0600967   | yes |     10% |
		| K30m20@9.75   | knee_30deg_mid20mm_y2mm         |    31.767 |     1.000 |   9.75 | 0.0616664   | yes |     10% |
		| K20m4@0.99    | knee_20deg_mid4mm_y2mm          |     6.720 |     1.000 |   0.99 | 0.0338709   | yes |     39% |
		| K20m4@2.01    | knee_20deg_mid4mm_y2mm          |     9.522 |     1.000 |   2.01 | 0.0651947   | yes |      6% |
		| K20m4@3.00    | knee_20deg_mid4mm_y2mm          |    12.242 |     1.000 |   3.00 | 0.0838939   | yes |      7% |
		| K20m4@3.99    | knee_20deg_mid4mm_y2mm          |    14.962 |     1.000 |   3.99 | 0.0977065   | yes |      4% |
		| K20m4@5.01    | knee_20deg_mid4mm_y2mm          |    17.765 |     1.000 |   5.01 | 0.108369    | yes |      4% |
		| K20m4@6.00    | knee_20deg_mid4mm_y2mm          |    20.485 |     1.000 |   6.00 | 0.116828    | yes |      4% |
		| K20m4@6.99    | knee_20deg_mid4mm_y2mm          |    23.205 |     1.000 |   6.99 | 0.12401     | yes |      4% |
		| K20m4@8.01    | knee_20deg_mid4mm_y2mm          |    26.007 |     1.000 |   8.01 | 0.130406    | yes |      5% |
		| K20m4@9.00    | knee_20deg_mid4mm_y2mm          |    28.727 |     1.000 |   9.00 | 0.135917    | yes |      5% |
		| K20m4@9.99    | knee_20deg_mid4mm_y2mm          |    31.447 |     1.000 |   9.99 | 0.140894    | yes |      5% |
		| K20m8@0.99    | knee_20deg_mid8mm_y2mm          |    10.720 |     1.000 |   0.99 | 0.034013    | yes |     39% |
		| K20m8@2.01    | knee_20deg_mid8mm_y2mm          |    13.522 |     1.000 |   2.01 | 0.0666814   | yes |      6% |
		| K20m8@3.00    | knee_20deg_mid8mm_y2mm          |    16.242 |     1.000 |   3.00 | 0.0863582   | yes |     10% |
		| K20m8@3.99    | knee_20deg_mid8mm_y2mm          |    18.962 |     1.000 |   3.99 | 0.100879    | yes |      7% |
		| K20m8@5.01    | knee_20deg_mid8mm_y2mm          |    21.765 |     1.000 |   5.01 | 0.112095    | yes |      5% |
		| K20m8@6.00    | knee_20deg_mid8mm_y2mm          |    24.485 |     1.000 |   6.00 | 0.121005    | yes |      4% |
		| K20m8@6.99    | knee_20deg_mid8mm_y2mm          |    27.205 |     1.000 |   6.99 | 0.128554    | yes |      4% |
		| K20m8@8.01    | knee_20deg_mid8mm_y2mm          |    30.007 |     1.000 |   8.01 | 0.135139    | yes |      4% |
		| K20m8@9.00    | knee_20deg_mid8mm_y2mm          |    32.727 |     1.000 |   9.00 | 0.140759    | yes |      4% |
		| K20m8@9.99    | knee_20deg_mid8mm_y2mm          |    35.447 |     1.000 |   9.99 | 0.145795    | yes |      4% |
		| K20m12@0.99   | knee_20deg_mid12mm_y2mm         |    14.720 |     1.000 |   0.99 | 0.0340158   | yes |     39% |
		| K20m12@2.01   | knee_20deg_mid12mm_y2mm         |    17.522 |     1.000 |   2.01 | 0.0669315   | yes |      6% |
		| K20m12@3.00   | knee_20deg_mid12mm_y2mm         |    20.242 |     1.000 |   3.00 | 0.0871887   | yes |     11% |
		| K20m12@3.99   | knee_20deg_mid12mm_y2mm         |    22.962 |     1.000 |   3.99 | 0.102202    | yes |      8% |
		| K20m12@5.01   | knee_20deg_mid12mm_y2mm         |    25.765 |     1.000 |   5.01 | 0.113736    | yes |      6% |
		| K20m12@6.00   | knee_20deg_mid12mm_y2mm         |    28.485 |     1.000 |   6.00 | 0.12289     | yes |      5% |
		| K20m12@6.99   | knee_20deg_mid12mm_y2mm         |    31.205 |     1.000 |   6.99 | 0.130686    | yes |      5% |
		| K20m12@8.01   | knee_20deg_mid12mm_y2mm         |    34.007 |     1.000 |   8.01 | 0.137482    | yes |      4% |
		| K20m12@9.00   | knee_20deg_mid12mm_y2mm         |    36.727 |     1.000 |   9.00 | 0.143292    | yes |      4% |
		| K20m12@9.99   | knee_20deg_mid12mm_y2mm         |    39.447 |     1.000 |   9.99 | 0.148508    | yes |      4% |
		| K20m16@0.99   | knee_20deg_mid16mm_y2mm         |    18.720 |     1.000 |   0.99 | 0.0340158   | yes |     39% |
		| K20m16@2.01   | knee_20deg_mid16mm_y2mm         |    21.522 |     1.000 |   2.01 | 0.0669684   | yes |      6% |
		| K20m16@3.00   | knee_20deg_mid16mm_y2mm         |    24.242 |     1.000 |   3.00 | 0.0874374   | yes |     12% |
		| K20m16@3.99   | knee_20deg_mid16mm_y2mm         |    26.962 |     1.000 |   3.99 | 0.102784    | yes |      9% |
		| K20m16@5.01   | knee_20deg_mid16mm_y2mm         |    29.765 |     1.000 |   5.01 | 0.114608    | yes |      7% |
		| K20m16@6.00   | knee_20deg_mid16mm_y2mm         |    32.485 |     1.000 |   6.00 | 0.123962    | yes |      6% |
		| K20m16@6.99   | knee_20deg_mid16mm_y2mm         |    35.205 |     1.000 |   6.99 | 0.131916    | yes |      6% |
		| K20m16@8.01   | knee_20deg_mid16mm_y2mm         |    38.007 |     1.000 |   8.01 | 0.138841    | yes |      5% |
		| K20m16@9.00   | knee_20deg_mid16mm_y2mm         |    40.727 |     1.000 |   9.00 | 0.144772    | yes |      5% |
		| K20m16@9.99   | knee_20deg_mid16mm_y2mm         |    43.447 |     1.000 |   9.99 | 0.150113    | yes |      4% |
		| K20m20@0.99   | knee_20deg_mid20mm_y2mm         |    22.720 |     1.000 |   0.99 | 0.0340158   | yes |     39% |
		| K20m20@2.01   | knee_20deg_mid20mm_y2mm         |    25.522 |     1.000 |   2.01 | 0.0669737   | yes |      6% |
		| K20m20@3.00   | knee_20deg_mid20mm_y2mm         |    28.242 |     1.000 |   3.00 | 0.0875068   | yes |     12% |
		| K20m20@3.99   | knee_20deg_mid20mm_y2mm         |    30.962 |     1.000 |   3.99 | 0.103018    | yes |      9% |
		| K20m20@5.01   | knee_20deg_mid20mm_y2mm         |    33.765 |     1.000 |   5.01 | 0.115055    | yes |      7% |
		| K20m20@6.00   | knee_20deg_mid20mm_y2mm         |    36.485 |     1.000 |   6.00 | 0.124596    | yes |      7% |
		| K20m20@6.99   | knee_20deg_mid20mm_y2mm         |    39.205 |     1.000 |   6.99 | 0.1327      | yes |      6% |
		| K20m20@8.01   | knee_20deg_mid20mm_y2mm         |    42.007 |     1.000 |   8.01 | 0.139734    | yes |      6% |
		| K20m20@9.00   | knee_20deg_mid20mm_y2mm         |    44.727 |     1.000 |   9.00 | 0.145752    | yes |      5% |
		| K20m20@9.99   | knee_20deg_mid20mm_y2mm         |    47.447 |     1.000 |   9.99 | 0.151177    | yes |      5% |
		| K20m28@0.99   | knee_20deg_mid28mm_y2mm         |    30.720 |     1.000 |   0.99 | 0.0340158   | yes |     39% |
		| K20m28@3.00   | knee_20deg_mid28mm_y2mm         |    36.242 |     1.000 |   3.00 | 0.0875312   | yes |     12% |
		| K20m28@5.01   | knee_20deg_mid28mm_y2mm         |    41.765 |     1.000 |   5.01 | 0.115374    | yes |      8% |
		| K20m28@6.99   | knee_20deg_mid28mm_y2mm         |    47.205 |     1.000 |   6.99 | 0.1335      | yes |      7% |
		| K20m28@9.00   | knee_20deg_mid28mm_y2mm         |    52.727 |     1.000 |   9.00 | 0.146928    | yes |      6% |
		| K20m28@11.01  | knee_20deg_mid28mm_y2mm         |    58.250 |     1.000 |  11.01 | 0.157558    | yes |      6% |
		| K20m28@12.99  | knee_20deg_mid28mm_y2mm         |    63.690 |     1.000 |  12.99 | 0.166216    | yes |      5% |
		| K20m28@15.00  | knee_20deg_mid28mm_y2mm         |    69.212 |     1.000 |  15.00 | 0.173618    | yes |      5% |
		| K20m28@17.01  | knee_20deg_mid28mm_y2mm         |    74.735 |     1.000 |  17.01 | 0.180056    | yes |      4% |
		| K20m28@18.99  | knee_20deg_mid28mm_y2mm         |    80.175 |     1.000 |  18.99 | 0.185679    | yes |      4% |
		| K20m28@21.00  | knee_20deg_mid28mm_y2mm         |    85.697 |     1.000 |  21.00 | 0.190745    | yes |      4% |
		| K20m28@23.01  | knee_20deg_mid28mm_y2mm         |    91.219 |     1.000 |  23.01 | 0.195325    | yes |      4% |
		| K20m28@24.99  | knee_20deg_mid28mm_y2mm         |    96.659 |     1.000 |  24.99 | 0.199449    | yes |      4% |
		| K20m28@27.00  | knee_20deg_mid28mm_y2mm         |   102.182 |     1.000 |  27.00 | 0.203265    | yes |      4% |
		| K20m28@29.01  | knee_20deg_mid28mm_y2mm         |   107.704 |     1.000 |  29.01 | 0.206797    | yes |      4% |
		| T25m4@0.99    | taper_25deg_mid4mm_y2mm         |     6.123 |     1.000 |   0.99 | 0.0230204   | yes |     32% |
		| T25m4@2.01    | taper_25deg_mid4mm_y2mm         |     8.310 |     1.000 |   2.01 | 0.0427427   | yes |      5% |
		| T25m4@3.00    | taper_25deg_mid4mm_y2mm         |    10.434 |     1.000 |   3.00 | 0.0542503   | yes |      9% |
		| T25m4@3.99    | taper_25deg_mid4mm_y2mm         |    12.557 |     1.000 |   3.99 | 0.0625492   | yes |      6% |
		| T25m4@5.01    | taper_25deg_mid4mm_y2mm         |    14.744 |     1.000 |   5.01 | 0.0690439   | yes |      6% |
		| T25m4@6.00    | taper_25deg_mid4mm_y2mm         |    16.867 |     1.000 |   6.00 | 0.0741352   | yes |      6% |
		| T25m4@6.99    | taper_25deg_mid4mm_y2mm         |    18.990 |     1.000 |   6.99 | 0.0784205   | yes |      5% |
		| T25m4@8.01    | taper_25deg_mid4mm_y2mm         |    21.178 |     1.000 |   8.01 | 0.0822768   | yes |      4% |
		| T25m4@9.00    | taper_25deg_mid4mm_y2mm         |    23.301 |     1.000 |   9.00 | 0.085601    | yes |      4% |
		| T25m4@9.99    | taper_25deg_mid4mm_y2mm         |    25.424 |     1.000 |   9.99 | 0.0886159   | yes |      4% |
		| T30m4@0.99    | taper_30deg_mid4mm_y2mm         |     5.715 |     1.000 |   0.99 | 0.016532    | yes |     28% |
		| T30m4@2.01    | taper_30deg_mid4mm_y2mm         |     7.481 |     1.000 |   2.01 | 0.0302596   | yes |      4% |
		| T30m4@3.00    | taper_30deg_mid4mm_y2mm         |     9.196 |     1.000 |   3.00 | 0.0379873   | yes |     13% |
		| T30m4@3.99    | taper_30deg_mid4mm_y2mm         |    10.911 |     1.000 |   3.99 | 0.0434423   | yes |     10% |
		| T30m4@5.01    | taper_30deg_mid4mm_y2mm         |    12.678 |     1.000 |   5.01 | 0.0476672   | yes |     11% |
		| T30m4@6.00    | taper_30deg_mid4mm_y2mm         |    14.392 |     1.000 |   6.00 | 0.0509008   | yes |     10% |
		| T30m4@6.99    | taper_30deg_mid4mm_y2mm         |    16.107 |     1.000 |   6.99 | 0.0536853   | yes |     10% |
		| T30m4@8.01    | taper_30deg_mid4mm_y2mm         |    17.874 |     1.000 |   8.01 | 0.0561886   | yes |      9% |
		| T30m4@9.00    | taper_30deg_mid4mm_y2mm         |    19.588 |     1.000 |   9.00 | 0.058347    | yes |      8% |
		| T30m4@9.99    | taper_30deg_mid4mm_y2mm         |    21.303 |     1.000 |   9.99 | 0.0603114   | yes |      8% |
		| T30m104@0.99  | taper_30deg_mid104mm_y2mm       |   105.715 |     1.000 |   0.99 | 0.0166583   | yes |     29% |
		| T30m104@2.01  | taper_30deg_mid104mm_y2mm       |   107.481 |     1.000 |   2.01 | 0.0315842   | yes |      5% |
		| T30m104@3.00  | taper_30deg_mid104mm_y2mm       |   109.196 |     1.000 |   3.00 | 0.0406222   | yes |     15% |
		| T30m104@3.99  | taper_30deg_mid104mm_y2mm       |   110.911 |     1.000 |   3.99 | 0.0473834   | yes |      5% |
		| T30m104@5.01  | taper_30deg_mid104mm_y2mm       |   112.678 |     1.000 |   5.01 | 0.0527798   | yes |      7% |
		| T30m104@6.00  | taper_30deg_mid104mm_y2mm       |   114.392 |     1.000 |   6.00 | 0.0570224   | yes |      7% |
		| T30m104@6.99  | taper_30deg_mid104mm_y2mm       |   116.107 |     1.000 |   6.99 | 0.0607302   | yes |      7% |
		| T30m104@8.01  | taper_30deg_mid104mm_y2mm       |   117.874 |     1.000 |   8.01 | 0.0640026   | yes |      7% |
		| T30m104@9.00  | taper_30deg_mid104mm_y2mm       |   119.588 |     1.000 |   9.00 | 0.0667978   | yes |      8% |
		| T30m104@9.99  | taper_30deg_mid104mm_y2mm       |   121.303 |     1.000 |   9.99 | 0.0693487   | yes |      8% |
		| T30m104@19.50 | taper_30deg_mid104mm_y2mm       |   137.775 |     1.000 |  19.50 | 0.0855359   | yes |      8% |
		| T30m104@29.49 | taper_30deg_mid104mm_y2mm       |   155.078 |     1.000 |  29.49 | 0.0952575   | yes |     9% |
		| Tube16@11.25  | tube_16mm_bore_y2mm             |     4.994 |     1.000 |  11.25 | 0.0124331   | yes |     22% |
		| Tube16@11.76  | tube_16mm_bore_y2mm             |     4.278 |     1.000 |  11.76 | 0.0164484   | yes |     18% |
		| Tube16@12.24  | tube_16mm_bore_y2mm             |     3.403 |     1.000 |  12.24 | 0.0235187   | yes |     10% |
		| Tube16@12.75  | tube_16mm_bore_y2mm             |     1.984 |     1.000 |  12.75 | 0.0445353   | yes |     14% |
		| Tube16L@12.24 | tube_16mm_bore_y2mm             |    -3.403 |     1.000 |  12.24 | 0.0235192   | yes |     10% |
		| Arc5@3.84     | arc_wedge_r5mm_y2mm             |    11.798 |     1.000 |   3.84 | 0.0153457   | yes |    54% |
		| Arc5@4.32     | arc_wedge_r5mm_y2mm             |    12.483 |     1.000 |   4.32 | 0.0218001   | yes |    40% |
		| Arc5@4.53     | arc_wedge_r5mm_y2mm             |    12.884 |     1.000 |   4.53 | 0.02678     | yes |    38% |
		| Arc5@4.71     | arc_wedge_r5mm_y2mm             |    13.322 |     1.000 |   4.71 | 0.0337552   | yes |    33% |
		| Arc5@4.83     | arc_wedge_r5mm_y2mm             |    13.707 |     1.000 |   4.83 | 0.0418738   | yes |    35% |
		| Arc5@4.92     | arc_wedge_r5mm_y2mm             |    14.109 |     1.000 |   4.92 | 0.0533435   | yes |    36% |
		| Arc10@7.65    | arc_wedge_r10mm_y2mm            |    13.560 |     1.000 |   7.65 | 0.0202514   | yes |    50% |
		| Arc10@8.67    | arc_wedge_r10mm_y2mm            |    15.017 |     1.000 |   8.67 | 0.0306709   | yes |    38% |
		| Arc10@9.06    | arc_wedge_r10mm_y2mm            |    15.767 |     1.000 |   9.06 | 0.0381719   | yes |    34% |
		| Arc10@9.39    | arc_wedge_r10mm_y2mm            |    16.561 |     1.000 |   9.39 | 0.0486777   | yes |    27% |
		| Arc10@9.66    | arc_wedge_r10mm_y2mm            |    17.415 |     1.000 |   9.66 | 0.0646061   | yes |    21% |
		| Arc10@9.84    | arc_wedge_r10mm_y2mm            |    18.218 |     1.000 |   9.84 | 0.0870098   | yes |    18% |
		| Arc15@11.49   | arc_wedge_r15mm_y2mm            |    15.357 |     1.000 |  11.49 | 0.0231959   | yes |    47% |
		| Arc15@12.99   | arc_wedge_r15mm_y2mm            |    17.499 |     1.000 |  12.99 | 0.0358347   | yes |    31% |
		| Arc15@13.59   | arc_wedge_r15mm_y2mm            |    18.651 |     1.000 |  13.59 | 0.045703    | yes |    24% |
		| Arc15@14.10   | arc_wedge_r15mm_y2mm            |    19.882 |     1.000 |  14.10 | 0.0602181   | yes |    23% |
		| Arc15@14.49   | arc_wedge_r15mm_y2mm            |    21.122 |     1.000 |  14.49 | 0.0811777   | yes |    14% |
		| Arc15@14.76   | arc_wedge_r15mm_y2mm            |    22.327 |     1.000 |  14.76 | 0.113363    | yes |    24% |
		| Arc20@15.33   | arc_wedge_r20mm_y2mm            |    17.155 |     1.000 |  15.33 | 0.0253563   | yes |    42% |
		| Arc20@17.31   | arc_wedge_r20mm_y2mm            |    19.982 |     1.000 |  17.31 | 0.0399122   | yes |    29% |
		| Arc20@18.12   | arc_wedge_r20mm_y2mm            |    21.534 |     1.000 |  18.12 | 0.0516329   | yes |    24% |
		| Arc20@18.78   | arc_wedge_r20mm_y2mm            |    23.122 |     1.000 |  18.78 | 0.0683225   | yes |    20% |
		| Arc20@19.32   | arc_wedge_r20mm_y2mm            |    24.829 |     1.000 |  19.32 | 0.095278    | yes |    17% |
		| Arc20@19.68   | arc_wedge_r20mm_y2mm            |    26.437 |     1.000 |  19.68 | 0.135407    | yes |    16% |
		| Arc30@22.98   | arc_wedge_r30mm_y2mm            |    20.715 |     1.000 |  22.98 | 0.028527    | yes |    38% |
		| Arc30@25.98   | arc_wedge_r30mm_y2mm            |    24.999 |     1.000 |  25.98 | 0.0461938   | yes |    25% |
		| Arc30@27.18   | arc_wedge_r30mm_y2mm            |    27.302 |     1.000 |  27.18 | 0.0607277   | yes |    19% |
		| Arc30@28.20   | arc_wedge_r30mm_y2mm            |    29.765 |     1.000 |  28.20 | 0.0826759   | yes |    15% |
		| Arc30@28.98   | arc_wedge_r30mm_y2mm            |    32.244 |     1.000 |  28.98 | 0.116822    | yes |    10% |
		| Arc30@29.52   | arc_wedge_r30mm_y2mm            |    34.655 |     1.000 |  29.52 | 0.172193    | yes |     6% |

Scenario: Accuracy against the 2D sections of the extruded parts
	Then the error against the 2D section reference is at most 9%

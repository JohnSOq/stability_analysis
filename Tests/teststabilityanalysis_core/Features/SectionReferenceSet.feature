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
ShrinkageSheetDepthMm (0.1mm) deep shrinks by Shrinkage (0.013) along x over the whole top layer, and, as the
model assumes, a melt pool PowderMeltPoolDepthMm (0.3mm) deep hangs under every down-facing surface, so the free edge
is 0.3mm thick. The reference is the vertical displacement at the top layer's overhanging edge, where the model's
cantilever ends. The cells are 0.01mm wide at every corner of the profile and wherever the top layer begins or
ends, growing to 0.05mm in between, and 0.0125mm tall under the top layer, growing to 0.25mm further down, the
cells within the sheet stretched to end on its depth: the edge reading lies within 1.2% of 0.01mm wide cells
throughout, the same scatter as between 0.01 and 0.005mm. Until 2026-10-27 the sheet was as deep as the growing cells
happened to reach, 0.0917mm, and every reference 5.5-11.5% lower. The
profiles are the ones the slice files were made from, and agree with them exactly. SectionReferenceTool
(ClaudeHelper\FEEvaluation, outside this repo) computes the references - --feature rewrites this table, every row
keeping its limit - checks the profiles against the slice files, and writes the slice file of a new part.

The scenario fits the single scale that best maps computed onto reference, and holds every point to its own
"max off" at that scale, set as in FeReferenceSet: 1.1 times the point's deviation plus 3 points, so a point over
its limit is one a change has made worse. The overall error is held to a ceiling set the same way. Taking each
cantilever's stiffness terms from its own depth profile moved K30m2@3.75 from -7.5 to -9.5%, and its limit was set
anew. Dropping the 100mm cap on a ray's length gave the tall T30m104 points back the anchor region behind their levers,
T30m104@19.50 from -5.4 to -4.7% and T30m104@29.49 from -8.3 to -5.1%, and their limits were set anew.
Reading a cliff over a melt track's width (0.15mm) instead of the recorded entries' 0.02mm, where the levels it
enters there go deeper than its own slope could take it, moved 49 points closer, the 30 degree knees by up to 1.5
points and C30u@7.74 from -14.3 to -10.1%; the limits it tightens were set anew. The knees' points at 3.24, 0.3mm out
from the stem and so inside that window, left the set: 0.0153 against 0.0111 there, stable either way.
Aiming the curved path switches at their curved path anchors took the overall error from 5.5 to 5.6%: most points moved by
under 0.2 points, W30w2@2.01 from +10.3 to +13.0%, W20t1@1.26 from +5.1 to +7.8% and A20t1@4.26 from +4.1 to +6.8%, all
inside their limits; the limits of the five it brought closer by enough were set anew.
Curling each section over its effective depth (CantileverModel.EffectiveCurlDepth) instead of its whole depth
took the overall error from 6.4 to 5.5% and, with the references of the 0.1mm sheet, every limit was set anew: the
arcs and knees came up 4-7 points, the arcs still 9-25% low at their steep end, Tube16 from -12 to 0%; the plain 30
degree fingers A30-D30 and the thin walls went from about -1 to +4-6%, W30w2 from 0 to +10%.
Completing rays short of probe depth from their exits and walk ends, re-read from the switch point, took the overall
error from 5.6 to 6.0%, the scale from 0.991 to 1.038, and 53 points past their limits, which were set anew. On the
fingers the ray walk-end switch options straight down through the 2mm width took z 3.75 2-3% stiffer; from z 5.76 to 8.25,
and on C15u-C30u higher up, aimed switch options 5 degrees off the direct ray come out up to 15% softer than the ray
over the same depth: the re-read holds each level of the depth map until the next is entered, where the ray's own
profile runs straight between the levels' entries, and the fingers there went from about +4 to +15-18% (C30@8.25
+18.1%). Reading the switch options straight between the entries too halved that, but took the knees mid12 and mid20
5-7% stiffer and 84 points past their limits; it is not done.
Reading the switch options along their walked route, at each cell the bottom of the column there, and weighing aimed
options against each other re-read, kept the overall error at 6.0%, the scale from 1.038 to 1.057, and took 45 points
past limits that had left them 0.5-4.9 points: the fingers at z 3.75-4.74 and C15u-C30u 5-12% stiffer, where a short
switch option beside the direct ray is now kept, T30m104 7% stiffer; W30w2 and W20t1 by the scale alone. Their limits were
set anew. On the 30 degree knees the switch options aimed at the stem's edge crossed the 2mm strip at 4 degrees and left
it through its side over the stem, taking a quarter of the anchor region the direct ray has behind its anchor: the knees'
stems are 6mm wide in their slice files since, the wedge still 2mm - SectionReferenceTool still writes 2mm strips.

Background:
	Given the measurement points
		| name          | component                       |         x |         y |      z | reference   | fit | max off |
		| A15@3.24      | A_finger_15deg_y2mm             |     4.896 |     1.000 |   3.24 | 0.0255124   | yes |     43% |
		| A15@3.75      | A_finger_15deg_y2mm             |     6.799 |     1.000 |   3.75 | 0.0700667   | yes |     19% |
		| A15@4.26      | A_finger_15deg_y2mm             |     8.702 |     1.000 |   4.26 | 0.101329    | yes |     17% |
		| A15@4.74      | A_finger_15deg_y2mm             |    10.494 |     1.000 |   4.74 | 0.12496     | yes |     12% |
		| A15@5.25      | A_finger_15deg_y2mm             |    12.397 |     1.000 |   5.25 | 0.119909    | yes |      5% |
		| A15@5.76      | A_finger_15deg_y2mm             |    14.300 |     1.000 |   5.76 | 0.119794    | yes |      5% |
		| A15@6.24      | A_finger_15deg_y2mm             |    16.092 |     1.000 |   6.24 | 0.119797    | yes |      5% |
		| A15@6.75      | A_finger_15deg_y2mm             |    17.995 |     1.000 |   6.75 | 0.119797    | yes |      5% |
		| B15@3.24      | B_double_finger_15deg_y2mm      |     2.896 |     1.000 |   3.24 | 0.025509    | yes |     43% |
		| B15@3.75      | B_double_finger_15deg_y2mm      |     4.799 |     1.000 |   3.75 | 0.0700343   | yes |     19% |
		| B15@4.26      | B_double_finger_15deg_y2mm      |     6.702 |     1.000 |   4.26 | 0.101272    | yes |     16% |
		| B15@4.74      | B_double_finger_15deg_y2mm      |     8.494 |     1.000 |   4.74 | 0.124933    | yes |     11% |
		| B15@5.25      | B_double_finger_15deg_y2mm      |    10.397 |     1.000 |   5.25 | 0.119848    | yes |      5% |
		| B15@5.76      | B_double_finger_15deg_y2mm      |    12.300 |     1.000 |   5.76 | 0.119795    | yes |      5% |
		| B15@6.24      | B_double_finger_15deg_y2mm      |    14.092 |     1.000 |   6.24 | 0.119797    | yes |      5% |
		| B15@6.75      | B_double_finger_15deg_y2mm      |    15.995 |     1.000 |   6.75 | 0.119797    | yes |      5% |
		| B15L@4.26     | B_double_finger_15deg_y2mm      |    -6.702 |     1.000 |   4.26 | 0.101272    | yes |     14% |
		| B15L@5.25     | B_double_finger_15deg_y2mm      |   -10.397 |     1.000 |   5.25 | 0.119848    | yes |      5% |
		| B15L@6.24     | B_double_finger_15deg_y2mm      |   -14.092 |     1.000 |   6.24 | 0.119797    | yes |      5% |
		| C15@3.24      | C_stacked_fingers_15deg_y2mm    |     4.896 |     1.000 |   3.24 | 0.0255124   | yes |     43% |
		| C15@3.75      | C_stacked_fingers_15deg_y2mm    |     6.799 |     1.000 |   3.75 | 0.0700667   | yes |     19% |
		| C15@4.26      | C_stacked_fingers_15deg_y2mm    |     8.702 |     1.000 |   4.26 | 0.101329    | yes |     17% |
		| C15@4.74      | C_stacked_fingers_15deg_y2mm    |    10.494 |     1.000 |   4.74 | 0.12496     | yes |     12% |
		| C15@5.25      | C_stacked_fingers_15deg_y2mm    |    12.397 |     1.000 |   5.25 | 0.130363    | yes |     11% |
		| C15@5.76      | C_stacked_fingers_15deg_y2mm    |    14.300 |     1.000 |   5.76 | 0.12429     | yes |      6% |
		| C15@6.24      | C_stacked_fingers_15deg_y2mm    |    16.092 |     1.000 |   6.24 | 0.121556    | yes |      3% |
		| C15@6.75      | C_stacked_fingers_15deg_y2mm    |    17.995 |     1.000 |   6.75 | 0.11991     | yes |      5% |
		| C15u@7.26     | C_stacked_fingers_15deg_y2mm    |     4.970 |     1.000 |   7.26 | 0.0274326   | yes |     12% |
		| C15u@7.74     | C_stacked_fingers_15deg_y2mm    |     6.762 |     1.000 |   7.74 | 0.0688084   | yes |     14% |
		| C15u@8.25     | C_stacked_fingers_15deg_y2mm    |     8.665 |     1.000 |   8.25 | 0.100557    | yes |     20% |
		| C15u@8.76     | C_stacked_fingers_15deg_y2mm    |    10.568 |     1.000 |   8.76 | 0.125913    | yes |     11% |
		| C15u@9.24     | C_stacked_fingers_15deg_y2mm    |    12.360 |     1.000 |   9.24 | 0.119914    | yes |     16% |
		| C15u@9.75     | C_stacked_fingers_15deg_y2mm    |    14.263 |     1.000 |   9.75 | 0.119796    | yes |      5% |
		| C15u@10.26    | C_stacked_fingers_15deg_y2mm    |    16.166 |     1.000 |  10.26 | 0.119797    | yes |      5% |
		| C15u@10.74    | C_stacked_fingers_15deg_y2mm    |    17.958 |     1.000 |  10.74 | 0.119797    | yes |      5% |
		| D15@3.24      | D_finger_into_wall_15deg_y2mm   |     4.896 |     1.000 |   3.24 | 0.0255124   | yes |     43% |
		| D15@3.75      | D_finger_into_wall_15deg_y2mm   |     6.799 |     1.000 |   3.75 | 0.0700667   | yes |     19% |
		| D15@4.26      | D_finger_into_wall_15deg_y2mm   |     8.702 |     1.000 |   4.26 | 0.101329    | yes |     17% |
		| D15@4.74      | D_finger_into_wall_15deg_y2mm   |    10.494 |     1.000 |   4.74 | 0.12496     | yes |     12% |
		| D15@5.25      | D_finger_into_wall_15deg_y2mm   |    12.397 |     1.000 |   5.25 | 0.119909    | yes |      5% |
		| D15@5.76      | D_finger_into_wall_15deg_y2mm   |    14.300 |     1.000 |   5.76 | 0.119794    | yes |      5% |
		| D15@6.24      | D_finger_into_wall_15deg_y2mm   |    16.092 |     1.000 |   6.24 | 0.119797    | yes |      5% |
		| D15@6.75      | D_finger_into_wall_15deg_y2mm   |    17.995 |     1.000 |   6.75 | 0.119797    | yes |      5% |
		| A20@3.24      | A_finger_20deg_y2mm             |     4.659 |     1.000 |   3.24 | 0.0173937   | yes |     37% |
		| A20@3.75      | A_finger_20deg_y2mm             |     6.061 |     1.000 |   3.75 | 0.0425961   | yes |     20% |
		| A20@4.26      | A_finger_20deg_y2mm             |     7.462 |     1.000 |   4.26 | 0.0599061   | yes |     12% |
		| A20@4.74      | A_finger_20deg_y2mm             |     8.781 |     1.000 |   4.74 | 0.072816    | yes |     18% |
		| A20@5.25      | A_finger_20deg_y2mm             |    10.182 |     1.000 |   5.25 | 0.0659484   | yes |      8% |
		| A20@5.76      | A_finger_20deg_y2mm             |    11.583 |     1.000 |   5.76 | 0.0658288   | yes |     17% |
		| A20@6.24      | A_finger_20deg_y2mm             |    12.902 |     1.000 |   6.24 | 0.0658343   | yes |     17% |
		| A20@6.75      | A_finger_20deg_y2mm             |    14.303 |     1.000 |   6.75 | 0.0658351   | yes |      6% |
		| A20@7.26      | A_finger_20deg_y2mm             |    15.704 |     1.000 |   7.26 | 0.0658353   | yes |      6% |
		| A20@7.74      | A_finger_20deg_y2mm             |    17.023 |     1.000 |   7.74 | 0.065835    | yes |      6% |
		| B20@3.24      | B_double_finger_20deg_y2mm      |     2.659 |     1.000 |   3.24 | 0.0173909   | yes |     37% |
		| B20@3.75      | B_double_finger_20deg_y2mm      |     4.061 |     1.000 |   3.75 | 0.0425717   | yes |     20% |
		| B20@4.26      | B_double_finger_20deg_y2mm      |     5.462 |     1.000 |   4.26 | 0.0598701   | yes |     11% |
		| B20@4.74      | B_double_finger_20deg_y2mm      |     6.781 |     1.000 |   4.74 | 0.0728141   | yes |     17% |
		| B20@5.25      | B_double_finger_20deg_y2mm      |     8.182 |     1.000 |   5.25 | 0.0658936   | yes |      8% |
		| B20@5.76      | B_double_finger_20deg_y2mm      |     9.583 |     1.000 |   5.76 | 0.0658287   | yes |     17% |
		| B20@6.24      | B_double_finger_20deg_y2mm      |    10.902 |     1.000 |   6.24 | 0.0658346   | yes |     17% |
		| B20@6.75      | B_double_finger_20deg_y2mm      |    12.303 |     1.000 |   6.75 | 0.0658351   | yes |      6% |
		| B20@7.26      | B_double_finger_20deg_y2mm      |    13.704 |     1.000 |   7.26 | 0.0658353   | yes |      6% |
		| B20@7.74      | B_double_finger_20deg_y2mm      |    15.023 |     1.000 |   7.74 | 0.065835    | yes |      6% |
		| B20L@4.26     | B_double_finger_20deg_y2mm      |    -5.462 |     1.000 |   4.26 | 0.0598701   | yes |     14% |
		| B20L@5.76     | B_double_finger_20deg_y2mm      |    -9.583 |     1.000 |   5.76 | 0.0658287   | yes |     17% |
		| B20L@7.26     | B_double_finger_20deg_y2mm      |   -13.704 |     1.000 |   7.26 | 0.0658353   | yes |      6% |
		| C20@3.24      | C_stacked_fingers_20deg_y2mm    |     4.659 |     1.000 |   3.24 | 0.0173937   | yes |     37% |
		| C20@3.75      | C_stacked_fingers_20deg_y2mm    |     6.061 |     1.000 |   3.75 | 0.0425961   | yes |     20% |
		| C20@4.26      | C_stacked_fingers_20deg_y2mm    |     7.462 |     1.000 |   4.26 | 0.0599061   | yes |     12% |
		| C20@4.74      | C_stacked_fingers_20deg_y2mm    |     8.781 |     1.000 |   4.74 | 0.072816    | yes |     18% |
		| C20@5.25      | C_stacked_fingers_20deg_y2mm    |    10.182 |     1.000 |   5.25 | 0.0739715   | yes |     12% |
		| C20@5.76      | C_stacked_fingers_20deg_y2mm    |    11.583 |     1.000 |   5.76 | 0.0691862   | yes |     11% |
		| C20@6.24      | C_stacked_fingers_20deg_y2mm    |    12.902 |     1.000 |   6.24 | 0.0671306   | yes |     14% |
		| C20@6.75      | C_stacked_fingers_20deg_y2mm    |    14.303 |     1.000 |   6.75 | 0.0658872   | yes |      6% |
		| C20@7.26      | C_stacked_fingers_20deg_y2mm    |    15.704 |     1.000 |   7.26 | 0.0651259   | yes |      8% |
		| C20@7.74      | C_stacked_fingers_20deg_y2mm    |    17.023 |     1.000 |   7.74 | 0.0650927   | yes |      8% |
		| C20u@7.26     | C_stacked_fingers_20deg_y2mm    |     4.714 |     1.000 |   7.26 | 0.0184178   | yes |      6% |
		| C20u@7.74     | C_stacked_fingers_20deg_y2mm    |     6.033 |     1.000 |   7.74 | 0.0419856   | yes |     13% |
		| C20u@8.25     | C_stacked_fingers_20deg_y2mm    |     7.434 |     1.000 |   8.25 | 0.0596713   | yes |     12% |
		| C20u@8.76     | C_stacked_fingers_20deg_y2mm    |     8.836 |     1.000 |   8.76 | 0.0734141   | yes |     20% |
		| C20u@9.24     | C_stacked_fingers_20deg_y2mm    |    10.154 |     1.000 |   9.24 | 0.0659569   | yes |      8% |
		| C20u@9.75     | C_stacked_fingers_20deg_y2mm    |    11.556 |     1.000 |   9.75 | 0.0658275   | yes |     17% |
		| C20u@10.26    | C_stacked_fingers_20deg_y2mm    |    12.957 |     1.000 |  10.26 | 0.0658345   | yes |     17% |
		| C20u@10.74    | C_stacked_fingers_20deg_y2mm    |    14.276 |     1.000 |  10.74 | 0.0658352   | yes |      6% |
		| C20u@11.25    | C_stacked_fingers_20deg_y2mm    |    15.677 |     1.000 |  11.25 | 0.065835    | yes |      6% |
		| C20u@11.76    | C_stacked_fingers_20deg_y2mm    |    17.078 |     1.000 |  11.76 | 0.065835    | yes |      6% |
		| D20@3.24      | D_finger_into_wall_20deg_y2mm   |     4.659 |     1.000 |   3.24 | 0.0173937   | yes |     37% |
		| D20@3.75      | D_finger_into_wall_20deg_y2mm   |     6.061 |     1.000 |   3.75 | 0.0425961   | yes |     20% |
		| D20@4.26      | D_finger_into_wall_20deg_y2mm   |     7.462 |     1.000 |   4.26 | 0.0599061   | yes |     12% |
		| D20@4.74      | D_finger_into_wall_20deg_y2mm   |     8.781 |     1.000 |   4.74 | 0.072816    | yes |     18% |
		| D20@5.25      | D_finger_into_wall_20deg_y2mm   |    10.182 |     1.000 |   5.25 | 0.0659484   | yes |      8% |
		| D20@5.76      | D_finger_into_wall_20deg_y2mm   |    11.583 |     1.000 |   5.76 | 0.0658288   | yes |     17% |
		| D20@6.24      | D_finger_into_wall_20deg_y2mm   |    12.902 |     1.000 |   6.24 | 0.0658343   | yes |     17% |
		| D20@6.75      | D_finger_into_wall_20deg_y2mm   |    14.303 |     1.000 |   6.75 | 0.0658351   | yes |      6% |
		| D20@7.26      | D_finger_into_wall_20deg_y2mm   |    15.704 |     1.000 |   7.26 | 0.0658353   | yes |      6% |
		| D20@7.74      | D_finger_into_wall_20deg_y2mm   |    17.023 |     1.000 |   7.74 | 0.065835    | yes |      6% |
		| A30@3.24      | A_finger_30deg_y2mm             |     4.416 |     1.000 |   3.24 | 0.010791    | yes |     58% |
		| A30@3.75      | A_finger_30deg_y2mm             |     5.299 |     1.000 |   3.75 | 0.0218697   | yes |     17% |
		| A30@4.26      | A_finger_30deg_y2mm             |     6.182 |     1.000 |   4.26 | 0.0289977   | yes |     19% |
		| A30@4.74      | A_finger_30deg_y2mm             |     7.014 |     1.000 |   4.74 | 0.0341397   | yes |     14% |
		| A30@5.25      | A_finger_30deg_y2mm             |     7.897 |     1.000 |   5.25 | 0.0272927   | yes |     11% |
		| A30@5.76      | A_finger_30deg_y2mm             |     8.780 |     1.000 |   5.76 | 0.0271173   | yes |     12% |
		| A30@6.24      | A_finger_30deg_y2mm             |     9.612 |     1.000 |   6.24 | 0.0271406   | yes |     12% |
		| A30@6.75      | A_finger_30deg_y2mm             |    10.495 |     1.000 |   6.75 | 0.0271471   | yes |     12% |
		| A30@7.26      | A_finger_30deg_y2mm             |    11.379 |     1.000 |   7.26 | 0.0271478   | yes |     19% |
		| A30@7.74      | A_finger_30deg_y2mm             |    12.210 |     1.000 |   7.74 | 0.0271478   | yes |     19% |
		| A30@8.25      | A_finger_30deg_y2mm             |    13.093 |     1.000 |   8.25 | 0.0271479   | yes |     21% |
		| A30@8.76      | A_finger_30deg_y2mm             |    13.977 |     1.000 |   8.76 | 0.0271488   | yes |     10% |
		| A30@9.24      | A_finger_30deg_y2mm             |    14.808 |     1.000 |   9.24 | 0.0271479   | yes |     10% |
		| A30@9.75      | A_finger_30deg_y2mm             |    15.691 |     1.000 |   9.75 | 0.0271479   | yes |     10% |
		| A30@10.26     | A_finger_30deg_y2mm             |    16.575 |     1.000 |  10.26 | 0.0271482   | yes |     10% |
		| A30@10.74     | A_finger_30deg_y2mm             |    17.406 |     1.000 |  10.74 | 0.0271479   | yes |     10% |
		| A30@11.25     | A_finger_30deg_y2mm             |    18.289 |     1.000 |  11.25 | 0.0271479   | yes |     10% |
		| B30@3.24      | B_double_finger_30deg_y2mm      |     2.416 |     1.000 |   3.24 | 0.0107888   | yes |     58% |
		| B30@3.75      | B_double_finger_30deg_y2mm      |     3.299 |     1.000 |   3.75 | 0.0218545   | yes |     16% |
		| B30@4.26      | B_double_finger_30deg_y2mm      |     4.182 |     1.000 |   4.26 | 0.0289836   | yes |     18% |
		| B30@4.74      | B_double_finger_30deg_y2mm      |     5.014 |     1.000 |   4.74 | 0.0341612   | yes |     13% |
		| B30@5.25      | B_double_finger_30deg_y2mm      |     5.897 |     1.000 |   5.25 | 0.0272563   | yes |     11% |
		| B30@5.76      | B_double_finger_30deg_y2mm      |     6.780 |     1.000 |   5.76 | 0.0271149   | yes |     12% |
		| B30@6.24      | B_double_finger_30deg_y2mm      |     7.612 |     1.000 |   6.24 | 0.0271409   | yes |     12% |
		| B30@6.75      | B_double_finger_30deg_y2mm      |     8.495 |     1.000 |   6.75 | 0.0271472   | yes |     12% |
		| B30@7.26      | B_double_finger_30deg_y2mm      |     9.379 |     1.000 |   7.26 | 0.0271478   | yes |     19% |
		| B30@7.74      | B_double_finger_30deg_y2mm      |    10.210 |     1.000 |   7.74 | 0.0271478   | yes |     19% |
		| B30@8.25      | B_double_finger_30deg_y2mm      |    11.093 |     1.000 |   8.25 | 0.0271479   | yes |     21% |
		| B30@8.76      | B_double_finger_30deg_y2mm      |    11.977 |     1.000 |   8.76 | 0.0271488   | yes |     10% |
		| B30@9.24      | B_double_finger_30deg_y2mm      |    12.808 |     1.000 |   9.24 | 0.0271479   | yes |     10% |
		| B30@9.75      | B_double_finger_30deg_y2mm      |    13.691 |     1.000 |   9.75 | 0.0271479   | yes |     10% |
		| B30@10.26     | B_double_finger_30deg_y2mm      |    14.575 |     1.000 |  10.26 | 0.0271482   | yes |     10% |
		| B30@10.74     | B_double_finger_30deg_y2mm      |    15.406 |     1.000 |  10.74 | 0.0271479   | yes |     10% |
		| B30@11.25     | B_double_finger_30deg_y2mm      |    16.289 |     1.000 |  11.25 | 0.0271479   | yes |     10% |
		| B30L@4.26     | B_double_finger_30deg_y2mm      |    -4.182 |     1.000 |   4.26 | 0.0289836   | yes |     19% |
		| B30L@7.26     | B_double_finger_30deg_y2mm      |    -9.379 |     1.000 |   7.26 | 0.0271478   | yes |     19% |
		| B30L@10.74    | B_double_finger_30deg_y2mm      |   -15.406 |     1.000 |  10.74 | 0.0271479   | yes |     10% |
		| C30@3.24      | C_stacked_fingers_30deg_y2mm    |     4.416 |     1.000 |   3.24 | 0.010791    | yes |     58% |
		| C30@3.75      | C_stacked_fingers_30deg_y2mm    |     5.299 |     1.000 |   3.75 | 0.0218697   | yes |     17% |
		| C30@4.26      | C_stacked_fingers_30deg_y2mm    |     6.182 |     1.000 |   4.26 | 0.0289977   | yes |     19% |
		| C30@4.74      | C_stacked_fingers_30deg_y2mm    |     7.014 |     1.000 |   4.74 | 0.0341397   | yes |     14% |
		| C30@5.25      | C_stacked_fingers_30deg_y2mm    |     7.897 |     1.000 |   5.25 | 0.0328385   | yes |     16% |
		| C30@5.76      | C_stacked_fingers_30deg_y2mm    |     8.780 |     1.000 |   5.76 | 0.0293489   | yes |      4% |
		| C30@6.24      | C_stacked_fingers_30deg_y2mm    |     9.612 |     1.000 |   6.24 | 0.0279782   | yes |      8% |
		| C30@6.75      | C_stacked_fingers_30deg_y2mm    |    10.495 |     1.000 |   6.75 | 0.0271451   | yes |     12% |
		| C30@7.26      | C_stacked_fingers_30deg_y2mm    |    11.379 |     1.000 |   7.26 | 0.0266473   | yes |     22% |
		| C30@7.74      | C_stacked_fingers_30deg_y2mm    |    12.210 |     1.000 |   7.74 | 0.026631    | yes |     22% |
		| C30@8.25      | C_stacked_fingers_30deg_y2mm    |    13.093 |     1.000 |   8.25 | 0.0266729   | yes |     23% |
		| C30@8.76      | C_stacked_fingers_30deg_y2mm    |    13.977 |     1.000 |   8.76 | 0.0267582   | yes |     12% |
		| C30@9.24      | C_stacked_fingers_30deg_y2mm    |    14.808 |     1.000 |   9.24 | 0.0271528   | yes |     15% |
		| C30@9.75      | C_stacked_fingers_30deg_y2mm    |    15.691 |     1.000 |   9.75 | 0.0271485   | yes |     10% |
		| C30@10.26     | C_stacked_fingers_30deg_y2mm    |    16.575 |     1.000 |  10.26 | 0.0271477   | yes |     10% |
		| C30@10.74     | C_stacked_fingers_30deg_y2mm    |    17.406 |     1.000 |  10.74 | 0.0271477   | yes |     10% |
		| C30@11.25     | C_stacked_fingers_30deg_y2mm    |    18.289 |     1.000 |  11.25 | 0.0271477   | yes |     10% |
		| C30u@7.26     | C_stacked_fingers_30deg_y2mm    |     4.450 |     1.000 |   7.26 | 0.011288    | yes |     44% |
		| C30u@7.74     | C_stacked_fingers_30deg_y2mm    |     5.282 |     1.000 |   7.74 | 0.0216521   | yes |     13% |
		| C30u@8.25     | C_stacked_fingers_30deg_y2mm    |     6.165 |     1.000 |   8.25 | 0.0289103   | yes |     19% |
		| C30u@8.76     | C_stacked_fingers_30deg_y2mm    |     7.048 |     1.000 |   8.76 | 0.0344029   | yes |     12% |
		| C30u@9.24     | C_stacked_fingers_30deg_y2mm    |     7.880 |     1.000 |   9.24 | 0.0273218   | yes |     11% |
		| C30u@9.75     | C_stacked_fingers_30deg_y2mm    |     8.763 |     1.000 |   9.75 | 0.0271225   | yes |     12% |
		| C30u@10.26    | C_stacked_fingers_30deg_y2mm    |     9.646 |     1.000 |  10.26 | 0.0271441   | yes |     12% |
		| C30u@10.74    | C_stacked_fingers_30deg_y2mm    |    10.478 |     1.000 |  10.74 | 0.0271475   | yes |     12% |
		| C30u@11.25    | C_stacked_fingers_30deg_y2mm    |    11.361 |     1.000 |  11.25 | 0.0271478   | yes |     22% |
		| C30u@11.76    | C_stacked_fingers_30deg_y2mm    |    12.245 |     1.000 |  11.76 | 0.0271478   | yes |     20% |
		| C30u@12.24    | C_stacked_fingers_30deg_y2mm    |    13.076 |     1.000 |  12.24 | 0.0271488   | yes |     21% |
		| C30u@12.75    | C_stacked_fingers_30deg_y2mm    |    13.959 |     1.000 |  12.75 | 0.0271479   | yes |     10% |
		| C30u@13.26    | C_stacked_fingers_30deg_y2mm    |    14.843 |     1.000 |  13.26 | 0.0271479   | yes |     10% |
		| C30u@13.74    | C_stacked_fingers_30deg_y2mm    |    15.674 |     1.000 |  13.74 | 0.0271482   | yes |     10% |
		| C30u@14.25    | C_stacked_fingers_30deg_y2mm    |    16.557 |     1.000 |  14.25 | 0.0271479   | yes |     10% |
		| C30u@14.76    | C_stacked_fingers_30deg_y2mm    |    17.441 |     1.000 |  14.76 | 0.0271479   | yes |     10% |
		| C30u@15.24    | C_stacked_fingers_30deg_y2mm    |    18.272 |     1.000 |  15.24 | 0.0271479   | yes |     10% |
		| D30@3.24      | D_finger_into_wall_30deg_y2mm   |     4.416 |     1.000 |   3.24 | 0.010791    | yes |     58% |
		| D30@3.75      | D_finger_into_wall_30deg_y2mm   |     5.299 |     1.000 |   3.75 | 0.0218697   | yes |     17% |
		| D30@4.26      | D_finger_into_wall_30deg_y2mm   |     6.182 |     1.000 |   4.26 | 0.0289977   | yes |     19% |
		| D30@4.74      | D_finger_into_wall_30deg_y2mm   |     7.014 |     1.000 |   4.74 | 0.0341397   | yes |     14% |
		| D30@5.25      | D_finger_into_wall_30deg_y2mm   |     7.897 |     1.000 |   5.25 | 0.0272927   | yes |     11% |
		| D30@5.76      | D_finger_into_wall_30deg_y2mm   |     8.780 |     1.000 |   5.76 | 0.0271173   | yes |     12% |
		| D30@6.24      | D_finger_into_wall_30deg_y2mm   |     9.612 |     1.000 |   6.24 | 0.0271406   | yes |     12% |
		| D30@6.75      | D_finger_into_wall_30deg_y2mm   |    10.495 |     1.000 |   6.75 | 0.0271471   | yes |     12% |
		| D30@7.26      | D_finger_into_wall_30deg_y2mm   |    11.379 |     1.000 |   7.26 | 0.0271478   | yes |     19% |
		| D30@7.74      | D_finger_into_wall_30deg_y2mm   |    12.210 |     1.000 |   7.74 | 0.0271478   | yes |     19% |
		| D30@8.25      | D_finger_into_wall_30deg_y2mm   |    13.093 |     1.000 |   8.25 | 0.0271479   | yes |     21% |
		| D30@8.76      | D_finger_into_wall_30deg_y2mm   |    13.977 |     1.000 |   8.76 | 0.0271488   | yes |     10% |
		| D30@9.24      | D_finger_into_wall_30deg_y2mm   |    14.808 |     1.000 |   9.24 | 0.0271479   | yes |     10% |
		| D30@9.75      | D_finger_into_wall_30deg_y2mm   |    15.691 |     1.000 |   9.75 | 0.0271479   | yes |     10% |
		| D30@10.26     | D_finger_into_wall_30deg_y2mm   |    16.575 |     1.000 |  10.26 | 0.0271482   | yes |     10% |
		| D30@10.74     | D_finger_into_wall_30deg_y2mm   |    17.406 |     1.000 |  10.74 | 0.0271479   | yes |     10% |
		| D30@11.25     | D_finger_into_wall_30deg_y2mm   |    18.289 |     1.000 |  11.25 | 0.0271479   | yes |     10% |
		| A20t1@3.24    | A_finger_20deg_1mm_y2mm         |     4.659 |     1.000 |   3.24 | 0.0173937   | yes |     37% |
		| A20t1@3.75    | A_finger_20deg_1mm_y2mm         |     6.061 |     1.000 |   3.75 | 0.0425961   | yes |     20% |
		| A20t1@4.26    | A_finger_20deg_1mm_y2mm         |     7.462 |     1.000 |   4.26 | 0.038324    | yes |     17% |
		| A20t1@4.74    | A_finger_20deg_1mm_y2mm         |     8.781 |     1.000 |   4.74 | 0.0383342   | yes |      8% |
		| A20t1@5.25    | A_finger_20deg_1mm_y2mm         |    10.182 |     1.000 |   5.25 | 0.0383352   | yes |      8% |
		| A20t1@5.76    | A_finger_20deg_1mm_y2mm         |    11.583 |     1.000 |   5.76 | 0.0383352   | yes |     18% |
		| A20t1@6.24    | A_finger_20deg_1mm_y2mm         |    12.902 |     1.000 |   6.24 | 0.0383352   | yes |     17% |
		| A20t1@6.75    | A_finger_20deg_1mm_y2mm         |    14.303 |     1.000 |   6.75 | 0.0383352   | yes |      7% |
		| A20t1@7.26    | A_finger_20deg_1mm_y2mm         |    15.704 |     1.000 |   7.26 | 0.0383352   | yes |      7% |
		| A20t1@7.74    | A_finger_20deg_1mm_y2mm         |    17.023 |     1.000 |   7.74 | 0.0383352   | yes |      7% |
		| A20t4@3.24    | A_finger_20deg_4mm_y2mm         |     4.659 |     1.000 |   3.24 | 0.0173937   | yes |     37% |
		| A20t4@3.75    | A_finger_20deg_4mm_y2mm         |     6.061 |     1.000 |   3.75 | 0.0425961   | yes |     20% |
		| A20t4@4.26    | A_finger_20deg_4mm_y2mm         |     7.462 |     1.000 |   4.26 | 0.0599061   | yes |     12% |
		| A20t4@4.74    | A_finger_20deg_4mm_y2mm         |     8.781 |     1.000 |   4.74 | 0.072816    | yes |     18% |
		| A20t4@5.25    | A_finger_20deg_4mm_y2mm         |    10.182 |     1.000 |   5.25 | 0.0832589   | yes |     11% |
		| A20t4@5.76    | A_finger_20deg_4mm_y2mm         |    11.583 |     1.000 |   5.76 | 0.0921574   | yes |     10% |
		| A20t4@6.24    | A_finger_20deg_4mm_y2mm         |    12.902 |     1.000 |   6.24 | 0.0992004   | yes |     12% |
		| A20t4@6.75    | A_finger_20deg_4mm_y2mm         |    14.303 |     1.000 |   6.75 | 0.105728    | yes |      4% |
		| A20t4@7.26    | A_finger_20deg_4mm_y2mm         |    15.704 |     1.000 |   7.26 | 0.100706    | yes |      5% |
		| A20t4@7.74    | A_finger_20deg_4mm_y2mm         |    17.023 |     1.000 |   7.74 | 0.100304    | yes |      5% |
		| W20@0.75      | W_leaning_wall_20deg_y2mm       |     7.556 |     1.000 |   0.75 | 0.0242056   | yes |     70% |
		| W20@1.26      | W_leaning_wall_20deg_y2mm       |     8.957 |     1.000 |   1.26 | 0.0468912   | yes |     24% |
		| W20@1.74      | W_leaning_wall_20deg_y2mm       |    10.276 |     1.000 |   1.74 | 0.060411    | yes |      9% |
		| W20@2.25      | W_leaning_wall_20deg_y2mm       |    11.677 |     1.000 |   2.25 | 0.0656647   | yes |      8% |
		| W20@2.76      | W_leaning_wall_20deg_y2mm       |    13.078 |     1.000 |   2.76 | 0.0659072   | yes |     18% |
		| W20@3.24      | W_leaning_wall_20deg_y2mm       |    14.397 |     1.000 |   3.24 | 0.0658367   | yes |      6% |
		| W20@3.75      | W_leaning_wall_20deg_y2mm       |    15.798 |     1.000 |   3.75 | 0.0658348   | yes |      6% |
		| W20@4.26      | W_leaning_wall_20deg_y2mm       |    17.199 |     1.000 |   4.26 | 0.0658353   | yes |      6% |
		| W20@4.74      | W_leaning_wall_20deg_y2mm       |    18.518 |     1.000 |   4.74 | 0.065835    | yes |      6% |
		| W20@5.25      | W_leaning_wall_20deg_y2mm       |    19.919 |     1.000 |   5.25 | 0.065835    | yes |      6% |
		| W20@5.76      | W_leaning_wall_20deg_y2mm       |    21.320 |     1.000 |   5.76 | 0.065835    | yes |      6% |
		| W20@6.24      | W_leaning_wall_20deg_y2mm       |    22.639 |     1.000 |   6.24 | 0.065835    | yes |      6% |
		| W20t1@0.75    | W_leaning_wall_20deg_1mm_y2mm   |     4.808 |     1.000 |   0.75 | 0.0234445   | yes |     54% |
		| W20t1@1.26    | W_leaning_wall_20deg_1mm_y2mm   |     6.209 |     1.000 |   1.26 | 0.0380058   | yes |     13% |
		| W20t1@1.74    | W_leaning_wall_20deg_1mm_y2mm   |     7.528 |     1.000 |   1.74 | 0.0383451   | yes |      8% |
		| W20t1@2.25    | W_leaning_wall_20deg_1mm_y2mm   |     8.929 |     1.000 |   2.25 | 0.0383351   | yes |      8% |
		| W20t1@2.76    | W_leaning_wall_20deg_1mm_y2mm   |    10.331 |     1.000 |   2.76 | 0.0383352   | yes |      7% |
		| W20t1@3.24    | W_leaning_wall_20deg_1mm_y2mm   |    11.649 |     1.000 |   3.24 | 0.0383352   | yes |      7% |
		| W20t1@3.75    | W_leaning_wall_20deg_1mm_y2mm   |    13.051 |     1.000 |   3.75 | 0.0383352   | yes |      7% |
		| W20t1@4.26    | W_leaning_wall_20deg_1mm_y2mm   |    14.452 |     1.000 |   4.26 | 0.0383352   | yes |      7% |
		| W20t1@4.74    | W_leaning_wall_20deg_1mm_y2mm   |    15.771 |     1.000 |   4.74 | 0.0383352   | yes |      7% |
		| W20t1@5.25    | W_leaning_wall_20deg_1mm_y2mm   |    17.172 |     1.000 |   5.25 | 0.0383352   | yes |      7% |
		| W20t1@5.76    | W_leaning_wall_20deg_1mm_y2mm   |    18.573 |     1.000 |   5.76 | 0.0383352   | yes |      7% |
		| W20t1@6.24    | W_leaning_wall_20deg_1mm_y2mm   |    19.892 |     1.000 |   6.24 | 0.0383352   | yes |      7% |
		| W20t1@6.75    | W_leaning_wall_20deg_1mm_y2mm   |    21.293 |     1.000 |   6.75 | 0.0383352   | yes |      7% |
		| W20t1@7.26    | W_leaning_wall_20deg_1mm_y2mm   |    22.694 |     1.000 |   7.26 | 0.0383352   | yes |      7% |
		| W20t4@0.75    | W_leaning_wall_20deg_4mm_y2mm   |    13.051 |     1.000 |   0.75 | 0.024229    | yes |     71% |
		| W20t4@1.26    | W_leaning_wall_20deg_4mm_y2mm   |    14.452 |     1.000 |   1.26 | 0.0477405   | yes |     31% |
		| W20t4@1.74    | W_leaning_wall_20deg_4mm_y2mm   |    15.771 |     1.000 |   1.74 | 0.0641208   | yes |     13% |
		| W20t4@2.25    | W_leaning_wall_20deg_4mm_y2mm   |    17.172 |     1.000 |   2.25 | 0.0772552   | yes |      4% |
		| W20t4@2.76    | W_leaning_wall_20deg_4mm_y2mm   |    18.573 |     1.000 |   2.76 | 0.0872021   | yes |     13% |
		| W20t4@3.24    | W_leaning_wall_20deg_4mm_y2mm   |    19.892 |     1.000 |   3.24 | 0.0943013   | yes |      5% |
		| W20t4@3.75    | W_leaning_wall_20deg_4mm_y2mm   |    21.293 |     1.000 |   3.75 | 0.0988423   | yes |      4% |
		| W20t4@4.26    | W_leaning_wall_20deg_4mm_y2mm   |    22.694 |     1.000 |   4.26 | 0.10024     | yes |      5% |
		| W30w2@0.99    | W_leaning_wall_30deg_w2mm_y2mm  |     3.715 |     1.000 |   0.99 | 0.0158389   | yes |     28% |
		| W30w2@2.01    | W_leaning_wall_30deg_w2mm_y2mm  |     5.481 |     1.000 |   2.01 | 0.0176298   | yes |     15% |
		| W30w2@3.00    | W_leaning_wall_30deg_w2mm_y2mm  |     7.196 |     1.000 |   3.00 | 0.0176237   | yes |     15% |
		| W30w2@3.99    | W_leaning_wall_30deg_w2mm_y2mm  |     8.911 |     1.000 |   3.99 | 0.0176249   | yes |     13% |
		| W30w2@5.01    | W_leaning_wall_30deg_w2mm_y2mm  |    10.678 |     1.000 |   5.01 | 0.0176241   | yes |     13% |
		| W30w2@6.00    | W_leaning_wall_30deg_w2mm_y2mm  |    12.392 |     1.000 |   6.00 | 0.0176241   | yes |     13% |
		| W30w2@6.99    | W_leaning_wall_30deg_w2mm_y2mm  |    14.107 |     1.000 |   6.99 | 0.0176241   | yes |     13% |
		| W30w2@8.01    | W_leaning_wall_30deg_w2mm_y2mm  |    15.874 |     1.000 |   8.01 | 0.0176241   | yes |     13% |
		| W30w2@9.00    | W_leaning_wall_30deg_w2mm_y2mm  |    17.588 |     1.000 |   9.00 | 0.0176241   | yes |     13% |
		| W30w2@9.99    | W_leaning_wall_30deg_w2mm_y2mm  |    19.303 |     1.000 |   9.99 | 0.0176241   | yes |     13% |
		| W30w2@11.01   | W_leaning_wall_30deg_w2mm_y2mm  |    21.070 |     1.000 |  11.01 | 0.0176241   | yes |     13% |
		| W30w2@12.00   | W_leaning_wall_30deg_w2mm_y2mm  |    22.785 |     1.000 |  12.00 | 0.0176241   | yes |     13% |
		| W30w4@0.99    | W_leaning_wall_30deg_w4mm_y2mm  |     5.715 |     1.000 |   0.99 | 0.0182054   | yes |     28% |
		| W30w4@2.01    | W_leaning_wall_30deg_w4mm_y2mm  |     7.481 |     1.000 |   2.01 | 0.0291201   | yes |     10% |
		| W30w4@3.00    | W_leaning_wall_30deg_w4mm_y2mm  |     9.196 |     1.000 |   3.00 | 0.0300887   | yes |     10% |
		| W30w4@3.99    | W_leaning_wall_30deg_w4mm_y2mm  |    10.911 |     1.000 |   3.99 | 0.030048    | yes |     20% |
		| W30w4@5.01    | W_leaning_wall_30deg_w4mm_y2mm  |    12.678 |     1.000 |   5.01 | 0.0300464   | yes |      9% |
		| W30w4@6.00    | W_leaning_wall_30deg_w4mm_y2mm  |    14.392 |     1.000 |   6.00 | 0.0300467   | yes |      9% |
		| W30w4@6.99    | W_leaning_wall_30deg_w4mm_y2mm  |    16.107 |     1.000 |   6.99 | 0.0300466   | yes |      9% |
		| W30w4@8.01    | W_leaning_wall_30deg_w4mm_y2mm  |    17.874 |     1.000 |   8.01 | 0.0300466   | yes |      9% |
		| W30w4@9.00    | W_leaning_wall_30deg_w4mm_y2mm  |    19.588 |     1.000 |   9.00 | 0.0300466   | yes |      9% |
		| W30w4@9.99    | W_leaning_wall_30deg_w4mm_y2mm  |    21.303 |     1.000 |   9.99 | 0.0300466   | yes |      9% |
		| W30w4@11.01   | W_leaning_wall_30deg_w4mm_y2mm  |    23.070 |     1.000 |  11.01 | 0.0300466   | yes |      9% |
		| W30w4@12.00   | W_leaning_wall_30deg_w4mm_y2mm  |    24.785 |     1.000 |  12.00 | 0.0300466   | yes |      9% |
		| W30w8@0.99    | W_leaning_wall_30deg_w8mm_y2mm  |     9.715 |     1.000 |   0.99 | 0.0185678   | yes |     33% |
		| W30w8@2.01    | W_leaning_wall_30deg_w8mm_y2mm  |    11.481 |     1.000 |   2.01 | 0.0334038   | yes |      7% |
		| W30w8@3.00    | W_leaning_wall_30deg_w8mm_y2mm  |    13.196 |     1.000 |   3.00 | 0.0415591   | yes |      9% |
		| W30w8@3.99    | W_leaning_wall_30deg_w8mm_y2mm  |    14.911 |     1.000 |   3.99 | 0.0447824   | yes |      6% |
		| W30w8@5.01    | W_leaning_wall_30deg_w8mm_y2mm  |    16.678 |     1.000 |   5.01 | 0.0453273   | yes |     15% |
		| W30w8@6.00    | W_leaning_wall_30deg_w8mm_y2mm  |    18.392 |     1.000 |   6.00 | 0.0452817   | yes |      6% |
		| W30w8@6.99    | W_leaning_wall_30deg_w8mm_y2mm  |    20.107 |     1.000 |   6.99 | 0.045252    | yes |      6% |
		| W30w8@8.01    | W_leaning_wall_30deg_w8mm_y2mm  |    21.874 |     1.000 |   8.01 | 0.0452494   | yes |      6% |
		| W30w8@9.00    | W_leaning_wall_30deg_w8mm_y2mm  |    23.588 |     1.000 |   9.00 | 0.0452498   | yes |      6% |
		| W30w8@9.99    | W_leaning_wall_30deg_w8mm_y2mm  |    25.303 |     1.000 |   9.99 | 0.0452496   | yes |      6% |
		| W30w8@11.01   | W_leaning_wall_30deg_w8mm_y2mm  |    27.070 |     1.000 |  11.01 | 0.0452496   | yes |      6% |
		| W30w8@12.00   | W_leaning_wall_30deg_w8mm_y2mm  |    28.785 |     1.000 |  12.00 | 0.0452496   | yes |      6% |
		| W30w16@0.99   | W_leaning_wall_30deg_w16mm_y2mm |    17.715 |     1.000 |   0.99 | 0.0185753   | yes |     33% |
		| W30w16@2.01   | W_leaning_wall_30deg_w16mm_y2mm |    19.481 |     1.000 |   2.01 | 0.0339863   | yes |      8% |
		| W30w16@3.00   | W_leaning_wall_30deg_w16mm_y2mm |    21.196 |     1.000 |   3.00 | 0.0438703   | yes |     10% |
		| W30w16@3.99   | W_leaning_wall_30deg_w16mm_y2mm |    22.911 |     1.000 |   3.99 | 0.050299    | yes |     15% |
		| W30w16@5.01   | W_leaning_wall_30deg_w16mm_y2mm |    24.678 |     1.000 |   5.01 | 0.0555177   | yes |      8% |
		| W30w16@6.00   | W_leaning_wall_30deg_w16mm_y2mm |    26.392 |     1.000 |   6.00 | 0.058925    | yes |      9% |
		| W30w16@6.99   | W_leaning_wall_30deg_w16mm_y2mm |    28.107 |     1.000 |   6.99 | 0.060886    | yes |      9% |
		| W30w16@8.01   | W_leaning_wall_30deg_w16mm_y2mm |    29.874 |     1.000 |   8.01 | 0.0619002   | yes |      7% |
		| W30w16@9.00   | W_leaning_wall_30deg_w16mm_y2mm |    31.588 |     1.000 |   9.00 | 0.0621858   | yes |      4% |
		| W30w16@9.99   | W_leaning_wall_30deg_w16mm_y2mm |    33.303 |     1.000 |   9.99 | 0.0622019   | yes |      4% |
		| W30w16@11.01  | W_leaning_wall_30deg_w16mm_y2mm |    35.070 |     1.000 |  11.01 | 0.0621606   | yes |      4% |
		| W30w16@12.00  | W_leaning_wall_30deg_w16mm_y2mm |    36.785 |     1.000 |  12.00 | 0.0621286   | yes |      4% |
		| W20a10@5.01   | W_leaning_wall_20deg_a10mm_y2mm |    43.003 |     1.000 |   5.01 | 0.124382    | yes |      6% |
		| W20a10@15.00  | W_leaning_wall_20deg_a10mm_y2mm |    70.450 |     1.000 |  15.00 | 0.155577    | yes |      5% |
		| W20a10@24.99  | W_leaning_wall_20deg_a10mm_y2mm |    97.898 |     1.000 |  24.99 | 0.155575    | yes |      5% |
		| W20a20@5.01   | W_leaning_wall_20deg_a20mm_y2mm |    72.241 |     1.000 |   5.01 | 0.124839    | yes |      7% |
		| W20a20@15.00  | W_leaning_wall_20deg_a20mm_y2mm |    99.688 |     1.000 |  15.00 | 0.188198    | yes |      5% |
		| W20a20@24.99  | W_leaning_wall_20deg_a20mm_y2mm |   127.136 |     1.000 |  24.99 | 0.19713     | yes |      4% |
		| Dome48@15.75  | dome_leg_48mm_y2mm              |    11.992 |     1.000 |  15.75 | 0.0390737   | yes |      6% |
		| Dome48@17.49  | dome_leg_48mm_y2mm              |     8.287 |     1.000 |  17.49 | 0.0696579   | yes |      7% |
		| Dome96@31.50  | dome_leg_96mm_y2mm              |    23.984 |     1.000 |  31.50 | 0.0531325   | yes |      8% |
		| Dome96@33.99  | dome_leg_96mm_y2mm              |    19.102 |     1.000 |  33.99 | 0.0785113   | yes |      8% |
		| K30m2@3.75    | knee_30deg_mid2mm_y2mm          |     3.369 |     1.000 |   3.75 | 0.0197416   | yes |     13% |
		| K30m2@4.26    | knee_30deg_mid2mm_y2mm          |     4.253 |     1.000 |   4.26 | 0.0261361   | yes |      7% |
		| K30m2@4.74    | knee_30deg_mid2mm_y2mm          |     5.085 |     1.000 |   4.74 | 0.0306872   | yes |      7% |
		| K30m2@5.25    | knee_30deg_mid2mm_y2mm          |     5.968 |     1.000 |   5.25 | 0.0344901   | yes |      4% |
		| K30m2@5.76    | knee_30deg_mid2mm_y2mm          |     6.852 |     1.000 |   5.76 | 0.0379268   | yes |      5% |
		| K30m2@6.24    | knee_30deg_mid2mm_y2mm          |     7.684 |     1.000 |   6.24 | 0.0405167   | yes |      4% |
		| K30m2@6.75    | knee_30deg_mid2mm_y2mm          |     8.568 |     1.000 |   6.75 | 0.0429971   | yes |      4% |
		| K30m2@7.26    | knee_30deg_mid2mm_y2mm          |     9.452 |     1.000 |   7.26 | 0.0453445   | yes |     14% |
		| K30m2@7.74    | knee_30deg_mid2mm_y2mm          |    10.284 |     1.000 |   7.74 | 0.0473503   | yes |     15% |
		| K30m2@8.25    | knee_30deg_mid2mm_y2mm          |    11.167 |     1.000 |   8.25 | 0.0492912   | yes |     14% |
		| K30m2@8.76    | knee_30deg_mid2mm_y2mm          |    12.051 |     1.000 |   8.76 | 0.0511306   | yes |      7% |
		| K30m2@9.24    | knee_30deg_mid2mm_y2mm          |    12.883 |     1.000 |   9.24 | 0.0527322   | yes |      7% |
		| K30m2@9.75    | knee_30deg_mid2mm_y2mm          |    13.767 |     1.000 |   9.75 | 0.0543536   | yes |      7% |
		| K30m4@3.75    | knee_30deg_mid4mm_y2mm          |     5.369 |     1.000 |   3.75 | 0.0224146   | yes |     14% |
		| K30m4@4.26    | knee_30deg_mid4mm_y2mm          |     6.253 |     1.000 |   4.26 | 0.0295591   | yes |     14% |
		| K30m4@4.74    | knee_30deg_mid4mm_y2mm          |     7.085 |     1.000 |   4.74 | 0.0345764   | yes |     14% |
		| K30m4@5.25    | knee_30deg_mid4mm_y2mm          |     7.968 |     1.000 |   5.25 | 0.0386474   | yes |     10% |
		| K30m4@5.76    | knee_30deg_mid4mm_y2mm          |     8.852 |     1.000 |   5.76 | 0.0422619   | yes |     12% |
		| K30m4@6.24    | knee_30deg_mid4mm_y2mm          |     9.684 |     1.000 |   6.24 | 0.0448633   | yes |     12% |
		| K30m4@6.75    | knee_30deg_mid4mm_y2mm          |    10.568 |     1.000 |   6.75 | 0.04731     | yes |     11% |
		| K30m4@7.26    | knee_30deg_mid4mm_y2mm          |    11.452 |     1.000 |   7.26 | 0.0495654   | yes |      7% |
		| K30m4@7.74    | knee_30deg_mid4mm_y2mm          |    12.284 |     1.000 |   7.74 | 0.0514408   | yes |      6% |
		| K30m4@8.25    | knee_30deg_mid4mm_y2mm          |    13.167 |     1.000 |   8.25 | 0.0532463   | yes |      6% |
		| K30m4@8.76    | knee_30deg_mid4mm_y2mm          |    14.051 |     1.000 |   8.76 | 0.0549324   | yes |      5% |
		| K30m4@9.24    | knee_30deg_mid4mm_y2mm          |    14.883 |     1.000 |   9.24 | 0.0563776   | yes |      5% |
		| K30m4@9.75    | knee_30deg_mid4mm_y2mm          |    15.767 |     1.000 |   9.75 | 0.0578506   | yes |      4% |
		| K30m8@3.75    | knee_30deg_mid8mm_y2mm          |     9.369 |     1.000 |   3.75 | 0.0239913   | yes |     20% |
		| K30m8@4.26    | knee_30deg_mid8mm_y2mm          |    10.253 |     1.000 |   4.26 | 0.031748    | yes |     19% |
		| K30m8@4.74    | knee_30deg_mid8mm_y2mm          |    11.085 |     1.000 |   4.74 | 0.0372975   | yes |     20% |
		| K30m8@5.25    | knee_30deg_mid8mm_y2mm          |    11.968 |     1.000 |   5.25 | 0.0418428   | yes |     15% |
		| K30m8@5.76    | knee_30deg_mid8mm_y2mm          |    12.852 |     1.000 |   5.76 | 0.0458663   | yes |     17% |
		| K30m8@6.24    | knee_30deg_mid8mm_y2mm          |    13.684 |     1.000 |   6.24 | 0.0487498   | yes |     18% |
		| K30m8@6.75    | knee_30deg_mid8mm_y2mm          |    14.568 |     1.000 |   6.75 | 0.0514385   | yes |     17% |
		| K30m8@7.26    | knee_30deg_mid8mm_y2mm          |    15.452 |     1.000 |   7.26 | 0.0538698   | yes |      9% |
		| K30m8@7.74    | knee_30deg_mid8mm_y2mm          |    16.284 |     1.000 |   7.74 | 0.0558548   | yes |      8% |
		| K30m8@8.25    | knee_30deg_mid8mm_y2mm          |    17.167 |     1.000 |   8.25 | 0.0577482   | yes |      9% |
		| K30m8@8.76    | knee_30deg_mid8mm_y2mm          |    18.051 |     1.000 |   8.76 | 0.0594825   | yes |      8% |
		| K30m8@9.24    | knee_30deg_mid8mm_y2mm          |    18.883 |     1.000 |   9.24 | 0.0609388   | yes |      8% |
		| K30m8@9.75    | knee_30deg_mid8mm_y2mm          |    19.767 |     1.000 |   9.75 | 0.0624125   | yes |      8% |
		| K30m12@3.75   | knee_30deg_mid12mm_y2mm         |    13.369 |     1.000 |   3.75 | 0.024393    | yes |     22% |
		| K30m12@4.26   | knee_30deg_mid12mm_y2mm         |    14.253 |     1.000 |   4.26 | 0.032324    | yes |     21% |
		| K30m12@4.74   | knee_30deg_mid12mm_y2mm         |    15.085 |     1.000 |   4.74 | 0.0380575   | yes |     21% |
		| K30m12@5.25   | knee_30deg_mid12mm_y2mm         |    15.968 |     1.000 |   5.25 | 0.042815    | yes |     17% |
		| K30m12@5.76   | knee_30deg_mid12mm_y2mm         |    16.852 |     1.000 |   5.76 | 0.0470609   | yes |     18% |
		| K30m12@6.24   | knee_30deg_mid12mm_y2mm         |    17.684 |     1.000 |   6.24 | 0.050147    | yes |     19% |
		| K30m12@6.75   | knee_30deg_mid12mm_y2mm         |    18.568 |     1.000 |   6.75 | 0.0530417   | yes |     19% |
		| K30m12@7.26   | knee_30deg_mid12mm_y2mm         |    19.452 |     1.000 |   7.26 | 0.0556613   | yes |      9% |
		| K30m12@7.74   | knee_30deg_mid12mm_y2mm         |    20.284 |     1.000 |   7.74 | 0.057801    | yes |     12% |
		| K30m12@8.25   | knee_30deg_mid12mm_y2mm         |    21.167 |     1.000 |   8.25 | 0.059843    | yes |     13% |
		| K30m12@8.76   | knee_30deg_mid12mm_y2mm         |    22.051 |     1.000 |   8.76 | 0.0617049   | yes |      8% |
		| K30m12@9.24   | knee_30deg_mid12mm_y2mm         |    22.883 |     1.000 |   9.24 | 0.0632604   | yes |      9% |
		| K30m12@9.75   | knee_30deg_mid12mm_y2mm         |    23.767 |     1.000 |   9.75 | 0.064828    | yes |      8% |
		| K30m16@3.75   | knee_30deg_mid16mm_y2mm         |    17.369 |     1.000 |   3.75 | 0.0245556   | yes |     22% |
		| K30m16@4.26   | knee_30deg_mid16mm_y2mm         |    18.253 |     1.000 |   4.26 | 0.0325733   | yes |     22% |
		| K30m16@4.74   | knee_30deg_mid16mm_y2mm         |    19.085 |     1.000 |   4.74 | 0.0383896   | yes |     22% |
		| K30m16@5.25   | knee_30deg_mid16mm_y2mm         |    19.968 |     1.000 |   5.25 | 0.0432358   | yes |     18% |
		| K30m16@5.76   | knee_30deg_mid16mm_y2mm         |    20.852 |     1.000 |   5.76 | 0.0475724   | yes |     19% |
		| K30m16@6.24   | knee_30deg_mid16mm_y2mm         |    21.684 |     1.000 |   6.24 | 0.0507478   | yes |     20% |
		| K30m16@6.75   | knee_30deg_mid16mm_y2mm         |    22.568 |     1.000 |   6.75 | 0.0537419   | yes |     20% |
		| K30m16@7.26   | knee_30deg_mid16mm_y2mm         |    23.452 |     1.000 |   7.26 | 0.0564646   | yes |      8% |
		| K30m16@7.74   | knee_30deg_mid16mm_y2mm         |    24.284 |     1.000 |   7.74 | 0.0587012   | yes |      8% |
		| K30m16@8.25   | knee_30deg_mid16mm_y2mm         |    25.167 |     1.000 |   8.25 | 0.0608464   | yes |     13% |
		| K30m16@8.76   | knee_30deg_mid16mm_y2mm         |    26.051 |     1.000 |   8.76 | 0.0628085   | yes |      8% |
		| K30m16@9.24   | knee_30deg_mid16mm_y2mm         |    26.883 |     1.000 |   9.24 | 0.0644523   | yes |      8% |
		| K30m16@9.75   | knee_30deg_mid16mm_y2mm         |    27.767 |     1.000 |   9.75 | 0.0661103   | yes |      8% |
		| K30m20@3.75   | knee_30deg_mid20mm_y2mm         |    21.369 |     1.000 |   3.75 | 0.0246184   | yes |     23% |
		| K30m20@4.26   | knee_30deg_mid20mm_y2mm         |    22.253 |     1.000 |   4.26 | 0.0326859   | yes |     22% |
		| K30m20@4.74   | knee_30deg_mid20mm_y2mm         |    23.085 |     1.000 |   4.74 | 0.0385563   | yes |     22% |
		| K30m20@5.25   | knee_30deg_mid20mm_y2mm         |    23.968 |     1.000 |   5.25 | 0.0434626   | yes |     18% |
		| K30m20@5.76   | knee_30deg_mid20mm_y2mm         |    24.852 |     1.000 |   5.76 | 0.0478577   | yes |     20% |
		| K30m20@6.24   | knee_30deg_mid20mm_y2mm         |    25.684 |     1.000 |   6.24 | 0.0510864   | yes |     21% |
		| K30m20@6.75   | knee_30deg_mid20mm_y2mm         |    26.568 |     1.000 |   6.75 | 0.0541353   | yes |     20% |
		| K30m20@7.26   | knee_30deg_mid20mm_y2mm         |    27.452 |     1.000 |   7.26 | 0.0569126   | yes |      9% |
		| K30m20@7.74   | knee_30deg_mid20mm_y2mm         |    28.284 |     1.000 |   7.74 | 0.0592004   | yes |      8% |
		| K30m20@8.25   | knee_30deg_mid20mm_y2mm         |    29.167 |     1.000 |   8.25 | 0.0614013   | yes |     13% |
		| K30m20@8.76   | knee_30deg_mid20mm_y2mm         |    30.051 |     1.000 |   8.76 | 0.0634206   | yes |      8% |
		| K30m20@9.24   | knee_30deg_mid20mm_y2mm         |    30.883 |     1.000 |   9.24 | 0.0651181   | yes |      8% |
		| K30m20@9.75   | knee_30deg_mid20mm_y2mm         |    31.767 |     1.000 |   9.75 | 0.0668343   | yes |      8% |
		| K20m4@0.99    | knee_20deg_mid4mm_y2mm          |     6.720 |     1.000 |   0.99 | 0.0362506   | yes |     42% |
		| K20m4@2.01    | knee_20deg_mid4mm_y2mm          |     9.522 |     1.000 |   2.01 | 0.070263    | yes |      8% |
		| K20m4@3.00    | knee_20deg_mid4mm_y2mm          |    12.242 |     1.000 |   3.00 | 0.0906951   | yes |     14% |
		| K20m4@3.99    | knee_20deg_mid4mm_y2mm          |    14.962 |     1.000 |   3.99 | 0.105198    | yes |      6% |
		| K20m4@5.01    | knee_20deg_mid4mm_y2mm          |    17.765 |     1.000 |   5.01 | 0.117125    | yes |      4% |
		| K20m4@6.00    | knee_20deg_mid4mm_y2mm          |    20.485 |     1.000 |   6.00 | 0.126409    | yes |      4% |
		| K20m4@6.99    | knee_20deg_mid4mm_y2mm          |    23.205 |     1.000 |   6.99 | 0.134226    | yes |      5% |
		| K20m4@8.01    | knee_20deg_mid4mm_y2mm          |    26.007 |     1.000 |   8.01 | 0.141229    | yes |      5% |
		| K20m4@9.00    | knee_20deg_mid4mm_y2mm          |    28.727 |     1.000 |   9.00 | 0.147237    | yes |      5% |
		| K20m4@9.99    | knee_20deg_mid4mm_y2mm          |    31.447 |     1.000 |   9.99 | 0.152709    | yes |      6% |
		| K20m8@0.99    | knee_20deg_mid8mm_y2mm          |    10.720 |     1.000 |   0.99 | 0.0364041   | yes |     42% |
		| K20m8@2.01    | knee_20deg_mid8mm_y2mm          |    13.522 |     1.000 |   2.01 | 0.071875    | yes |      7% |
		| K20m8@3.00    | knee_20deg_mid8mm_y2mm          |    16.242 |     1.000 |   3.00 | 0.0933621   | yes |     10% |
		| K20m8@3.99    | knee_20deg_mid8mm_y2mm          |    18.962 |     1.000 |   3.99 | 0.108446    | yes |      7% |
		| K20m8@5.01    | knee_20deg_mid8mm_y2mm          |    21.765 |     1.000 |   5.01 | 0.12118     | yes |      5% |
		| K20m8@6.00    | knee_20deg_mid8mm_y2mm          |    24.485 |     1.000 |   6.00 | 0.130942    | yes |      4% |
		| K20m8@6.99    | knee_20deg_mid8mm_y2mm          |    27.205 |     1.000 |   6.99 | 0.138998    | yes |      4% |
		| K20m8@8.01    | knee_20deg_mid8mm_y2mm          |    30.007 |     1.000 |   8.01 | 0.146383    | yes |      4% |
		| K20m8@9.00    | knee_20deg_mid8mm_y2mm          |    32.727 |     1.000 |   9.00 | 0.152498    | yes |      4% |
		| K20m8@9.99    | knee_20deg_mid8mm_y2mm          |    35.447 |     1.000 |   9.99 | 0.157933    | yes |      4% |
		| K20m12@0.99   | knee_20deg_mid12mm_y2mm         |    14.720 |     1.000 |   0.99 | 0.0364071   | yes |     42% |
		| K20m12@2.01   | knee_20deg_mid12mm_y2mm         |    17.522 |     1.000 |   2.01 | 0.0721462   | yes |      7% |
		| K20m12@3.00   | knee_20deg_mid12mm_y2mm         |    20.242 |     1.000 |   3.00 | 0.0942601   | yes |     11% |
		| K20m12@3.99   | knee_20deg_mid12mm_y2mm         |    22.962 |     1.000 |   3.99 | 0.109804    | yes |      9% |
		| K20m12@5.01   | knee_20deg_mid12mm_y2mm         |    25.765 |     1.000 |   5.01 | 0.122964    | yes |      6% |
		| K20m12@6.00   | knee_20deg_mid12mm_y2mm         |    28.485 |     1.000 |   6.00 | 0.132991    | yes |      5% |
		| K20m12@6.99   | knee_20deg_mid12mm_y2mm         |    31.205 |     1.000 |   6.99 | 0.141247    | yes |      5% |
		| K20m12@8.01   | knee_20deg_mid12mm_y2mm         |    34.007 |     1.000 |   8.01 | 0.148934    | yes |      4% |
		| K20m12@9.00   | knee_20deg_mid12mm_y2mm         |    36.727 |     1.000 |   9.00 | 0.155253    | yes |      4% |
		| K20m12@9.99   | knee_20deg_mid12mm_y2mm         |    39.447 |     1.000 |   9.99 | 0.160819    | yes |      4% |
		| K20m16@0.99   | knee_20deg_mid16mm_y2mm         |    18.720 |     1.000 |   0.99 | 0.0364072   | yes |     42% |
		| K20m16@2.01   | knee_20deg_mid16mm_y2mm         |    21.522 |     1.000 |   2.01 | 0.0721861   | yes |      7% |
		| K20m16@3.00   | knee_20deg_mid16mm_y2mm         |    24.242 |     1.000 |   3.00 | 0.0945289   | yes |     12% |
		| K20m16@3.99   | knee_20deg_mid16mm_y2mm         |    26.962 |     1.000 |   3.99 | 0.110398    | yes |      9% |
		| K20m16@5.01   | knee_20deg_mid16mm_y2mm         |    29.765 |     1.000 |   5.01 | 0.123912    | yes |      7% |
		| K20m16@6.00   | knee_20deg_mid16mm_y2mm         |    32.485 |     1.000 |   6.00 | 0.134156    | yes |      6% |
		| K20m16@6.99   | knee_20deg_mid16mm_y2mm         |    35.205 |     1.000 |   6.99 | 0.142549    | yes |      5% |
		| K20m16@8.01   | knee_20deg_mid16mm_y2mm         |    38.007 |     1.000 |   8.01 | 0.150414    | yes |      5% |
		| K20m16@9.00   | knee_20deg_mid16mm_y2mm         |    40.727 |     1.000 |   9.00 | 0.156862    | yes |      4% |
		| K20m16@9.99   | knee_20deg_mid16mm_y2mm         |    43.447 |     1.000 |   9.99 | 0.162532    | yes |      4% |
		| K20m20@0.99   | knee_20deg_mid20mm_y2mm         |    22.720 |     1.000 |   0.99 | 0.0364072   | yes |     42% |
		| K20m20@2.01   | knee_20deg_mid20mm_y2mm         |    25.522 |     1.000 |   2.01 | 0.0721918   | yes |      7% |
		| K20m20@3.00   | knee_20deg_mid20mm_y2mm         |    28.242 |     1.000 |   3.00 | 0.0946041   | yes |     12% |
		| K20m20@3.99   | knee_20deg_mid20mm_y2mm         |    30.962 |     1.000 |   3.99 | 0.110636    | yes |     10% |
		| K20m20@5.01   | knee_20deg_mid20mm_y2mm         |    33.765 |     1.000 |   5.01 | 0.124398    | yes |      7% |
		| K20m20@6.00   | knee_20deg_mid20mm_y2mm         |    36.485 |     1.000 |   6.00 | 0.134844    | yes |      6% |
		| K20m20@6.99   | knee_20deg_mid20mm_y2mm         |    39.205 |     1.000 |   6.99 | 0.143378    | yes |      6% |
		| K20m20@8.01   | knee_20deg_mid20mm_y2mm         |    42.007 |     1.000 |   8.01 | 0.151387    | yes |      5% |
		| K20m20@9.00   | knee_20deg_mid20mm_y2mm         |    44.727 |     1.000 |   9.00 | 0.157928    | yes |      5% |
		| K20m20@9.99   | knee_20deg_mid20mm_y2mm         |    47.447 |     1.000 |   9.99 | 0.16367     | yes |      4% |
		| K20m28@0.99   | knee_20deg_mid28mm_y2mm         |    30.720 |     1.000 |   0.99 | 0.0364072   | yes |     42% |
		| K20m28@3.00   | knee_20deg_mid28mm_y2mm         |    36.242 |     1.000 |   3.00 | 0.0946303   | yes |     12% |
		| K20m28@5.01   | knee_20deg_mid28mm_y2mm         |    41.765 |     1.000 |   5.01 | 0.124745    | yes |      7% |
		| K20m28@6.99   | knee_20deg_mid28mm_y2mm         |    47.205 |     1.000 |   6.99 | 0.144223    | yes |      6% |
		| K20m28@9.00   | knee_20deg_mid28mm_y2mm         |    52.727 |     1.000 |   9.00 | 0.159208    | yes |      5% |
		| K20m28@11.01  | knee_20deg_mid28mm_y2mm         |    58.250 |     1.000 |  11.01 | 0.170823    | yes |      5% |
		| K20m28@12.99  | knee_20deg_mid28mm_y2mm         |    63.690 |     1.000 |  12.99 | 0.180092    | yes |      4% |
		| K20m28@15.00  | knee_20deg_mid28mm_y2mm         |    69.212 |     1.000 |  15.00 | 0.18829     | yes |      4% |
		| K20m28@17.01  | knee_20deg_mid28mm_y2mm         |    74.735 |     1.000 |  17.01 | 0.195337    | yes |      4% |
		| K20m28@18.99  | knee_20deg_mid28mm_y2mm         |    80.175 |     1.000 |  18.99 | 0.201393    | yes |      4% |
		| K20m28@21.00  | knee_20deg_mid28mm_y2mm         |    85.697 |     1.000 |  21.00 | 0.206985    | yes |      4% |
		| K20m28@23.01  | knee_20deg_mid28mm_y2mm         |    91.219 |     1.000 |  23.01 | 0.21199     | yes |      4% |
		| K20m28@24.99  | knee_20deg_mid28mm_y2mm         |    96.659 |     1.000 |  24.99 | 0.216446    | yes |      4% |
		| K20m28@27.00  | knee_20deg_mid28mm_y2mm         |   102.182 |     1.000 |  27.00 | 0.220639    | yes |      4% |
		| K20m28@29.01  | knee_20deg_mid28mm_y2mm         |   107.704 |     1.000 |  29.01 | 0.2245      | yes |      4% |
		| T25m4@0.99    | taper_25deg_mid4mm_y2mm         |     6.123 |     1.000 |   0.99 | 0.0248043   | yes |     36% |
		| T25m4@2.01    | taper_25deg_mid4mm_y2mm         |     8.310 |     1.000 |   2.01 | 0.0461947   | yes |      9% |
		| T25m4@3.00    | taper_25deg_mid4mm_y2mm         |    10.434 |     1.000 |   3.00 | 0.0588117   | yes |      7% |
		| T25m4@3.99    | taper_25deg_mid4mm_y2mm         |    12.557 |     1.000 |   3.99 | 0.0677193   | yes |     11% |
		| T25m4@5.01    | taper_25deg_mid4mm_y2mm         |    14.744 |     1.000 |   5.01 | 0.0748998   | yes |      4% |
		| T25m4@6.00    | taper_25deg_mid4mm_y2mm         |    16.867 |     1.000 |   6.00 | 0.0804635   | yes |      4% |
		| T25m4@6.99    | taper_25deg_mid4mm_y2mm         |    18.990 |     1.000 |   6.99 | 0.0851543   | yes |      4% |
		| T25m4@8.01    | taper_25deg_mid4mm_y2mm         |    21.178 |     1.000 |   8.01 | 0.0893574   | yes |      4% |
		| T25m4@9.00    | taper_25deg_mid4mm_y2mm         |    23.301 |     1.000 |   9.00 | 0.0929804   | yes |      5% |
		| T25m4@9.99    | taper_25deg_mid4mm_y2mm         |    25.424 |     1.000 |   9.99 | 0.0962925   | yes |      5% |
		| T30m4@0.99    | taper_30deg_mid4mm_y2mm         |     5.715 |     1.000 |   0.99 | 0.018425    | yes |     32% |
		| T30m4@2.01    | taper_30deg_mid4mm_y2mm         |     7.481 |     1.000 |   2.01 | 0.0325628   | yes |     10% |
		| T30m4@3.00    | taper_30deg_mid4mm_y2mm         |     9.196 |     1.000 |   3.00 | 0.041144    | yes |      7% |
		| T30m4@3.99    | taper_30deg_mid4mm_y2mm         |    10.911 |     1.000 |   3.99 | 0.0468707   | yes |     11% |
		| T30m4@5.01    | taper_30deg_mid4mm_y2mm         |    12.678 |     1.000 |   5.01 | 0.0515619   | yes |      9% |
		| T30m4@6.00    | taper_30deg_mid4mm_y2mm         |    14.392 |     1.000 |   6.00 | 0.0551512   | yes |      5% |
		| T30m4@6.99    | taper_30deg_mid4mm_y2mm         |    16.107 |     1.000 |   6.99 | 0.0581635   | yes |      4% |
		| T30m4@8.01    | taper_30deg_mid4mm_y2mm         |    17.874 |     1.000 |   8.01 | 0.060891    | yes |      4% |
		| T30m4@9.00    | taper_30deg_mid4mm_y2mm         |    19.588 |     1.000 |   9.00 | 0.0632463   | yes |      4% |
		| T30m4@9.99    | taper_30deg_mid4mm_y2mm         |    21.303 |     1.000 |   9.99 | 0.0654012   | yes |      4% |
		| T30m104@0.99  | taper_30deg_mid104mm_y2mm       |   105.715 |     1.000 |   0.99 | 0.0185753   | yes |     33% |
		| T30m104@2.01  | taper_30deg_mid104mm_y2mm       |   107.481 |     1.000 |   2.01 | 0.0339993   | yes |      8% |
		| T30m104@3.00  | taper_30deg_mid104mm_y2mm       |   109.196 |     1.000 |   3.00 | 0.0440657   | yes |     10% |
		| T30m104@3.99  | taper_30deg_mid104mm_y2mm       |   110.911 |     1.000 |   3.99 | 0.0509912   | yes |     14% |
		| T30m104@5.01  | taper_30deg_mid104mm_y2mm       |   112.678 |     1.000 |   5.01 | 0.0571176   | yes |     10% |
		| T30m104@6.00  | taper_30deg_mid104mm_y2mm       |   114.392 |     1.000 |   6.00 | 0.0618676   | yes |     10% |
		| T30m104@6.99  | taper_30deg_mid104mm_y2mm       |   116.107 |     1.000 |   6.99 | 0.0656865   | yes |     10% |
		| T30m104@8.01  | taper_30deg_mid104mm_y2mm       |   117.874 |     1.000 |   8.01 | 0.0693919   | yes |      7% |
		| T30m104@9.00  | taper_30deg_mid104mm_y2mm       |   119.588 |     1.000 |   9.00 | 0.0724912   | yes |     10% |
		| T30m104@9.99  | taper_30deg_mid104mm_y2mm       |   121.303 |     1.000 |   9.99 | 0.0751349   | yes |      9% |
		| T30m104@19.50 | taper_30deg_mid104mm_y2mm       |   137.775 |     1.000 |  19.50 | 0.0928779   | yes |      5% |
		| T30m104@29.49 | taper_30deg_mid104mm_y2mm       |   155.078 |     1.000 |  29.49 | 0.103441    | yes |      6% |
		| Tube16@11.25  | tube_16mm_bore_y2mm             |     4.994 |     1.000 |  11.25 | 0.0133015   | yes |     11% |
		| Tube16@11.76  | tube_16mm_bore_y2mm             |     4.278 |     1.000 |  11.76 | 0.0176459   | yes |      4% |
		| Tube16@12.24  | tube_16mm_bore_y2mm             |     3.403 |     1.000 |  12.24 | 0.0251798   | yes |      8% |
		| Tube16@12.75  | tube_16mm_bore_y2mm             |     1.984 |     1.000 |  12.75 | 0.0477991   | yes |     11% |
		| Tube16L@12.24 | tube_16mm_bore_y2mm             |    -3.403 |     1.000 |  12.24 | 0.0251775   | yes |      8% |
		| Arc5@3.84     | arc_wedge_r5mm_y2mm             |    11.798 |     1.000 |   3.84 | 0.0164748   | yes |     37% |
		| Arc5@4.32     | arc_wedge_r5mm_y2mm             |    12.483 |     1.000 |   4.32 | 0.0234408   | yes |     28% |
		| Arc5@4.53     | arc_wedge_r5mm_y2mm             |    12.884 |     1.000 |   4.53 | 0.0287993   | yes |     29% |
		| Arc5@4.71     | arc_wedge_r5mm_y2mm             |    13.322 |     1.000 |   4.71 | 0.0363139   | yes |     27% |
		| Arc5@4.83     | arc_wedge_r5mm_y2mm             |    13.707 |     1.000 |   4.83 | 0.0450198   | yes |     30% |
		| Arc5@4.92     | arc_wedge_r5mm_y2mm             |    14.109 |     1.000 |   4.92 | 0.0573801   | yes |     33% |
		| Arc10@7.65    | arc_wedge_r10mm_y2mm            |    13.560 |     1.000 |   7.65 | 0.0217606   | yes |     32% |
		| Arc10@8.67    | arc_wedge_r10mm_y2mm            |    15.017 |     1.000 |   8.67 | 0.033104    | yes |     27% |
		| Arc10@9.06    | arc_wedge_r10mm_y2mm            |    15.767 |     1.000 |   9.06 | 0.0411768   | yes |     27% |
		| Arc10@9.39    | arc_wedge_r10mm_y2mm            |    16.561 |     1.000 |   9.39 | 0.0525883   | yes |     22% |
		| Arc10@9.66    | arc_wedge_r10mm_y2mm            |    17.415 |     1.000 |   9.66 | 0.0695718   | yes |     18% |
		| Arc10@9.84    | arc_wedge_r10mm_y2mm            |    18.218 |     1.000 |   9.84 | 0.093784    | yes |     18% |
		| Arc15@11.49   | arc_wedge_r15mm_y2mm            |    15.357 |     1.000 |  11.49 | 0.0250366   | yes |     30% |
		| Arc15@12.99   | arc_wedge_r15mm_y2mm            |    17.499 |     1.000 |  12.99 | 0.0387159   | yes |     21% |
		| Arc15@13.59   | arc_wedge_r15mm_y2mm            |    18.651 |     1.000 |  13.59 | 0.0493669   | yes |     18% |
		| Arc15@14.10   | arc_wedge_r15mm_y2mm            |    19.882 |     1.000 |  14.10 | 0.0650657   | yes |     19% |
		| Arc15@14.49   | arc_wedge_r15mm_y2mm            |    21.122 |     1.000 |  14.49 | 0.0875308   | yes |     12% |
		| Arc15@14.76   | arc_wedge_r15mm_y2mm            |    22.327 |     1.000 |  14.76 | 0.121992    | yes |     23% |
		| Arc20@15.33   | arc_wedge_r20mm_y2mm            |    17.155 |     1.000 |  15.33 | 0.0274126   | yes |     24% |
		| Arc20@17.31   | arc_wedge_r20mm_y2mm            |    19.982 |     1.000 |  17.31 | 0.0430656   | yes |     19% |
		| Arc20@18.12   | arc_wedge_r20mm_y2mm            |    21.534 |     1.000 |  18.12 | 0.0557601   | yes |     17% |
		| Arc20@18.78   | arc_wedge_r20mm_y2mm            |    23.122 |     1.000 |  18.78 | 0.0737691   | yes |     17% |
		| Arc20@19.32   | arc_wedge_r20mm_y2mm            |    24.829 |     1.000 |  19.32 | 0.102804    | yes |     16% |
		| Arc20@19.68   | arc_wedge_r20mm_y2mm            |    26.437 |     1.000 |  19.68 | 0.146208    | yes |     17% |
		| Arc30@22.98   | arc_wedge_r30mm_y2mm            |    20.715 |     1.000 |  22.98 | 0.0307907   | yes |     20% |
		| Arc30@25.98   | arc_wedge_r30mm_y2mm            |    24.999 |     1.000 |  25.98 | 0.0499971   | yes |     17% |
		| Arc30@27.18   | arc_wedge_r30mm_y2mm            |    27.302 |     1.000 |  27.18 | 0.0655657   | yes |     13% |
		| Arc30@28.20   | arc_wedge_r30mm_y2mm            |    29.765 |     1.000 |  28.20 | 0.089489    | yes |     13% |
		| Arc30@28.98   | arc_wedge_r30mm_y2mm            |    32.244 |     1.000 |  28.98 | 0.126268    | yes |     10% |
		| Arc30@29.52   | arc_wedge_r30mm_y2mm            |    34.655 |     1.000 |  29.52 | 0.186013    | yes |      7% |

Scenario: Accuracy against the 2D sections of the extruded parts
	Then the error against the 2D section reference is at most 9%

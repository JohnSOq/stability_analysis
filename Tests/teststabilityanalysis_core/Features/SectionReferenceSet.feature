Feature: SectionReferenceSet

The extruded test parts against 2D sections of themselves. Each of these parts is a profile in xz pushed 2mm
along y, so a plane-stress section is the part rather than an approximation of it, and it has none of the 3D FE's
mesh in it - on a free finger the FE values wiggle by up to 8% from one height to the next as the edge climbs
across the element columns, where the section and the model are flat.

	A, B, C, D       the extruded fingers at 15, 20 and 30 degrees, as in FeReferenceSet: a single finger, two
	                 fingers off one stem (L the left one), two stacked (u the upper one), a finger running into a wall
	A20t1, A20t4     the 20 degree single finger 1 and 4mm thick instead of 2
	W20              a wall leaning at 20 degrees, 2mm thick, standing on the plate
	name@z           after the @, the point's build height: every 0.5mm along each overhanging edge

A section is the part up to the top layer, fixed on the plate, linear elastic in plane stress on 0.01mm cells. A
sheet SolidMeltPoolDepths (0.1mm) deep shrinks by totalShrinkage (0.013) along x over the whole top layer, and,
as the model assumes, a melt pool PowderMeltPoolDepth (0.3mm) deep hangs under every down-facing surface, so the
free edge is 0.3mm thick. The reference is the vertical displacement at the top layer's overhanging edge, where
the model's cantilever ends; it moves by at most 1.5% from 0.02 to 0.01mm cells. The profiles are the ones the
slice files were made from, and agree with them exactly. StandaloneTools/SectionReferenceTool computes the
references - --feature rewrites this table, every row keeping its limit - and checks the profiles against the
slice files.

The scenario fits the single scale that best maps computed onto reference, and holds every point to its own
"max off" at that scale, set as in FeReferenceSet: 1.1 times the point's deviation plus 3 points, so a point over
its limit is one a change has made worse. The overall error is held to a ceiling set the same way.

Background:
	Given the measurement points
		| name       | component                     |         x |         y |      z | reference   | fit | max off |
		| A15@3.24   | A_finger_15deg_y2mm           |     4.896 |     1.000 |   3.24 | 0.024343    | yes |     40% |
		| A15@3.75   | A_finger_15deg_y2mm           |     6.799 |     1.000 |   3.75 | 0.0650946   | yes |      4% |
		| A15@4.26   | A_finger_15deg_y2mm           |     8.702 |     1.000 |   4.26 | 0.0943675   | yes |     12% |
		| A15@4.74   | A_finger_15deg_y2mm           |    10.494 |     1.000 |   4.74 | 0.11596     | yes |      5% |
		| A15@5.25   | A_finger_15deg_y2mm           |    12.397 |     1.000 |   5.25 | 0.111658    | yes |     10% |
		| A15@5.76   | A_finger_15deg_y2mm           |    14.300 |     1.000 |   5.76 | 0.111277    | yes |      4% |
		| A15@6.24   | A_finger_15deg_y2mm           |    16.092 |     1.000 |   6.24 | 0.111254    | yes |      4% |
		| A15@6.75   | A_finger_15deg_y2mm           |    17.995 |     1.000 |   6.75 | 0.111729    | yes |      5% |
		| B15@3.24   | B_double_finger_15deg_y2mm    |     2.896 |     1.000 |   3.24 | 0.0243399   | yes |     42% |
		| B15@3.75   | B_double_finger_15deg_y2mm    |     4.799 |     1.000 |   3.75 | 0.0650663   | yes |      8% |
		| B15@4.26   | B_double_finger_15deg_y2mm    |     6.702 |     1.000 |   4.26 | 0.0943118   | yes |     19% |
		| B15@4.74   | B_double_finger_15deg_y2mm    |     8.494 |     1.000 |   4.74 | 0.11593     | yes |      5% |
		| B15@5.25   | B_double_finger_15deg_y2mm    |    10.397 |     1.000 |   5.25 | 0.111604    | yes |     10% |
		| B15@5.76   | B_double_finger_15deg_y2mm    |    12.300 |     1.000 |   5.76 | 0.111278    | yes |      4% |
		| B15@6.24   | B_double_finger_15deg_y2mm    |    14.092 |     1.000 |   6.24 | 0.111254    | yes |      4% |
		| B15@6.75   | B_double_finger_15deg_y2mm    |    15.995 |     1.000 |   6.75 | 0.111729    | yes |      5% |
		| B15L@4.26  | B_double_finger_15deg_y2mm    |    -6.702 |     1.000 |   4.26 | 0.0943118   | yes |     19% |
		| B15L@5.25  | B_double_finger_15deg_y2mm    |   -10.397 |     1.000 |   5.25 | 0.111604    | yes |     10% |
		| B15L@6.24  | B_double_finger_15deg_y2mm    |   -14.092 |     1.000 |   6.24 | 0.111254    | yes |      4% |
		| C15@3.24   | C_stacked_fingers_15deg_y2mm  |     4.896 |     1.000 |   3.24 | 0.024343    | yes |     40% |
		| C15@3.75   | C_stacked_fingers_15deg_y2mm  |     6.799 |     1.000 |   3.75 | 0.0650946   | yes |      4% |
		| C15@4.26   | C_stacked_fingers_15deg_y2mm  |     8.702 |     1.000 |   4.26 | 0.0943675   | yes |     12% |
		| C15@4.74   | C_stacked_fingers_15deg_y2mm  |    10.494 |     1.000 |   4.74 | 0.11596     | yes |      5% |
		| C15@5.25   | C_stacked_fingers_15deg_y2mm  |    12.397 |     1.000 |   5.25 | 0.121354    | yes |     18% |
		| C15@5.76   | C_stacked_fingers_15deg_y2mm  |    14.300 |     1.000 |   5.76 | 0.11547     | yes |      8% |
		| C15@6.24   | C_stacked_fingers_15deg_y2mm  |    16.092 |     1.000 |   6.24 | 0.112906    | yes |      6% |
		| C15@6.75   | C_stacked_fingers_15deg_y2mm  |    17.995 |     1.000 |   6.75 | 0.111846    | yes |      5% |
		| C15u@7.26  | C_stacked_fingers_15deg_y2mm  |     4.970 |     1.000 |   7.26 | 0.0255015   | yes |      4% |
		| C15u@7.74  | C_stacked_fingers_15deg_y2mm  |     6.762 |     1.000 |   7.74 | 0.0643495   | yes |      6% |
		| C15u@8.25  | C_stacked_fingers_15deg_y2mm  |     8.665 |     1.000 |   8.25 | 0.0942199   | yes |      5% |
		| C15u@8.76  | C_stacked_fingers_15deg_y2mm  |    10.568 |     1.000 |   8.76 | 0.117286    | yes |      9% |
		| C15u@9.24  | C_stacked_fingers_15deg_y2mm  |    12.360 |     1.000 |   9.24 | 0.111459    | yes |      4% |
		| C15u@9.75  | C_stacked_fingers_15deg_y2mm  |    14.263 |     1.000 |   9.75 | 0.111166    | yes |      4% |
		| C15u@10.26 | C_stacked_fingers_15deg_y2mm  |    16.166 |     1.000 |  10.26 | 0.111604    | yes |     10% |
		| C15u@10.74 | C_stacked_fingers_15deg_y2mm  |    17.958 |     1.000 |  10.74 | 0.111521    | yes |      5% |
		| D15@3.24   | D_finger_into_wall_15deg_y2mm |     4.896 |     1.000 |   3.24 | 0.024343    | yes |     40% |
		| D15@3.75   | D_finger_into_wall_15deg_y2mm |     6.799 |     1.000 |   3.75 | 0.0650946   | yes |      4% |
		| D15@4.26   | D_finger_into_wall_15deg_y2mm |     8.702 |     1.000 |   4.26 | 0.0943675   | yes |     12% |
		| D15@4.74   | D_finger_into_wall_15deg_y2mm |    10.494 |     1.000 |   4.74 | 0.11596     | yes |      5% |
		| D15@5.25   | D_finger_into_wall_15deg_y2mm |    12.397 |     1.000 |   5.25 | 0.111658    | yes |     10% |
		| D15@5.76   | D_finger_into_wall_15deg_y2mm |    14.300 |     1.000 |   5.76 | 0.111277    | yes |      4% |
		| D15@6.24   | D_finger_into_wall_15deg_y2mm |    16.092 |     1.000 |   6.24 | 0.111254    | yes |      4% |
		| D15@6.75   | D_finger_into_wall_15deg_y2mm |    17.995 |     1.000 |   6.75 | 0.111729    | yes |      5% |
		| A20@3.24   | A_finger_20deg_y2mm           |     4.659 |     1.000 |   3.24 | 0.0164524   | yes |     35% |
		| A20@3.75   | A_finger_20deg_y2mm           |     6.061 |     1.000 |   3.75 | 0.0397113   | yes |      5% |
		| A20@4.26   | A_finger_20deg_y2mm           |     7.462 |     1.000 |   4.26 | 0.0557968   | yes |     13% |
		| A20@4.74   | A_finger_20deg_y2mm           |     8.781 |     1.000 |   4.74 | 0.0676855   | yes |     10% |
		| A20@5.25   | A_finger_20deg_y2mm           |    10.182 |     1.000 |   5.25 | 0.0612677   | yes |      7% |
		| A20@5.76   | A_finger_20deg_y2mm           |    11.583 |     1.000 |   5.76 | 0.0610487   | yes |      6% |
		| A20@6.24   | A_finger_20deg_y2mm           |    12.902 |     1.000 |   6.24 | 0.0611454   | yes |      7% |
		| A20@6.75   | A_finger_20deg_y2mm           |    14.303 |     1.000 |   6.75 | 0.0610571   | yes |      6% |
		| A20@7.26   | A_finger_20deg_y2mm           |    15.704 |     1.000 |   7.26 | 0.060937    | yes |      6% |
		| A20@7.74   | A_finger_20deg_y2mm           |    17.023 |     1.000 |   7.74 | 0.061057    | yes |      6% |
		| B20@3.24   | B_double_finger_20deg_y2mm    |     2.659 |     1.000 |   3.24 | 0.0164497   | yes |     37% |
		| B20@3.75   | B_double_finger_20deg_y2mm    |     4.061 |     1.000 |   3.75 | 0.0396894   | yes |      6% |
		| B20@4.26   | B_double_finger_20deg_y2mm    |     5.462 |     1.000 |   4.26 | 0.0557615   | yes |     20% |
		| B20@4.74   | B_double_finger_20deg_y2mm    |     6.781 |     1.000 |   4.74 | 0.0676791   | yes |     17% |
		| B20@5.25   | B_double_finger_20deg_y2mm    |     8.182 |     1.000 |   5.25 | 0.0612176   | yes |      7% |
		| B20@5.76   | B_double_finger_20deg_y2mm    |     9.583 |     1.000 |   5.76 | 0.0610486   | yes |      6% |
		| B20@6.24   | B_double_finger_20deg_y2mm    |    10.902 |     1.000 |   6.24 | 0.0611456   | yes |      7% |
		| B20@6.75   | B_double_finger_20deg_y2mm    |    12.303 |     1.000 |   6.75 | 0.0610571   | yes |      6% |
		| B20@7.26   | B_double_finger_20deg_y2mm    |    13.704 |     1.000 |   7.26 | 0.060937    | yes |      6% |
		| B20@7.74   | B_double_finger_20deg_y2mm    |    15.023 |     1.000 |   7.74 | 0.061057    | yes |      6% |
		| B20L@4.26  | B_double_finger_20deg_y2mm    |    -5.462 |     1.000 |   4.26 | 0.0557615   | yes |     20% |
		| B20L@5.76  | B_double_finger_20deg_y2mm    |    -9.583 |     1.000 |   5.76 | 0.0610486   | yes |      6% |
		| B20L@7.26  | B_double_finger_20deg_y2mm    |   -13.704 |     1.000 |   7.26 | 0.060937    | yes |      6% |
		| C20@3.24   | C_stacked_fingers_20deg_y2mm  |     4.659 |     1.000 |   3.24 | 0.0164524   | yes |     35% |
		| C20@3.75   | C_stacked_fingers_20deg_y2mm  |     6.061 |     1.000 |   3.75 | 0.0397113   | yes |      5% |
		| C20@4.26   | C_stacked_fingers_20deg_y2mm  |     7.462 |     1.000 |   4.26 | 0.0557968   | yes |     13% |
		| C20@4.74   | C_stacked_fingers_20deg_y2mm  |     8.781 |     1.000 |   4.74 | 0.0676855   | yes |     10% |
		| C20@5.25   | C_stacked_fingers_20deg_y2mm  |    10.182 |     1.000 |   5.25 | 0.068695    | yes |     18% |
		| C20@5.76   | C_stacked_fingers_20deg_y2mm  |    11.583 |     1.000 |   5.76 | 0.0641818   | yes |     12% |
		| C20@6.24   | C_stacked_fingers_20deg_y2mm  |    12.902 |     1.000 |   6.24 | 0.0623607   | yes |      9% |
		| C20@6.75   | C_stacked_fingers_20deg_y2mm  |    14.303 |     1.000 |   6.75 | 0.0611152   | yes |      6% |
		| C20@7.26   | C_stacked_fingers_20deg_y2mm  |    15.704 |     1.000 |   7.26 | 0.0602964   | yes |      5% |
		| C20@7.74   | C_stacked_fingers_20deg_y2mm  |    17.023 |     1.000 |   7.74 | 0.0603771   | yes |      5% |
		| C20u@7.26  | C_stacked_fingers_20deg_y2mm  |     4.714 |     1.000 |   7.26 | 0.0170955   | yes |      5% |
		| C20u@7.74  | C_stacked_fingers_20deg_y2mm  |     6.033 |     1.000 |   7.74 | 0.039152    | yes |      5% |
		| C20u@8.25  | C_stacked_fingers_20deg_y2mm  |     7.434 |     1.000 |   8.25 | 0.0552571   | yes |      9% |
		| C20u@8.76  | C_stacked_fingers_20deg_y2mm  |     8.836 |     1.000 |   8.76 | 0.068431    | yes |      6% |
		| C20u@9.24  | C_stacked_fingers_20deg_y2mm  |    10.154 |     1.000 |   9.24 | 0.0610634   | yes |      6% |
		| C20u@9.75  | C_stacked_fingers_20deg_y2mm  |    11.556 |     1.000 |   9.75 | 0.0614003   | yes |      7% |
		| C20u@10.26 | C_stacked_fingers_20deg_y2mm  |    12.957 |     1.000 |  10.26 | 0.0613844   | yes |      7% |
		| C20u@10.74 | C_stacked_fingers_20deg_y2mm  |    14.276 |     1.000 |  10.74 | 0.061408    | yes |      8% |
		| C20u@11.25 | C_stacked_fingers_20deg_y2mm  |    15.677 |     1.000 |  11.25 | 0.0613847   | yes |      7% |
		| C20u@11.76 | C_stacked_fingers_20deg_y2mm  |    17.078 |     1.000 |  11.76 | 0.0613441   | yes |      7% |
		| D20@3.24   | D_finger_into_wall_20deg_y2mm |     4.659 |     1.000 |   3.24 | 0.0164524   | yes |     35% |
		| D20@3.75   | D_finger_into_wall_20deg_y2mm |     6.061 |     1.000 |   3.75 | 0.0397113   | yes |      5% |
		| D20@4.26   | D_finger_into_wall_20deg_y2mm |     7.462 |     1.000 |   4.26 | 0.0557968   | yes |     13% |
		| D20@4.74   | D_finger_into_wall_20deg_y2mm |     8.781 |     1.000 |   4.74 | 0.0676855   | yes |     10% |
		| D20@5.25   | D_finger_into_wall_20deg_y2mm |    10.182 |     1.000 |   5.25 | 0.0612677   | yes |      7% |
		| D20@5.76   | D_finger_into_wall_20deg_y2mm |    11.583 |     1.000 |   5.76 | 0.0610487   | yes |      6% |
		| D20@6.24   | D_finger_into_wall_20deg_y2mm |    12.902 |     1.000 |   6.24 | 0.0611454   | yes |      7% |
		| D20@6.75   | D_finger_into_wall_20deg_y2mm |    14.303 |     1.000 |   6.75 | 0.0610571   | yes |      6% |
		| D20@7.26   | D_finger_into_wall_20deg_y2mm |    15.704 |     1.000 |   7.26 | 0.060937    | yes |      6% |
		| D20@7.74   | D_finger_into_wall_20deg_y2mm |    17.023 |     1.000 |   7.74 | 0.061057    | yes |      6% |
		| A30@3.24   | A_finger_30deg_y2mm           |     4.416 |     1.000 |   3.24 | 0.0103099   | yes |     53% |
		| A30@3.75   | A_finger_30deg_y2mm           |     5.299 |     1.000 |   3.75 | 0.020394    | yes |      5% |
		| A30@4.26   | A_finger_30deg_y2mm           |     6.182 |     1.000 |   4.26 | 0.0269547   | yes |      4% |
		| A30@4.74   | A_finger_30deg_y2mm           |     7.014 |     1.000 |   4.74 | 0.0316691   | yes |      4% |
		| A30@5.25   | A_finger_30deg_y2mm           |     7.897 |     1.000 |   5.25 | 0.0255566   | yes |     11% |
		| A30@5.76   | A_finger_30deg_y2mm           |     8.780 |     1.000 |   5.76 | 0.0252446   | yes |      9% |
		| A30@6.24   | A_finger_30deg_y2mm           |     9.612 |     1.000 |   6.24 | 0.0252288   | yes |      9% |
		| A30@6.75   | A_finger_30deg_y2mm           |    10.495 |     1.000 |   6.75 | 0.0254624   | yes |     10% |
		| A30@7.26   | A_finger_30deg_y2mm           |    11.379 |     1.000 |   7.26 | 0.0253447   | yes |     10% |
		| A30@7.74   | A_finger_30deg_y2mm           |    12.210 |     1.000 |   7.74 | 0.0252698   | yes |     10% |
		| A30@8.25   | A_finger_30deg_y2mm           |    13.093 |     1.000 |   8.25 | 0.0251721   | yes |      9% |
		| A30@8.76   | A_finger_30deg_y2mm           |    13.977 |     1.000 |   8.76 | 0.0254266   | yes |     10% |
		| A30@9.24   | A_finger_30deg_y2mm           |    14.808 |     1.000 |   9.24 | 0.0253524   | yes |     10% |
		| A30@9.75   | A_finger_30deg_y2mm           |    15.691 |     1.000 |   9.75 | 0.0252613   | yes |      9% |
		| A30@10.26  | A_finger_30deg_y2mm           |    16.575 |     1.000 |  10.26 | 0.0251609   | yes |      9% |
		| A30@10.74  | A_finger_30deg_y2mm           |    17.406 |     1.000 |  10.74 | 0.0254624   | yes |     10% |
		| A30@11.25  | A_finger_30deg_y2mm           |    18.289 |     1.000 |  11.25 | 0.0253289   | yes |     10% |
		| B30@3.24   | B_double_finger_30deg_y2mm    |     2.416 |     1.000 |   3.24 | 0.0103078   | yes |     54% |
		| B30@3.75   | B_double_finger_30deg_y2mm    |     3.299 |     1.000 |   3.75 | 0.0203804   | yes |      4% |
		| B30@4.26   | B_double_finger_30deg_y2mm    |     4.182 |     1.000 |   4.26 | 0.0269406   | yes |      9% |
		| B30@4.74   | B_double_finger_30deg_y2mm    |     5.014 |     1.000 |   4.74 | 0.0316868   | yes |      9% |
		| B30@5.25   | B_double_finger_30deg_y2mm    |     5.897 |     1.000 |   5.25 | 0.0255229   | yes |     11% |
		| B30@5.76   | B_double_finger_30deg_y2mm    |     6.780 |     1.000 |   5.76 | 0.0252424   | yes |      9% |
		| B30@6.24   | B_double_finger_30deg_y2mm    |     7.612 |     1.000 |   6.24 | 0.0252291   | yes |      9% |
		| B30@6.75   | B_double_finger_30deg_y2mm    |     8.495 |     1.000 |   6.75 | 0.0254625   | yes |     10% |
		| B30@7.26   | B_double_finger_30deg_y2mm    |     9.379 |     1.000 |   7.26 | 0.0253447   | yes |     10% |
		| B30@7.74   | B_double_finger_30deg_y2mm    |    10.210 |     1.000 |   7.74 | 0.0252698   | yes |     10% |
		| B30@8.25   | B_double_finger_30deg_y2mm    |    11.093 |     1.000 |   8.25 | 0.0251721   | yes |      9% |
		| B30@8.76   | B_double_finger_30deg_y2mm    |    11.977 |     1.000 |   8.76 | 0.0254266   | yes |     10% |
		| B30@9.24   | B_double_finger_30deg_y2mm    |    12.808 |     1.000 |   9.24 | 0.0253524   | yes |     10% |
		| B30@9.75   | B_double_finger_30deg_y2mm    |    13.691 |     1.000 |   9.75 | 0.0252613   | yes |      9% |
		| B30@10.26  | B_double_finger_30deg_y2mm    |    14.575 |     1.000 |  10.26 | 0.0251609   | yes |      9% |
		| B30@10.74  | B_double_finger_30deg_y2mm    |    15.406 |     1.000 |  10.74 | 0.0254624   | yes |     10% |
		| B30@11.25  | B_double_finger_30deg_y2mm    |    16.289 |     1.000 |  11.25 | 0.0253289   | yes |     10% |
		| B30L@4.26  | B_double_finger_30deg_y2mm    |    -4.182 |     1.000 |   4.26 | 0.0269406   | yes |      9% |
		| B30L@7.26  | B_double_finger_30deg_y2mm    |    -9.379 |     1.000 |   7.26 | 0.0253447   | yes |     10% |
		| B30L@10.74 | B_double_finger_30deg_y2mm    |   -15.406 |     1.000 |  10.74 | 0.0254624   | yes |     10% |
		| C30@3.24   | C_stacked_fingers_30deg_y2mm  |     4.416 |     1.000 |   3.24 | 0.0103099   | yes |     53% |
		| C30@3.75   | C_stacked_fingers_30deg_y2mm  |     5.299 |     1.000 |   3.75 | 0.020394    | yes |      5% |
		| C30@4.26   | C_stacked_fingers_30deg_y2mm  |     6.182 |     1.000 |   4.26 | 0.0269547   | yes |      4% |
		| C30@4.74   | C_stacked_fingers_30deg_y2mm  |     7.014 |     1.000 |   4.74 | 0.0316691   | yes |      4% |
		| C30@5.25   | C_stacked_fingers_30deg_y2mm  |     7.897 |     1.000 |   5.25 | 0.0306859   | yes |     28% |
		| C30@5.76   | C_stacked_fingers_30deg_y2mm  |     8.780 |     1.000 |   5.76 | 0.0273174   | yes |     17% |
		| C30@6.24   | C_stacked_fingers_30deg_y2mm  |     9.612 |     1.000 |   6.24 | 0.0260131   | yes |     13% |
		| C30@6.75   | C_stacked_fingers_30deg_y2mm  |    10.495 |     1.000 |   6.75 | 0.0254684   | yes |     10% |
		| C30@7.26   | C_stacked_fingers_30deg_y2mm  |    11.379 |     1.000 |   7.26 | 0.0248884   | yes |      8% |
		| C30@7.74   | C_stacked_fingers_30deg_y2mm  |    12.210 |     1.000 |   7.74 | 0.0247961   | yes |      8% |
		| C30@8.25   | C_stacked_fingers_30deg_y2mm  |    13.093 |     1.000 |   8.25 | 0.0247361   | yes |      7% |
		| C30@8.76   | C_stacked_fingers_30deg_y2mm  |    13.977 |     1.000 |   8.76 | 0.0250676   | yes |      9% |
		| C30@9.24   | C_stacked_fingers_30deg_y2mm  |    14.808 |     1.000 |   9.24 | 0.0253571   | yes |     10% |
		| C30@9.75   | C_stacked_fingers_30deg_y2mm  |    15.691 |     1.000 |   9.75 | 0.025262    | yes |      9% |
		| C30@10.26  | C_stacked_fingers_30deg_y2mm  |    16.575 |     1.000 |  10.26 | 0.0251609   | yes |      9% |
		| C30@10.74  | C_stacked_fingers_30deg_y2mm  |    17.406 |     1.000 |  10.74 | 0.0254624   | yes |     10% |
		| C30@11.25  | C_stacked_fingers_30deg_y2mm  |    18.289 |     1.000 |  11.25 | 0.0253289   | yes |     10% |
		| C30u@7.26  | C_stacked_fingers_30deg_y2mm  |     4.450 |     1.000 |   7.26 | 0.0104888   | yes |     41% |
		| C30u@7.74  | C_stacked_fingers_30deg_y2mm  |     5.282 |     1.000 |   7.74 | 0.0201132   | yes |      4% |
		| C30u@8.25  | C_stacked_fingers_30deg_y2mm  |     6.165 |     1.000 |   8.25 | 0.027079    | yes |     10% |
		| C30u@8.76  | C_stacked_fingers_30deg_y2mm  |     7.048 |     1.000 |   8.76 | 0.032084    | yes |      9% |
		| C30u@9.24  | C_stacked_fingers_30deg_y2mm  |     7.880 |     1.000 |   9.24 | 0.025435    | yes |     10% |
		| C30u@9.75  | C_stacked_fingers_30deg_y2mm  |     8.763 |     1.000 |   9.75 | 0.0251496   | yes |      9% |
		| C30u@10.26 | C_stacked_fingers_30deg_y2mm  |     9.646 |     1.000 |  10.26 | 0.0254374   | yes |     10% |
		| C30u@10.74 | C_stacked_fingers_30deg_y2mm  |    10.478 |     1.000 |  10.74 | 0.0253558   | yes |     10% |
		| C30u@11.25 | C_stacked_fingers_30deg_y2mm  |    11.361 |     1.000 |  11.25 | 0.0252627   | yes |     10% |
		| C30u@11.76 | C_stacked_fingers_30deg_y2mm  |    12.245 |     1.000 |  11.76 | 0.0251609   | yes |      9% |
		| C30u@12.24 | C_stacked_fingers_30deg_y2mm  |    13.076 |     1.000 |  12.24 | 0.0254624   | yes |     10% |
		| C30u@12.75 | C_stacked_fingers_30deg_y2mm  |    13.959 |     1.000 |  12.75 | 0.0253289   | yes |     10% |
		| C30u@13.26 | C_stacked_fingers_30deg_y2mm  |    14.843 |     1.000 |  13.26 | 0.0252037   | yes |      9% |
		| C30u@13.74 | C_stacked_fingers_30deg_y2mm  |    15.674 |     1.000 |  13.74 | 0.0251609   | yes |      9% |
		| C30u@14.25 | C_stacked_fingers_30deg_y2mm  |    16.557 |     1.000 |  14.25 | 0.0253646   | yes |     10% |
		| C30u@14.76 | C_stacked_fingers_30deg_y2mm  |    17.441 |     1.000 |  14.76 | 0.0252691   | yes |     10% |
		| C30u@15.24 | C_stacked_fingers_30deg_y2mm  |    18.272 |     1.000 |  15.24 | 0.0252259   | yes |      9% |
		| D30@3.24   | D_finger_into_wall_30deg_y2mm |     4.416 |     1.000 |   3.24 | 0.0103099   | yes |     53% |
		| D30@3.75   | D_finger_into_wall_30deg_y2mm |     5.299 |     1.000 |   3.75 | 0.020394    | yes |      5% |
		| D30@4.26   | D_finger_into_wall_30deg_y2mm |     6.182 |     1.000 |   4.26 | 0.0269547   | yes |      4% |
		| D30@4.74   | D_finger_into_wall_30deg_y2mm |     7.014 |     1.000 |   4.74 | 0.0316691   | yes |      4% |
		| D30@5.25   | D_finger_into_wall_30deg_y2mm |     7.897 |     1.000 |   5.25 | 0.0255566   | yes |     11% |
		| D30@5.76   | D_finger_into_wall_30deg_y2mm |     8.780 |     1.000 |   5.76 | 0.0252446   | yes |      9% |
		| D30@6.24   | D_finger_into_wall_30deg_y2mm |     9.612 |     1.000 |   6.24 | 0.0252288   | yes |      9% |
		| D30@6.75   | D_finger_into_wall_30deg_y2mm |    10.495 |     1.000 |   6.75 | 0.0254624   | yes |     10% |
		| D30@7.26   | D_finger_into_wall_30deg_y2mm |    11.379 |     1.000 |   7.26 | 0.0253447   | yes |     10% |
		| D30@7.74   | D_finger_into_wall_30deg_y2mm |    12.210 |     1.000 |   7.74 | 0.0252698   | yes |     10% |
		| D30@8.25   | D_finger_into_wall_30deg_y2mm |    13.093 |     1.000 |   8.25 | 0.0251721   | yes |      9% |
		| D30@8.76   | D_finger_into_wall_30deg_y2mm |    13.977 |     1.000 |   8.76 | 0.0254266   | yes |     10% |
		| D30@9.24   | D_finger_into_wall_30deg_y2mm |    14.808 |     1.000 |   9.24 | 0.0253524   | yes |     10% |
		| D30@9.75   | D_finger_into_wall_30deg_y2mm |    15.691 |     1.000 |   9.75 | 0.0252613   | yes |      9% |
		| D30@10.26  | D_finger_into_wall_30deg_y2mm |    16.575 |     1.000 |  10.26 | 0.0251609   | yes |      9% |
		| D30@10.74  | D_finger_into_wall_30deg_y2mm |    17.406 |     1.000 |  10.74 | 0.0254624   | yes |     10% |
		| D30@11.25  | D_finger_into_wall_30deg_y2mm |    18.289 |     1.000 |  11.25 | 0.0253289   | yes |     10% |
		| A20t1@3.24 | A_finger_20deg_1mm_y2mm       |     4.659 |     1.000 |   3.24 | 0.0164524   | yes |     35% |
		| A20t1@3.75 | A_finger_20deg_1mm_y2mm       |     6.061 |     1.000 |   3.75 | 0.0397113   | yes |      5% |
		| A20t1@4.26 | A_finger_20deg_1mm_y2mm       |     7.462 |     1.000 |   4.26 | 0.035592    | yes |      4% |
		| A20t1@4.74 | A_finger_20deg_1mm_y2mm       |     8.781 |     1.000 |   4.74 | 0.035622    | yes |      5% |
		| A20t1@5.25 | A_finger_20deg_1mm_y2mm       |    10.182 |     1.000 |   5.25 | 0.0355882   | yes |      4% |
		| A20t1@5.76 | A_finger_20deg_1mm_y2mm       |    11.583 |     1.000 |   5.76 | 0.035509    | yes |      5% |
		| A20t1@6.24 | A_finger_20deg_1mm_y2mm       |    12.902 |     1.000 |   6.24 | 0.0355882   | yes |      4% |
		| A20t1@6.75 | A_finger_20deg_1mm_y2mm       |    14.303 |     1.000 |   6.75 | 0.035509    | yes |      4% |
		| A20t1@7.26 | A_finger_20deg_1mm_y2mm       |    15.704 |     1.000 |   7.26 | 0.0354403   | yes |      5% |
		| A20t1@7.74 | A_finger_20deg_1mm_y2mm       |    17.023 |     1.000 |   7.74 | 0.035509    | yes |      4% |
		| A20t4@3.24 | A_finger_20deg_4mm_y2mm       |     4.659 |     1.000 |   3.24 | 0.0164524   | yes |     35% |
		| A20t4@3.75 | A_finger_20deg_4mm_y2mm       |     6.061 |     1.000 |   3.75 | 0.0397113   | yes |      5% |
		| A20t4@4.26 | A_finger_20deg_4mm_y2mm       |     7.462 |     1.000 |   4.26 | 0.0557968   | yes |     13% |
		| A20t4@4.74 | A_finger_20deg_4mm_y2mm       |     8.781 |     1.000 |   4.74 | 0.0676855   | yes |     10% |
		| A20t4@5.25 | A_finger_20deg_4mm_y2mm       |    10.182 |     1.000 |   5.25 | 0.0772606   | yes |      8% |
		| A20t4@5.76 | A_finger_20deg_4mm_y2mm       |    11.583 |     1.000 |   5.76 | 0.0854754   | yes |     18% |
		| A20t4@6.24 | A_finger_20deg_4mm_y2mm       |    12.902 |     1.000 |   6.24 | 0.0920374   | yes |     16% |
		| A20t4@6.75 | A_finger_20deg_4mm_y2mm       |    14.303 |     1.000 |   6.75 | 0.0980082   | yes |     16% |
		| A20t4@7.26 | A_finger_20deg_4mm_y2mm       |    15.704 |     1.000 |   7.26 | 0.0931529   | yes |      6% |
		| A20t4@7.74 | A_finger_20deg_4mm_y2mm       |    17.023 |     1.000 |   7.74 | 0.0929304   | yes |      5% |
		| W20@0.75   | W_leaning_wall_20deg_y2mm     |     7.556 |     1.000 |   0.75 | 0.0230677   | yes |     71% |
		| W20@1.26   | W_leaning_wall_20deg_y2mm     |     8.957 |     1.000 |   1.26 | 0.0438892   | yes |     25% |
		| W20@1.74   | W_leaning_wall_20deg_y2mm     |    10.276 |     1.000 |   1.74 | 0.0564666   | yes |      6% |
		| W20@2.25   | W_leaning_wall_20deg_y2mm     |    11.677 |     1.000 |   2.25 | 0.0612695   | yes |      7% |
		| W20@2.76   | W_leaning_wall_20deg_y2mm     |    13.078 |     1.000 |   2.76 | 0.0613916   | yes |      7% |
		| W20@3.24   | W_leaning_wall_20deg_y2mm     |    14.397 |     1.000 |   3.24 | 0.0613857   | yes |      7% |
		| W20@3.75   | W_leaning_wall_20deg_y2mm     |    15.798 |     1.000 |   3.75 | 0.0613439   | yes |      7% |
		| W20@4.26   | W_leaning_wall_20deg_y2mm     |    17.199 |     1.000 |   4.26 | 0.0612233   | yes |      7% |
		| W20@4.74   | W_leaning_wall_20deg_y2mm     |    18.518 |     1.000 |   4.74 | 0.0613441   | yes |      7% |
		| W20@5.25   | W_leaning_wall_20deg_y2mm     |    19.919 |     1.000 |   5.25 | 0.0612233   | yes |      7% |
		| W20@5.76   | W_leaning_wall_20deg_y2mm     |    21.320 |     1.000 |   5.76 | 0.0612229   | yes |      7% |
		| W20@6.24   | W_leaning_wall_20deg_y2mm     |    22.639 |     1.000 |   6.24 | 0.0612233   | yes |      7% |

Scenario: Accuracy against the 2D sections of the extruded parts
	Then the error against the 2D section reference is at most 11%

Feature: SectionAgainstFe

The two references against each other, not the model: the 3D FE values of the extruded parts it was run for - the
knees and the lever 10mm along y, the fingers 2mm - against 2D sections of the same profiles, made exactly as
SectionReferenceSet's references are. SectionReferenceTool (ClaudeHelper\FEEvaluation, outside this repo) solved
them once: their values are the section column. profile names the tool's part, the profile the FE part was extruded
from, and x is the overhanging edge at z in that profile's coordinates.

The sections carry the 0.3mm melt pool the model assumes, and that is where the two agree. The FE's 0.6mm mesh, its
nodes projected onto the surface, cannot resolve a sharp edge, and its edge behaves like one about 0.3mm thick:
against sections with no melt pool, FE / section on the lever climbs 24% from z 4.5 to z 29.5; with 0.1mm 16%, with
0.2mm 8%, with 0.3mm 1%, and with 0.4mm it falls 4%.

The FE's absolute level is its own - an inherent strain of -0.005 on its own layer, see FeReferenceSet - so each
scenario fits a single scale, and the 2mm and the 10mm parts each their own: a section is plane stress, exact for
the narrow fingers, while the 10mm parts sit nearer plane strain, and the FE puts the fingers at 0.78 of the knees'
level against their sections. Every point is held to its own "max off" and each scenario to a ceiling, set as in
the other sets at 1.1 times the deviation plus 3 points. On the 10mm parts the two agree to 1.1%, every point within
4%. The fingers scatter more, 5.7%: their FE values wiggle with height as the edge climbs across the element columns,
and xC20.upperLo sits at z 9.0, the layer that finishes the stem block under the upper finger.

Background:
	Given the FE points of the extruded parts
		| name             | profile                       |         x |      z | width | FE         | section      | max off |
		| knee30.mid2      | knee_30deg_mid2mm_y2mm        |    13.351 |   9.51 | 10mm  | 0.010113   | 0.053610423  |      4% |
		| knee30.mid4      | knee_30deg_mid4mm_y2mm        |    15.351 |   9.51 | 10mm  | 0.011066   | 0.057180678  |      7% |
		| knee30.mid8      | knee_30deg_mid8mm_y2mm        |    19.351 |   9.51 | 10mm  | 0.01189    | 0.061748676  |      6% |
		| knee30.mid12     | knee_30deg_mid12mm_y2mm       |    23.351 |   9.51 | 10mm  | 0.012183   | 0.064123638  |      5% |
		| knee30.mid16     | knee_30deg_mid16mm_y2mm       |    27.351 |   9.51 | 10mm  | 0.012727   | 0.065365118  |      8% |
		| knee30.mid20     | knee_30deg_mid20mm_y2mm       |    31.351 |   9.51 | 10mm  | 0.012709   | 0.066062102  |      6% |
		| knee20.mid4      | knee_20deg_mid4mm_y2mm        |    30.129 |   9.51 | 10mm  | 0.027931   | 0.15009599   |      4% |
		| knee20.mid8      | knee_20deg_mid8mm_y2mm        |    34.129 |   9.51 | 10mm  | 0.029111   | 0.15540093   |      4% |
		| knee20.mid12     | knee_20deg_mid12mm_y2mm       |    38.129 |   9.51 | 10mm  | 0.02971    | 0.15826016   |      4% |
		| knee20.mid16     | knee_20deg_mid16mm_y2mm       |    42.129 |   9.51 | 10mm  | 0.030049   | 0.15994084   |      4% |
		| lever.z4.5.mid   | knee_20deg_mid28mm_y2mm       |    40.364 |   4.50 | 10mm  | 0.022228   | 0.11838223   |      4% |
		| lever.z9.51.mid  | knee_20deg_mid28mm_y2mm       |    54.129 |   9.51 | 10mm  | 0.030532   | 0.16241874   |      4% |
		| lever.z14.49.mid | knee_20deg_mid28mm_y2mm       |    67.811 |  14.49 | 10mm  | 0.034563   | 0.18626874   |      5% |
		| lever.z19.5.mid  | knee_20deg_mid28mm_y2mm       |    81.576 |  19.50 | 10mm  | 0.037619   | 0.20290454   |      5% |
		| lever.z24.51.mid | knee_20deg_mid28mm_y2mm       |    95.341 |  24.51 | 10mm  | 0.04       | 0.21542051   |      4% |
		| lever.z29.49.mid | knee_20deg_mid28mm_y2mm       |   109.023 |  29.49 | 10mm  | 0.042719   | 0.22536275   |      5% |
		| xA15.lo          | A_finger_15deg_y2mm           |     9.598 |   4.50 | 2mm   | 0.015593   | 0.1138056    |     11% |
		| xA15.hi          | A_finger_15deg_y2mm           |    14.263 |   5.75 | 2mm   | 0.017594   | 0.11979558   |      4% |
		| xB15.lo          | B_double_finger_15deg_y2mm    |     7.598 |   4.50 | 2mm   | 0.017379   | 0.11377739   |      8% |
		| xB15.hi          | B_double_finger_15deg_y2mm    |    12.263 |   5.75 | 2mm   | 0.019535   | 0.11979651   |     15% |
		| xB15.hiLeft      | B_double_finger_15deg_y2mm    |   -12.263 |   5.75 | 2mm   | 0.018244   | 0.11979651   |      8% |
		| xC15.lower       | C_stacked_fingers_15deg_y2mm  |     9.598 |   4.50 | 2mm   | 0.015593   | 0.1138056    |     11% |
		| xC15.upperLo     | C_stacked_fingers_15deg_y2mm  |     9.598 |   8.50 | 2mm   | 0.01558    | 0.1137936    |     11% |
		| xC15.upperHi     | C_stacked_fingers_15deg_y2mm  |    14.263 |   9.75 | 2mm   | 0.01764    | 0.11979556   |      4% |
		| xD15.lo          | D_finger_into_wall_15deg_y2mm |     9.598 |   4.50 | 2mm   | 0.015593   | 0.1138056    |     11% |
		| xD15.hi          | D_finger_into_wall_15deg_y2mm |    14.263 |   5.75 | 2mm   | 0.017594   | 0.11979558   |      4% |
		| xD15.nearWall    | D_finger_into_wall_15deg_y2mm |    17.995 |   6.75 | 2mm   | 0.017975   | 0.11979737   |      6% |
		| xA20.lo          | A_finger_20deg_y2mm           |     8.080 |   4.50 | 2mm   | 0.0099249  | 0.066544079  |      5% |
		| xA20.hi          | A_finger_20deg_y2mm           |    14.303 |   6.75 | 2mm   | 0.009534   | 0.065835055  |      4% |
		| xB20.lo          | B_double_finger_20deg_y2mm    |     6.080 |   4.50 | 2mm   | 0.0096539  | 0.066530893  |      5% |
		| xB20.hi          | B_double_finger_20deg_y2mm    |    12.303 |   6.75 | 2mm   | 0.009465   | 0.065835056  |      5% |
		| xB20.hiLeft      | B_double_finger_20deg_y2mm    |   -12.303 |   6.75 | 2mm   | 0.009743   | 0.065835056  |      5% |
		| xC20.lower       | C_stacked_fingers_20deg_y2mm  |     8.080 |   4.50 | 2mm   | 0.0099252  | 0.066544079  |      5% |
		| xC20.upperLo     | C_stacked_fingers_20deg_y2mm  |     9.495 |   9.00 | 2mm   | 0.00968    | 0.078301734  |     23% |
		| xC20.upperHi     | C_stacked_fingers_20deg_y2mm  |    14.303 |  10.75 | 2mm   | 0.009536   | 0.065835055  |      4% |
		| xD20.lo          | D_finger_into_wall_20deg_y2mm |     8.080 |   4.50 | 2mm   | 0.0099247  | 0.066544079  |      5% |
		| xD20.hi          | D_finger_into_wall_20deg_y2mm |    14.303 |   6.75 | 2mm   | 0.009533   | 0.065835055  |      4% |
		| xD20.nearWall    | D_finger_into_wall_20deg_y2mm |    17.737 |   8.00 | 2mm   | 0.010371   | 0.065834991  |     12% |
		| xA30.lo          | A_finger_30deg_y2mm           |     9.196 |   6.00 | 2mm   | 0.004192   | 0.027138187  |      9% |
		| xA30.hi          | A_finger_30deg_y2mm           |    14.392 |   9.00 | 2mm   | 0.004506   | 0.027147887  |     17% |
		| xB30.lo          | B_double_finger_30deg_y2mm    |     7.196 |   6.00 | 2mm   | 0.003955   | 0.027138157  |      4% |
		| xB30.hi          | B_double_finger_30deg_y2mm    |    12.392 |   9.00 | 2mm   | 0.003983   | 0.027147887  |      4% |
		| xB30.hiLeft      | B_double_finger_30deg_y2mm    |   -12.392 |   9.00 | 2mm   | 0.003941   | 0.027147887  |      4% |
		| xC30.lower       | C_stacked_fingers_30deg_y2mm  |     9.196 |   6.00 | 2mm   | 0.004737   | 0.028500679  |     17% |
		| xC30.upperLo     | C_stacked_fingers_30deg_y2mm  |     9.196 |  10.00 | 2mm   | 0.004193   | 0.027138169  |      9% |
		| xC30.upperHi     | C_stacked_fingers_30deg_y2mm  |    14.392 |  13.00 | 2mm   | 0.004507   | 0.027147887  |     17% |
		| xD30.lo          | D_finger_into_wall_30deg_y2mm |     9.196 |   6.00 | 2mm   | 0.004192   | 0.027138187  |      9% |
		| xD30.hi          | D_finger_into_wall_30deg_y2mm |    14.392 |   9.00 | 2mm   | 0.004506   | 0.027147887  |     17% |
		| xD30.nearWall    | D_finger_into_wall_30deg_y2mm |    18.289 |  11.25 | 2mm   | 0.004094   | 0.027147886  |      7% |

@Integration-Test @Expensive
Scenario: The 10mm wide knees and lever against their sections
	Then the 2D sections match the FE on the 10mm wide parts within 5%

@Integration-Test @Expensive
Scenario: The 2mm wide fingers against their sections
	Then the 2D sections match the FE on the 2mm wide parts within 10%

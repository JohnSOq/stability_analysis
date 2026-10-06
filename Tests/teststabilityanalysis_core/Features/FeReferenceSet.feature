Feature: FeReferenceSet

The whole FE reference set: every middle point FeReferenceTool has been run for, on every geometry family
collected so far, against the model on the depth grid caster.

	knee30, knee20   the mid convergence parts: material behind a 30 / 20 degree overhanging edge, 2 to 28mm
	lever            the 20 degree, 28mm mid part at six heights, the free edge advancing from its support
	hollowCone...    30 degree hollow cones, overhanging outwards: wall 2, 4, 8 and 16mm and solid, @ the angle
	                 around the cone; Half and Quarter, a half and a quarter of the 8mm one; Finger6, 24 and 48,
	                 fingers that wide cut from it
	dome48, dome96   half domes, a curved underside steepening with distance, near their top: the underside at
	                 31 and 20 degrees from horizontal on dome48 (z15.75, z17.5), 31 and 25 on dome96 (z31.5,
	                 z34). The points higher up, at 11 degrees, are left out: the FE there is not trusted.
	halfCone...      half cones overhanging inwards at 20 degrees, a cone cut from a cone with one half taken
	                 away: inner diameter 160mm on the plate, wall 10 and 20mm perpendicular to it, at z 5, 15
	                 and 25. Their slice files are thinned to within 50um of 3DXpert's output.
	x...             2mm extruded fingers at 15, 20 and 30 degrees: a single finger (A), two fingers off one
	                 stem (B), two stacked (C), a finger running into a wall (D); .lo/.hi the points near the
	                 root and near the tip, .hiLeft on B's other finger, .lower/.upperLo/.upperHi on C's two
	                 fingers, .nearWall on D where the finger meets the wall

The 20 degree fingers' root points sit at z 4.5, while the stem block is still being built: at z 5.0, where
the block is finished, the FE drops by a tenth within one layer, and a model point a layer either side of it
measures the step rather than the model.

The middle points fit the scale and make up the overall error. The cut ends of the half domes and half cones
are listed too, with fit = no: they are held to their own limit but take no part in the scale or the overall error, since at a
corner FE gives a higher deflection than real builds show, probably because the melt pool runs deeper there.

Values from StandaloneTools/FeReferenceTool with the settings in DeformationRatiosAcrossGeometries.feature, all at one
coarsening step (--max-coarsen 1). The parts and their FE runs are under CorrectnessTests on the simulation
team's OneDrive; the slice files here are copies, renamed, and the larger ones stop 1mm above the highest point
evaluated on them - a layer is analysed from the layers below it, so nothing above changes a value here. A
point higher up needs the full slice file from there.

The scenario fits the single scale that best maps computed onto reference over the fitted points, and holds
every point to its own "max off": how far its scaled value may lie from the reference. Each limit was set at
1.1 times the point's deviation plus 3 points - all of them last when the shrinking sheet's curl came to be
integrated over each cantilever's own depth profile and the mid region's fan moved to that region's middle - so
the size of a limit says how well the model does there - a few per cent where it is good, more where it is known
to be off - and a point over its limit is one a change has made worse. The overall error is held to a ceiling set the same way. Tighten a limit when
the model has improved there for good. The per-point table the scenario prints is the thing to read while
working on the model.

Background:
	Given the measurement points
		| name                   | component                        |         x |         y |      z | reference | fit | max off |
		| knee30.mid2            | mid_30deg_2mm                    |    15.443 |    13.290 |   9.51 | 0.010113  | yes |     10% |
		| knee30.mid4            | mid_30deg_4mm                    |    -6.411 |    26.976 |   9.51 | 0.011066  | yes |     12% |
		| knee30.mid8            | mid_30deg_8mm                    |    -1.687 |    12.233 |   9.51 | 0.01189   | yes |     11% |
		| knee30.mid12           | mid_30deg_12mm                   |    -0.121 |   -16.654 |   9.51 | 0.012183  | yes |      9% |
		| knee30.mid16           | mid_30deg_16mm                   |    13.251 |     0.000 |   9.51 | 0.012727  | yes |     11% |
		| knee30.mid20           | mid_30deg_20mm                   |   -25.889 |    10.653 |   9.51 | 0.012709  | yes |      9% |
		| knee20.mid4            | mid_20deg_4mm                    |    18.085 |   -29.256 |   9.51 | 0.027931  | yes |      7% |
		| knee20.mid8            | mid_20deg_8mm                    |    42.346 |    41.932 |   9.51 | 0.029111  | yes |      6% |
		| knee20.mid12           | mid_20deg_12mm                   |    -4.738 |    30.326 |   9.51 | 0.02971   | yes |      5% |
		| knee20.mid16           | mid_20deg_16mm                   |   -26.510 |    -4.657 |   9.51 | 0.030049  | yes |      4% |
		| lever.z4.5.mid         | mid_20deg_28mm                   |    18.476 |    67.685 |   4.50 | 0.022228  | yes |     11% |
		| lever.z9.51.mid        | mid_20deg_28mm                   |     4.711 |    67.685 |   9.51 | 0.030532  | yes |      5% |
		| lever.z14.49.mid       | mid_20deg_28mm                   |    -8.970 |    67.685 |  14.49 | 0.034563  | yes |      6% |
		| lever.z19.5.mid        | mid_20deg_28mm                   |   -22.735 |    67.685 |  19.50 | 0.037619  | yes |      6% |
		| lever.z24.51.mid       | mid_20deg_28mm                   |   -36.500 |    67.685 |  24.51 | 0.04      | yes |      6% |
		| lever.z29.49.mid       | mid_20deg_28mm                   |   -50.182 |    67.685 |  29.49 | 0.042719  | yes |      5% |
		| dome48.z15.75.mid      | semi_dome_48mm                   |   -44.912 |   -67.545 |  15.75 | 0.005762  | yes |      8% |
		| dome48.z15.75.endA     | semi_dome_48mm                   |   -32.904 |   -55.537 |  15.75 | 0.0089805 | no  |     12% |
		| dome48.z15.75.endB     | semi_dome_48mm                   |   -56.920 |   -55.537 |  15.75 | 0.0088666 | no  |     11% |
		| dome48.z17.5.mid       | semi_dome_48mm                   |   -44.912 |   -63.836 |  17.50 | 0.0090675 | yes |      8% |
		| dome48.z17.5.endA      | semi_dome_48mm                   |   -36.613 |   -55.537 |  17.50 | 0.014423  | no  |     10% |
		| dome48.z17.5.endB      | semi_dome_48mm                   |   -53.211 |   -55.537 |  17.50 | 0.013752  | no  |     16% |
		| dome96.z31.5.mid       | semi_dome_96mm                   |    30.636 |  -111.225 |  31.50 | 0.0091962 | yes |     21% |
		| dome96.z31.5.endA      | semi_dome_96mm                   |    54.651 |   -87.209 |  31.50 | 0.013491  | no  |     22% |
		| dome96.z31.5.endB      | semi_dome_96mm                   |     6.620 |   -87.209 |  31.50 | 0.01345   | no  |     22% |
		| dome96.z34.mid         | semi_dome_96mm                   |    30.636 |  -106.331 |  34.00 | 0.013403  | yes |     22% |
		| dome96.z34.endA        | semi_dome_96mm                   |    49.758 |   -87.209 |  34.00 | 0.018851  | no  |     16% |
		| dome96.z34.endB        | semi_dome_96mm                   |    11.514 |   -87.209 |  34.00 | 0.018799  | no  |     15% |
		| hollowCone2mm@-90      | hollow_cone_30deg_2mm            |   220.126 |  -266.567 |   9.51 | 0.01539   | yes |     11% |
		| hollowCone2mm@180      | hollow_cone_30deg_2mm            |   151.693 |  -198.134 |   9.51 | 0.01559   | yes |     11% |
		| hollowCone2mm@0        | hollow_cone_30deg_2mm            |   288.559 |  -198.134 |   9.51 | 0.01366   | yes |     10% |
		| hollowCone2mm@90       | hollow_cone_30deg_2mm            |   220.126 |  -129.701 |   9.51 | 0.01348   | yes |     12% |
		| hollowCone2mm@-45      | hollow_cone_30deg_2mm            |   268.515 |  -246.523 |   9.51 | 0.020254  | yes |     35% |
		| hollowCone2mm@45       | hollow_cone_30deg_2mm            |   268.515 |  -149.745 |   9.51 | 0.020509  | yes |     36% |
		| hollowCone4mm@-90      | hollow_cone_30deg_4mm            |   209.166 |   -57.447 |   9.51 | 0.014364  | yes |      4% |
		| hollowCone4mm@180      | hollow_cone_30deg_4mm            |   140.733 |    10.986 |   9.51 | 0.014353  | yes |      4% |
		| hollowCone4mm@0        | hollow_cone_30deg_4mm            |   277.599 |    10.986 |   9.51 | 0.013472  | yes |     11% |
		| hollowCone4mm@90       | hollow_cone_30deg_4mm            |   209.166 |    79.419 |   9.51 | 0.013485  | yes |     10% |
		| hollowCone4mm@-45      | hollow_cone_30deg_4mm            |   257.555 |   -37.403 |   9.51 | 0.018147  | yes |     27% |
		| hollowCone4mm@45       | hollow_cone_30deg_4mm            |   257.555 |    59.375 |   9.51 | 0.018264  | yes |     28% |
		| hollowCone8mm@-90      | hollow_cone_30deg_8mm            |   198.207 |   151.672 |   9.51 | 0.014715  | yes |     10% |
		| hollowCone8mm@180      | hollow_cone_30deg_8mm            |   129.774 |   220.105 |   9.51 | 0.01471   | yes |     10% |
		| hollowCone8mm@0        | hollow_cone_30deg_8mm            |   266.640 |   220.105 |   9.51 | 0.013827  | yes |      4% |
		| hollowCone8mm@90       | hollow_cone_30deg_8mm            |   198.207 |   288.538 |   9.51 | 0.013836  | yes |      4% |
		| hollowCone8mm@-45      | hollow_cone_30deg_8mm            |   246.596 |   171.716 |   9.51 | 0.017156  | yes |     25% |
		| hollowCone8mm@45       | hollow_cone_30deg_8mm            |   246.596 |   268.494 |   9.51 | 0.017288  | yes |     26% |
		| hollowCone16mm@-90     | hollow_cone_30deg_16mm           |     0.000 |   -68.433 |   9.51 | 0.017053  | yes |     31% |
		| hollowCone16mm@180     | hollow_cone_30deg_16mm           |   -68.433 |     0.000 |   9.51 | 0.017049  | yes |     31% |
		| hollowCone16mm@0       | hollow_cone_30deg_16mm           |    68.433 |     0.000 |   9.51 | 0.016172  | yes |     26% |
		| hollowCone16mm@90      | hollow_cone_30deg_16mm           |     0.000 |    68.433 |   9.51 | 0.016177  | yes |     26% |
		| hollowCone16mm@-45     | hollow_cone_30deg_16mm           |    48.389 |   -48.389 |   9.51 | 0.019176  | yes |     40% |
		| hollowCone16mm@45      | hollow_cone_30deg_16mm           |    48.389 |    48.389 |   9.51 | 0.019309  | yes |     41% |
		| hollowConeSolid@-90    | hollow_cone_30deg_solid          |  -220.033 |   129.753 |   9.51 | 0.01954   | yes |     15% |
		| hollowConeSolid@180    | hollow_cone_30deg_solid          |  -288.466 |   198.186 |   9.51 | 0.019536  | yes |     15% |
		| hollowConeSolid@0      | hollow_cone_30deg_solid          |  -151.600 |   198.186 |   9.51 | 0.018648  | yes |     10% |
		| hollowConeSolid@90     | hollow_cone_30deg_solid          |  -220.033 |   266.619 |   9.51 | 0.018655  | yes |     10% |
		| hollowConeSolid@-45    | hollow_cone_30deg_solid          |  -171.644 |   149.797 |   9.51 | 0.021658  | yes |     25% |
		| hollowConeSolid@45     | hollow_cone_30deg_solid          |  -171.644 |   246.575 |   9.51 | 0.021787  | yes |     25% |
		| hollowConeHalf@0       | hollow_cone_30deg_8mm_half       |  -247.582 |     4.659 |   9.51 | 0.014621  | yes |      9% |
		| hollowConeHalf@45      | hollow_cone_30deg_8mm_half       |  -267.626 |    53.048 |   9.51 | 0.017127  | yes |     21% |
		| hollowConeHalf@-45     | hollow_cone_30deg_8mm_half       |  -267.626 |   -43.730 |   9.51 | 0.017569  | yes |     27% |
		| hollowConeQuarter@45   | hollow_cone_30deg_8mm_quarter    |   -66.047 |  -128.024 |   9.51 | 0.016593  | yes |     18% |
		| hollowConeQuarter@22.5 | hollow_cone_30deg_8mm_quarter    |   -51.212 |  -150.225 |   9.51 | 0.01387   | yes |      4% |
		| hollowConeQuarter@67.5 | hollow_cone_30deg_8mm_quarter    |   -88.248 |  -113.189 |   9.51 | 0.013825  | yes |      4% |
		| hollowConeFinger6.mid  | hollow_cone_30deg_8mm_finger6mm  |    -5.399 |     0.001 |   9.51 | 0.008102  | yes |     13% |
		| hollowConeFinger24.mid | hollow_cone_30deg_8mm_finger24mm |    89.035 |    97.771 |   9.51 | 0.010187  | yes |      5% |
		| hollowConeFinger48.mid | hollow_cone_30deg_8mm_finger48mm |  -139.204 |    46.633 |   9.51 | 0.012407  | yes |      9% |
		| xA15.lo                | A_finger_15deg_y2mm              |     9.598 |     1.000 |   4.50 | 0.015593  | yes |     40% |
		| xA15.hi                | A_finger_15deg_y2mm              |    14.263 |     1.000 |   5.75 | 0.017594  | yes |     22% |
		| xB15.lo                | B_double_finger_15deg_y2mm       |     7.598 |     1.000 |   4.50 | 0.017379  | yes |     31% |
		| xB15.hi                | B_double_finger_15deg_y2mm       |    12.263 |     1.000 |   5.75 | 0.019535  | yes |      9% |
		| xB15.hiLeft            | B_double_finger_15deg_y2mm       |   -12.263 |     1.000 |   5.75 | 0.018244  | yes |     17% |
		| xC15.lower             | C_stacked_fingers_15deg_y2mm     |     9.598 |     1.000 |   4.50 | 0.015593  | yes |     40% |
		| xC15.upperLo           | C_stacked_fingers_15deg_y2mm     |     9.598 |     1.000 |   8.50 | 0.01558   | yes |     33% |
		| xC15.upperHi           | C_stacked_fingers_15deg_y2mm     |    14.263 |     1.000 |   9.75 | 0.01764   | yes |     21% |
		| xD15.lo                | D_finger_into_wall_15deg_y2mm    |     9.598 |     1.000 |   4.50 | 0.015593  | yes |     40% |
		| xD15.hi                | D_finger_into_wall_15deg_y2mm    |    14.263 |     1.000 |   5.75 | 0.017594  | yes |     22% |
		| xD15.nearWall          | D_finger_into_wall_15deg_y2mm    |    17.995 |     1.000 |   6.75 | 0.017975  | yes |     19% |
		| xA20.lo                | A_finger_20deg_y2mm              |     8.080 |     1.000 |   4.50 | 0.0099249 | yes |     33% |
		| xA20.hi                | A_finger_20deg_y2mm              |    14.303 |     1.000 |   6.75 | 0.009534  | yes |     21% |
		| xB20.lo                | B_double_finger_20deg_y2mm       |     6.080 |     1.000 |   4.50 | 0.0096539 | yes |     46% |
		| xB20.hi                | B_double_finger_20deg_y2mm       |    12.303 |     1.000 |   6.75 | 0.009465  | yes |     22% |
		| xB20.hiLeft            | B_double_finger_20deg_y2mm       |   -12.303 |     1.000 |   6.75 | 0.009743  | yes |     18% |
		| xC20.lower             | C_stacked_fingers_20deg_y2mm     |     8.080 |     1.000 |   4.50 | 0.0099252 | yes |     33% |
		| xC20.upperLo           | C_stacked_fingers_20deg_y2mm     |     9.495 |     1.000 |   9.00 | 0.00968   | yes |     19% |
		| xC20.upperHi           | C_stacked_fingers_20deg_y2mm     |    14.303 |     1.000 |  10.75 | 0.009536  | yes |     20% |
		| xD20.lo                | D_finger_into_wall_20deg_y2mm    |     8.080 |     1.000 |   4.50 | 0.0099247 | yes |     33% |
		| xD20.hi                | D_finger_into_wall_20deg_y2mm    |    14.303 |     1.000 |   6.75 | 0.009533  | yes |     21% |
		| xD20.nearWall          | D_finger_into_wall_20deg_y2mm    |    17.737 |     1.000 |   8.00 | 0.010371  | yes |     10% |
		| xA30.lo                | A_finger_30deg_y2mm              |     9.196 |     1.000 |   6.00 | 0.004192  | yes |     10% |
		| xA30.hi                | A_finger_30deg_y2mm              |    14.392 |     1.000 |   9.00 | 0.004506  | yes |      5% |
		| xB30.lo                | B_double_finger_30deg_y2mm       |     7.196 |     1.000 |   6.00 | 0.003955  | yes |     17% |
		| xB30.hi                | B_double_finger_30deg_y2mm       |    12.392 |     1.000 |   9.00 | 0.003983  | yes |     16% |
		| xB30.hiLeft            | B_double_finger_30deg_y2mm       |   -12.392 |     1.000 |   9.00 | 0.003941  | yes |     17% |
		| xC30.lower             | C_stacked_fingers_30deg_y2mm     |     9.196 |     1.000 |   6.00 | 0.004737  | yes |     11% |
		| xC30.upperLo           | C_stacked_fingers_30deg_y2mm     |     9.196 |     1.000 |  10.00 | 0.004193  | yes |     10% |
		| xC30.upperHi           | C_stacked_fingers_30deg_y2mm     |    14.392 |     1.000 |  13.00 | 0.004507  | yes |      5% |
		| xD30.lo                | D_finger_into_wall_30deg_y2mm    |     9.196 |     1.000 |   6.00 | 0.004192  | yes |     10% |
		| xD30.hi                | D_finger_into_wall_30deg_y2mm    |    14.392 |     1.000 |   9.00 | 0.004506  | yes |      5% |
		| xD30.nearWall          | D_finger_into_wall_30deg_y2mm    |    18.289 |     1.000 |  11.25 | 0.004094  | yes |     12% |
		| halfCone10mm.z5.mid    | half_cone_20deg_10mm             |    47.397 |    83.687 |   5.00 | 0.027828  | yes |      8% |
		| halfCone10mm.z5.endA   | half_cone_20deg_10mm             |   -18.838 |    17.452 |   5.00 | 0.034415  | no  |      8% |
		| halfCone10mm.z5.endB   | half_cone_20deg_10mm             |   113.632 |    17.452 |   5.00 | 0.033678  | no  |      6% |
		| halfCone10mm.z15.mid   | half_cone_20deg_10mm             |    47.397 |    56.240 |  15.00 | 0.027139  | yes |      4% |
		| halfCone10mm.z15.endA  | half_cone_20deg_10mm             |     8.609 |    17.452 |  15.00 | 0.039745  | no  |     13% |
		| halfCone10mm.z15.endB  | half_cone_20deg_10mm             |    86.184 |    17.452 |  15.00 | 0.040278  | no  |     14% |
		| halfCone10mm.z25.mid   | half_cone_20deg_10mm             |    47.397 |    28.793 |  25.00 | 0.01773   | yes |     15% |
		| halfCone10mm.z25.endA  | half_cone_20deg_10mm             |    36.056 |    17.452 |  25.00 | 0.02981   | no  |     13% |
		| halfCone10mm.z25.endB  | half_cone_20deg_10mm             |    58.737 |    17.452 |  25.00 | 0.032465  | no  |      4% |
		| halfCone20mm.z5.mid    | half_cone_20deg_20mm             |   -64.867 |  -114.145 |   5.00 | 0.027969  | yes |     12% |
		| halfCone20mm.z5.endA   | half_cone_20deg_20mm             |  -131.102 |  -180.381 |   5.00 | 0.033974  | no  |      4% |
		| halfCone20mm.z5.endB   | half_cone_20deg_20mm             |     1.368 |  -180.381 |   5.00 | 0.033166  | no  |      7% |
		| halfCone20mm.z15.mid   | half_cone_20deg_20mm             |   -64.867 |  -141.593 |  15.00 | 0.036903  | yes |      6% |
		| halfCone20mm.z15.endA  | half_cone_20deg_20mm             |  -103.654 |  -180.381 |  15.00 | 0.047274  | no  |      9% |
		| halfCone20mm.z15.endB  | half_cone_20deg_20mm             |   -26.079 |  -180.381 |  15.00 | 0.049839  | no  |     15% |
		| halfCone20mm.z25.mid   | half_cone_20deg_20mm             |   -64.867 |  -169.040 |  25.00 | 0.025728  | yes |     12% |
		| halfCone20mm.z25.endA  | half_cone_20deg_20mm             |   -76.207 |  -180.381 |  25.00 | 0.039638  | no  |     10% |
		| halfCone20mm.z25.endB  | half_cone_20deg_20mm             |   -53.526 |  -180.381 |  25.00 | 0.042544  | no  |     17% |

@Integration-Test @Expensive
Scenario: Accuracy against the whole FE reference set
	Then the error against the FE reference is at most 18%

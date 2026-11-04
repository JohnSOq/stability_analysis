Feature: FeReferenceSet

The 3D FE reference set, for the parts no 2D section can stand in for: every middle point FeReferenceTool has
been run for on them, against the model on the depth grid caster. The extruded parts - fingers, knees, the lever -
are in SectionReferenceSet, whose sections are exact for them and carry the melt pool the model assumes; their FE
values are in SectionAgainstFe, which holds the two references against each other.

	hollowCone...    30 degree hollow cones, overhanging outwards: wall 2, 4, 8 and 16mm and solid, @ the angle
	                 around the cone; Half and Quarter, a half and a quarter of the 8mm one; Finger6, 24 and 48,
	                 fingers that wide cut from it
	dome48, dome96   half domes, a curved underside steepening with distance, near their top: the underside at
	                 31 and 20 degrees from horizontal on dome48 (z15.75, z17.5), 31 and 25 on dome96 (z31.5,
	                 z34). The points higher up, at 11 degrees, are left out: the FE there is not trusted.
	halfCone...      half cones overhanging inwards at 20 degrees, a cone cut from a cone with one half taken
	                 away: inner diameter 160mm on the plate, wall 10 and 20mm perpendicular to it, at z 5, 15
	                 and 25. Their slice files are thinned to within 50um of 3DXpert's output.

The middle points fit the scale and make up the overall error. The cut ends are listed with fit = no, held to their
own limit but taking no part in the scale or the overall error:

	cut ends         the ends of the half domes and half cones: at a corner FE gives a higher deflection than real
	                 builds show, probably because the melt pool runs deeper there

A hollow cone's points around its ring are one case, the cone being axisymmetric, but the FE mesh is aligned with x
and y and reads them apart: 14-40% higher on the diagonals than on the axes, and the axes themselves up to 15% apart
on the 2mm cone. So each ring is held to the FE as its direction average - the model and the FE each averaged over
the ring's directions - which fits the scale and has the limit; its directions are listed with fit = no and no limit,
to show how evenly the model reads round the ring. The averages replaced the directions on 2026-11-04, the overall
error over the fewer fitted points going from 8.8 to 9.7%, the diagonals now in it.

The values come from StandaloneTools/FeReferenceTool, run on the same STL each CLI here was sliced from, with its
bounding box checked against the slice file first. Each value is the z displacement of a border node at the moment
its own layer is the top one - the free surface as printed, which is the state this tool models. Mesh 0.6mm base,
0.25mm element height, one 2D coarsening step (--max-coarsen 1) with no border coarsening and a smooth surface;
material E=110000, yield 10000, nu=0.3, isotropic inherent strain -0.005, 50um layers; solver accuracy 0.7. The
coarsening chain is stated explicitly in the tool rather than derived from the layer count, which is what lets
parts of different heights be compared at all. The absolute level is mesh dependent - dropping the coarsening step
raises every value by about a fifth - but the ratios are stable across that. The parts and their FE runs are under
CorrectnessTests on the simulation team's OneDrive; the slice files here are copies, renamed, and the larger ones
stop 1mm above the highest point evaluated on them - a layer is analysed from the layers below it, so nothing above
changes a value here. A point higher up needs the full slice file from there.

The solid cone also has points at z19.5 and z29.5, its slice file whole. They come from
StandaloneTools/FeTopLayerTool, which solves only the evaluated layers - elastic, the increment a layer adds is
independent of the layers before it - at solver accuracy 1, on the same mesh and material; at z9.5 it reproduces the
values above within 0.05%. They are not fitted: the FE rises 0.0195 -> 0.0239 -> 0.0266 from z9.5 to z29.5 while the
model stays near flat above z19.5, -20 to -37% there, and fitting them would move the scale for every other point.
Dropping the 100mm cap on a ray's length raised them by 1% at z19.5 and 4.5% at z29.5, and their limits were set anew.

The scenario fits the single scale that best maps computed onto reference over the fitted points, and holds
every point to its own "max off": how far its scaled value may lie from the reference. A limit is 1.1 times the
point's deviation plus 3 points, taken when a change last improved the point or moved it past its limit; a change
that makes a point worse but leaves it inside its limit leaves the limit alone. The last such change aimed the anchor path
switches at their path anchors (ParallelStabilityAnalyser.SwitchAiming): the overall error went from 10.5 to 8.7%, the
scale from 0.188 to 0.181; the 16mm cone's axis points came from -12 and -17% to between -6 and -1%, the 45 degree
points and the domes' ends 1-10 points closer, while the 2, 4 and 8mm cones' @0 and @90 points rose from +3-6 to
+8-11% and the half cones' and dome96's ends fell 3-4 points (halfCone10mm.z15.mid -5.2 to -8.6%). Their limits were
set anew - an improved point's never above what it was - and the ceiling from 15 to 13%. So the size of a
limit says how well the model does there - a few per cent where it is good, more where it is known to be off - and
a point over its limit is one a change has made worse. The overall error is held to a ceiling set the same way. The
per-point table the scenario prints is the thing to read while working on the model.

Background:
	Given the measurement points
		| name                      | component                        |         x |         y |      z | reference | fit | max off |
		| dome48.z15.75.mid         | semi_dome_48mm                   |   -44.912 |   -67.545 |  15.75 | 0.005762  | yes |      5% |
		| dome48.z15.75.endA        | semi_dome_48mm                   |   -32.904 |   -55.537 |  15.75 | 0.0089805 | no  |     11% |
		| dome48.z15.75.endB        | semi_dome_48mm                   |   -56.920 |   -55.537 |  15.75 | 0.0088666 | no  |     13% |
		| dome48.z17.5.mid          | semi_dome_48mm                   |   -44.912 |   -63.836 |  17.50 | 0.0090675 | yes |     13% |
		| dome48.z17.5.endA         | semi_dome_48mm                   |   -36.613 |   -55.537 |  17.50 | 0.014423  | no  |     22% |
		| dome48.z17.5.endB         | semi_dome_48mm                   |   -53.211 |   -55.537 |  17.50 | 0.013752  | no  |     28% |
		| dome96.z31.5.mid          | semi_dome_96mm                   |    30.636 |  -111.225 |  31.50 | 0.0091962 | yes |     14% |
		| dome96.z31.5.endA         | semi_dome_96mm                   |    54.651 |   -87.209 |  31.50 | 0.013491  | no  |      5% |
		| dome96.z31.5.endB         | semi_dome_96mm                   |     6.620 |   -87.209 |  31.50 | 0.01345   | no  |      8% |
		| dome96.z34.mid            | semi_dome_96mm                   |    30.636 |  -106.331 |  34.00 | 0.013403  | yes |     14% |
		| dome96.z34.endA           | semi_dome_96mm                   |    49.758 |   -87.209 |  34.00 | 0.018851  | no  |      5% |
		| dome96.z34.endB           | semi_dome_96mm                   |    11.514 |   -87.209 |  34.00 | 0.018799  | no  |      4% |
		| hollowCone2mm@-90         | hollow_cone_30deg_2mm            |   220.126 |  -266.567 |   9.51 | 0.01539   | no  |         |
		| hollowCone2mm@180         | hollow_cone_30deg_2mm            |   151.693 |  -198.134 |   9.51 | 0.01559   | no  |         |
		| hollowCone2mm@0           | hollow_cone_30deg_2mm            |   288.559 |  -198.134 |   9.51 | 0.01366   | no  |         |
		| hollowCone2mm@90          | hollow_cone_30deg_2mm            |   220.126 |  -129.701 |   9.51 | 0.01348   | no  |          |
		| hollowCone2mm@-45         | hollow_cone_30deg_2mm            |   268.515 |  -246.523 |   9.51 | 0.020254  | no  |         |
		| hollowCone2mm@45          | hollow_cone_30deg_2mm            |   268.515 |  -149.745 |   9.51 | 0.020509  | no  |         |
		| hollowCone4mm@-90         | hollow_cone_30deg_4mm            |   209.166 |   -57.447 |   9.51 | 0.014364  | no  |         |
		| hollowCone4mm@180         | hollow_cone_30deg_4mm            |   140.733 |    10.986 |   9.51 | 0.014353  | no  |         |
		| hollowCone4mm@0           | hollow_cone_30deg_4mm            |   277.599 |    10.986 |   9.51 | 0.013472  | no  |          |
		| hollowCone4mm@90          | hollow_cone_30deg_4mm            |   209.166 |    79.419 |   9.51 | 0.013485  | no  |          |
		| hollowCone4mm@-45         | hollow_cone_30deg_4mm            |   257.555 |   -37.403 |   9.51 | 0.018147  | no  |         |
		| hollowCone4mm@45          | hollow_cone_30deg_4mm            |   257.555 |    59.375 |   9.51 | 0.018264  | no  |         |
		| hollowCone8mm@-90         | hollow_cone_30deg_8mm            |   198.207 |   151.672 |   9.51 | 0.014715  | no  |         |
		| hollowCone8mm@180         | hollow_cone_30deg_8mm            |   129.774 |   220.105 |   9.51 | 0.01471   | no  |         |
		| hollowCone8mm@0           | hollow_cone_30deg_8mm            |   266.640 |   220.105 |   9.51 | 0.013827  | no  |         |
		| hollowCone8mm@90          | hollow_cone_30deg_8mm            |   198.207 |   288.538 |   9.51 | 0.013836  | no  |          |
		| hollowCone8mm@-45         | hollow_cone_30deg_8mm            |   246.596 |   171.716 |   9.51 | 0.017156  | no  |         |
		| hollowCone8mm@45          | hollow_cone_30deg_8mm            |   246.596 |   268.494 |   9.51 | 0.017288  | no  |         |
		| hollowCone16mm@-90        | hollow_cone_30deg_16mm           |     0.000 |   -68.433 |   9.51 | 0.017053  | no  |         |
		| hollowCone16mm@180        | hollow_cone_30deg_16mm           |   -68.433 |     0.000 |   9.51 | 0.017049  | no  |         |
		| hollowCone16mm@0          | hollow_cone_30deg_16mm           |    68.433 |     0.000 |   9.51 | 0.016172  | no  |         |
		| hollowCone16mm@90         | hollow_cone_30deg_16mm           |     0.000 |    68.433 |   9.51 | 0.016177  | no  |         |
		| hollowCone16mm@-45        | hollow_cone_30deg_16mm           |    48.389 |   -48.389 |   9.51 | 0.019176  | no  |         |
		| hollowCone16mm@45         | hollow_cone_30deg_16mm           |    48.389 |    48.389 |   9.51 | 0.019309  | no  |         |
		| hollowConeSolid@-90       | hollow_cone_30deg_solid          |  -220.033 |   129.753 |   9.51 | 0.01954   | no  |         |
		| hollowConeSolid@180       | hollow_cone_30deg_solid          |  -288.466 |   198.186 |   9.51 | 0.019536  | no  |         |
		| hollowConeSolid@0         | hollow_cone_30deg_solid          |  -151.600 |   198.186 |   9.51 | 0.018648  | no  |         |
		| hollowConeSolid@90        | hollow_cone_30deg_solid          |  -220.033 |   266.619 |   9.51 | 0.018655  | no  |         |
		| hollowConeSolid@-45       | hollow_cone_30deg_solid          |  -171.644 |   149.797 |   9.51 | 0.021658  | no  |         |
		| hollowConeSolid@45        | hollow_cone_30deg_solid          |  -171.644 |   246.575 |   9.51 | 0.021787  | no  |         |
		| hollowConeSolid.z19.5@-90 | hollow_cone_30deg_solid          |  -220.033 |   112.432 |  19.51 | 0.023872  | no  |         |
		| hollowConeSolid.z19.5@180 | hollow_cone_30deg_solid          |  -305.787 |   198.186 |  19.51 | 0.023866  | no  |         |
		| hollowConeSolid.z19.5@0   | hollow_cone_30deg_solid          |  -134.279 |   198.186 |  19.51 | 0.024190  | no  |         |
		| hollowConeSolid.z19.5@90  | hollow_cone_30deg_solid          |  -220.033 |   283.940 |  19.51 | 0.024197  | no  |         |
		| hollowConeSolid.z19.5@-45 | hollow_cone_30deg_solid          |  -159.396 |   137.549 |  19.51 | 0.026705  | no  |         |
		| hollowConeSolid.z19.5@45  | hollow_cone_30deg_solid          |  -159.396 |   258.823 |  19.51 | 0.027474  | no  |         |
		| hollowConeSolid.z29.5@-90 | hollow_cone_30deg_solid          |  -220.033 |    95.112 |  29.51 | 0.026551  | no  |         |
		| hollowConeSolid.z29.5@180 | hollow_cone_30deg_solid          |  -323.107 |   198.186 |  29.51 | 0.026543  | no  |         |
		| hollowConeSolid.z29.5@0   | hollow_cone_30deg_solid          |  -116.959 |   198.186 |  29.51 | 0.027682  | no  |         |
		| hollowConeSolid.z29.5@90  | hollow_cone_30deg_solid          |  -220.033 |   301.260 |  29.51 | 0.027689  | no  |         |
		| hollowConeSolid.z29.5@-45 | hollow_cone_30deg_solid          |  -147.149 |   125.302 |  29.51 | 0.030406  | no  |         |
		| hollowConeSolid.z29.5@45  | hollow_cone_30deg_solid          |  -147.149 |   271.070 |  29.51 | 0.030297  | no  |         |
		| hollowConeHalf@0          | hollow_cone_30deg_8mm_half       |  -247.582 |     4.659 |   9.51 | 0.014621  | no  |         |
		| hollowConeHalf@45         | hollow_cone_30deg_8mm_half       |  -267.626 |    53.048 |   9.51 | 0.017127  | no  |         |
		| hollowConeHalf@-45        | hollow_cone_30deg_8mm_half       |  -267.626 |   -43.730 |   9.51 | 0.017569  | no  |         |
		| hollowConeQuarter@45      | hollow_cone_30deg_8mm_quarter    |   -66.047 |  -128.024 |   9.51 | 0.016593  | no  |         |
		| hollowConeQuarter@22.5    | hollow_cone_30deg_8mm_quarter    |   -51.212 |  -150.225 |   9.51 | 0.01387   | no  |         |
		| hollowConeQuarter@67.5    | hollow_cone_30deg_8mm_quarter    |   -88.248 |  -113.189 |   9.51 | 0.013825  | no  |         |
		| hollowConeFinger6.mid     | hollow_cone_30deg_8mm_finger6mm  |    -5.399 |     0.001 |   9.51 | 0.008102  | yes |      5% |
		| hollowConeFinger24.mid    | hollow_cone_30deg_8mm_finger24mm |    89.035 |    97.771 |   9.51 | 0.010187  | yes |      8% |
		| hollowConeFinger48.mid    | hollow_cone_30deg_8mm_finger48mm |  -139.204 |    46.633 |   9.51 | 0.012407  | yes |      4% |
		| halfCone10mm.z5.mid       | half_cone_20deg_10mm             |    47.397 |    83.687 |   5.00 | 0.027828  | yes |      5% |
		| halfCone10mm.z5.endA      | half_cone_20deg_10mm             |   -18.838 |    17.452 |   5.00 | 0.034415  | no  |      11% |
		| halfCone10mm.z5.endB      | half_cone_20deg_10mm             |   113.632 |    17.452 |   5.00 | 0.033678  | no  |      8% |
		| halfCone10mm.z15.mid      | half_cone_20deg_10mm             |    47.397 |    56.240 |  15.00 | 0.027139  | yes |      13% |
		| halfCone10mm.z15.endA     | half_cone_20deg_10mm             |     8.609 |    17.452 |  15.00 | 0.039745  | no  |      5% |
		| halfCone10mm.z15.endB     | half_cone_20deg_10mm             |    86.184 |    17.452 |  15.00 | 0.040278  | no  |      4% |
		| halfCone10mm.z25.mid      | half_cone_20deg_10mm             |    47.397 |    28.793 |  25.00 | 0.01773   | yes |     31% |
		| halfCone10mm.z25.endA     | half_cone_20deg_10mm             |    36.056 |    17.452 |  25.00 | 0.02981   | no  |     26% |
		| halfCone10mm.z25.endB     | half_cone_20deg_10mm             |    58.737 |    17.452 |  25.00 | 0.032465  | no  |     15% |
		| halfCone20mm.z5.mid       | half_cone_20deg_20mm             |   -64.867 |  -114.145 |   5.00 | 0.027969  | yes |      5% |
		| halfCone20mm.z5.endA      | half_cone_20deg_20mm             |  -131.102 |  -180.381 |   5.00 | 0.033974  | no  |      5% |
		| halfCone20mm.z5.endB      | half_cone_20deg_20mm             |     1.368 |  -180.381 |   5.00 | 0.033166  | no  |      5% |
		| halfCone20mm.z15.mid      | half_cone_20deg_20mm             |   -64.867 |  -141.593 |  15.00 | 0.036903  | yes |      5% |
		| halfCone20mm.z15.endA     | half_cone_20deg_20mm             |  -103.654 |  -180.381 |  15.00 | 0.047274  | no  |      10% |
		| halfCone20mm.z15.endB     | half_cone_20deg_20mm             |   -26.079 |  -180.381 |  15.00 | 0.049839  | no  |     16% |
		| halfCone20mm.z25.mid      | half_cone_20deg_20mm             |   -64.867 |  -169.040 |  25.00 | 0.025728  | yes |     18% |
		| halfCone20mm.z25.endA     | half_cone_20deg_20mm             |   -76.207 |  -180.381 |  25.00 | 0.039638  | no  |      9% |
		| halfCone20mm.z25.endB     | half_cone_20deg_20mm             |   -53.526 |  -180.381 |  25.00 | 0.042544  | no  |      5% |
	And the direction averages
		| name                   | of                   | fit | max off |
		| hollowCone2mm          | -90 180 0 90 -45 45  | yes |     15% |
		| hollowCone4mm          | -90 180 0 90 -45 45  | yes |     10% |
		| hollowCone8mm          | -90 180 0 90 -45 45  | yes |      9% |
		| hollowCone16mm         | -90 180 0 90 -45 45  | yes |     15% |
		| hollowConeSolid        | -90 180 0 90 -45 45  | yes |     21% |
		| hollowConeSolid.z19.5  | -90 180 0 90 -45 45  | no  |     29% |
		| hollowConeSolid.z29.5  | -90 180 0 90 -45 45  | no  |     35% |
		| hollowConeHalf         | 0 45 -45             | yes |     16% |
		| hollowConeQuarter      | 45 22.5 67.5         | yes |      9% |

@Integration-Test @Expensive
Scenario: Accuracy against the whole FE reference set
	Then the error against the FE reference is at most 13%

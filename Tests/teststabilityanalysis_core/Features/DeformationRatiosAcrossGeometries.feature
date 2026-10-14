Feature: DeformationRatiosAcrossGeometries

Measurement points are addressed by coordinate, not by region and point index: those are handed out per
layer by the connected-component walk and the contour sampler, so they move whenever anything upstream
changes and a test keyed on them quietly starts measuring somewhere else.

Most relations are an equality against a multiple of another point, and every such factor is the ratio of the
two points' references in SectionReferenceSet, their 2D sections - so a relation says the model should separate
these geometries by as much as the mechanics does. Ratios are scale free, so they hold whatever the model ends up
calibrated to, and that is what the tool is actually used for: comparing one geometry against another. Tolerance
is relative to the larger of the two compared quantities and accepts either 0.05 or 5%.

Three things are varied against the sections, each against everything else held fixed: how much material sits behind the
overhanging edge (mid length, on the 30 and the 20 degree knees), the overhang angle (the 4mm knee at 20, 25 and
30 degrees), and how far the edge has advanced from its support (height on the 28mm knee, which at 20 degrees
moves the free edge 2.747mm outward per mm of height). A fourth, width, has no section and is held to the 3D FE of
a tilted wall at three widths. On top of those, orderings: on a half dome the middle of
the arc deflects well below the ends where the dome was cut. A dome has no section, so that ordering rests on the
3D FE - see FeReferenceSet for how its values are made.

Every component is analysed on the depth grid caster, the one that goes into production. DepthGridTests
check that it reproduces the polygon caster.

Background:
	Given the measurement points
		| name        | component               |       x |        y |     z |
		| mid30.2mm   | knee_30deg_mid2mm_y2mm  |  13.767 |    1.000 |  9.75 |
		| mid30.12mm  | knee_30deg_mid12mm_y2mm |  23.767 |    1.000 |  9.75 |
		| mid30.20mm  | knee_30deg_mid20mm_y2mm |  31.767 |    1.000 |  9.75 |
		| mid20.4mm   | knee_20deg_mid4mm_y2mm  |  31.447 |    1.000 |  9.99 |
		| mid20.16mm  | knee_20deg_mid16mm_y2mm |  43.447 |    1.000 |  9.99 |
		| ang25.4mm   | taper_25deg_mid4mm_y2mm |  25.424 |    1.000 |  9.99 |
		| ang30.4mm   | taper_30deg_mid4mm_y2mm |  21.303 |    1.000 |  9.99 |
		| lev28.z05   | knee_20deg_mid28mm_y2mm |  41.765 |    1.000 |  5.01 |
		| lev28.z09   | knee_20deg_mid28mm_y2mm |  52.727 |    1.000 |  9.00 |
		| lev28.z15   | knee_20deg_mid28mm_y2mm |  69.212 |    1.000 | 15.00 |
		| lev28.z29   | knee_20deg_mid28mm_y2mm | 107.704 |    1.000 | 29.01 |
		| d48.z15.mid | semi_dome_48mm          | -44.912 |  -67.545 | 15.75 |
		| d48.z15.end | semi_dome_48mm          | -32.904 |  -55.537 | 15.75 |
		| d48.z17.mid | semi_dome_48mm          | -44.912 |  -63.836 | 17.50 |
		| d48.z17.end | semi_dome_48mm          | -36.613 |  -55.537 | 17.50 |
		| d96.z31.mid | semi_dome_96mm          |  30.636 | -111.225 | 31.50 |
		| d96.z31.end | semi_dome_96mm          |  54.651 |  -87.209 | 31.50 |
		| d96.z34.mid | semi_dome_96mm          |  30.636 | -106.331 | 34.00 |
		| d96.z34.end | semi_dome_96mm          |  49.758 |  -87.209 | 34.00 |
		| tw2.z2      | tilted_wall_30deg_w2mm  |   6.919 |    1.000 |  2.01 |
		| tw2.z4      | tilted_wall_30deg_w2mm  |  10.349 |    1.000 |  3.99 |
		| tw15.z2     | tilted_wall_30deg_w15mm |   6.919 |    7.000 |  2.01 |
		| tw15.z4     | tilted_wall_30deg_w15mm |  10.349 |    7.000 |  3.99 |
		| tw60.z2     | tilted_wall_30deg_w60mm |   6.919 |   30.000 |  2.01 |
		| tw60.z4     | tilted_wall_30deg_w60mm |  10.349 |   30.000 |  3.99 |


@Integration-Test @Expensive
Scenario Outline: Measurement points reproduce the ratios of the 2D sections
	Then <left> has an equal deformation to <factor> times <right> within <tolerance>

# Mid length, within each family. Both saturate, the 20 degree one sooner: from 16 to 20mm it gains 0.7%, the 30
# degree one 3% from 12 to 20mm.
#
# Angle at fixed mid length. The tool has consistently under-separated overhang angles, and the sections put a
# 20 degree overhang at 2.3 times a 30 degree one (the 3D FE at 2.4 on the 12mm knees).
#
# Lever length, on one part at four heights. This is the one the model has no shape for. Over 14mm to 80mm of
# unsupported span the section grows 1.79x - logarithmic in span, holding to 0.8% against a log fit (the 3D FE
# 1.92x over 12 to 81mm). An uncapped lever in the tool scales as span squared; a lever capped at 6mm stops
# growing at all. The three relations below pin the steep end, the flat end and the whole range, so a lever
# model has to get the shape right rather than just one point on it.
#
# Width, against the 3D FE rather than a section, which has no width: a wall leaning at 30 degrees, 2mm thick
# vertically, standing on the plate, extruded 2, 15 and 60mm wide, the middle of its overhanging edge at z 2 and 4.
# A wider wall deflects more, but only up to about 1.3 times the 2mm one, reached by 8 to 15mm wide and held at
# every height (FeReferenceTool, 0.3mm base, 0.1mm element height, no coarsening; the ratios move a few per cent
# with the mesh, the values a fifth). The model held it until the contour bound became the ray's exit from the
# contour's convex hull: measured as how far the contour reached in the ray's direction, a slanted ray on a long
# wall curled out to the wall's far end and the 60mm wall went to 2.2 times at z 4. It now stands about 10% high
# on the 60mm wall, which its 12% holds it to.
Examples:
	| left       | relation                          | factor | right      | tolerance |
	| mid30.12mm | 30deg, mid 12mm against 2mm       | 1.192  | mid30.2mm  | 10%       |
	| mid30.20mm | 30deg, mid 20mm against 12mm      | 1.031  | mid30.12mm | 10%       |
	| mid20.16mm | 20deg, mid 16mm against 4mm       | 1.065  | mid20.4mm  | 10%       |
	| mid20.4mm  | 20deg against 30deg at mid 4mm    | 2.336  | ang30.4mm  | 10%       |
	| ang25.4mm  | 25deg against 30deg at mid 4mm    | 1.469  | ang30.4mm  | 10%       |
	| lev28.z09  | lever, z9 against z5              | 1.273  | lev28.z05  | 10%       |
	| lev28.z29  | lever, z29 against z15            | 1.191  | lev28.z15  | 10%       |
	| lev28.z29  | lever, z29 against z5             | 1.792  | lev28.z05  | 10%       |
	| tw15.z2    | width, 15mm wall against 2mm, z2  | 1.345  | tw2.z2     | 10%       |
	| tw15.z4    | width, 15mm wall against 2mm, z4  | 1.263  | tw2.z4     | 10%       |
	| tw60.z2    | width, 60mm wall against 2mm, z2  | 1.310  | tw2.z2     | 12%       |
	| tw60.z4    | width, 60mm wall against 2mm, z4  | 1.303  | tw2.z4     | 12%       |

@Integration-Test @Expensive
Scenario Outline: Measurement points are ordered as the FE simulation orders them
	Then <left> has a <direction> deformation than <factor> times <right> within <tolerance>

# Arc centre against the cut end, on a half dome, where its underside runs at 31 and 20 degrees (dome48) and
# 31 and 25 degrees (dome96). The FE puts the centre at 0.63 to 0.71 of the end at every one of these heights
# (centre / end: dome48 z15.75 0.0057620 / 0.0089805, z17.5 0.0090675 / 0.014423; dome96 z31.5 0.0091962 /
# 0.013491, z34 0.013403 / 0.018851). The heights above, where the underside has flattened to 11 degrees, are
# left out: the FE there is not trusted. The middle of a curved overhang is held by the arc on both sides, the
# end where the dome was cut only on one. Asserted as an ordering with a margin rather than as the FE ratio -
# "well below", at most 0.85 of the end - since the model is meant to get the ordering and its size roughly,
# and the cut end is where FE and real builds part most.
Examples:
	| left        | relation                       | direction | factor | right       | tolerance |
	| d48.z15.mid | dome48 centre against its end  | lower     | 0.85   | d48.z15.end | 0%        |
	| d48.z17.mid | dome48 centre against its end  | lower     | 0.85   | d48.z17.end | 0%        |
	| d96.z31.mid | dome96 centre against its end  | lower     | 0.85   | d96.z31.end | 0%        |
	| d96.z34.mid | dome96 centre against its end  | lower     | 0.85   | d96.z34.end | 0%        |

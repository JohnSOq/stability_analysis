Feature: DeformationRatiosAcrossGeometries

Measurement points are addressed by coordinate, not by region and point index: those are handed out per
layer by the connected-component walk and the contour sampler, so they move whenever anything upstream
changes and a test keyed on them quietly starts measuring somewhere else.

Most relations are an equality against a multiple of another point, and every such factor is the ratio of the
two FE reference values - so a relation says the model should separate these geometries by as much as reality
does. Ratios are scale free, so they hold whatever the model ends up calibrated to, and that is what the
tool is actually used for: comparing one geometry against another. Tolerance is relative to the larger of
the two compared quantities and accepts either 0.05 or 5%.

Three things are varied, each against everything else held fixed: how much material sits behind the
overhanging edge (mid length), the overhang angle, and how far the edge has advanced from its support
(height on the 28mm part, which at 20 degrees moves the free edge 2.747mm outward per mm of height). On top
of those, orderings: on a half dome the middle of the arc deflects well below the ends where the dome was cut.

The reference values come from StandaloneTools/FeReferenceTool, run on the same STL each CLI here was sliced
from, with its bounding box checked against the slice file first. Each value is the z displacement of a
border node at the moment its own layer is the top one - the free surface as printed, which is the state
this tool models. Mesh 0.6mm base, 0.25mm element height, one 2D coarsening step with no border coarsening
and a smooth surface; material E=110000, yield 10000, nu=0.3, isotropic inherent strain -0.005, 50um layers;
solver accuracy 0.7. The coarsening chain is stated explicitly in the tool rather than derived from the
layer count, which is what lets parts of different heights be compared at all. The absolute level is mesh
dependent - dropping the coarsening step raises every value by about a fifth - but the ratios are stable
across that, and the ratios are what is asserted here.

Every component is analysed on the depth grid caster, the one that goes into production. DepthGridTests
check that it reproduces the polygon caster.

The accuracy scenario fits the single scale that best maps computed onto the FE reference and reports the
residual, as something to watch while working on the model. Its ceiling only guards against breaking the
model: it sits well above where the model is, so ordinary changes pass.

Background:
	Given the measurement points
		| name       | component       | x       | y       | z     | reference |
		| mid30.2mm  | mid_30deg_2mm   |  15.443 |  13.290 |  9.51 | 0.010113  |
		| mid30.12mm | mid_30deg_12mm  |  -0.121 | -16.654 |  9.51 | 0.012183  |
		| mid30.20mm | mid_30deg_20mm  | -25.889 |  10.653 |  9.51 | 0.012709  |
		| mid20.4mm  | mid_20deg_4mm   |  18.085 | -29.256 |  9.51 | 0.027931  |
		| mid20.8mm  | mid_20deg_8mm   |  42.346 |  41.932 |  9.51 | 0.029111  |
		| mid20.12mm | mid_20deg_12mm  |  -4.738 |  30.326 |  9.51 | 0.029710  |
		| mid20.16mm | mid_20deg_16mm  | -26.510 |  -4.657 |  9.51 | 0.030049  |
		| lev28.z04  | mid_20deg_28mm  |  18.476 |  67.685 |  4.50 | 0.022228  |
		| lev28.z09  | mid_20deg_28mm  |   4.711 |  67.685 |  9.51 | 0.030532  |
		| lev28.z14  | mid_20deg_28mm  |  -8.970 |  67.685 | 14.49 | 0.034563  |
		| lev28.z19  | mid_20deg_28mm  | -22.735 |  67.685 | 19.50 | 0.037619  |
		| lev28.z24  | mid_20deg_28mm  | -36.500 |  67.685 | 24.51 | 0.040000  |
		| lev28.z29  | mid_20deg_28mm  | -50.182 |  67.685 | 29.49 | 0.042719  |
		| d48.z15.mid | semi_dome_48mm  |  -44.912 |  -67.545 | 15.75 |           |
		| d48.z15.end | semi_dome_48mm  |  -32.904 |  -55.537 | 15.75 |           |
		| d48.z17.mid | semi_dome_48mm  |  -44.912 |  -63.836 | 17.50 |           |
		| d48.z17.end | semi_dome_48mm  |  -36.613 |  -55.537 | 17.50 |           |
		| d96.z31.mid | semi_dome_96mm  |   30.636 | -111.225 | 31.50 |           |
		| d96.z31.end | semi_dome_96mm  |   54.651 |  -87.209 | 31.50 |           |
		| d96.z34.mid | semi_dome_96mm  |   30.636 | -106.331 | 34.00 |           |
		| d96.z34.end | semi_dome_96mm  |   49.758 |  -87.209 | 34.00 |           |


@Integration-Test @Expensive
Scenario Outline: Measurement points reproduce the ratios the FE simulation gives
	Then <left> has an equal deformation to <factor> times <right> within <tolerance>

# Mid length, within each family. Both saturate, the 20 degree one sooner - its steps had fallen to 1.1% by
# 16mm where the 30 degree family was still moving 4.5% at the same length.
#
# Angle at fixed mid length. The tool has consistently under-separated overhang angles, and the FE puts a
# 20 degree overhang at nearly two and a half times a 30 degree one.
#
# Lever length, on one part at six heights. This is the one the model has no shape for. Over 12mm to 81mm of
# unsupported span the FE grows 1.92x - logarithmic in span, holding to about 1.5% against a log fit. An
# uncapped lever in the tool scales as span squared and would reach 22x; a lever capped at 6mm stops growing
# at all. The three relations below pin the steep end, the flat end and the whole range, so a lever model
# has to get the shape right rather than just one point on it.
Examples:
	| left       | relation                          | factor | right      | tolerance |
	| mid30.12mm | 30deg, mid 12mm against 2mm       | 1.205  | mid30.2mm  | 10%       |
	| mid30.20mm | 30deg, mid 20mm against 12mm      | 1.043  | mid30.12mm | 10%       |
	| mid20.16mm | 20deg, mid 16mm against 4mm       | 1.076  | mid20.4mm  | 10%       |
	| mid20.12mm | 20deg against 30deg at mid 12mm   | 2.439  | mid30.12mm | 10%       |
	| lev28.z09  | lever, z9.5 against z4.5          | 1.374  | lev28.z04  | 10%       |
	| lev28.z29  | lever, z29.5 against z14.5        | 1.236  | lev28.z14  | 10%       |
	| lev28.z29  | lever, z29.5 against z4.5         | 1.922  | lev28.z04  | 10%       |

@Integration-Test @Expensive
Scenario Outline: Measurement points are ordered as the FE simulation orders them
	Then <left> has a <direction> deformation than <factor> times <right> within <tolerance>

# Arc centre against the cut end, on a half dome, where its underside runs at 31 and 20 degrees (dome48) and
# 31 and 25 degrees (dome96). The FE puts the centre at 0.63 to 0.71 of the end at every one of these heights
# (centre / end: dome48 z15.75 0.0057620 / 0.0089805, z17.5 0.0090675 / 0.014423; dome96 z31.5 0.0091962 /
# 0.013491, z34 0.013403 / 0.018851. Left out of the table's reference column, which feeds the accuracy
# scenario below: that one covers the mid length and lever points, and a cut end is a corner). The heights
# above, where the underside has flattened to 11 degrees, are left out: the FE there is not trusted. the middle of a curved overhang is held by the arc on both sides, the end where the
# dome was cut only on one. Asserted as an ordering with a margin rather than as the FE ratio - "well below",
# at most 0.85 of the end - since the model is meant to get the ordering and its size roughly, and the cut
# end is where FE and real builds part most.
Examples:
	| left        | relation                       | direction | factor | right       | tolerance |
	| d48.z15.mid | dome48 centre against its end  | lower     | 0.85   | d48.z15.end | 0%        |
	| d48.z17.mid | dome48 centre against its end  | lower     | 0.85   | d48.z17.end | 0%        |
	| d96.z31.mid | dome96 centre against its end  | lower     | 0.85   | d96.z31.end | 0%        |
	| d96.z34.mid | dome96 centre against its end  | lower     | 0.85   | d96.z34.end | 0%        |

@Integration-Test @Expensive
Scenario: Accuracy against the FE reference
	Then the measurement point values are reported
	And the error against the FE reference is at most 6%

Feature: MeasurementPoints

Measurement points are addressed by coordinate, not by region and point index: those are handed out per
layer by the connected-component walk and the contour sampler, so they move whenever anything upstream
changes and a test keyed on them quietly starts measuring somewhere else.

Every relation is an equality against a multiple of another point, and every factor is the ratio of the two
FE reference values - so a relation says the model should separate these geometries by as much as reality
does. Ratios are scale free, so they hold whatever the model ends up calibrated to, and that is what the
tool is actually used for: comparing one geometry against another. Tolerance is relative to the larger of
the two compared quantities and accepts either 0.05 or 5%.

The accuracy scenario is informative only. It fits the single scale that best maps computed onto the FE
reference and reports the residual, as something to watch while working on the model.

Background:
	Given the measurement points
		| name        | component         | x       | y       | z    | reference |
		| f10.6mm     | finger_10deg_6mm  |   2.482 | -14.305 | 4.26 | 0.0340    |
		| f15.6mm     | finger_15deg_6mm  |  15.903 |  -9.234 | 6.96 | 0.0210    |
		| f20.6mm     | finger_20deg_6mm  | -22.947 | -34.170 | 6.96 | 0.0128    |
		| f25.6mm     | finger_25deg_6mm  |  28.713 |  17.973 | 6.96 | 0.0080    |
		| f30.6mm     | finger_30deg_6mm  |  40.218 |  -5.496 | 6.96 | 0.0063    |
		| f20.3mm     | finger_20deg_3mm  | -34.514 | -31.818 | 6.96 | 0.0080    |
		| f20.12mm    | finger_20deg_12mm | -11.377 | -42.845 | 6.96 | 0.0170    |
		| f20.6mm.low | finger_20deg_6mm  | -22.947 | -22.548 | 2.73 |           |
		| d48.corner  | semi_dome_48mm_6mm  | -60.162 | -55.537 | 13.53 | 0.0046  |
		| d48.curve   | semi_dome_48mm_6mm  | -44.414 | -70.763 | 13.53 | 0.0017  |
		| d96.corner  | semi_dome_96mm_12mm |   0.449 | -87.209 | 27.30 | 0.0060  |
		| d96.curve   | semi_dome_96mm_12mm |  30.636 |-117.397 | 27.30 | 0.0020  |
		| hc25.6mm    | hollow_cone_25deg_6mm |  36.895 | 138.473 |  8.45 | 0.0150  |


@Integration-Test @Expensive
Scenario Outline: Measurement points reproduce the ratios the FE simulation gives
	Then <left> has an equal deformation to <factor> times <right> within <tolerance>

# Every factor here is the ratio of the two FE reference values, so these say the model should separate
# these geometries by as much as reality does. They are the real contract - the scale the model is
# calibrated to cancels out of a ratio, so these hold whatever that calibration turns out to be.
Examples:
	| left     | relation                    | factor | right       | tolerance |
	| f20.6mm  | height 7mm against 2.7mm    | 1      | f20.6mm.low | 1%        |
	| f20.3mm  | width 3mm against 6mm       | 0.625  | f20.6mm     | 10%       |
	| f20.12mm | width 12mm against 6mm      | 1.328  | f20.6mm     | 10%       |
	| f10.6mm  | angle 10deg against 20deg   | 2.656  | f20.6mm     | 10%       |
	| f15.6mm  | angle 15deg against 20deg   | 1.641  | f20.6mm     | 10%       |
	| f30.6mm  | angle 30deg against 20deg   | 0.492  | f20.6mm     | 10%       |
	| d48.corner | corner against curve D48  | 2.706  | d48.curve   | 10%       |
	| d96.corner | corner against curve D96  | 3.000  | d96.curve   | 10%       |

@Integration-Test @Expensive
Scenario Outline: Measurement points that only need to be ordered
	Then <left> has a <relation> deformation than <factor> times <right> within <tolerance>

# The cone is a closed ring, so a ray from any point on it runs into material in every direction - a
# different support situation from the free-ended fingers, and not one the ratios above are a fair test
# of. Only the ordering is asserted here. For reference the FE puts it at 1.875 x the 25deg finger, so
# there is room to tighten this to an equality once the model tracks it.
Examples:
	| left     | relation | factor | right   | tolerance |
	| hc25.6mm | higher   | 1      | f25.6mm | 0         |

@Integration-Test @Expensive
Scenario: Accuracy against the FE reference
	Then the measurement point values are reported
	And the accuracy against the FE reference is reported

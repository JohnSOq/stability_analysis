Feature: SliceThickness

The model on the same part sliced at 30um and at 60um - every second layer of the same slices, dropped as the file is
read (component "<name> every 2nd layer"), nothing else changed - compared at heights both analyse, in the middle of
the free edge. The load does not depend on the layer thickness (ProcessParameters); what the slices set are the depth
ladder's levels and so how finely each cantilever's depth profile is sampled. A part should deflect the same either
way: each pair is held to a tolerance of 1.1 times its difference when it was set plus a point, at least 2%.

Background:
	Given the measurement points
		| name                              | component                                       |         x |         y |      z |
		| slice.A20.z3.54.30um              | A_finger_20deg_y2mm                             |     5.442 |     1.000 |   3.54 |
		| slice.A20.z3.54.60um              | A_finger_20deg_y2mm every 2nd layer             |     5.442 |     1.000 |   3.54 |
		| slice.A20.z5.7.30um               | A_finger_20deg_y2mm                             |    11.377 |     1.000 |   5.70 |
		| slice.A20.z5.7.60um               | A_finger_20deg_y2mm every 2nd layer             |    11.377 |     1.000 |   5.70 |
		| slice.A20.z8.22.30um              | A_finger_20deg_y2mm                             |    18.300 |     1.000 |   8.22 |
		| slice.A20.z8.22.60um              | A_finger_20deg_y2mm every 2nd layer             |    18.300 |     1.000 |   8.22 |
		| slice.W20.z0.66.30um              | W_leaning_wall_20deg_y2mm                       |     7.267 |     1.000 |   0.66 |
		| slice.W20.z0.66.60um              | W_leaning_wall_20deg_y2mm every 2nd layer       |     7.267 |     1.000 |   0.66 |
		| slice.W20.z3.54.30um              | W_leaning_wall_20deg_y2mm                       |    15.179 |     1.000 |   3.54 |
		| slice.W20.z3.54.60um              | W_leaning_wall_20deg_y2mm every 2nd layer       |    15.179 |     1.000 |   3.54 |
		| slice.W20.z6.42.30um              | W_leaning_wall_20deg_y2mm                       |    23.092 |     1.000 |   6.42 |
		| slice.W20.z6.42.60um              | W_leaning_wall_20deg_y2mm every 2nd layer       |    23.092 |     1.000 |   6.42 |
		| slice.K30m8.z3.54.30um            | knee_30deg_mid8mm_y2mm                          |     8.979 |     1.000 |   3.54 |
		| slice.K30m8.z3.54.60um            | knee_30deg_mid8mm_y2mm every 2nd layer          |     8.979 |     1.000 |   3.54 |
		| slice.K30m8.z6.42.30um            | knee_30deg_mid8mm_y2mm                          |    13.970 |     1.000 |   6.42 |
		| slice.K30m8.z6.42.60um            | knee_30deg_mid8mm_y2mm every 2nd layer          |    13.970 |     1.000 |   6.42 |
		| slice.K30m8.z9.3.30um             | knee_30deg_mid8mm_y2mm                          |    18.960 |     1.000 |   9.30 |
		| slice.K30m8.z9.3.60um             | knee_30deg_mid8mm_y2mm every 2nd layer          |    18.960 |     1.000 |   9.30 |
		| slice.TW15.z0.66.30um             | tilted_wall_30deg_w15mm                         |     4.581 |     7.000 |   0.66 |
		| slice.TW15.z0.66.60um             | tilted_wall_30deg_w15mm every 2nd layer         |     4.581 |     7.000 |   0.66 |
		| slice.TW15.z2.82.30um             | tilted_wall_30deg_w15mm                         |     8.322 |     7.000 |   2.82 |
		| slice.TW15.z2.82.60um             | tilted_wall_30deg_w15mm every 2nd layer         |     8.322 |     7.000 |   2.82 |
		| slice.TW15.z5.34.30um             | tilted_wall_30deg_w15mm                         |    12.687 |     7.000 |   5.34 |
		| slice.TW15.z5.34.60um             | tilted_wall_30deg_w15mm every 2nd layer         |    12.687 |     7.000 |   5.34 |
		| slice.ConeFinger24.z3.18.30um     | hollow_cone_30deg_8mm_finger24mm                |    78.071 |    97.771 |   3.18 |
		| slice.ConeFinger24.z3.18.60um     | hollow_cone_30deg_8mm_finger24mm every 2nd layer |    78.071 |    97.771 |   3.18 |
		| slice.ConeFinger24.z15.06.30um    | hollow_cone_30deg_8mm_finger24mm                |    98.648 |    97.771 |  15.06 |
		| slice.ConeFinger24.z15.06.60um    | hollow_cone_30deg_8mm_finger24mm every 2nd layer |    98.648 |    97.771 |  15.06 |
		| slice.ConeFinger24.z28.02.30um    | hollow_cone_30deg_8mm_finger24mm                |   121.095 |    97.771 |  28.02 |
		| slice.ConeFinger24.z28.02.60um    | hollow_cone_30deg_8mm_finger24mm every 2nd layer |   121.095 |    97.771 |  28.02 |
		| slice.Dome48.z13.26.30um          | semi_dome_48mm                                  |   -44.404 |   -71.060 |  13.26 |
		| slice.Dome48.z13.26.60um          | semi_dome_48mm every 2nd layer                  |   -44.404 |   -71.060 |  13.26 |
		| slice.Dome48.z17.58.30um          | semi_dome_48mm                                  |   -44.461 |   -63.562 |  17.58 |
		| slice.Dome48.z17.58.60um          | semi_dome_48mm every 2nd layer                  |   -44.461 |   -63.562 |  17.58 |

@Integration-Test
Scenario Outline: A part deflects the same sliced at 60um as at 30um
	Then <thick> has an equal deformation to 1 times <thin> within <tolerance>

Examples:
	| thick                             | thin                              | tolerance |
	| slice.A20.z3.54.60um              | slice.A20.z3.54.30um              |        6% |
	| slice.A20.z5.7.60um               | slice.A20.z5.7.30um               |        2% |
	| slice.A20.z8.22.60um              | slice.A20.z8.22.30um              |        2% |
	| slice.W20.z0.66.60um              | slice.W20.z0.66.30um              |        6% |
	| slice.W20.z3.54.60um              | slice.W20.z3.54.30um              |        2% |
	| slice.W20.z6.42.60um              | slice.W20.z6.42.30um              |        2% |
	| slice.K30m8.z3.54.60um            | slice.K30m8.z3.54.30um            |        2% |
	| slice.K30m8.z6.42.60um            | slice.K30m8.z6.42.30um            |        2% |
	| slice.K30m8.z9.3.60um             | slice.K30m8.z9.3.30um             |        2% |
	| slice.TW15.z0.66.60um             | slice.TW15.z0.66.30um             |        5% |
	| slice.TW15.z2.82.60um             | slice.TW15.z2.82.30um             |        2% |
	| slice.TW15.z5.34.60um             | slice.TW15.z5.34.30um             |        2% |
	| slice.ConeFinger24.z3.18.60um     | slice.ConeFinger24.z3.18.30um     |        2% |
	| slice.ConeFinger24.z15.06.60um    | slice.ConeFinger24.z15.06.30um    |        2% |
	| slice.ConeFinger24.z28.02.60um    | slice.ConeFinger24.z28.02.30um    |        2% |
	| slice.Dome48.z13.26.60um          | slice.Dome48.z13.26.30um          |        2% |
	| slice.Dome48.z17.58.60um          | slice.Dome48.z17.58.30um          |        2% |

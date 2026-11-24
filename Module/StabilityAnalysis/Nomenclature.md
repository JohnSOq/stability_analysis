# The stability analysis model - how it works and what its terms mean

> Maintained together with the model: a change to the model updates this file in the same change. Each concept has
> one name here; the name it has in the code is given alongside. "Since" gives when a term entered the model;
> 2026-10-13 marks the working tree.

Units are mm and rad. Values in *italics* are the ones the tests and `Program.cs` use.

---

## 1. What the model computes

At every point along the **free edge** of every analysed layer - the part of the layer's contour that overhangs - the
model estimates how far that edge rises when the **sheet** of freshly re-melted material on top shrinks. That rise is
the point's **deflection**, in mm. A large deflection means risk; the decisions downstream are made at about 0.1mm.

It does not solve an FE problem. Around each point it builds a small set of beams - **cantilevers** - from the
material below. It loads them with the sheet's shrinkage and solves for the point's motion.

## 2. The model in eight steps

1. **Contour points.** Along the free edge there is a **contour point** every *1mm*. The **analysis point** sits
   *0.3mm* inside it, along the **inward normal**. A point is **fully stable** and skipped when the material *0.2mm*
   below the top layer reaches out to it within 45 degrees, i.e. when the wall there is self-supporting.

2. **What lies below.** The **depth ladder** is a set of **levels** from just below the top layer down to the **probe
   window**, *30mm* deep. Each level is the region that is solid all the way from that depth up to the top layer. The
   **raw slices** are the layers below, one by one.

3. **Rays.** *40* **rays** start from the analysis point, every 9 degrees.
   - Each ray records where it enters each level. That gives the **depth profile**: how deep the material under the
     ray is, going inwards from the free edge.
   - The ray's **anchor** is where it first reaches the deepest level it reaches at all (its **MaxDepth**).
   - The ray leaves the top layer at its **exit**.

4. **Walk.** Sometimes a ray stays at its deepest level all the way out to its exit: a thin tilted wall, such as a
   cone or a finger. The ray then **walks** down the material below, layer by layer, for as long as it stays
   connected, down to the probe window or the part's bottom. How deep it gets is its **reached depth**; where it
   reached each depth is its **walk profile**. Where the walk carries the ray's end further out, its cantilever
   becomes longer and deeper.

5. **The point's cantilevers.** The rays that reach the deepest reached depth of the point, in the top layer or by
   walking, carry a cantilever. Together they are the **spider**.

6. **Each cantilever.** It is a beam from the free edge to its **end**: the anchor, or for a walked ray the walk's
   end. Its depth follows the depth profile and then the walk profile, plus the *0.3mm* **melt-pool lip** under it.
   Two things make its tip rise:
   - **Curl.** The shrinking sheet on top of the cantilever bends the cantilever itself, like a bimetal strip. Only
     the top layer shrinks, and only as one beam with the material under it, so a walked cantilever curls only
     its **curling part**. That part ends at the walk's first **bend**, where the wall turns back towards the free
     edge, or where the walk exceeds the **contour bound** - where the ray leaves the convex hull of the point's
     contour - whichever comes first. The model marks that end with a **cap node**. The **non-curling part** beyond
     lies under powder: it only adds to the cantilever's length and stiffness.
   - **Anchor rotation.** The sheet also shrinks on the **mid region**, the top layer behind the cantilever's end.
     That region curls up too, so the cantilever's end turns by theta. The cantilever follows as a rigid body, so its
     tip rises by theta·L. How much the end turns comes from the **anchor law**, fitted to 2D simulations of a
     **block**.

7. **Factorization.** At a curved free edge - a dome, a hole - more of the top layer can lie on the tip's side of a
   cantilever than on its end's side. That material shrinks too and pulls against the curl. Two **factors**,
   2A/(A+T), reduce the curl (**overhang factor**) and the anchor rotation (**mid factor**) there. On every straight
   extrusion they are exactly 1.

8. **Combine.** The spider's cantilevers are joined at the analysis point and share one motion of the point: its
   rise and its two tilts. Each brings its own full curl and its own anchor rotation, and resists the rise and the
   tilts with its own **stiffness terms**, taken from its depth profile; solving the 3x3 system finds the motion that
   balances them all, and its rise is the deflection.
   - A wider part has more cantilevers reaching the deepest depth at an angle, longer than the one along the normal,
     so it deflects more. How much more depends on its shape: from 2mm to 40mm wide, a 30 degree knee gained nothing,
     a finger 1.3-1.6 times, a wall 1.6 times (measured before the walk-based spider). The FE puts 10mm wide parts at
     1.28 times 2mm ones, and experiments show corners deflecting more than the middle of an edge. Width and corners
     are an open issue.

---

## 3. Sketches

### 3.1 Section along a ray: cantilever, mid region, plate

```
                analysis point (0.3 in from the free edge)
                 |
   free edge     v                                anchor = the cantilever's end
       |         .<-------------- lever L ------------>|<------------ span -------------->|
       v                                               |                                  | exit: the ray
  z -> +=====================sheet ts (0.1)============+==================================+ leaves the top
       |\      top layer                               |                                  | layer
       | \                                             |          mid region              |
  lip  |  \_   cantilever                        root  |                                  |
  0.3  |    \__                                  depth |                                  |
       +       \__        underside              h     |    body under the mid region     |
                  \__                                  |    (the anchor law's "block")    |
                     \__                               +                                  |
                        \______________________________|                                  |
                                                       |   stem                           |
   ====================================================+==================================+==== plate
```

### 3.2 What the anchor rotation is

```
  before shrinking:
        tip                       end
         +=========================+==================================+   top layer
          \__     cantilever       |          mid region              |
             \__                   |                                  |

  after (exaggerated): the sheet on the mid region curls it up like a bimetal strip. Its face, where the
  cantilever hangs, tilts by the ANCHOR ROTATION theta. The cantilever is carried along rigidly:

        tip  +  rises by theta·L
              ' .                       end
                  ' .                 +   <- turned by theta
                      ' .            /'========================+
                          ' .       /     mid region (curled)  |
```

The anchor rotation has been in the model since 2026-06. Its effect on the tip grows with the lever L. The end also
rises a little as a whole (the lift, section 6), which the model leaves out.

### 3.3 Plan view: rays, inward normal, overhang region and mid region

```
   ------------------------------------------+------------------------------------------   free edge
                                             | contour point
                                             o analysis point
                   ray at angle a  .        /|\
                               .           / | \        40 rays, 9 degrees apart
                           .              /  |  \
                       .                 /   | n = inward normal
       overhang region      x overhang middle
   - - - - - - - - - - - - - - - - - - - - - + - - - - - - - - - - - - - - - - - - - - - -   split: through the
       mid region                            x mid middle                                    cantilever's end,
                                             |                                               parallel to the free edge
   ------------------------------------------+------------------------------------------   contour, where the ray exits
```

- From each middle, a fan of rays runs to the top layer's contour, and every reach is projected on n.
- Reaches towards the cantilever's end add to **A**, reaches towards the tip add to **T**. The factor is 2A/(A+T)
  where T > A, otherwise 1.
- The mid middle's fan stops at the split on its tip side. The overhang middle's fan runs on into the mid region.

### 3.4 Depth ladder along a ray: anchor and cliff

```
  distance along the ray ->                anchor (where MaxDepth is first reached)
  +======+======+======+==================+===================== top layer (depth 0)
  |\_ level 0.1        |                   |
  |  \_______ level 0.2                    |
  |          \_______ level 0.3 = ramp end: the depth the ray holds up to the cliff (held depth)
  |                  \______________       |
  |                                 |______|  cliff: the deeper levels all start at the anchor,
  |                                        |  e.g. a finger running into its stem; next level = RampNextDepth
  =========================================+===================== MaxDepth
```

### 3.5 Walk down a thin tilted wall: cone and finger

```
  cone (tip at the bottom), radial ray              thin leaning finger, ray across it

  free edge +====+ <- exit   contour bound: the     free edge +====+ <- exit = contour bound
             \    \          far side of the ring              \    \
              \    \                                            \    \    the walk runs on past the bound,
               \    \   the walk ends at the                     \    \   under powder
                \____\  bottom, inside the bound                  \____\  <- the walk's end
  =================================== plate         =================================== plate

  [tip]-----------curl-----------[walk's end]       [tip]--curl--[cap node]--no curl--[walk's end]
```

The ray walks down the connected material layer by layer, from where it reached its MaxDepth, until the material
ends or the probe window or the part's bottom is reached. Where along the ray the material at each depth begins is
the walk profile: the cantilever's depth beyond its anchor follows it, so a wall that stays thin and then drops into
a stem stays thin up to the stem. The walked cantilever is the full wedge from the free edge to the walk's end: a
thin cone shell is treated as stiff as a solid wedge, which is how the model represents the ring's 3D stiffening. A
walked cantilever has no mid region.

The contour bound is where the ray leaves the convex hull of the point's own contour. Only the top layer shrinks, so
the curl stops at the cap node where the walk exceeds it - or earlier, at the first bend, where the wall turns back
towards the free edge and stops being one beam with the top layer (a wall dropping straight down is no bend: a
cone-like part may run at constant diameter for a while); past it the cantilever bends only as the rest of the spider makes it. On its own, a walked
finger's cantilever therefore deflects exactly as the unwalked one (`TaperProfileTests`); the walk only changes how
firmly it holds the point among the other cantilevers. Without the cap node the 2D error was 22%.

### 3.6 The block the anchor law was fitted to

```
                 span                                 sheet on the block's top only
   |<------------------------------>|
   +================================+---------------------------+  arm: the cantilever's root,
   |                                |  arm (no sheet)           | h  h deep, 4h long, free underneath
   |        block                   +---------------------------+
   |   (stands in for the mid       |   theta = the arm's rigid rotation
   |    region and the body below)  |
   +================================+   fixed underneath, 10mm below the top
```

---

## 4. Glossary

### Geometry

| Term | Code | Meaning | Since |
|---|---|---|---|
| Top layer | `layerIndex` | The layer being analysed. Everything else is read from the layers below it. | |
| Contour | `ContourAndHoles` | The boundary of the top layer: outer contours and holes. | |
| Free edge | | The part of the contour that overhangs. The cantilevers' tips lie on it. | |
| Plate | | The build plate. Rigid. | |
| Depth | | Distance below the top of the top layer. | |
| Depth ladder, level | `DepthLadderBuilder`, `depthLadder`, `LadderLevels` | Regions solid from a given depth up to the top layer. Spacing *0.1mm to 1mm deep, 0.2 to 2, 0.3 to 6, 0.5 beyond*, down to the probe window. | |
| Probe window | `ProbeWindowMm` (*30*) | How deep below the top layer the model looks. | |
| Raw slices | `SliceLevels`, `_sliceDepth` | The layers below, one by one. The walk uses them. | |

### Points and rays

| Term | Code | Meaning | Since |
|---|---|---|---|
| Contour point | `contourPoint` | A sample on the free edge, every *1mm*. | |
| Inward normal n | `inwardNormal`, `(nx, ny)` | Direction from the free edge into the part. | |
| Analysis point | `analysisPoint` | Where the rays start: *0.3mm* in along n (`contourOffset`). | |
| Fully stable point | `fullyStablePoint`, `StabilityValues.FullyStablePoint` | Self-supporting (45 degrees or steeper), not analysed: deflection 0, at its contour point, and marked in the results (`FullyStablePoint` in wholeJob.csv). Until 2026-10-22 the flag was never written - always False - and such a point read like an analysed one with 0. | flag written 2026-10-22 |
| Too thin | `structureTooThin`, `StabilityValues.TooThin` | No room under the contour point to place the analysis point inside the material; the point is analysed anyway and marked in the results (`TooThin`). Written since 2026-10-22, computed but dropped before. | 2026-10-22 |
| Ray | `Ray` | One of the *40* directions from the analysis point - or, with the fine fan, of *40* × its rays per sector. | |
| Exit | `ExitDistance` | Where the ray leaves the top layer, i.e. crosses the contour. | |
| Ray bound | `RayBoundMm` | How far any march along a ray may go: the depth map's diagonal. The map covers the whole part, so no ray is longer - in the top layer or walking down below it - and a ray ends where the part does: at the contour, or where its walk stops. Not a length of the model; it only keeps a march that leaves the grid without crossing a boundary finite. | 2026-10-15 |
| Depth profile | `DepthProfile`, `DepthProfileFalls` | How deep the material under the ray is, from the free edge inwards, read from the levels the ray enters - and, where the depth falls back, the levels it leaves: it steps down there. Until 2026-10-14 only where each level was first entered, so the profile could only deepen: a support, a rib or a tooth under a cantilever counted as that deep all the way to the anchor (a thin column under a 30mm finger, 5mm from its tip: -31% at the tip, now -2%). | 2026-09-26, falls 2026-10-14 |
| Depth fall, final entry | `FindDepthFalls`, `DepthSteps`, `LevelFinalEntry` | Where the depth under a ray falls back before its anchor - found where a cell of the depth map is clearly shallower than the first entries say and the layers agree - and, for every level, where its last stretch begins, the one it holds on to the anchor. Placed on the layers' own boundaries to 1um: where the ray crosses the level's deepest layer, checked just beyond, bisected where a layer in between decides; a level not held before is entered where it is first entered. Only for the spider's rays: done for every ray cast, and every level bisected, it made GMPPU 13 to 20 times slower; now a few per cent. A ray that only deepens has neither, its first entries saying all. | 2026-10-14 |
| MaxDepth | `MaxDepth` | The deepest level the ray reaches before its exit. | |
| Anchor | `AnchorDistance` | Where the ray first reaches its MaxDepth. | |
| Ramp end, cliff | `RampEndDepth`, `RampNextDepth`, `ResolveRampEndDepths`, `HeldLevelBeforeCliff` | Where the depth profile ends in a cliff into a deeper body, the ramp end is the depth the ray holds up to it: the deepest level it entered before the cliff window - the last *0.15mm* before the anchor, see cliff window - and the next level the first one after. A cliff is a step deeper than the ray's own slope could make: the deepest level entered in the window lies more than one ladder step below the held level's depth carried on to the anchor at the slope the ray reached it with (0 for a skin held from the start). Levels already under the analysis point are held, whatever the window. The depth at the anchor lies between the two. Read on the levels' final entries: a bump in front of the body is not its cliff (a column under a finger put it at 5.73 instead of 5.25mm). Until 2026-10-16 a binary search over the ladder cuts, the knee, found the ramp end; the held depth with a 0.02mm window gave the same depth on every reference point, the 0.15mm window and slope rule moved 49 points of the 2D set closer, up to 4 points, and none further. | 2026-09-18, 2026-10-09, final entries 2026-10-14, held depth 2026-10-16 |
| Held depth | `Ray.HeldDepth`, `HeldBeforeCliff` | The ramp end's held depth carried into the profile: where a cantilever ray's ramp ends deeper than a cliff in front of its anchor - its ramp depth set elsewhere, by a fall or a switch - the profile keeps the held depth up to the anchor and steps down there, instead of running a straight taper from the tip to the anchor's depth. 0 for a skin thinner than the first level. A thin skin running into a thin deep wall - a finger's edge along a 0.6mm support wall - had become a solid wedge down to the wall's foot every third or fourth layer, some 10000 times too stiff, and read ~0 where the FE has 0.08. Profile samples deeper than the held depth are the cliff itself, entered within its window, and stay out of the profile before the anchor: taken in, its deepest level made a taper of the skin up to the support's face. A 25 degree wedge on 56 degree fins, between two fins at z 16: one ray along the edge, 0.12mm of skin to a fin 2mm away, came out 300 times as stiff as its mirror, and the edge read 6% of the plain wedge where the FE has 31%; now 37%. | 2026-10-16, cliff samples out of the profile 2026-10-19 |
| Cliff window | `CliffWindowMm` (*0.15mm*) | How far before its anchor a ray may enter a level and still count as entering it at the anchor, the cliff: one melt track's width - a real cliff is that blurred in the part, and a few cells on the depth grid. A point closer to the stem than that - the 30 degree knees' first 0.3mm - reads its ramp's last level into the cliff and a level too thin: 0.0153 against 0.0111 at K30m4@3.24, stable either way; those points left the 2D set. | 2026-10-16 |
| Walk, unidirectional walk | `WalkLength`, `WalkDepth` | Following the connected material down past the exit (3.5): walked length and walked depth, where the walk carried the ray's end further out. Every ray whose MaxDepth reaches its exit walks. Only material touching the stretch the walk stands on carries it on - a separate piece further back along the ray, another plate under the point with powder between, is not where the wall goes. Where the slice holds the walk's position the wall drops straight down there, whatever joins it from the side (a lower finger growing out of the stem); where it does not, the wall leans out to where the slice's material begins further along. The walk is unidirectional: it ends where neither holds - the bend. | 2026-09-25, every ray 86da25989, connected material and unidirectional 2026-10-13 |
| Reached depth | `ReachedDepth` | How deep the ray reaches: its MaxDepth, or how deep its walk got where that is deeper, read on the depth ladder. | 86da25989 |
| Walk profile | `WalkProfile` | Where along the ray the walk reached each depth, past the anchor: the cantilever's depth there. A walk ending in a straight drop keeps the drop as a step at the cantilever's end; until 2026-10-13 the last point before the end was joined straight to the deepest, which made such cantilevers stiffer (2D set 5.56% -> 5.54%, at most 5% on 81 points, FE unchanged). | 86da25989, step at the end 2026-10-13 |
| Contour bound | `RayGeometry.HullExitAlong`, `ConvexHull` | Where the ray, from the analysis point, leaves the convex hull of the point's own contour; 0 where it never enters it. Until 2026-10-14 how far the contour reached in the ray's direction anywhere across it - the largest projection of a contour vertex onto the ray: on a long straight wall that was the wall's far end, so a slanted ray curled along its whole walk however wide the wall, and a tilted wall's middle kept deflecting more the wider it was (60mm: 2.2 times the 2mm wall at z 4, the FE 1.3 from 8-15mm wide on). With the hull: 1.45, 2D set unchanged, FE set 11.2%, Finger24 0.0 to -8.4%, Finger48 +9.6 to -1.6%. A ring's radial ray still leaves the hull at the far side of the ring. Called the cap until 2026-10-12; until 86da25989 it stopped the walk. | 2026-09-25, hull exit 2026-10-14 |
| Bend | `WalkTrace.Bent` | Where the walked wall turns back towards the free edge: the slice no longer holds the walk's position and has nothing further along it. The unidirectional walk ends there. A straight drop is no bend. Until 2026-10-13 the walk went on past it, and any slice whose material began nearer than the pivot counted as one - also a separate plate under the point, or a finger joining the stem from the side. | b50f51301, the walk's end 2026-10-13 |
| Stable depth | `StableDepth` | The deepest MaxDepth of all the point's rays. The cantilever's own depth profile ends no deeper. | 2026-07 |
| Spider | `spider` | The point's cantilevers: those of its rays that reach the deepest reached depth of the point. With anchor path switching, every ray reaching probe depth - in the top layer, by its walk, or switched and kept by the switch choice by deflection, which keeps every completed ray where no ray is direct (completion choice) - and the deepest rule only where none does. | 2026-07, by reached depth 86da25989, switching 2026-10-13 |

### Cantilever and its loads

| Term | Symbol, code | Meaning | Since |
|---|---|---|---|
| Cantilever | | A beam along a ray, from the free edge to the cantilever's end, as deep as the depth profile. | |
| Cantilever's end | `EndDistance` | The anchor, or for a walked ray the walk's end. Its section is the **root**. | |
| Lever | L, `lever` | The cantilever's length, from the free edge to its end. | |
| Melt-pool lip | `lip`, `PowderMeltPoolDepth` (*0.3*) | The melt pool hanging under every down-facing surface: the cantilever's depth at its tip, and added along its underside. | |
| Root depth | h, `rootDepth` | How deep the cantilever is at its end: from the top surface down to its underside there, plus the 0.3mm lip. A finger's own thickness where it meets its stem; a wedge standing on the plate, its whole height there. | |
| Sheet | ts, `SolidMeltPoolDepths` (*0.1*) | The top of the top layer, re-melted and shrinking in this pass. | |
| Shrinkage | eps, `totalShrinkage` (*0.013*) | The sheet's strain. | |
| Curl | w0, `FreeCurlDeflection` | How far the sheet on the cantilever bends the cantilever's own tip up, integrated over its depth profile out to the cap node. | 2026-10-06 |
| Stiffness terms | a, b, d, `CantileverStiffness`, `ProfileFlexibility` | How a cantilever resists its tip's rise and tilt, E = 1: a against a tip force with the tilt held, d against a tip moment with the rise held, b between the two. Each comes from the cantilever's own depth profile: with s running from the tip and I = h³/12, the tip's rise per tip force is Fss = ∫s²/I, its tilt per tip moment F1 = ∫1/I, and the cross term Fs = ∫s/I; inverting that 2x2 gives a = F1/det, b = Fs/det, d = Fss/det, det = Fss·F1 - Fs². Exact for any profile within beam theory - for a straight taper too - and 12I/L³, 6I/L², 4I/L on a prismatic beam. Until 2026-10-14 all three came from one equivalent depth, the prismatic beam's with the same Fss (`TaperedEquivalentDepth` on a straight taper): right for a, but on a ray whose thin tip runs into a deep root it gave d the root's depth, so such a ray held the point's tilt as if deep out to its tip - on the half cones 25mm up about a thousand times too stiff. That restraint had covered an over-prediction there: 2D 5.54 -> 5.57%, FE 11.20 -> 12.79% (half cones z25 +25 -> +36% and +13 -> +23%, z5 +12 -> +6% and +7%). Taking the terms from the profile was tried before and dropped because the shrinkage moment stayed on the single depth: 2D 47%, every knee tripled. Torsion, g, still takes the single equivalent depth. | 2026-10-14 |
| Shrinkage moment | m, `AddCantilever` | The tip moment that bends the cantilever as far as its curl, w0: a tip moment M lifts the tip M·Fs, so m = w0 / Fs, from the same profile as the stiffness terms - 2I·w0/L² on a prismatic beam. So a cantilever left alone curls exactly w0, whatever the profile. A pure moment, not the tip force and moment that would also reproduce the free tip's slope: two opposite rays curving near their tips then hold each other into a negative deflection, which turned a dome's curved overhangs negative. Scaled by the overhang factor. | 2026-10-14 (2I·w0/L² on the equivalent depth before) |
| Cap node | `CapDistance`, `CurlingPart` | The node the model puts on a cantilever where its curling part ends: where its unidirectional walk exceeds the contour bound, but not before the ray's exit - max(min(walk length, contour bound), exit), the walk length 0 where it carried the pivot no further. A switched ray keeps its own, or curls out to its exit where it did not walk. The curl acts from the free edge to here only. | 86da25989, max with the exit 2026-10-13 |
| Curling part, non-curling part | | A cantilever's stretch from the free edge to the cap node, and the stretch beyond it. A cantilever whose walk stays within its contour bound curls all along. | 86da25989 |
| Anchor path distance | `AnchorPathField` | The shortest horizontal length of a path through material from a cell of the top layer down to the probe depth - or the plate, on a part not yet that tall: sideways within a layer at the cost of the distance, down onto the same cell of the layer below for free, never up. 0 over a straight column of material, half the span in the middle of a bridge, about P / tan(angle) on a sloped wall. Kept for every cell of the newest analysed layer, layer by layer from the plate up, on a 0.5mm grid with the window's bottom moving in the ladder's 0.5mm steps; checked against a brute-force search. Used by anchor path switching. A cell is material where the layer touches it (`AnchorPathTouchedCells`, *true*), not only where it covers the cell's centre: a pin thinner than the cell's diagonal falls between centres in some layers, and one layer without it cuts every path down it - a part standing on pins 0.6mm across, 2mm apart and leaning 45 degrees was free floating, none of its rays had a switch option. Touched, pins 0.15 and 0.6mm across leaning 15 or 45 degrees read alike; what is still lost is a pin thinner than its own sideways shift between two analysed layers (about 0.1mm at 45 degrees). Touch also joins material across a powder gap narrower than a cell. 2D and FE sets: only the leaning T moves, -0.5%; DAP demo print: 1.7% of the points change, four in five down; run time about +5%, within the noise of two runs. | 2026-10-13, touched cells 2026-10-27 |
| Saved field | `savedFields`, `AnchorPathField.LayerDistances` | The anchor path distances of an analysed layer as they were when it was the newest - to probe depth below that layer, its window's bottom (`BottomHeight`) - kept for the analysed layers down to probe depth below the current top. A walk ending below the top layer is completed from the saved field of the layer at that height. The current window's own distances, to probe depth below the top layer, would need the field kept in step with the analysis instead of running ahead: about a minute more on GMPPU, nearly doubling the run. | 2026-10-14 |
| Direct ray | | A ray that reaches probe depth itself, in the top layer or by its walk. Its connection is used however long it is - unless the depth under it falls back on the way, over a support it crosses: see direct ray switch. | 2026-10-13, switches 2026-10-14 |
| Direct ray switch, support | `SwitchDirectRays` | Where the depth under a direct ray falls back before its anchor - see depth fall - something holds it up on the way: a support, a column, a rib reaching down. Every local depth maximum - the deepest stretch of each such bump, risen into along the ray and fallen from to material still there - is a candidate: the ray completed from the bump's start by the anchor path from there, in the top layer's field, as a ray that is not direct is completed. Every candidate is one of the ray's options in the switch choice by deflection. A ray that only deepens has no candidates, so no extrusion of the 2D set changes. A wedge 30mm long over a thin column 5mm from its tip that splits into two legs: tip 0.43 -> 0.21 (0.11 with the bending terms on one equivalent depth, whose stiff d also held the tilt). On GMPPU 2.5% of the points change, 85% of them down. With the bending terms on one equivalent depth, a third had risen instead (up to 4x, 0.006 -> 0.026): not from the mid region, as first thought - limiting it changed nothing there - but because the long tapered ray a switch replaced had held the point's tilt as if deep out to its tip; see stiffness terms. | 2026-10-14 |
| Depth maximum | `GridRayCaster.DepthMaximaAlong` | A place along the ray, in the top layer, where the material under it stops getting deeper: the start of a plateau after a rise. A ray that did not walk switches only here. Only a real maximum: the ray rises into it - the depth at the analysis point itself is no rise - and falls from it to material still there - a fall to no material is the material running out. Until 2026-10-30 a ray's start counted as a rise and a fall to nothing as a fall, and a maximum needed *3* melt-pool lips under it to keep out the start of a ray pointing back out of the part (section 6); a real maximum needs neither. | 2026-10-13, real maxima 2026-10-30 |
| Anchor path switching, completion | `AnchorPathMode.SwitchRays` (default), `FindAnchorPathSwitches` | A ray that is not direct is completed by an anchor path from where it ends. A walked ray ends where its unidirectional walk did, at its first bend or where the wall ran out, at depth D: the path starts there, in the saved field of the layer at that height, its distance scaled by the share of that field's depth still to go down to the top layer's probe depth - (P - D) / P, half at D = P / 2, 1 on a part shorter than probe depth. Only where the walk went deeper than the ray already was (`ReachedDepth > MaxDepth`): a ray leaving through a free side face and following it down to the depth it had ends at the part's outline, and its path only led back into the part, to the support the point's other rays stand on - on a wedge over pins it made the free sides the stiffest part of the edge, the FE has them the softest. Any other ray can switch at every real depth maximum before its exit - where it or one of its candidate rays crosses a support - each one of its options in the switch choice by deflection; depth still rising at the exit is no candidate, the material only runs out there. Candidates where the anchor path distance has a minimum were tried instead (2026-10-16): they switched rays to pins 5mm beside them, and vertical pins came out 25% too stiff. Each switch is aimed at its path anchor where its path runs on down a shell - see aimed switch - and the switch choice by deflection then decides whether it stays in the spider. `Off` builds no field. | 2026-10-13, direct rays never switch 2026-10-13, from the walk's end 2026-10-14, only from a deeper walk end 2026-10-19, every depth maximum an option 2026-10-23 |
| Candidate rays | `SwitchCandidateRaysEachSide` (*2*), `SectorSupportDistances` | Rays beside each ray that only look for supports for it to switch to: *2* on either side, splitting the ray's *9°* sector into *5*, so the whole fan is a uniform *200*, every fifth a ray - *1.8°* apart, *0.31mm* at *10mm*, *0.63mm* at *20mm*, *1mm* at *32mm*. They only read the depth along them - out to the ray's anchor, or its exit - for its maxima, up to where they first leave the material: the material running out beside the ray is no support; in the 2D set's *2mm* strips nothing else is found, and its values do not change. Where one crosses a support, the ray evaluates a switch candidate at that distance along itself, with its own depth there and the anchor path distance at its own point - the rays are at most *3.6°* apart, the profiles alike. A distance within a cell (*0.5mm*) of one already there is the same support and is evaluated once. With the *40* rays alone a pin *1mm* wide *10mm* out was crossed by at most one ray, often none; further out they miss more, so the candidate rays run as far as the ray. Cone wedge on pins, against its FE: 20.8 -> 20.2% (20 degree pins), vertical pins 19.0%, pins leaning sideways 22.9%. GMPPU *+9%* (1:40 -> 1:49). | 2026-10-19 |
| Switch point | `at` | Where along the ray it switches: the end of a walk that went deeper, or a depth maximum in the top layer before the exit - where the ray first reaches its depth, cell by cell, not the first 0.5mm sample past it: a switch point a sample into the support put the cliff outside its window before the new anchor. Its own depth profile, and its walk, end here. | 2026-10-13, not at the outline 2026-10-19, at the support's face 2026-10-19 |
| Switched cantilever, completed cantilever | `SwitchToAnchorPath` | A switched ray's cantilever: its own depth profile - and its walk, where it walked - out to the switch point, then a part as long as the path, along which nothing is measured. Its depth there goes on straight from the switch point at the ray's own slope - switch depth over switch distance - but no steeper than the straight rise to probe depth at the path's end: the weaker of the two, so the cantilever is never taken stiffer. At the path's end it steps down to probe depth: a path ends over material reaching straight down there, as a stem does. It curls out to the cap node of its own walk, or to its exit where it did not walk. | 2026-10-13, extrapolated 2026-10-13, walk kept and step at the end 2026-10-14 |
| Switch choice by deflection | `SwitchesByDeflection(...)`, `RayCantileverAnalyser.Contribution` | Which switches a point takes: of all its choices - each ray short of probe depth left out or completed to one of the supports it can switch to (a ray short of probe depth with an option left completed only: see aimed switch), each direct ray on its connection or switched to one of the supports it crosses - the combination that leaves the point's deflection lowest. Every valid support is an option: what makes a support valid is decided before (real depth maxima, a path, the walk-end rule, aiming and de-duplication), which one to take only here. Each cantilever only adds its stiffness and load to the point's system of deflection and two tilts, so a combination costs a sum and one 3x3 solve; from each choice on the option that alone leaves the lowest deflection, and from none, each step makes the one change - any choice to any of its options - that lowers the deflection most until none does, the lower end wins. Chosen on the cantilevers unfactorized - the factors scale curl and anchor rotation, not stiffness - and only the chosen are factorized: on the test sets and the wedges on pins the same choice as factorized. Replaced the stiffness rule and the direct-ray margin (section 6), which judged each switch alone: between two pins, the connection to each was too weak on its own (1.5e-3 against 2.65e-3 needed), but together they hold the point's tilt - on a beam held at both ends the point is 4x as stiff as on its two halves added up. Wedge on 20 degree pins against its FE 20.2 -> 18.9%, pins leaning sideways 22.8 -> 19.5%; FE set 12.8 -> 11.9% (half cones at z25 4% lower), 2D set unchanged. | 2026-10-19, the only choice 2026-10-23, every support an option 2026-10-23 |
| Path anchor E | `Ray.PathAnchorX`, `PathAnchorY`, `LayerDistances.AnchorNear`, `AimAtPathAnchor` | Where a switch's anchor path reaches the window's bottom: the cell of the bottom its shortest path ends on, carried through the field with the distance wherever a path gets shorter - a cell of the bottom is its own. Known to its cell, *0.5mm*; a switch within a cell of the bottom is its own anchor. `Ray.SwitchAt` keeps where along the ray the switch S is. Of paths exactly as long, the anchor of the smaller index (`AnchorPathField.Pack`): an arbitrary but fixed choice, distance and anchor kept as one value so that the field's parallel rounds and the bottom's moves end the same whatever order they lower cells in. Taking whichever path got there first, two runs of the DAP demo print differed at about 800 of its 2.58M points, some several times over; the fixed rule moves about 5000 points against either run, the reference sets 8 of 787 values (the pinned probe 13.9 -> 13.3%). A rule that prefers the anchor with more material around it was suggested; only exact ties would see it. | 2026-10-30 |
| Aimed switch | `SwitchAiming.Aimed`, `TowardAnchor` | A switch option whose path runs on down a shell - see re-aim rule - turned to point from the analysis point A at its path anchor E: one cantilever A-E, not a straight lever along the ray and on along the path, which counted a cone's shell from 17 rays as 17 levers longer than the shell. Its profile is laid onto A-E by how far each point has come toward E, abs(A-E) - abs(P-E): on a cone with its anchor near the axis that is the distance from the rim, and a path heading for E keeps its length. Along the ray to S by each point's own distance to E, never back once the ray passes E; the path after S, along which nothing is measured, evenly over what is left, its depth ramping from S's to probe depth at E. Its exit and curl cap are taken along A-E: an option's oblique chord through a ring stays in it far longer than A-E does. An option with E within a cell of A keeps its ray. A ray cast toward E instead was rejected for leaning pins: the line A-E runs beside the pin, over the shallow wedge. With the re-aim rule, de-duplication and every completion with an option kept, against the model before, each set at the scale fitted to the model before: fine FE set 12.5% either (mean -2.5 -> -0.4%), CHD20, CHD30 and CSD20 about 3 points better, CSD30 1.3, finger48 13.8 -> 5.1%, but the hollow 30 degree cones softer - CHD30°_w8-half 5.5 -> 12.4%, w10 3.1 -> 10.1%: their completions along the wall are kept at full weight (section 8); old FE set 15.0 -> 14.3%, 2D set 5.5 -> 5.6%; cone wedge on pins against its FE: 20 degree pins 16.2 -> 17.3%, vertical 18.3 -> 17.6%, leaning sideways 17.5 -> 18.6%. The DAP demo point at z 23.88 over probe depths 5-30mm: 0.048, 0.045, 0.051, 0.051, 0.051, 0.051, against 0.048, 0.039, 0.043, 0.053, 0.053, 0.052 - completions no longer dropped beside a direct fan that a deeper probe finds. | 2026-10-30 |
| Re-aim rule, gap walk | `SwitchAiming.GapAtEnd`, `ComesBackToA`, `PathFrom`, `GridRayCaster.GapUnderTop` | Whether a switch option is aimed. With E in the top layer, where the material under E's cell or one around it reaches probe depth - read off the depth map at its own resolution, E being known to its cell and the field's cells taking in what only touches them: a pin or a wall under an overhang ends at E without reaching down. With E outside the top layer, the option's own path is walked from S down the saved fields (`LayerDistances.WayAcross`: sideways while on a shortest path, down where the field below is as short) and looked at where it is about to leave the top layer's contour - *95%* of its way under it, but at least a cell short of the last cell under it (`EndLooked`): where there is a gap between the top layer and the path there, read on the layers' exact outlines in that cell and the cells around it (`GapAround`), the path ends on a pin or a body it curves round - not aimed; where the path stays one with the top layer, it runs on down a shell - aimed. Nor is an option aimed whose path comes back toward A: any cell closer to A than *0.9* x (abs(S-A) - a cell) - a path from a wedge's side to a pin leaning back past A. A vertical pin may be aimed, a leaning one not. Replaced the departure cell (`DepartsAtEdge`, 2026-10-30), the top layer cell with the shortest path toward E: one pin joined to a wedge's edge took every other pin ending at the same E with it. A window of one layer has nothing under its top to tell them apart: aimed. | 2026-10-30, gap walk 2026-11-04 |
| Re-aim rule, line cast (dropped) | `SwitchAiming.ReachesAlong` until 2026-11-24 | Was: an option is aimed only where a direct ray from A toward E, cast and walked down tilted walls as the fan's rays are, reaches probe depth - at E's angle or half a field cell to either side. GMPPU tooth: 0.33 -> 0.03. Dropped: the aimed profile follows the path, not the line, so the line only decided which options got aimed. On a slotted half cone (IN718 DOE, 25 degrees, slits 7.5 degrees apart in staggered rows) a slit of a lower row, 5mm below and 12mm out, stopped the cast at a slit corner: its options stayed on their own rays along the shallow rim, 0.065 against 0.049 mid-block; without the check 0.052 and 0.043. Test suite: 3 of 760 values move, all on the sideways pin wedge at z7 (y1 +10.3 -> -10.9%, y7.5 -17.9 -> -24.1%, limit raised to 25%, y10 -10.6 -> -9.6%), fits and ratios unchanged. DAP demo print: 22k of 2.58M points move by more than 0.5%, 375 cross 0.070 down and 417 up; the points at z 94.7, x +-40-42 from 10.6-11.6 to 2.5-3.5. The GMPPU tooth was not re-run. | 2026-10-30, dropped 2026-11-24 |
| Gap sample neighbours | `GridRayCaster.GapUnderTop`, `GapSampleNeighbourMm` (*0.01mm*) | A point of the gap walk's cell reads a gap under the top layer only where the points 0.01mm to either side of it in x and y read it as well. A point on a vertical wall lies in material in some slices and not in others - the sliced edge wobbles by a few micrometres - and read as material under the top layer with powder between: on the slotted IN718 DOE half cone (hcone_a25_t2_r6_h15_perf5) one such point on a slit wall took a point mid-block at z 11.32 to the pin case, its options left on their short cantilevers, 0.0265 where the next block's middle reads 0.0423; with the neighbours 0.0418. Over that cone the rim's mid-block points spread 6.5 -> 1.7% within a layer (std/mean), mean 0.041 unchanged; 13 points above 0.070 drop below. Test suite: 72 passed, none of the 760 values moves; pin wedges identical but 6 of 13k points of the 20 degree one +0.5%. | 2026-11-24 |
| Gap cap | `SwitchAiming.FirstGap`, `Ray.CapAlongPath`, `GapCheckBisections` (*5*) | Where an option not aimed, its path ending under the top layer with a gap, curls out to: where the gap first opens along the path, found by bisection between S and the looked-at cell - a perforated connection counts as solid. Up to there the path is one beam with the top layer. A ray out through a wedge's side face, its path running back through the wedge to a pin, curled only out to the face and was stiff without load. | 2026-11-04 |
| Own-part gap rule | `SwitchAiming.OwnPartCovers`, `SwitchAiming.Aimed` | Two changes to options in the pin case - the gap rule fired, the option not aimed. The re-aim rule's gap walk counts a path cell, and E, as under the top layer only where the point's own part in the top layer covers some of that field cell, not any part's. And the gap cap never curls the lever past where its ray leaves the top layer and the hull of the point's contour: where S lies beyond max(contour bound, exit), the cap is that, otherwise the gap cap as before, S + FirstGap. A ladder of four 0.3mm blades at 10 degrees, 1mm apart, joined by pins: the bottom blade's rays at 126, 144, 216 and 234 degrees walked down it and their paths ran on down its own side edge to its foot, but each path's first 0.5mm cell touched blade 2's or blade 3's section in the top layer, with powder between - a pin under an overhang: not aimed, and the cap moved from the exit, 2.43mm, out to S at the walk's end under powder, 12.22mm; the point at z 5.24 read 0.146, the same blade alone, a finger, 0.042. On: 0.042 (the cap limit alone 0.049). The limit takes the larger of the hull and the ray's exit because the exit is read on the grid: on dome_leg_48 at z 14.16 two rays switch at 6.40, inside their exit 6.41, where the hull reads 6.39, and their path runs 1.0-1.5mm on under the top layer - the case the gap cap is for, kept. Limiting the cap to the option's own cap instead cut that path on the 2mm tilted wall tw2.z2 (0.0259 -> 0.0220, the 15mm and 60mm width ratios failed); max(min(own cap, SwitchAt) + FirstGap, exit) kept it but placed a FirstGap of a neighbour's cell after the own cap on the ladders. Logged over the test parts, 130k options in the pin case: S beyond hull and exit in 37, by at most 0.23mm, at finger and wall corners and on the sideways pin wedge. Test suite: 72 passed; 5 of 760 values move, A30/B30/D30@5.25 +2.1%, C30@9.24 -4.1%, C30u@9.24 +1.8%; section set RMS 4.5250 -> 4.5257E-3; the FE sets and ratios unchanged. Blade ladders, the middle of the overhanging edge, peak off -> on: 20mm wide at 5/10/15/20 degrees 0.471 -> 0.213, 0.183 -> 0.064, 0.086 -> 0.036, 0.056 -> 0.035, still 10-30% above the 0.3mm fingers - each cantilever brings its own load; 4.3mm wide at 5/7.5/10/15/20 degrees 0.555 -> 0.170, 0.313 -> 0.088, 0.212 -> 0.068, 0.111 -> 0.111, 0.107 -> 0.107 - the last two single-layer spikes the rule does not touch. The 0.3mm fingers at 5 and 10 degrees unchanged, at 15 and 20 degrees 10 points of their first layers, z 0.5mm and below, by under 0.0003. | 2026-11-18, opt-in until 2026-11-23 |
| Completion re-read | `ReadCompletionFromSwitch`, `Ray.PathProfile`, `Ray.ReadFromSwitch`, `CompletionReanalysisShare` | A completion's depth past its switch point S read anew where its path is more than `CompletionReanalysisShare` of its lever: along its path as walked (`WalkedProfile`), at each cell the bottom of the column there (see column bottom), no shallower than at S - placed by progress toward E on an aimed one, evenly over the path's length on one along its own ray. Before 2026-11-04 an aimed one was read off the depth map along the straight line S-E (gaps bridged straight, probe depth at E): on the DAP demo print it ran beside a 0.8mm fin the path goes down, along the fin's flared top, and read 0.95 alone where down the fin reads 0.04; and one not aimed took the path's own depth. Each level is held until the next is entered; reading only the level entries, linear between, took the 30 degree knees 5-7% stiffer: not done. Read after the choice, and before it those beside an option or a direct ray in the same direction - see option de-duplication - each once. | 2026-11-03, route 2026-11-04 |
| Section hold | `RayCantileverAnalyser.ProfiledSection` | Where a profile appended to a cantilever's section - a walk, or a completion's path as re-read - runs shallower than the section so far, the section holds its depth there and steps down only where the profile deepens again. A walk only deepens; a completion's path read cell by cell does not: from a thicker area onto a one-layer strip, then a pin. Dropped, the next deeper node was joined straight to the last one kept: a 4mm path along a pin wedge's edge strip to a pin ramped from 0.45 to the pin's 29mm, a cantilever 25 times too stiff. The reference sets moved by 0.1 point at most, the pin wedges by 1.3um at most. | 2026-11-05 |
| Completion from the point | `CompleteFromPoint` | Where no ray of a point reaches probe depth - or the first layer on a part not that tall - and none is completed, the point is completed from where it stands: one cantilever from A along its own anchor path to its path anchor E, on the fan's ray nearest A-E, switching at A, read along the path as walked and aimed or not as any option. Before, such a point kept only the rays that walked deepest, each as long as its walk: on the DAP demo print beside a slot whose end the point's own path went round in 3mm, a 40mm walk read 3.53 where the points around read 0.007 - every walk's completion was longer than the point's own path (HeadsForAnchor) - now 0.013; the ring's 12 points above 2 at z 175.2-176.1 down to 2. Not in any reference point: the suite unchanged. A point with one ray walking all the way to probe depth beside such a short path of its own (3.18 at z 175.98, a 54mm walk against 2.7mm) is not covered. | 2026-11-05 |
| Own-path connection | `OwnPathConnectionFactor` (*1.5*), `ConnectionLength`, `OwnPathLeavesRegion`, `GridRayCaster.InAnotherRegion` | Where the shortest connection a point takes - a completion's switch distance and path, a walked ray's walk, a ray's distance to probe depth - is more than 1.5 times the point's own anchor path, the fan has missed the support that path reaches: the completion from the point (see completion from the point) is added to the cantilevers it takes. Not where the point's own path across the top layer, or its anchor E in the top layer, lies in material of another region: the field's 0.5mm cells join a pin's top 0.08mm beside a wedge's edge before it reaches the edge. Connection over own path on the test parts: median 1.0, 99.9% below 1.9; on the DAP print 9.9. DAP: the ring's points beside a slot, 3.18 (one ray walking 54mm against an own path of 2.7mm) and 3.53, to 0.01. Pin wedges: RMS against the FE 19.2 / 22.2 / 20.3% (t20 / t0 / t20y) against 17.9 / 22.4 / 20.8% before; the layer just under a pin row still takes it where the coarse field reaches the pin first (test points at z 7 -38, -18 and -11%, limits set anew). Without the region check and the section hold: 23.6 / 28.7 / 22.5%, whole layers under and at every pin row dropping, some below zero. 1.2 did as well on DAP but moved more test points. | 2026-11-06 |
| Column bottom | `SwitchAiming.ColumnBottom`, `GridRayCaster.WallDepthAt` | How deep the material reaches at a cell of a walked path: the column from the top layer down where the top layer has material there, otherwise the run the path is in, under powder; read across the path's 0.5mm field cell - the average where the reads differ by no more than a 45 degree slope between them or a ladder step (a tilted or curved underside), the deepest where they differ more (a narrow fin or wall in the cell); never shallower than the path. The path's own depth is degenerate: across a body and down are as short as down and across, and a path along a fin's flared top stayed in the top layer to the fin's root. The deepest alone took the half cones' and domes' cut ends 4-5% stiffer. | 2026-11-04 |
| Region | `LayerRegion.CreateConnectionRegions` | A positive path of the layer with the holes it holds. A hole belongs to the smallest contour holding it, whichever comes first in the layer. Before 2026-11-05 it went to the first region in the layer's order whose contour held it: with a ring inside another's hole, the inner ring's hole went to the outer ring, filled there, and the inner ring was taken solid - on the Novacron print a ring printed in mid-air at z 43.86 was joined to the ring around it and read 0.000 instead of unsupported up to its bridge at z 48.99, and a middle ring after the outer one in the slice was analysed as a disk at z 41.4-42.4. A hole before its contour was left out. The reference sets unchanged. | 2026-11-05 |
| Interior point | `InteriorPointsByRegion`, `InteriorPointsOf`, `StabilityAnalysisSettings.InteriorPoints` (*off*), `InteriorPointClearance` (*0.75*), exe `--interior` | An analysis point inside the contour, where the top layer's area is new since the analysed layer before - a bridge's first layer, a flat overhang: on a world grid at the contour's point spacing (1mm), at least 0.75 of it from every contour point, analysed from where it lies, with no inward normal (0, 0 in the export). A new region standing on nothing is unsupported, its interior points -1 too. The new area is taken from the whole slice, each point given to the innermost region whose contour holds it - see region; before the region fix of 2026-11-05 a region's own holes put a whole inner ring's hole into the new area of every layer, 6.7M points on the Novacron print. The surface export shows them on faces looking straight down. On a bridge over a 20mm gap the deflection rises from 0.036 beside a pillar to 0.208 4mm out and falls to 0.092 mid-span, where two cantilevers as long as each other hold the tilt; on the Novacron print a ring bridging its vanes at z 34.05 took 4046 points, 1.2% more, at no measurable cost. | 2026-11-04 |
| Analysed heights | `ParallelStabilityAnalyser.AnalyseHeights`, tests `Analysed` | Stretches of a part's height whose analysed layers alone get their points analysed, in one run; every layer below still goes into the depth map and the anchor path field, so the points are those of the whole run (`ReducedAnalysisTests`: exactly equal on a leaning tee, a knee, the half 8mm cone and the bridge with interior points). The measurement point tests analyse each component over *0.15mm* around every height its tables ask for, widened to the distance of the nearest point found where that reaches further: the suite 21.5 -> 4.5 min, every value unchanged. `STABILITY_TEST_WHOLE_PARTS` runs whole parts as before. | 2026-11-05 |
| Option de-duplication | `SwitchAiming.Aim` | Aimed options of different rays whose cantilevers take the same direction, within half the fan's step, are the same support seen twice: the one that alone leaves the lower deflection stays, of two alike the one turned least from its own ray - each judged re-read from its switch (see completion re-read): on their ramps to probe depth at E they are nearly alike (0.039-0.049 on the DAP fin point), and the one kept by its ramp, its switch beside the fin, read 0.95. An option within half a step of a direct ray other than its own goes unless it alone leaves the lower deflection, judged the same way; on the 2mm wide 30 degree knee two such options took the point 7% above the ray alone. Without de-duplication no profile map kept the cones (fine CSD/CHD/CHU: uniform 14.5%, normal ratio 20.8%, against 13.0% before); kept as an intermediate state (section 8). Open: a ray short of probe depth whose every option is dropped is left out - on finger48 the side rays' completions, aimed, fall beside the direct rays down the wall, and the middle point is 15% too stiff where, completed along their own rays before, it was 1.4% off. | 2026-10-30, re-read 2026-11-04 |
| Mid region | `MidRegionLimit` | The top layer behind the cantilever's end. Along the ray it runs from the end to the exit; as an area (factorization, 3.3) it is everything from the split to the contour. A walked cantilever has none. A direct ray switched to a support keeps the length of mid region its direct cantilever had: a thin wall under the skin is not one with the top layer beyond it, and does not turn as that shrinks. No reference point switches a direct ray, so neither set sees it; on GMPPU it lowers 2% of the points, by little. | limit 2026-10-14 |
| Span | `span` | The mid region's length along the ray. | |
| Anchor rotation | theta, `GetAnchorRotation`, `Ray.AnchorSpan` | How far the mid region turns the cantilever's end when the sheet on it shrinks (3.2). Larger for a thinner root, growing with span until the span is a few root depths. The span is the top layer behind the anchor: the exit less the lever's end along the cantilever; for a completion left along its own ray, along A-E behind E, its own ray from A to S being often a fraction of a millimetre. A completion's root is its depth a field cell before its end, without its step down to probe depth there, as a direct ray's root leaves out its cliff into the body: on the 30 degree knee with a 12mm block a completion took the whole block as its root, kept half the direct ray's rotation and failed the mid12/mid2 ratio. | 2026-06, completions 2026-11-04 |
| Anchor law | | The formula for the anchor rotation, fitted to the 2D block (3.6). | 2026-10-09 |

### Factorization and combining

| Term | Symbol, code | Meaning | Since |
|---|---|---|---|
| Overhang region | `overhang` in `RegionMiddles` | The top layer between the free edge and the split. A walked cantilever's overhang region is the whole region. | 2026-10-09 |
| Split | | The line through the cantilever's end, parallel to the free edge. It separates the overhang region from the mid region. | 2026-10-09 |
| A, T | `towardsAnchor`, `towardsTip` | How much top layer lies on the end's side and on the tip's side of a region's middle. | 2026-10-05 |
| Overhang factor | `OverhangFactor` | 2A/(A+T) from the overhang middle. Scales the curl. | 2026-10-05 |
| Mid factor | `MidFactor` | 2A/(A+T) from the mid middle. Scales the anchor rotation. | 2026-07 |
| Deflection | `ZDeformation` | How far the point rises: the result. | |

### References and tests

| Term | Where | Meaning |
|---|---|---|
| 2D section | `SectionReferenceTool`, `SectionReferenceSet.feature` | A plane-stress FE of a part's profile. The reference for every extruded part. The model is meant to be almost exact on these. |
| Meridian section (twin) | W30w, W20a, Dome, T30m104 | The 2D section of a cone, half cone, dome or solid cone, without its curvature. The FE's value over its twin's is what the 3D shape adds. |
| FE reference | `FeReferenceSet.feature` | 3D FE values of the parts that have no 2D equivalent (domes, cones). |
| Scale | | The single factor that maps the model onto a reference set: *~1.00* for 2D, *~0.26* for FE, which has its own absolute level. |
| Max off | feature column | A point's own limit: 1.1 x its deviation + 3 points. A point past it is one a change has made worse. |

### Output

| Term | Where | Meaning |
|---|---|---|
| Point cloud | `wholeJob.csv` (`ParaViewExporter`) | One row per contour point of every analysed layer: position, ZDeformation (the deflection; -1 unsupported, NaN not evaluated), and the inward normal. |
| Surface | `surface.vtp` (`SurfaceExporter`) | The part's STL, refined - where its results are more than plain stable - to edges of at most one contour spacing (1mm) sideways and *0.3mm* in height (an option after the STL path), with every surface point showing the deflection of the nearest contour points of the two analysed layers around it that face the same way, linear in height between them. Status: 0 no data (faces straight up or down, or no analysed contour near - where the STL and the slices differ), 1 analysed, 2 unsupported, 3 not evaluated, 4 internal. Deflection is -1 where unsupported, as in the analysis, 0 where there is no data (NaN until 2026-11-23), and NaN only where not evaluated (until 2026-11-02 also where unsupported). Per face, OverhangAngle: degrees from horizontal, 0 for a flat underside, 90 for a wall, none for a face looking up. Written when the run is given the STL; `--surface` maps an earlier wholeJob.csv, with the run's CLI to find internal faces. |
| Internal face | `Status.Internal`, `LayerOutlines`, `MaterialProbeMm` (*0.1*) | A face of the STL lying inside the part: where two of its shells touch - a lug against a wall - both their faces there do. A wall face with no analysed point of its own within reach is internal where the slice nearest its height, filled as the analysis fills it (nonzero), holds material 0.1mm in front of it, past where the face runs sideways to that slice's height. It shows the value of the nearest analysed point of the material, whichever way that faces, so it reads as the material around it. On InnoSpace 38 000 surface points, the no-data walls left (4 300) all where the STL and the slices differ. |

---

## 5. Code names (for reading the code)

The code measures most lengths from the analysis point, the lever L from the free edge.

| Code | Meaning |
|---|---|
| `CappedAnchorDistance` | Distance to the anchor, capped at `AnchorDistanceCapMm` (*1000*: effectively off). |
| `EndDistance`, `endDistance` | Distance to the cantilever's end: the walked length for a walked ray, otherwise CappedAnchorDistance. L = endDistance + edgeBehind. |
| `edgeBehind` | How far behind the analysis point the free edge lies along the ray: contourOffset / cos a, with a the ray's angle to the inward normal (cos at least 0.5). |
| `LengthBeforeExit` | The part of the cantilever before the exit. |
| `MaxDepthReachesExit` | The ray stays at its MaxDepth out to its exit. A ray needs it to walk. |
| `WalkTrace` | One ray's walk: the end so far, and the walk profile, kept to within one probed step (`ConnectivityLayerDistanceMm`, *0.1*) of the straight line between the points it keeps. |
| `CenterFactor`, `factorizeShrinkage` | Removed 2026-10-21: computed from the analysis point's own fan - the balance of the top layer ahead of the point against behind it - but no longer applied since it made a 2mm cone deflect three quarters of a 4mm one (see the comment at the curl load in RayCantileverAnalyser). |
| `MidDeformationScale` | Scales the anchor rotation (*1*). |
| `a, b, d, g` | The cantilever's tip stiffness: the stiffness terms from its depth profile (12I/L³, 6I/L², 4I/L on a prismatic beam), and torsion on the single equivalent depth. |
| `hBend`, `Section.HBend` | The single equivalent depth: the prismatic beam's with the cantilever's tip deflection under a tip force. Only the torsion uses it. |
| `GridRayCaster`, `RayGeometry` | The depth-grid caster, and the geometry it shares between the casting, the walk and the factorization. The polygon caster it was checked against was removed on 2026-10-14; the depth grid tests check its values against the geometry instead. |
| `PointRays`, `FactorizedPointRays` | A point's rays with its analysis point and stable depth, before and after factorization. |
| `RayFan` | A fan of reaches from one point, for the factors' A and T. |
| `origin` | In the casters, where a ray starts: the analysis point, or a region's middle. |

---

## 6. Removed terms

Terms you may meet in older commits or notes, no longer in the model.

| Term | Was | Removed |
|---|---|---|
| Completion choice, `StabilityAnalysisSettings.Completions`, `CompletionChoice` (*KeptWhereNoDirectRay*) | Whether the switch choice could leave out a completed ray: *Droppable*, *KeptWhereNoDirectRay* (completed where no ray of the point is direct, from 2026-10-27), *Kept* (never left out, rejected: beside a direct fan it added the rays leaving a thin finger's sides). With aimed switches every ray short of probe depth with an option left is completed: the duplicates of a direct fan that made *Kept* fail are dropped by de-duplication, and a deeper probe no longer drops completions a shallower one kept. A 30 degree T on a body leaning at 60 degrees against the same T standing straight, FE 0.985 and 0.975: droppable 0.75 and 0.80, kept where no ray is direct 0.90 and 0.91. | 2026-10-30 |
| Fine fan, `FineFanRaysPerSector` (*1*), `FactorizeSharedPerSector` | Several rays in each of the *40* sectors (*9°*) of the fan, each a cantilever of its own. The rays of a sector share its factorization: the factors of the ray nearest the sector's centre, factorized as a *40*-ray fan. Each ray adds its stiffness and load to the point's system, so this is the deflection of *40* rays each averaged over its sector; the factorization, whose cost grows with the square of the ray count, stays at *40* (8.4 -> 0.9 s on the cone wedge; median change against factorizing all 160: 0.00%). A pin *1mm* wide *10mm* out is crossed by two or three rays instead of at most one: with *40* rays the field under a row of pins flickered from point to point and layer to layer as single rays hit or missed one. Sampling each sector's area directly was estimated 2-10x slower than casting its rays. Off, because with *4* rays per sector rays a few degrees apart through the same 2D section counted it several times: in a 2mm strip the ±2.25° rays reach 25mm and anchor on the stem, the 30 degree knees of the 2D set read 13-15% low, and GMPPU took twice as long (3:06 against 1:33). | 2026-11-02 |
| `DepthProfileResolution.TwoSamples`, `StabilityAnalysisSettings.DepthProfile` | A cantilever's depth profile sampled only at the levels nearest a third and two thirds of its ramp depth, cheaper, kept for debugging; every run sampled every level. | 2026-11-02 |
| `UseOverhangFactor` | Whether the curl is scaled by the overhang factor; always on. | 2026-11-02 |
| `SanitizeLayerGeometry` | A NonZero union of each layer's paths before the analysis, for input whose outer contours overlap; never on, slicers emit clean layers. | 2026-11-02 |
| Column march, `RayColumn`, `ContactTolerance`; `EdgeGrid.FirstEntry` | Reading a ray's slices off the depth map's cells where no edge grids of the raw layers were given. Every caster is given them; the walk still built a column per ray it never used. | 2026-11-02 |
| Minimum depth at a switch, `AnchorPathMinDepthLips` (*3*) | A depth maximum, and a walk's end, only counted as a switch with 3 melt-pool lips (0.9mm) of material under it: a ray pointing back out of the part has its deepest point right at its start, over the melt pool alone. Real depth maxima (section 4) do not count a ray's start, which makes the minimum unnecessary. | 2026-10-30 |
| Stiffness rule, stiffness margin, `SwitchesByDeflection`, `AnchorPathMode.DryRun` | A switched cantilever stayed in the spider only if its tip stiffness was at least `AnchorPathStiffnessMargin` (*1.5*) times that of the point's stiffest direct ray (`KeepSwitchedStifferThanDirect`), and a direct ray switched to a support where that was 1.5 times as stiff as the ray itself. Kept for `SwitchesByDeflection` off, which nothing ran since the choice by deflection; `DryRun` recorded the switches without making them (`AnchorPathDryRun`). No value changed on removal. | 2026-10-23 |
| Shortest-path completion, stiffest direct switch, tip stiffness (`RayCantileverAnalyser.TipStiffness`) | Of a ray's supports only one was offered to the switch choice: for a ray short of probe depth the depth maximum with the shortest length out to there plus anchor path distance, for a direct ray the candidate stiffest against a force at its tip (12 I / L^3 on a prismatic beam). Two rules picking by different measures what the choice by deflection decides anyway; every support is now an option. With only those picks offered, the new choice gives byte-identical results. Wedge on 20 degree pins against its FE 16.92 -> 16.85%, vertical 19.01% unchanged, sideways 18.78 -> 18.76%; on the DAP flange up to z 145.5, 6905 of 1.87M points change, 6576 down. | 2026-10-23 |
| Knee, `KneeMinLevelsBelowOwnDepth` (*1.5*), `RampFlatToleranceMm` (*0.02mm*) | The ramp end found by a binary search over the ladder cuts: the deepest cut that still moved the ray's anchor, held at least 1.5 levels below the ray's own depth. Gave the same depth as the held depth on every reference point, but flipped between a skin and a wall's foot from layer to layer. Replaced by the held depth. | 2026-10-16 |
| Ray length cap, `MaxRayLengthMm` (*100mm*) | Every ray, walk and factorization fan was cut at 100mm, meant to keep the model to local support. A ray running further lost the rest of its mid region, and a lever longer than 100mm its anchor: a 15 degree wedge's edge dropped from 0.36 to 0.19 at z 26.8, where its overhang passes 100mm, and the mid region of the 30 degree wedge and solid cone shrank as they grew, flattening their rise with height. Without it the 2D set went 5.46 -> 5.45%, the FE set stayed at 12.79%, T30m104@29.49 -8.8 -> -5.6% and the solid cone at z29.5 rose 4.5%; on GMPPU 1.25% of the points changed, in the same time. Replaced by the ray bound. | 2026-10-15 |
| Single equivalent depth for bending, `ShrinkageTipMoment` | Every bending term and the shrinkage moment taken on one depth, the prismatic beam's with the same tip deflection under a tip force: 12I/L³, 6I/L², 4I/L and 2I·w0/L². Replaced by the stiffness terms and shrinkage moment from the profile. | 2026-10-14 |
| Lift (w) | The rise of the cantilever's end as a whole, besides its rotation, when the sheet on the mid region shrinks: 1.1332 eps ts ln(span/h). Added in e32c40ea2. Under 4% of every 3D deflection, nothing at half the 2D points; only in the first millimetre of an overhang did it matter (up to 15%), making single fingers worse and 30 degree knees better. Without it 2D 5.69% against 5.81%, FE 11.60% against 11.12%. | e0fe69399 |
| Block depth D | How deep the body under the mid region reaches before the plate holds it, which capped the lift's span at 2.125 D and cut the rotation where D < 2h. Tried 2026-10-12, never committed. | never committed |
| Share along the normal | Each cantilever's curl counted times cos²a and its anchor rotation times cos a, a its angle to the inward normal: the part as a cylinder bent about its free edge. Every straight extrusion then deflected as its 2D section at any width, which removed the real width effect and gave corners no extra. Tried 2026-10-12, never committed. | never committed |
| Shared anchor rotation | Every cantilever taking the anchor rotation found along the ray nearest the normal. Went with the share along the normal. | never committed |
| Anchored by descent (`AnchoredByDescent`, `ResolveAnchoringByDescent`) | A ray whose MaxDepth reaches its exit but stays above the stable depth joined the spider when the material below it, followed down layer by layer through overlapping slices, reached the stable depth. The walk now follows every such ray and the spider takes it by its reached depth: dropping the rule changed no value in either reference set. It also measured against the stable depth rather than the deepest reached depth, and could have added a ray shallower than the others. | 86da25989 |
| Nearest-anchor rule (`AnchorPathMustBeatNearestAnchor`), switch margin (`AnchorPathSwitchMargin`) | A ray switched only if its path was 10% shorter than its own classic anchor and than the nearest classic anchor of any ray of its point. Direct rays could switch to a slightly shorter path. On GMPPU a 22mm ray over a thin skin vetoed the 28mm paths down a 45 degree wall beside it, leaving that point at 1.88. Replaced by: direct rays never switch, and the stiffness rule. | 2026-10-13 |
| Curl reach (`AnchorPathCurlReach`) | Where a switched cantilever's cap node lay between its switch point (0) and its contour bound (1), 0.5, made up. On a large part the contour bound is the far side of the whole region: on GMPPU a 45 degree chamfer's switched rays curled over 50mm of their path, 0.10 against 0.03 cut at the exit. Replaced by the cap node of the ray's own walk, never short of its exit. | 2026-10-13 |
| Cap as the walk's stop | Only the spider's rays walked, the spider being the rays at the stable depth, and the walk stopped at the cap - now the contour bound - with the depth interpolated there (`MinWalkExtensionMm`: a ray whose cap did not pass its anchor by 0.1mm did not walk). Fingers were never walked; a dome's radial rays stopped at the outer edge of the top layer. | 86da25989 |

---

## 7. Old code names

Renamed 2026-10-12 to the terms above, behaviour unchanged; older commits and notes use the old names.

| Old | New |
|---|---|
| `MidRayRep`, `FactorizedMidRayRep` | `Ray`, `FactorizedRay` |
| `RankedRayCastResult`, `FactorizedRankedRayCastResult`, `rayCastOrigin` | `PointRays`, `FactorizedPointRays`, `AnalysisPoint` |
| `SingleLayerRayCastResult`, `Orientation2ClosesContourIntersection` | `RayFan`, `Reaches` |
| `LayerBucketBuilder`, `BuildDepthLayerBucket`, `BucketLevels`, `BuildProbeBucket`, `depthLayers` | `DepthLadderBuilder`, `BuildDepthLadder` (removed 2026-10-14), `LadderLevels`, `BuildProbeLevels`, `depthLadder` |
| `SimplifiedRayCaster`, `ComputeRankedRaysInAllDirections`, `ComputeRankedRays`, `FactorizeRankedRayCastResut` | `PolygonRayCaster`, `CastRays`, `CastRays`, `Factorize` - removed 2026-10-14, `GridRayCaster` alone casts |
| `CheckRankOfPointAndComputeOfsettedAnalysisPoint` | `PlaceAnalysisPoint` |
| `ClosestContourIntersection`, `ClosestMaxDepthIntersection` | `ExitDistance`, `AnchorDistance` |
| `MaxDepthReachesContour`, `AnchoredToGlobalMaxDepth` | `MaxDepthReachesExit`, `AnchoredByDescent` (removed, section 6) |
| `LeverLength`, `CantileverLeverLength`, `lDown`, `measuredAnchor` | `CappedAnchorDistance`, `EndDistance`, `endDistance`, `anchorDistance` |
| `SurfaceLeverLength`, `SubsurfaceLeverLength` | `LengthBeforeExit`, `LengthPastExit` |
| `TiltedWallLeverLength`, `TiltedWallDepth`, `ExtendTiltedWallLevers`, `TiltedWallMinExtensionMm` | `WalkLength`, `WalkDepth`, `WalkDownTiltedWalls`, `MinWalkExtensionMm` |
| `TaperSamples`, `SampleTaperProfiles`, `TaperProfile`, `TaperProfileResolution` | `DepthProfile`, `SampleDepthProfiles`, `DepthProfile`, `DepthProfileResolution` |
| `FactorizationDownMiddle`, `FactorizationAtMid`, `FactorizationDownCenter` | `OverhangFactor`, `MidFactor`, `CenterFactor` (removed 2026-10-21) |
| `FactorizeShrinkageAtCantileverMiddle`, `AnchorProbeDepthMm`, `CantileverLeverLengthMm` | `UseOverhangFactor`, `ProbeWindowMm`, `AnchorDistanceCapMm` |
| `AddStiffnessAndRHS` | `AddCantilever` |
| `hBase`, `midThickness`, `midHeight`, `hTip`, `midLength`, `layerDepth` | `rootDepth`, `rootDepth`, `rootDepth`, `lip`, `span`, `stableDepth` |
| `selectedRaysAtTip`, `raysInAllDirections`, `origin` (the contour point, in the analyser) | `spider`, `pointRays`, `contourPoint` |

---

## 8. Ideas for later review

Not in the model. Each with what prompted it, so it can be picked up again.

### Melt-pool bridging: closing shallow gaps under new overhang (2026-10-14)

**Seen on GMPPU (30um layers), around (-21.95, 68.21, z 104.45):** a support stands under the part with a tiny gap between the
support's top and the part's underside - 0.06, 0.12, 0.24mm along the middle of the support strip, 0.54 and 0.81mm towards its
ends. The model sees no contact: the part hangs over powder there and is only connected 30-60mm away, so the points above the
contact get deflections around 0.15 where a supported 45 degree wall is expected.

**Idea:** close vertical gaps under newly overhanging material when they are shallower than the powder melt-pool depth
(`PowderMeltPoolDepth`, 0.3mm). The first layer melted over such a gap reaches that deep into the powder and fuses to the
material below, so in the real build the gap is not there.

**How:** on the slices, before the analysis. For each layer, the material that is new over the layer below (a polygon
difference); where any layer within the threshold further down holds material under it again, fill the layers in between with
that overlap. Every later step - depth map, walks, anchor paths - then sees the connection the same way. Cost: one polygon
difference per layer plus a few small intersections where a gap closes; expected to be a few seconds on GMPPU.

**To keep in mind:**
- It closes any gap that shallow, not only between support and part: a part 0.2mm above another part is joined to it too,
  which is what the melt pool would do.
- The part's own lowest points beside a support stay first layers above powder and keep their high values; only the material
  over the closed contact gets a direct connection down.
- Threshold: the melt-pool depth, or a parameter of its own.

### Aimed switches without de-duplication (2026-10-30)

**Prompted by:** de-duplication of aimed options depends on how well each option's anchor E is known, and an arbitrary part
may have two different supports in one direction. It is kept as an intermediate state.

**Idea:** a profile map for aimed options that gives a cone point the profile of its single walked ray however many of its
rays are aimed at the same shell, so that duplicates do no harm and need no dropping. E is now exact (carried in the field).
Tried without de-duplication: the walked ray's profile, uniform and normal-ratio maps (fine CSD/CHD/CHU 14.5% and 20.8%,
against 13.0% before and 10-11% with de-duplication); the progress map (`TowardAnchor`) was built as the candidate. A ray
cast toward E fits cones but not leaning pins.

### Each cantilever brings its own curl load (2026-10-30)

**Seen on the hollow 30 degree cones** (fine.half8.z9.5@0, CHD30°_w8-half): two completions along the wall, L 41-43mm, w0 0.25
against 0.06-0.14 for the direct rays, add 2.4% of the point's stiffness but 8% of its load: +8.3% deflection, away from the
FE. In the 3x3 solve every cantilever adds its own stiffness and its own curl moment, so a point's deflection is about the
stiffness-weighted mean of its cantilevers' own curls, and a long soft cantilever pulls it toward its own large w0 - its load
falls about like 1/L, its stiffness far faster. At its extreme a stiff short lever takes the curl moments of every cantilever
pointing the other way and the point reads below 0.

**Idea:** share a fixed curl load among the cantilevers - by stiffness or by fan share - rather than each bringing its own, so
a long soft support takes its small share of the load. Check against the hollow 30 degree cones (CHD30° w2-w16, w8-half and
quarter) and teeLean.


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

2. **What lies below.** The **graded levels** are a set of **levels** from just below the top layer down to the **probe
   window**, *30mm* deep. Each level is the region that is solid all the way from that depth up to the top layer. The
   **slices** are the layers below, one by one.

3. **Rays.** *40* **rays** start from the analysis point, every 9 degrees.
   - Each ray records where it enters each level. That gives the **depth profile**: how deep the material under the
     ray is, going inwards from the free edge.
   - The ray's **anchor** is where it first reaches the deepest level it reaches at all (its **depth before layer exit**).
   - The ray leaves the top layer at its **exit**.

4. **Walk.** Sometimes a ray stays at its deepest level all the way out to its exit: a thin tilted wall, such as a
   cone or a finger. The ray then **walks** down the material below, layer by layer, for as long as it stays
   connected, down to the max probe depth or the part's bottom. How deep it gets is its **reached depth**; where it
   reached each depth is its **walk profile**. Where the ray walk carries the ray's end further out, its cantilever
   becomes longer and deeper.

5. **The point's cantilevers.** The rays that reach the deepest reached depth of the point, in the top layer or by
   walking, carry a cantilever. Together they are the **spider**.

6. **Each cantilever.** It is a beam from the free edge to its **end**: the anchor, or for a walked ray the ray walk's
   end. Its depth follows the depth profile and then the ray walk profile, plus the *0.3mm* **melt-pool lip** under it.
   Two things make its tip rise:
   - **Curl.** The shrinking sheet on top of the cantilever bends the cantilever itself, like a bimetal strip. Only
     the top layer shrinks, and only as one beam with the material under it, so a walked cantilever curls only
     its **curling part**. That part ends at the ray walk's first **bend**, where the wall turns back towards the free
     edge, or where the ray walk exceeds the **convex hull exit** - where the ray leaves the convex hull of the point's
     contour - whichever comes first. The model marks that end with a **curl end**. The **non-curling part** beyond
     lies under powder: it only adds to the cantilever's length and stiffness.
   - **Anchor rotation.** The sheet also shrinks on the **anchor region**, the top layer behind the cantilever's end.
     That region curls up too, so the cantilever's end turns by theta. The cantilever follows as a rigid body, so its
     tip rises by theta·L. How much the end turns comes from the **anchor law**, fitted to 2D simulations of a
     **block**.

7. **Factorization.** At a curved free edge - a dome, a hole - more of the top layer can lie on the tip's side of a
   cantilever than on its end's side. That material shrinks too and pulls against the curl. Two **factors**,
   2A/(A+T), reduce the curl (**overhang region factor**) and the anchor rotation (**anchor region factor**) there. On every straight
   extrusion they are exactly 1.

8. **Combine.** The spider's cantilevers are joined at the analysis point and share one motion of the point: its
   rise and its two tilts. Each brings its own full curl and its own anchor rotation, and resists the rise and the
   tilts with its own **stiffness terms**, taken from its depth profile; solving the 3x3 system finds the motion that
   balances them all, and its rise is the deflection.
   - A wider part has more cantilevers reaching the deepest depth at an angle, longer than the one along the normal,
     so it deflects more. How much more depends on its shape: from 2mm to 40mm wide, a 30 degree knee gained nothing,
     a finger 1.3-1.6 times, a wall 1.6 times (measured before the ray walk-based spider). The FE puts 10mm wide parts at
     1.28 times 2mm ones, and experiments show corners deflecting more than the middle of an edge. Width and corners
     are an open issue.

---

## 3. Sketches

### 3.1 Section along a ray: cantilever, anchor region, plate

```
                analysis point (0.3 in from the free edge)
                 |
   free edge     v                                anchor = the cantilever's end
       |         .<-------------- lever L ------------>|<----- anchor region length ----->|
       v                                               |                                  | exit: the ray
  z -> +=====================sheet ts (0.1)============+==================================+ leaves the top
       |\      top layer                               |                                  | layer
       | \                                             |          anchor region           |
  lip  |  \_   cantilever                        root  |                                  |
  0.3  |    \__                                  depth |                                  |
       +       \__        underside              h     |   body under the anchor region   |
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
          \__     cantilever       |          anchor region           |
             \__                   |                                  |

  after (exaggerated): the sheet on the anchor region curls it up like a bimetal strip. Its face, where the
  cantilever hangs, tilts by the ANCHOR ROTATION theta. The cantilever is carried along rigidly:

        tip  +  rises by theta·L
              ' .                       end
                  ' .                 +   <- turned by theta
                      ' .            /'========================+
                          ' .       /  anchor region (curled)  |
```

The anchor rotation has been in the model since 2026-06. Its effect on the tip grows with the lever L. The end also
rises a little as a whole (the lift, section 6), which the model leaves out.

### 3.3 Plan view: rays, inward normal, overhang region and anchor region

```
   ------------------------------------------+------------------------------------------   free edge
                                             | contour point
                                             o analysis point
                   ray at angle a  .        /|\
                               .           / | \        40 rays, 9 degrees apart
                           .              /  |  \
                       .                 /   | n = inward normal
       overhang region      x overhang middle
   - - - - - - - - - - - - - - - - - - - - - + - - - - - - - - - - - - - - - - - - - - - -   anchor region boundary:
       anchor region                         x anchor region middle                          through the cantilever's end,
                                             |                                               parallel to the free edge
   ------------------------------------------+------------------------------------------   contour, where the ray exits
```

- From each middle, a fan of rays runs to the top layer's contour, and every reach is projected on n.
- Reaches towards the cantilever's end add to **A**, reaches towards the tip add to **T**. The factor is 2A/(A+T)
  where T > A, otherwise 1.
- The anchor region middle's fan stops at the anchor region boundary on its tip side. The overhang middle's fan runs on into the anchor region.

### 3.4 Graded levels along a ray: anchor and cliff

```
  distance along the ray ->                anchor (where its depth before layer exit is first reached)
  +======+======+======+==================+===================== top layer (depth 0)
  |\_ level 0.1        |                   |
  |  \_______ level 0.2                    |
  |          \_______ level 0.3 = ramp end: the depth the ray holds up to the cliff (held depth)
  |                  \______________       |
  |                                 |______|  cliff: the deeper levels all start at the anchor,
  |                                        |  e.g. a finger running into its stem; next level = CliffStartDepth
  =========================================+===================== depth before layer exit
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

The ray walks down the connected material layer by layer, from where it reached its depth before layer exit, until the material
ends or the max probe depth or the part's bottom is reached. Where along the ray the material at each depth begins is
the ray walk profile: the cantilever's depth beyond its anchor follows it, so a wall that stays thin and then drops into
a stem stays thin up to the stem. The walked cantilever is the full wedge from the free edge to the ray walk's end: a
thin cone shell is treated as stiff as a solid wedge, which is how the model represents the ring's 3D stiffening. A
walked cantilever has no anchor region.

The convex hull exit is where the ray leaves the convex hull of the point's own contour. Only the top layer shrinks, so
the curl stops at the curl end where the ray walk exceeds it - or earlier, at the first bend, where the wall turns back
towards the free edge and stops being one beam with the top layer (a wall dropping straight down is no bend: a
cone-like part may run at constant diameter for a while); past it the cantilever bends only as the rest of the spider makes it. On its own, a walked
finger's cantilever therefore deflects exactly as the unwalked one (`TaperProfileTests`); the ray walk only changes how
firmly it holds the point among the other cantilevers. Without the curl end the 2D error was 22%.

### 3.6 The block the anchor law was fitted to

```
         anchor region length                         sheet on the block's top only
   |<------------------------------>|
   +================================+---------------------------+  arm: the cantilever's root,
   |                                |  arm (no sheet)           | h  h deep, 4h long, free underneath
   |        block                   +---------------------------+
   |   (stands in for the anchor    |   theta = the arm's rigid rotation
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
| Graded levels, level | `GradedLevels`, `levels`, `LevelsAt` | Regions solid from a given depth up to the top layer. Spacing *0.1mm to 1mm deep, 0.2 to 2, 0.3 to 6, 0.5 beyond*, down to the max probe depth. | |
| Max probe depth | `MaxProbeDepthMm` (*30*) | How deep below the top layer the model looks. | |
| Slices | `Slices`, `_sliceDepth` | The layers below, one by one. The ray walk uses them. | |

### Points and rays

| Term | Code | Meaning | Since |
|---|---|---|---|
| Contour point | `contourPoint` | A sample on the free edge, every *1mm*. | |
| Inward normal n | `inwardNormal`, `(nx, ny)` | Direction from the free edge into the part. | |
| Analysis point | `analysisPoint` | Where the rays start: *0.3mm* in along n (`inset`). | |
| Fully stable point | `fullyStablePoint`, `PointValues.FullyStablePoint` | Self-supporting (45 degrees or steeper), not analysed - tested at the 45 degree wall's offset at *0.2mm* depth (`FullyStableCheckDepthMm`), and halfway in, since a wall thinner than that offset ends before the test point (2026-11-17): deflection 0, at its contour point, and marked in the results (`FullyStablePoint` in wholeJob.csv). Until 2026-10-22 the flag was never written - always False - and such a point read like an analysed one with 0. | flag written 2026-10-22 |
| Too thin | `tooThin`, `PointValues.TooThin` | No room under the contour point to place the analysis point inside the material; the point is analysed anyway and marked in the results (`TooThin`). Written since 2026-10-22, computed but dropped before. | 2026-10-22 |
| Ray | `Cantilever` | One of the *40* directions from the analysis point - or, with the fine fan, of *40* × its rays per sector. | |
| Layer exit | `LayerExitDistance` | Where the ray leaves the top layer, i.e. crosses the contour. | |
| Ray bound | `RayBoundMm` | How far any march along a ray may go: the depth map's diagonal. The map covers the whole part, so no ray is longer - in the top layer or walking down below it - and a ray ends where the part does: at the contour, or where its walk stops. Not a length of the model; it only keeps a march that leaves the grid without crossing a boundary finite. | 2026-10-15 |
| Depth profile | `DepthProfile`, `DepthProfileFalls` | How deep the material under the ray is, from the free edge inwards, read from the levels the ray enters - and, where the depth falls back, the levels it leaves: it steps down there. Until 2026-10-14 only where each level was first entered, so the profile could only deepen: a support, a rib or a tooth under a cantilever counted as that deep all the way to the anchor (a thin column under a 30mm finger, 5mm from its tip: -31% at the tip, now -2%). | 2026-09-26, falls 2026-10-14 |
| Depth fall, final entry | `FindDepthFalls`, `DepthSteps`, `LevelFinalEntry` | Where the depth under a ray falls back before its anchor - found where a cell of the depth map is clearly shallower than the first entries say and the layers agree - and, for every level, where its last stretch begins, the one it holds on to the anchor. Placed on the layers' own boundaries to 1um: where the ray crosses the level's deepest layer, checked just beyond, bisected where a layer in between decides; a level not held before is entered where it is first entered. Only for the spider's rays: done for every ray cast, and every level bisected, it made GMPPU 13 to 20 times slower; now a few per cent. A ray that only deepens has neither, its first entries saying all. | 2026-10-14 |
| Depth before layer exit | `DepthBeforeLayerExit` | The deepest level the ray reaches before its exit. | |
| Anchor | `AnchorDistance` | Where the ray first reaches its depth before layer exit. | |
| Ramp end, cliff | `RampEndDepth`, `CliffStartDepth`, `ResolveRampEndDepths`, `HeldLevelBeforeCliff` | Where the depth profile ends in a cliff into a deeper body, the ramp end is the depth the ray holds up to it: the deepest level it entered before the cliff window - the last *0.15mm* before the anchor, see cliff window - and the next level the first one after. A cliff is a step deeper than the ray's own slope could make: the deepest level entered in the window lies more than one level step below the held level's depth carried on to the anchor at the slope the ray reached it with (0 for a skin held from the start). Levels already under the analysis point are held, whatever the window. The depth at the anchor lies between the two. Read on the levels' final entries: a bump in front of the body is not its cliff (a column under a finger put it at 5.73 instead of 5.25mm). Until 2026-10-16 a binary search over the level cuts, the knee, found the ramp end; the held depth with a 0.02mm window gave the same depth on every reference point, the 0.15mm window and slope rule moved 49 points of the 2D set closer, up to 4 points, and none further. | 2026-09-18, 2026-10-09, final entries 2026-10-14, held depth 2026-10-16 |
| Held depth | `Cantilever.HeldDepth`, `HeldBeforeCliff` | The ramp end's held depth carried into the profile: where a cantilever ray's ramp ends deeper than a cliff in front of its anchor - its ramp depth set elsewhere, by a fall or a switch - the profile keeps the held depth up to the anchor and steps down there, instead of running a straight taper from the tip to the anchor's depth. 0 for a skin thinner than the first level. A thin skin running into a thin deep wall - a finger's edge along a 0.6mm support wall - had become a solid wedge down to the wall's foot every third or fourth layer, some 10000 times too stiff, and read ~0 where the FE has 0.08. Profile samples deeper than the held depth are the cliff itself, entered within its window, and stay out of the profile before the anchor: taken in, its deepest level made a taper of the skin up to the support's face. A 25 degree wedge on 56 degree fins, between two fins at z 16: one ray along the edge, 0.12mm of skin to a fin 2mm away, came out 300 times as stiff as its mirror, and the edge read 6% of the plain wedge where the FE has 31%; now 37%. | 2026-10-16, cliff samples out of the profile 2026-10-19 |
| Cliff window | `CliffWindowMm` (*0.15mm*) | How far before its anchor a ray may enter a level and still count as entering it at the anchor, the cliff: one melt track's width - a real cliff is that blurred in the part, and a few cells on the depth grid. A point closer to the stem than that - the 30 degree knees' first 0.3mm - reads its ramp's last level into the cliff and a level too thin: 0.0153 against 0.0111 at K30m4@3.24, stable either way; those points left the 2D set. | 2026-10-16 |
| Walk, ray walk | `WalkLength`, `WalkDepth` | Following the connected material down past the exit (3.5): walked length and walked depth, where the ray walk carried the ray's end further out. Every ray whose depth before layer exit reaches its exit walks. Only material touching the stretch the ray walk stands on carries it on - a separate piece further back along the ray, another plate under the point with powder between, is not where the wall goes. Where the slice holds the ray walk's position the wall drops straight down there, whatever joins it from the side (a lower finger growing out of the stem); where it does not, the wall leans out to where the slice's material begins further along. The ray walk is unidirectional: it ends where neither holds - the bend. | 2026-09-25, every ray 86da25989, connected material and unidirectional 2026-10-13 |
| Reached depth | `ReachedDepth` | How deep the ray reaches: its depth before layer exit, or how deep its walk got where that is deeper, read on the graded levels. | 86da25989 |
| Walk profile | `WalkProfile` | Where along the ray the ray walk reached each depth, past the anchor: the cantilever's depth there. A walk ending in a straight drop keeps the drop as a step at the cantilever's end; until 2026-10-13 the last point before the end was joined straight to the deepest, which made such cantilevers stiffer (2D set 5.56% -> 5.54%, at most 5% on 81 points, FE unchanged). | 86da25989, step at the end 2026-10-13 |
| Convex hull exit | `CantileverGeometry.ConvexHullExitAlong`, `ConvexHull` | Where the ray, from the analysis point, leaves the convex hull of the point's own contour; 0 where it never enters it. Until 2026-10-14 how far the contour reached in the ray's direction anywhere across it - the largest projection of a contour vertex onto the ray: on a long straight wall that was the wall's far end, so a slanted ray curled along its whole walk however wide the wall, and a tilted wall's middle kept deflecting more the wider it was (60mm: 2.2 times the 2mm wall at z 4, the FE 1.3 from 8-15mm wide on). With the hull: 1.45, 2D set unchanged, FE set 11.2%, Finger24 0.0 to -8.4%, Finger48 +9.6 to -1.6%. A ring's radial ray still leaves the hull at the far side of the ring. Called the cap until 2026-10-12; until 86da25989 it stopped the ray walk. | 2026-09-25, hull exit 2026-10-14 |
| Bend | `RayWalk.Bent` | Where the walked wall turns back towards the free edge: the slice no longer holds the ray walk's position and has nothing further along it. The ray walk ends there. A straight drop is no bend. Until 2026-10-13 the ray walk went on past it, and any slice whose material began nearer than the pivot counted as one - also a separate plate under the point, or a finger joining the stem from the side. | b50f51301, the ray walk's end 2026-10-13 |
| Deepest before layer exit | `DeepestBeforeLayerExit` | The deepest depth before layer exit of all the point's rays. The cantilever's own depth profile ends no deeper. | 2026-07 |
| Spider | `spider` | The point's cantilevers: those of its rays that reach the deepest reached depth of the point. With curved path switching, every ray reaching probe depth - in the top layer, by its walk, or switched and kept by the switch choice by deflection, which keeps every switched ray where no ray is direct (switch option choice) - and the deepest rule only where none does. | 2026-07, by reached depth 86da25989, switching 2026-10-13 |

### Cantilever and its loads

| Term | Symbol, code | Meaning | Since |
|---|---|---|---|
| Cantilever | | A beam along a ray, from the free edge to the cantilever's end, as deep as the depth profile. | |
| Cantilever's end | `EndDistance` | The anchor, or for a walked ray the ray walk's end. Its section is the **root**. | |
| Lever | L, `lever` | The cantilever's length, from the free edge to its end. | |
| Melt-pool lip | `lip`, `PowderMeltPoolDepthMm` (*0.3*) | The melt pool hanging under every down-facing surface: the cantilever's depth at its tip, and added along its underside. | |
| Anchor depth | h, `anchorDepth` | How deep the cantilever is at its end: from the top surface down to its underside there, plus the 0.3mm lip. A finger's own thickness where it meets its stem; a wedge standing on the plate, its whole height there. | |
| Sheet | ts, `ShrinkageSheetDepthMm` (*0.1*) | The top of the top layer, re-melted and shrinking in this pass. | |
| Shrinkage | eps, `Shrinkage` (*0.013*) | The sheet's strain. | |
| Curl | w0, `FreeCurlDeflection` | How far the sheet on the cantilever bends the cantilever's own tip up, integrated over its depth profile out to the curl end. | 2026-10-06 |
| Stiffness terms | a, b, d, `CantileverStiffness`, `ProfileFlexibility` | How a cantilever resists its tip's rise and tilt, E = 1: a against a tip force with the tilt held, d against a tip moment with the rise held, b between the two. Each comes from the cantilever's own depth profile: with s running from the tip and I = h³/12, the tip's rise per tip force is Fss = ∫s²/I, its tilt per tip moment F1 = ∫1/I, and the cross term Fs = ∫s/I; inverting that 2x2 gives a = F1/det, b = Fs/det, d = Fss/det, det = Fss·F1 - Fs². Exact for any profile within beam theory - for a straight taper too - and 12I/L³, 6I/L², 4I/L on a prismatic beam. Until 2026-10-14 all three came from one equivalent depth, the prismatic beam's with the same Fss (`TaperedEquivalentDepth` on a straight taper): right for a, but on a ray whose thin tip runs into a deep root it gave d the root's depth, so such a ray held the point's tilt as if deep out to its tip - on the half cones 25mm up about a thousand times too stiff. That restraint had covered an over-prediction there: 2D 5.54 -> 5.57%, FE 11.20 -> 12.79% (half cones z25 +25 -> +36% and +13 -> +23%, z5 +12 -> +6% and +7%). Taking the terms from the profile was tried before and dropped because the curl moment stayed on the single depth: 2D 47%, every knee tripled. Torsion, g, still takes the single equivalent depth. | 2026-10-14 |
| Curl moment | m, `AddCantilever` | The tip moment that bends the cantilever as far as its curl, w0: a tip moment M lifts the tip M·Fs, so m = w0 / Fs, from the same profile as the stiffness terms - 2I·w0/L² on a prismatic beam. So a cantilever left alone curls exactly w0, whatever the profile. A pure moment, not the tip force and moment that would also reproduce the free tip's slope: two opposite rays curving near their tips then hold each other into a negative deflection, which turned a dome's curved overhangs negative. Scaled by the overhang factor. | 2026-10-14 (2I·w0/L² on the equivalent depth before) |
| Curl end | `CurlEndDistance`, `CurlingPart` | The node the model puts on a cantilever where its curling part ends: where its ray walk exceeds the convex hull exit, but not before the ray's exit - max(min(walk length, convex hull exit), exit), the ray walk length 0 where it carried the pivot no further. A switched ray keeps its own, or curls out to its exit where it did not walk. The curl acts from the free edge to here only. | 86da25989, max with the exit 2026-10-13 |
| Curling part, non-curling part | | A cantilever's stretch from the free edge to the curl end, and the stretch beyond it. A cantilever whose walk stays within its convex hull exit curls all along. | 86da25989 |
| Curved path anchor distance | `CurvedPathAnchorDistanceField` | The shortest horizontal length of a path through material from a cell of the top layer down to the probe depth - or the plate, on a part not yet that tall: sideways within a layer at the cost of the distance, down onto the same cell of the layer below for free, never up. 0 over a straight column of material, half the anchor region length in the middle of a bridge, about P / tan(angle) on a sloped wall. Kept for every cell of the newest analysed layer, layer by layer from the plate up, on a 0.5mm grid with the window's bottom moving in the graded levels' 0.5mm steps; checked against a brute-force search. Used by curved path switching. A cell is material where the layer touches it, not only where it covers the cell's centre: a pin thinner than the cell's diagonal falls between centres in some layers, and one layer without it cuts every path down it - a part standing on pins 0.6mm across, 2mm apart and leaning 45 degrees was free floating, none of its rays had a switch option. Touched, pins 0.15 and 0.6mm across leaning 15 or 45 degrees read alike; what is still lost is a pin thinner than its own sideways shift between two analysed layers (about 0.1mm at 45 degrees). Touch also joins material across a powder gap narrower than a cell. 2D and FE sets: only the leaning T moves, -0.5%; DAP demo print: 1.7% of the points change, four in five down; run time about +5%, within the noise of two runs. | 2026-10-13, touched cells 2026-10-27 |
| Saved field | `savedFieldsDownToProbeDepth`, `CurvedPathAnchorDistanceField.SavedField` | The curved path anchor distances of an analysed layer as they were when it was the newest - to probe depth below that layer, its window's bottom (`BottomHeight`) - kept for the analysed layers down to probe depth below the current top. A walk ending below the top layer is switched from the saved field of the layer at that height. The current window's own distances, to probe depth below the top layer, would need the field kept in step with the analysis instead of running ahead: about a minute more on GMPPU, nearly doubling the run. | 2026-10-14 |
| Direct ray | | A ray that reaches probe depth itself, in the top layer or by its walk. Its connection is used however long it is - unless the depth under it falls back on the way, over a support it crosses: see direct ray switch. | 2026-10-13, switches 2026-10-14 |
| Direct ray switch, support | `FindSwitchOptionsOfDirectRays` | Where the depth under a direct ray falls back before its anchor - see depth fall - something holds it up on the way: a support, a column, a rib reaching down. Every local depth maximum - the deepest stretch of each such bump, risen into along the ray and fallen from to material still there - is a switch option: the ray switched from the bump's start by the curved path from there, in the top layer's field, as a ray that is not direct is switched. Every one is one of the ray's options in the switch choice by deflection. A ray that only deepens has no switch options, so no extrusion of the 2D set changes. A wedge 30mm long over a thin column 5mm from its tip that splits into two legs: tip 0.43 -> 0.21 (0.11 with the bending terms on one equivalent depth, whose stiff d also held the tilt). On GMPPU 2.5% of the points change, 85% of them down. With the bending terms on one equivalent depth, a third had risen instead (up to 4x, 0.006 -> 0.026): not from the anchor region, as first thought - limiting it changed nothing there - but because the long tapered ray a switch replaced had held the point's tilt as if deep out to its tip; see stiffness terms. | 2026-10-14 |
| Depth maximum | `LayerProbe.DepthMaximaAlong` | A place along the ray, in the top layer, where the material under it stops getting deeper: the start of a plateau after a rise. A ray that did not walk switches only here. Only a real maximum: the ray rises into it - the depth at the analysis point itself is no rise - and falls from it to material still there - a fall to no material is the material running out. Until 2026-10-30 a ray's start counted as a rise and a fall to nothing as a fall, and a maximum needed *3* melt-pool lips under it to keep out the start of a ray pointing back out of the part (section 6); a real maximum needs neither. | 2026-10-13, real maxima 2026-10-30 |
| Curved path switching, switch option | `FindSwitchOptionsOfNonDirectRays` | A ray that is not direct switches to a curved path from where it ends. A walked ray ends where its ray walk did, at its first bend or where the wall ran out, at depth D: the path starts there, in the saved field of the layer at that height, its distance scaled by the share of that field's depth still to go down to the top layer's probe depth - (P - D) / P, half at D = P / 2, 1 on a part shorter than probe depth. Only where the ray walk went deeper than the ray already was (`ReachedDepth > DepthBeforeLayerExit`): a ray leaving through a free side face and following it down to the depth it had ends at the part's outline, and its path only led back into the part, to the support the point's other rays stand on - on a wedge over pins it made the free sides the stiffest part of the edge, the FE has them the softest. Any other ray can switch at every real depth maximum before its exit - where it or one of its support search lines crosses a support - each one of its options in the switch choice by deflection; depth still rising at the exit is no switch option, the material only runs out there. Candidates where the curved path anchor distance has a minimum were tried instead (2026-10-16): they switched rays to pins 5mm beside them, and vertical pins came out 25% too stiff. Each switch is aimed at its curved path anchor where its path runs on down a shell - see aimed switch - and the switch choice by deflection then decides whether it stays in the spider. | 2026-10-13, direct rays never switch 2026-10-13, from the ray walk's end 2026-10-14, only from a deeper walk end 2026-10-19, every depth maximum an option 2026-10-23 |
| Support search lines | `SupportSearchLinesEachSide` (*2*), `SupportDistancesBeside` | Rays beside each ray that only look for supports for it to switch to: *2* on either side, splitting the ray's *9°* sector into *5*, so the whole fan is a uniform *200*, every fifth a ray - *1.8°* apart, *0.31mm* at *10mm*, *0.63mm* at *20mm*, *1mm* at *32mm*. They only read the depth along them - out to the ray's anchor, or its exit - for its maxima, up to where they first leave the material: the material running out beside the ray is no support; in the 2D set's *2mm* strips nothing else is found, and its values do not change. Where one crosses a support, the ray evaluates a switch option at that distance along itself, with its own depth there and the curved path anchor distance at its own point - the rays are at most *3.6°* apart, the profiles alike. A distance within a cell (*0.5mm*) of one already there is the same support and is evaluated once. With the *40* rays alone a pin *1mm* wide *10mm* out was crossed by at most one ray, often none; further out they miss more, so the support search lines run as far as the ray. Cone wedge on pins, against its FE: 20.8 -> 20.2% (20 degree pins), vertical pins 19.0%, pins leaning sideways 22.9%. GMPPU *+9%* (1:40 -> 1:49). | 2026-10-19 |
| Switch point | `at` | Where along the ray it switches: the end of a walk that went deeper, or a depth maximum in the top layer before the exit - where the ray first reaches its depth, cell by cell, not the first 0.5mm sample past it: a switch point a sample into the support put the cliff outside its window before the new anchor. Its own depth profile, and its walk, end here. | 2026-10-13, not at the outline 2026-10-19, at the support's face 2026-10-19 |
| Switched cantilever, switched cantilever | `SwitchToCurvedPath` | A switched ray's cantilever: its own depth profile - and its walk, where it walked - out to the switch point, then a part as long as the path, along which nothing is measured. Its depth there goes on straight from the switch point at the ray's own slope - switch depth over switch distance - but no steeper than the straight rise to probe depth at the path's end: the weaker of the two, so the cantilever is never taken stiffer. At the path's end it steps down to probe depth: a path ends over material reaching straight down there, as a stem does. It curls out to the curl end of its own walk, or to its exit where it did not walk. | 2026-10-13, extrapolated 2026-10-13, walk kept and step at the end 2026-10-14 |
| Switch choice by deflection | `ChooseSwitchOptionsByDeflection(...)`, `CantileverModel.Contribution` | Which switches a point takes: of all its choices - each ray short of probe depth left out or switched to one of the supports it can switch to (a ray short of probe depth with an option left switched only: see aimed switch), each direct ray on its connection or switched to one of the supports it crosses - the combination that leaves the point's deflection lowest. Every valid support is an option: what makes a support valid is decided before (real depth maxima, a path, the ray walk-end rule, aiming and de-duplication), which one to take only here. Each cantilever only adds its stiffness and load to the point's system of deflection and two tilts, so a combination costs a sum and one 3x3 solve; from each choice on the option that alone leaves the lowest deflection, and from none, each step makes the one change - any choice to any of its options - that lowers the deflection most until none does, the lower end wins. Chosen on the cantilevers unfactorized - the factors scale curl and anchor rotation, not stiffness - and only the chosen are factorized: on the test sets and the wedges on pins the same choice as factorized. Replaced the stiffness rule and the direct-ray margin (section 6), which judged each switch alone: between two pins, the connection to each was too weak on its own (1.5e-3 against 2.65e-3 needed), but together they hold the point's tilt - on a beam held at both ends the point is 4x as stiff as on its two halves added up. Wedge on 20 degree pins against its FE 20.2 -> 18.9%, pins leaning sideways 22.8 -> 19.5%; FE set 12.8 -> 11.9% (half cones at z25 4% lower), 2D set unchanged. | 2026-10-19, the only choice 2026-10-23, every support an option 2026-10-23 |
| Curved path anchor E | `Cantilever.CurvedPathAnchorX`, `CurvedPathAnchorY`, `SavedField.AnchorNear`, `SetSwitchAndPathAnchor` | Where a switch's curved path reaches the window's bottom: the cell of the bottom its shortest path ends on, carried through the field with the distance wherever a path gets shorter - a cell of the bottom is its own. Known to its cell, *0.5mm*; a switch within a cell of the bottom is its own anchor. `Cantilever.SwitchPointDistance` keeps where along the ray the switch S is. Of paths exactly as long, the anchor of the smaller index (`CurvedPathAnchorDistanceField.Pack`): an arbitrary but fixed choice, distance and anchor kept as one value so that the field's parallel rounds and the bottom's moves end the same whatever order they lower cells in. Taking whichever path got there first, two runs of the DAP demo print differed at about 800 of its 2.58M points, some several times over; the fixed rule moves about 5000 points against either run, the reference sets 8 of 787 values (the pinned probe 13.9 -> 13.3%). A rule that prefers the anchor with more material around it was suggested; only exact ties would see it. | 2026-10-30 |
| Aimed switch | `SwitchOptionCantilevers.OptionToCantilever`, `TowardAnchor` | A switch option whose path runs on down a shell - see pin case rule - turned to point from the analysis point A at its curved path anchor E: one cantilever A-E, not a straight lever along the ray and on along the path, which counted a cone's shell from 17 rays as 17 levers longer than the shell. Its profile is laid onto A-E by how far each point has come toward E, abs(A-E) - abs(P-E): on a cone with its anchor near the axis that is the distance from the rim, and a path heading for E keeps its length. Along the ray to S by each point's own distance to E, never back once the ray passes E; the path after S, along which nothing is measured, evenly over what is left, its depth ramping from S's to probe depth at E. Its exit and curl end are taken along A-E: an option's oblique chord through a ring stays in it far longer than A-E does. An option with E within a cell of A keeps its ray. A ray cast toward E instead was rejected for leaning pins: the line A-E runs beside the pin, over the shallow wedge. With the pin case rule, de-duplication and every switch option with an option kept, against the model before, each set at the scale fitted to the model before: fine FE set 12.5% either (mean -2.5 -> -0.4%), CHD20, CHD30 and CSD20 about 3 points better, CSD30 1.3, finger48 13.8 -> 5.1%, but the hollow 30 degree cones softer - CHD30°_w8-half 5.5 -> 12.4%, w10 3.1 -> 10.1%: their switch options along the wall are kept at full weight (section 8); old FE set 15.0 -> 14.3%, 2D set 5.5 -> 5.6%; cone wedge on pins against its FE: 20 degree pins 16.2 -> 17.3%, vertical 18.3 -> 17.6%, leaning sideways 17.5 -> 18.6%. The DAP demo point at z 23.88 over probe depths 5-30mm: 0.048, 0.045, 0.051, 0.051, 0.051, 0.051, against 0.048, 0.039, 0.043, 0.053, 0.053, 0.052 - switch options no longer dropped beside a direct fan that a deeper probe finds. | 2026-10-30 |
| Pin case rule, curved path walk | `SwitchOptionCantilevers.IsPinCase`, `ComesBackToA`, `WalkCurvedPath`, `LayerProbe.GapUnderTop` | Whether a switch option is aimed. With E in the top layer, where the material under E's cell or one around it reaches probe depth - read off the depth map at its own resolution, E being known to its cell and the field's cells taking in what only touches them: a pin or a wall under an overhang ends at E without reaching down. With E outside the top layer, the option's own path is walked from S down the saved fields (`SavedField.CurvedPathWalk`: sideways while on a shortest path, down where the field below is as short) and looked at where it is about to leave the top layer's contour - *95%* of its way under it, but at least a cell short of the last cell under it (`CellLookedAtForGap`): where there is a gap between the top layer and the path there, read on the layers' exact outlines in that cell and the cells around it (`GapAround`), the path ends on a pin or a body it curves round - not aimed; where the path stays one with the top layer, it runs on down a shell - aimed. Nor is an option aimed whose path comes back toward A: any cell closer to A than *0.9* x (abs(S-A) - a cell) - a path from a wedge's side to a pin leaning back past A. A vertical pin may be aimed, a leaning one not. Replaced the departure cell (`DepartsAtEdge`, 2026-10-30), the top layer cell with the shortest path toward E: one pin joined to a wedge's edge took every other pin ending at the same E with it. A window of one layer has nothing under its top to tell them apart: aimed. | 2026-10-30, curved path walk 2026-11-04 |
| Pin case rule, line cast (dropped) | `SwitchAiming.ReachesAlong` until 2026-11-24 | Was: an option is aimed only where a direct ray from A toward E, cast and walked down tilted walls as the fan's rays are, reaches probe depth - at E's angle or half a field cell to either side. GMPPU tooth: 0.33 -> 0.03. Dropped: the aimed profile follows the path, not the line, so the line only decided which options got aimed. On a slotted half cone (IN718 DOE, 25 degrees, slits 7.5 degrees apart in staggered rows) a slit of a lower row, 5mm below and 12mm out, stopped the cast at a slit corner: its options stayed on their own rays along the shallow rim, 0.065 against 0.049 mid-block; without the check 0.052 and 0.043. Test suite: 3 of 760 values move, all on the sideways pin wedge at z7 (y1 +10.3 -> -10.9%, y7.5 -17.9 -> -24.1%, limit raised to 25%, y10 -10.6 -> -9.6%), fits and ratios unchanged. DAP demo print: 22k of 2.58M points move by more than 0.5%, 375 cross 0.070 down and 417 up; the points at z 94.7, x +-40-42 from 10.6-11.6 to 2.5-3.5. The GMPPU tooth was not re-run. | 2026-10-30, dropped 2026-11-24 |
| Gap sample neighbours | `LayerProbe.GapUnderTop`, `GapSampleNeighbourMm` (*0.01mm*) | A point of the curved path walk's cell reads a gap under the top layer only where the points 0.01mm to either side of it in x and y read it as well. A point on a vertical wall lies in material in some slices and not in others - the sliced edge wobbles by a few micrometres - and read as material under the top layer with powder between: on the slotted IN718 DOE half cone (hcone_a25_t2_r6_h15_perf5) one such point on a slit wall took a point mid-block at z 11.32 to the pin case, its options left on their short cantilevers, 0.0265 where the next block's middle reads 0.0423; with the neighbours 0.0418. Over that cone the rim's mid-block points spread 6.5 -> 1.7% within a layer (std/mean), mean 0.041 unchanged; 13 points above 0.070 drop below. Test suite: 72 passed, none of the 760 values moves; pin wedges identical but 6 of 13k points of the 20 degree one +0.5%. | 2026-11-24 |
| Curved path walk curl end | `SwitchOptionCantilevers.FirstGap`, `Cantilever.CurlEndFromCurvedPathWalk`, `GapCheckBisections` (*5*) | Where an option not aimed, its path ending under the top layer with a gap, curls out to: where the gap first opens along the path, found by bisection between S and the looked-at cell - a perforated connection counts as solid. Up to there the path is one beam with the top layer. A ray out through a wedge's side face, its path running back through the wedge to a pin, curled only out to the face and was stiff without load. | 2026-11-04 |
| Own-part gap rule | `SwitchOptionCantilevers.OwnPartCovers`, `SwitchOptionCantilevers.OptionToCantilever` | Two changes to options in the pin case - the gap rule fired, the option not aimed. The pin case rule's curved path walk counts a path cell, and E, as under the top layer only where the point's own part in the top layer covers some of that field cell, not any part's. And the curved path walk curl end never curls the lever past where its ray leaves the top layer and the hull of the point's contour: where S lies beyond max(convex hull exit, exit), the cap is that, otherwise the curved path walk curl end as before, S + FirstGap. A ladder of four 0.3mm blades at 10 degrees, 1mm apart, joined by pins: the bottom blade's rays at 126, 144, 216 and 234 degrees walked down it and their paths ran on down its own side edge to its foot, but each path's first 0.5mm cell touched blade 2's or blade 3's section in the top layer, with powder between - a pin under an overhang: not aimed, and the cap moved from the exit, 2.43mm, out to S at the ray walk's end under powder, 12.22mm; the point at z 5.24 read 0.146, the same blade alone, a finger, 0.042. On: 0.042 (the cap limit alone 0.049). The limit takes the larger of the hull and the ray's exit because the exit is read on the grid: on dome_leg_48 at z 14.16 two rays switch at 6.40, inside their exit 6.41, where the hull reads 6.39, and their path runs 1.0-1.5mm on under the top layer - the case the curved path walk curl end is for, kept. Limiting the cap to the option's own cap instead cut that path on the 2mm tilted wall tw2.z2 (0.0259 -> 0.0220, the 15mm and 60mm width ratios failed); max(min(own cap, SwitchAt) + FirstGap, exit) kept it but placed a FirstGap of a neighbour's cell after the own cap on the ladders. Logged over the test parts, 130k options in the pin case: S beyond hull and exit in 37, by at most 0.23mm, at finger and wall corners and on the sideways pin wedge. Test suite: 72 passed; 5 of 760 values move, A30/B30/D30@5.25 +2.1%, C30@9.24 -4.1%, C30u@9.24 +1.8%; section set RMS 4.5250 -> 4.5257E-3; the FE sets and ratios unchanged. Blade ladders, the middle of the overhanging edge, peak off -> on: 20mm wide at 5/10/15/20 degrees 0.471 -> 0.213, 0.183 -> 0.064, 0.086 -> 0.036, 0.056 -> 0.035, still 10-30% above the 0.3mm fingers - each cantilever brings its own load; 4.3mm wide at 5/7.5/10/15/20 degrees 0.555 -> 0.170, 0.313 -> 0.088, 0.212 -> 0.068, 0.111 -> 0.111, 0.107 -> 0.107 - the last two single-layer spikes the rule does not touch. The 0.3mm fingers at 5 and 10 degrees unchanged, at 15 and 20 degrees 10 points of their first layers, z 0.5mm and below, by under 0.0003. | 2026-11-18, opt-in until 2026-11-23 |
| Switch option re-read | `ReReadFromSwitchPoint`, `Cantilever.CurvedPathProfile`, `Cantilever.ReReadFromSwitchPoint`, `CurvedPathReReadShare` | A switch option's depth past its switch point S read anew where its path is more than `CurvedPathReReadShare` of its lever: along its path as walked (`CurvedPathWalkProfile`), at each cell the bottom of the column there (see column bottom), no shallower than at S - placed by progress toward E on an aimed one, evenly over the path's length on one along its own ray. Before 2026-11-04 an aimed one was read off the depth map along the straight line S-E (gaps bridged straight, probe depth at E): on the DAP demo print it ran beside a 0.8mm fin the path goes down, along the fin's flared top, and read 0.95 alone where down the fin reads 0.04; and one not aimed took the path's own depth. Each level is held until the next is entered; reading only the level entries, linear between, took the 30 degree knees 5-7% stiffer: not done. Read after the choice, and before it those beside an option or a direct ray in the same direction - see option de-duplication - each once. | 2026-11-03, route 2026-11-04 |
| Section hold | `CantileverModel.ProfiledSection` | Where a profile appended to a cantilever's section - a walk, or a switch option's path as re-read - runs shallower than the section so far, the section holds its depth there and steps down only where the profile deepens again. A walk only deepens; a switch option's path read cell by cell does not: from a thicker area onto a one-layer strip, then a pin. Dropped, the next deeper node was joined straight to the last one kept: a 4mm path along a pin wedge's edge strip to a pin ramped from 0.45 to the pin's 29mm, a cantilever 25 times too stiff. The reference sets moved by 0.1 point at most, the pin wedges by 1.3um at most. | 2026-11-05 |
| Switch from the point | `SwitchFromPoint` | Where no ray of a point reaches probe depth - or the first layer on a part not that tall - and none is switched, the point is switched from where it stands: one cantilever from A along its own curved path to its curved path anchor E, on the fan's ray nearest A-E, switching at A, read along the path as walked and aimed or not as any option. Before, such a point kept only the rays that walked deepest, each as long as its walk: on the DAP demo print beside a slot whose end the point's own path went round in 3mm, a 40mm walk read 3.53 where the points around read 0.007 - every walk's switch option was longer than the point's own path (HeadsForAnchor) - now 0.013; the ring's 12 points above 2 at z 175.2-176.1 down to 2. Not in any reference point: the suite unchanged. A point with one ray walking all the way to probe depth beside such a short path of its own (3.18 at z 175.98, a 54mm walk against 2.7mm) is not covered. | 2026-11-05 |
| Own-path connection | `OwnPathConnectionFactor` (*1.5*), `ConnectionLength`, `OwnPathLeavesRegion`, `LayerProbe.InAnotherRegion` | Where the shortest connection a point takes - a switch option's switch distance and path, a walked ray's walk, a ray's distance to probe depth - is more than 1.5 times the point's own curved path, the fan has missed the support that path reaches: the switch option from the point (see switch from the point) is added to the cantilevers it takes. Not where the point's own path across the top layer, or its anchor E in the top layer, lies in material of another region: the field's 0.5mm cells join a pin's top 0.08mm beside a wedge's edge before it reaches the edge. Connection over own path on the test parts: median 1.0, 99.9% below 1.9; on the DAP print 9.9. DAP: the ring's points beside a slot, 3.18 (one ray walking 54mm against an own path of 2.7mm) and 3.53, to 0.01. Pin wedges: RMS against the FE 19.2 / 22.2 / 20.3% (t20 / t0 / t20y) against 17.9 / 22.4 / 20.8% before; the layer just under a pin row still takes it where the coarse field reaches the pin first (test points at z 7 -38, -18 and -11%, limits set anew). Without the region check and the section hold: 23.6 / 28.7 / 22.5%, whole layers under and at every pin row dropping, some below zero. 1.2 did as well on DAP but moved more test points. | 2026-11-06 |
| Column bottom | `SwitchOptionCantilevers.ColumnBottom`, `LayerProbe.WallDepthAt` | How deep the material reaches at a cell of a walked path: the column from the top layer down where the top layer has material there, otherwise the run the path is in, under powder; read across the path's 0.5mm field cell - the average where the reads differ by no more than a 45 degree slope between them or a level step (a tilted or curved underside), the deepest where they differ more (a narrow fin or wall in the cell); never shallower than the path. The path's own depth is degenerate: across a body and down are as short as down and across, and a path along a fin's flared top stayed in the top layer to the fin's root. The deepest alone took the half cones' and domes' cut ends 4-5% stiffer. | 2026-11-04 |
| Region | `LayerRegion.Of` | A positive path of the layer with the holes it holds. A hole belongs to the smallest contour holding it, whichever comes first in the layer. Before 2026-11-05 it went to the first region in the layer's order whose contour held it: with a ring inside another's hole, the inner ring's hole went to the outer ring, filled there, and the inner ring was taken solid - on the Novacron print a ring printed in mid-air at z 43.86 was joined to the ring around it and read 0.000 instead of unsupported up to its bridge at z 48.99, and a middle ring after the outer one in the slice was analysed as a disk at z 41.4-42.4. A hole before its contour was left out. The reference sets unchanged. | 2026-11-05 |
| Interior point | `InteriorPointsByRegion`, `InteriorPointsOf`, `StabilityAnalysisSettings.InteriorPoints` (*on*), `InteriorPointClearance` (*0.75*), exe `--no-interior` | An analysis point inside the contour, where the top layer's area is new since the analysed layer before - a bridge's first layer, a flat overhang: on a world grid at the contour's point spacing (1mm), at least 0.75 of it from every contour point, analysed from where it lies, with no inward normal (0, 0 in the export). A new region standing on nothing is unsupported, its interior points -1 too. The new area is taken from the whole slice, each point given to the innermost region whose contour holds it - see region; before the region fix of 2026-11-05 a region's own holes put a whole inner ring's hole into the new area of every layer, 6.7M points on the Novacron print. The surface export shows them on faces looking straight down. On a bridge over a 20mm gap the deflection rises from 0.036 beside a pillar to 0.208 4mm out and falls to 0.092 mid-span, where two cantilevers as long as each other hold the tilt; on the Novacron print a ring bridging its vanes at z 34.05 took 4046 points, 1.2% more, at no measurable cost. On by default since 2026-11-26: on the DAP demo thruster 809 points more, every contour value unchanged, 1% run time. | 2026-11-04 |
| Analysed heights | `StabilityAnalyser.AnalyseHeights`, tests `Analysed` | Stretches of a part's height whose analysed layers alone get their points analysed, in one run; every layer below still goes into the depth map and the curved path field, so the points are those of the whole run (`ReducedAnalysisTests`: exactly equal on a leaning tee, a knee, the half 8mm cone and the bridge with interior points). The measurement point tests analyse each component over *0.15mm* around every height its tables ask for, widened to the distance of the nearest point found where that reaches further: the suite 21.5 -> 4.5 min, every value unchanged. Until 2026-11-25 `STABILITY_TEST_WHOLE_PARTS` ran whole parts as before. | 2026-11-05 |
| Option de-duplication | `SwitchOptionCantilevers.Aim` | Aimed options of different rays whose cantilevers take the same direction, within half the fan's step, are the same support seen twice: the one that alone leaves the lower deflection stays, of two alike the one turned least from its own ray - each judged re-read from its switch (see switch option re-read): on their ramps to probe depth at E they are nearly alike (0.039-0.049 on the DAP fin point), and the one kept by its ramp, its switch beside the fin, read 0.95. An option within half a step of a direct ray other than its own goes unless it alone leaves the lower deflection, judged the same way; on the 2mm wide 30 degree knee two such options took the point 7% above the ray alone. Without de-duplication no profile map kept the cones (fine CSD/CHD/CHU: uniform 14.5%, normal ratio 20.8%, against 13.0% before); kept as an intermediate state (section 8). Open: a ray short of probe depth whose every option is dropped is left out - on finger48 the side rays' switch options, aimed, fall beside the direct rays down the wall, and the middle point is 15% too stiff where, switched along their own rays before, it was 1.4% off. | 2026-10-30, re-read 2026-11-04 |
| Anchor region | `MaxAnchorRegionLength` | The top layer behind the cantilever's end. Along the ray it runs from the end to the exit; as an area (factorization, 3.3) it is everything from the anchor region boundary to the contour. A walked cantilever has none. A direct ray switched to a support keeps the length of anchor region its direct cantilever had: a thin wall under the skin is not one with the top layer beyond it, and does not turn as that shrinks. No reference point switches a direct ray, so neither set sees it; on GMPPU it lowers 2% of the points, by little. | limit 2026-10-14 |
| Anchor region length | `anchorRegionLength` | The anchor region's length along the ray. | |
| Anchor rotation | theta, `AnchorRotation`, `Cantilever.AnchorRegionLengthAlongAToE` | How far the anchor region turns the cantilever's end when the sheet on it shrinks (3.2). Larger for a thinner root, growing with the anchor region length until the anchor region length is a few root depths. The anchor region length is the top layer behind the anchor: the exit less the lever's end along the cantilever; for a switch option left along its own ray, along A-E behind E, its own ray from A to S being often a fraction of a millimetre. A switch option's root is its depth a field cell before its end, without its step down to probe depth there, as a direct ray's root leaves out its cliff into the body: on the 30 degree knee with a 12mm block a switch option took the whole block as its root, kept half the direct ray's rotation and failed the mid12/mid2 ratio. | 2026-06, switch options 2026-11-04 |
| Anchor law | | The formula for the anchor rotation, fitted to the 2D block (3.6). | 2026-10-09 |

### Factorization and combining

| Term | Symbol, code | Meaning | Since |
|---|---|---|---|
| Overhang region | `overhangMiddle` in `RegionMiddles` | The top layer between the free edge and the anchor region boundary. A walked cantilever's overhang region is the whole region. | 2026-10-09 |
| Anchor region boundary | | The line through the cantilever's end, parallel to the free edge. It separates the overhang region from the anchor region. | 2026-10-09 |
| A, T | `towardsAnchor`, `towardsTip` | How much top layer lies on the end's side and on the tip's side of a region's middle. | 2026-10-05 |
| Overhang region factor | `OverhangRegionFactor` | 2A/(A+T) from the overhang middle. Scales the curl. | 2026-10-05 |
| Anchor region factor | `AnchorRegionFactor` | 2A/(A+T) from the anchor region middle. Scales the anchor rotation. | 2026-07 |
| Deflection | `Deflection` | How far the point rises: the result. | |

### References and tests

| Term | Where | Meaning |
|---|---|---|
| 2D section | `SectionReferenceTool` (ClaudeHelper\FEEvaluation, outside the repo), `SectionReferenceSet.feature` | A plane-stress FE of a part's profile. The reference for every extruded part. The model is meant to be almost exact on these. |
| Meridian section (twin) | W30w, W20a, Dome, T30m104 | The 2D section of a cone, half cone, dome or solid cone, without its curvature. The FE's value over its twin's is what the 3D shape adds. |
| FE reference | `FeReferenceSet.feature` | 3D FE values of the parts that have no 2D equivalent (domes, cones). |
| Scale | | The single factor that maps the model onto a reference set: *~1.00* for 2D, *~0.26* for FE, which has its own absolute level. |
| Max off | feature column | A point's own limit: 1.1 x its deviation + 3 points. A point past it is one a change has made worse. |

### Output

| Term | Where | Meaning |
|---|---|---|
| Point cloud | `wholeJob.csv` (`PointCloudExporter`) | One row per contour point of every analysed layer: CenterX, CenterY, CenterZ (the contour point), DistanceToAnchor (the nearest anchor of its cantilevers), Deflection (-1 unsupported, NaN not evaluated), FullyStablePoint, TooThin, Unsupported, LayerIndex, RegionIndex, PointIndex, InwardNormalX, InwardNormalY. Until 2026-11-25 the deflection column was ZDeformation, the layer column layerIndex, and InwardDistanceToAnchor, DistanceToContour and OriginRank were written as well, always 0. |
| Surface | `surface.vtp` (`SurfaceExporter`) | The part's STL, refined - where its results are more than plain stable - to edges of at most one contour spacing (1mm) sideways and *0.3mm* in height (an option after the STL path), with every surface point showing the deflection of the nearest contour points of the two analysed layers around it that face the same way, linear in height between them. Status: 0 no data (faces straight up or down, or no analysed contour near - where the STL and the slices differ), 1 analysed, 2 unsupported, 3 not evaluated, 4 internal. Deflection is -1 where unsupported, as in the analysis, 0 where there is no data (NaN until 2026-11-23), and NaN only where not evaluated (until 2026-11-02 also where unsupported). Per face, OverhangAngle: degrees from horizontal, 0 for a flat underside, 90 for a wall, none for a face looking up. Written when the run is given the STL; `--surface` maps an earlier wholeJob.csv, with the run's CLI to find internal faces. |
| Internal face | `Status.Internal`, `LayerOutlines`, `MaterialProbeMm` (*0.1*) | A face of the STL lying inside the part: where two of its shells touch - a lug against a wall - both their faces there do. A wall face with no analysed point of its own within reach is internal where the slice nearest its height, filled as the analysis fills it (nonzero), holds material 0.1mm in front of it, past where the face runs sideways to that slice's height. It shows the value of the nearest analysed point of the material, whichever way that faces, so it reads as the material around it. On InnoSpace 38 000 surface points, the no-data walls left (4 300) all where the STL and the slices differ. |

---

## 5. Code names (for reading the code)

The code measures most lengths from the analysis point, the lever L from the free edge.

| Code | Meaning |
|---|---|
| `Cantilever` | One cantilever of an analysis point: a ray as cast, then extended by the stages in turn - its ray walk, a switch to a curved path, aiming at the curved path anchor - each filling in its own fields. `FactorizedCantilever` adds the two region factors. |
| `EndDistance`, `endDistance` | Distance to the cantilever's end: the walked length for a walked ray, otherwise `AnchorDistance`. L = endDistance + contourDistanceBeforeAnalysisPoint. |
| `contourDistanceBeforeAnalysisPoint` | How far behind the analysis point the free edge lies along the cantilever: inset / cos a, with a the ray's angle to the inward normal (cos at least 0.5). |
| `inset` | The analysis point's distance in from its contour point: *0.3mm* (`AnalysisPointInsetMm`), less where the wall is too thin. |
| `LengthBeforeLayerExit` | The part of the cantilever before the layer exit. |
| `HoldsDepthToLayerExit` | The ray stays at its depth before layer exit out to its exit. A ray needs it to walk. |
| `RayWalk` | One ray's walk: the end so far, and the walk profile, kept to within one probed step (`RayWalkSliceStepMm`, *0.1*) of the straight line between the points it keeps. |
| `a, b, d, g` | The cantilever's tip stiffness: the stiffness terms from its depth profile (12I/L³, 6I/L², 4I/L on a prismatic beam), and torsion on the equivalent uniform depth. |
| `equivalentUniformDepth`, `Section.EquivalentUniformDepth` | The prismatic beam's depth with the cantilever's tip deflection under a tip force. Only the torsion uses it. |
| `PointCantilevers`, `FactorizedPointCantilevers` | A point's cantilevers with its analysis point and deepest depth before the layer exit, before and after factorization. |
| `origin` | In the layer probe, where a ray starts: the analysis point, or a region's middle. |

**Where it lives.** One file per class; `LayerProbe` is split by topic into partial files.

| File | What |
|---|---|
| `StabilityAnalyser` | The entry point: the layers analysed, the run over them, the point cloud written. |
| `LayerSweep` | The sweep up the part: depth map, curved path field and layer preparation running ahead, each analysed layer's points in parallel work items. |
| `LayerPreparation`, `PreparedLayer`, `RegionPoints` | What a layer needs from its own slice: contour points, the fully stable check, analysis points, interior points. |
| `ContourSampler`, `ContourPoint`, `AnalysisPoint` | The contour points along each contour, every *1mm* and at every corner. |
| `PointBatchAnalysis` | One work item: its points through the stages - cast, ramp ends, ray walk, switch options, spider and depth profiles, switch choice, factorization, deflection. |
| `GradedLevels`, `DepthMap`, `EdgeGrid` | The graded levels and slices; every layer's history on a grid; a region's boundary for exact ray queries. |
| `LayerProbe` (`.Casting`, `.RayWalk`, `.DepthFalls`, `.Profiles`, `.SwitchQueries`, `.Factorize`) | One analysed layer's view of the material below it. |
| `CurvedPathAnchorDistanceField` | The curved path anchor distances, layer by layer, and the saved fields. |
| `SwitchOptionSearch`, `CurvedPathSwitch`, `SwitchOptionCantilevers`, `SwitchOptions`, `SwitchOptionChoice` | Finding switch options, switching a cantilever to its curved path, an option as its cantilever (aimed or not, de-duplicated), the choice by deflection. |
| `CantileverModel`, `CantileverGeometry` | The cantilever's section, stiffness and loads, and the point's 3x3 solve; geometry shared by the stages. |
| `LayerResult`, `PointResult`, `PointValues`, `PointCloudExporter`, `SurfaceExporter` | The results and their export. |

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
| Anchor path mode Off, `AnchorPathMode`, `StabilityAnalysisSettings.AnchorPath` | `Off` built no curved path field and switched nothing; `SwitchRays`, the default, did. Only two depth grid tests ran Off. | 2026-11-25 |
| Centre-only cells, `AnchorPathTouchedCells` (*true*) | A cell of the curved path field material only where the layer covers its centre (false). Touched cells were the default from 2026-10-27; see curved path anchor distance. | 2026-11-25 |
| Single fully stable test, `ThinWallStableProbe` (*true*), exe `--no-thin-walls` | A contour point failing the fully stable test was not tested again halfway in (false). A 0.2mm cap leaning 5 degrees failed at 0.2mm and was analysed from behind it, where its switch options, read as solid sections, took the point to -0.003; the second test is the default from 2026-11-17. | 2026-11-25 |
| Anchor distance cap, `AnchorDistanceCapMm` (*1000*), `CappedAnchorDistance` | An upper bound on the free length of the outer cantilever: a ray nearer its anchor kept its own length, the cap only shortened. Uncapped, the free length scales as 1/tan(overhang), which forces the deflection to scale as its square. Paired with the max probe depth a cap binds at exactly 45 degrees. An earlier 6.0 was calibrated against two overhang angles; against the five angles and five widths of the test set it cost more than it bought, from 6.0 to uncapped against the FE ratios: width 3mm vs 6mm +40% -> +6%, 12mm vs 6mm -23% -> -4%, 15 vs 20 degrees -14% -> +7%, 30 vs 20 degrees +16% -> -9%. So a flat cap was the main reason thin and medium fingers were wrong, not the anchor rotation; only 10 degrees overshot uncapped, +47%. The same bar at two heights, FE z=7mm at 2.06x z=2.7mm: 1.02 capped, 1.17 uncapped - not about the lever: tilt accumulates up the build and the model has no term for an anchor that is itself displaced. Effectively off at 1000 since then; results unchanged on removal. | 2026-11-25 |
| `MidDeformationScale` (*1*) | A scale on the anchor rotation, always 1. | 2026-11-25 |
| `InwardDistanceToAnchor`, `DistanceToContour`, `OriginRank` (wholeJob.csv) | Columns always written as 0. | 2026-11-25 |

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


Renamed 2026-11-25, behaviour unchanged.

| Old | New |
|---|---|
| depth ladder, `DepthLadderBuilder`, `LadderResolution`, `LadderLevels`, `LadderStepAt`, `BuildProbeLevels` | graded levels, `GradedLevels`, `LevelGrading`, `LevelsAt`, `LevelStepAt`, `FullyStableCheckContour` |
| raw slices, `SliceLevels` | slices, `Slices` |
| probe window, `ProbeWindowMm`, `DeepestLevelDepth` | max probe depth, `MaxProbeDepthMm`, `ProbeDepth` (this layer's, at most the max) |
| `Accuracy`, `AnalysisPointSpacingMm`, `contourOffset`, `DepthGridCellMm`, `FullyStableProbeDepthMm`, `AnalysisLayerHeightMm` | `MmPerClipperUnit`, `ContourPointSpacingMm`, `inset`, `DepthMapCellSizeMm`, `FullyStableCheckDepthMm`, `AnalysisLayerSpacingMm` |
| `SolidMeltPoolDepths`, `PowderMeltPoolDepth`, `totalShrinkage` | `ShrinkageSheetDepthMm`, `PowderMeltPoolDepthMm`, `Shrinkage` |
| `LayerRegion.CreateConnectionRegions` | `LayerRegion.Of` |
| walk, unidirectional walk, `WalkDownTiltedWalls`, `WalkTrace`, `Ray.WalkPath`, `ConnectivityLayerDistanceMm` | ray walk, `WalkRays`, `RayWalk`, `WalkSteps`, `RayWalkSliceStepMm` |
| gap walk, `LayerDistances.WayAcross`, `SwitchAiming.PathFrom`, `WalkedProfile` | curved path walk, `CurvedPathWalk`, `WalkCurvedPath`, `CurvedPathWalkProfile` |
| `Ray`, `FactorizedRay`, `PointRays`, `FactorizedPointRays` | `Cantilever`, `FactorizedCantilever`, `PointCantilevers`, `FactorizedPointCantilevers` |
| MaxDepth, `MaxDepth`, `MaxDepthReachesExit`, stable depth, `StableDepth`, `ExitDistance`, `LengthBeforeExit` | depth before layer exit, `DepthBeforeLayerExit`, `HoldsDepthToLayerExit`, `DeepestBeforeLayerExit`, `LayerExitDistance`, `LengthBeforeLayerExit` |
| contour bound, `ContourBound`, `HullExit`, `HullExitAlong` | convex hull exit, `ConvexHullExit`, `ConvexHullExitFrom`, `ConvexHullExitAlong` |
| `Orientation`, `RampNextDepth`, `structureTooThin` | `Angle`, `CliffStartDepth`, `tooThin` |
| `edgeBehind`, `EdgeBehind`, `hBend` | `contourDistanceBeforeAnalysisPoint`, `ContourDistanceBeforeAnalysisPoint`, `equivalentUniformDepth` |
| cap node, `CapDistance`; gap cap, `CapAlongPath` | curl end, `CurlEndDistance`; curved path walk curl end, `CurlEndFromCurvedPathWalk` |
| shrinkage moment, `m_eff`, `GetAnchorRotation` | curl moment, `curlMoment`, `AnchorRotation` |
| anchor path, `AnchorPathField`, `AnchorPathCellMm`, `LayerDistances`, `NewestLayerDistances`, `DistanceAt`, `DistanceNear`, path anchor, `PathAnchorX/Y` | curved path, `CurvedPathAnchorDistanceField`, `CurvedPathFieldCellSizeMm`, `SavedField`, `SaveNewestLayer`, `CurvedPathAnchorDistanceAt`, `CurvedPathAnchorDistanceNear`, curved path anchor, `CurvedPathAnchorX/Y` |
| completion, `FindAnchorPathSwitches`, `SwitchDirectRays`, `SwitchToAnchorPath`, `CompleteFromPoint`, `AimAtPathAnchor` | switch option, `FindSwitchOptionsOfNonDirectRays`, `FindSwitchOptionsOfDirectRays`, `SwitchToCurvedPath`, `SwitchFromPoint`, `SetSwitchAndPathAnchor` |
| candidate rays, `SwitchCandidateRaysEachSide`, `SectorSupportDistances`, `AddSectorCandidates` | support search lines, `SupportSearchLinesEachSide`, `SupportDistancesBeside`, `AddSupportsBeside` |
| `SwitchAt`, `SwitchX/Y/Depth`, `SwitchGroup(Default, ...)`, `SwitchesByDeflection` | `SwitchPointDistance`, `SwitchPointX/Y/Depth`, `SwitchOptions(Unswitched, ...)`, `ChooseSwitchOptionsByDeflection` |
| `SwitchAiming`, `Aim`, `Aimed`, re-aim rule, `GapAtEnd`, `EndLooked`, `Lengths` | `SwitchOptionCantilevers`, `OptionsToCantilevers`, `OptionToCantilever`, pin case rule, `IsPinCase`, `CellLookedAtForGap`, `PathLengths` |
| `ReadCompletionFromSwitch`, `CompletionReanalysisShare`, `Ray.PathProfile`, `Ray.ReadFromSwitch`, `Ray.PathField` | `ReReadFromSwitchPoint`, `CurvedPathReReadShare`, `CurvedPathProfile`, `ReReadFromSwitchPoint`, `CurvedPathStartField` |
| mid region, span, `MidRegionLimit`, `AnchorSpan`, `MidFactor`, `OverhangFactor`, root depth, `rootDepth` | anchor region, anchor region length, `MaxAnchorRegionLength`, `AnchorRegionLengthAlongAToE`, `AnchorRegionFactor`, `OverhangRegionFactor`, anchor depth, `anchorDepth` |
| split, `SplitToleranceMm`, `FactorizeTipSide`, `RayFan` | anchor region boundary, `AnchorRegionBoundaryToleranceMm`, `RegionFactor`, a plain list of reaches |
| `ParallelStabilityAnalyser`, `GridRayCaster`, `RayCantileverAnalyser`, `RayGeometry`, `ParaViewExporter` | `StabilityAnalyser`, `LayerProbe`, `CantileverModel`, `CantileverGeometry`, `PointCloudExporter` |
| `LayerStabilityAnalysisResult.Stabilies`, `SegmentStability`, `StabilityValues.ZDeformation` | `LayerResult.Points`, `PointResult`, `PointValues.Deflection` |

---

## 8. Ideas for later review

Not in the model. Each with what prompted it, so it can be picked up again.

### Melt-pool bridging: closing shallow gaps under new overhang (2026-10-14)

**Seen on GMPPU (30um layers), around (-21.95, 68.21, z 104.45):** a support stands under the part with a tiny gap between the
support's top and the part's underside - 0.06, 0.12, 0.24mm along the middle of the support strip, 0.54 and 0.81mm towards its
ends. The model sees no contact: the part hangs over powder there and is only connected 30-60mm away, so the points above the
contact get deflections around 0.15 where a supported 45 degree wall is expected.

**Idea:** close vertical gaps under newly overhanging material when they are shallower than the powder melt-pool depth
(`PowderMeltPoolDepthMm`, 0.3mm). The first layer melted over such a gap reaches that deep into the powder and fuses to the
material below, so in the real build the gap is not there.

**How:** on the slices, before the analysis. For each layer, the material that is new over the layer below (a polygon
difference); where any layer within the threshold further down holds material under it again, fill the layers in between with
that overlap. Every later step - depth map, walks, curved paths - then sees the connection the same way. Cost: one polygon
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

**Seen on the hollow 30 degree cones** (fine.half8.z9.5@0, CHD30°_w8-half): two switch options along the wall, L 41-43mm, w0 0.25
against 0.06-0.14 for the direct rays, add 2.4% of the point's stiffness but 8% of its load: +8.3% deflection, away from the
FE. In the 3x3 solve every cantilever adds its own stiffness and its own curl moment, so a point's deflection is about the
stiffness-weighted mean of its cantilevers' own curls, and a long soft cantilever pulls it toward its own large w0 - its load
falls about like 1/L, its stiffness far faster. At its extreme a stiff short lever takes the curl moments of every cantilever
pointing the other way and the point reads below 0.

**Idea:** share a fixed curl load among the cantilevers - by stiffness or by fan share - rather than each bringing its own, so
a long soft support takes its small share of the load. Check against the hollow 30 degree cones (CHD30° w2-w16, w8-half and
quarter) and teeLean.

### No anchor region in the pin case (2026-11-25)

A switch option left on its own ray takes the top layer behind its curved path anchor E along A-E as its anchor region
(`AnchorRegionLengthAlongAToE`, a12efcfae). In the pin case its end is the pin's foot, at probe depth under powder, and the
top layer behind E is the overhang above, across the gap - not attached to the end, as the anchor law's block is. A ray walk
past the layer exit ends under powder the same way and gets no anchor region. **Idea:** no anchor region in the pin case;
check the options whose path comes back toward A or ends at S separately. A model change: try it on the pin wedges, the
blade ladders and the slotted cone first.

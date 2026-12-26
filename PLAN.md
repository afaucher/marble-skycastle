# Plan and status

Last updated 26 December 2026. How the repo is laid out, and the sizes measured on the printer, are in [README.md](README.md). What changed in each print file is in [prints/VERSIONS.md](prints/VERSIONS.md).

## Where we are
The castle is designed but has never been printed. We are testing its mechanisms one at a time as small hand-cranked prints. What we learn goes into the castle in one go afterwards.

**Printing now:** lifting wheels v2.
**Next to print:** `wheel_fix_v1` (needed with wheel parts v2), `cam_fix_v1`, `screw_hood_v1`.
**Waiting for:** 8 mm steel balls. The road slopes will not be redesigned before they are tested with steel.

## Plan
1. **Finish the test prints** (table below).
2. **Repeat the ball tests with steel balls**, road slopes first.
3. **Carry the working shapes over to the castle** (list under "Known issues"), then rerun the ball simulations and the checks for collisions and unsupported spots.
4. **Put the castle through the assembly check** (`src/check_rigs.py`), as the test prints already are.
5. **Slice the castle** for real: supports, brims, print time. It prints as three castle sections plus the base box and lid.
6. **Print and assemble** the base and drive first, then the castle sections.
7. **Add the motor and electronics**, run from the 8 V adapter.

## Tests
"Simulated" means pushed only by the crank or motor, with the parts and balls as solid bodies.

| # | Test | Files in `prints/` | Simulated | On the bench |
|---|---|---|---|---|
| 1 | Fits plate | `fits_v3` | not needed | **Done**, sizes are in the README. Not reported: the screw's bearing ring (F) and hole 2 |
| 2 | Screw entry | `steeper_ramp_v1`, `screw_hood_v1`; the rest is in `testpiece/`: `body`, `cap`, `spacer`, `washer`, `crank`, `screw_v3`, `shaft_v2` | yes | **Works** with the second screw and shaft. Two problems: a lone ball needs others behind it to get onto the screw, and fast cranking throws balls out at the top. **To do:** try the steeper ramp (no result yet) and the hood |
| 3 | Road slopes | `road_slopes_v1` | yes, but it was too optimistic about starting from rest | **Done with printed balls**, see below. **To do:** steel balls, left four lanes, let go from rest, 5 times each |
| 4 | Camshaft | `cam_frame_v2`, `cam_parts_v5`; if you have parts v4, add `cam_fix_v1` | yes | **Works:** two printed balls climbed and left at about 35 turns a minute. The shaft slid out and jammed. **To do:** fit `cam_fix_v1`, run it with nobody holding the shaft |
| 5 | Lifting wheels | `wheel_frame_v2`, `wheel_parts_v3`; if you have parts v2, add `wheel_fix_v1` | yes | **v2 printing.** In v2 only friction holds the shafts, so fit `wheel_fix_v1` |
| 6 | Tipping arms | `tip_stand_v2`, `tip_forks_v2`, `tip_arms_v2`; needs steel balls and two 2 x 12 mm dowels | yes, but not since the pivot holes were made looser | No result yet |
| 7 | Motor and gears | `drive_frame_v3`, `drive_parts_v3`; needs bearings | yes, from the crank and from the motor | No result yet |

**What to look for**
- **Camshaft and wheels:** does the shaft stay in, does anything jam, does every ball make it to the end?
- **Tipping arms:** does each arm tip under one ball and come back by itself?
- **Motor and gears:** does it turn freely by hand with no tight spot, and do the clips stay on?

**Road slopes with printed balls:** from rest, balls stop at 3 degrees and sometimes at 5; at 7 they are hard to keep still. Balls already rolling get down 3 and 5 degrees in the castle's groove. Some stopped in the bend at 7 and 9 degrees. The flatter groove was worse.

## Known issues
### In the test prints
- `wheel_parts_v2` and `cam_parts_v4` have shafts held only by friction. The two fix plates solve it on paper; neither has been tried yet.
- Clips have only been tried on the fits plate, where they held but wobbled. They are thicker now.
- The screw hood is only simulated. The simulation needed the rig rocked 10 degrees before a ball escaped, so the real cause may differ.
- A ball that stops at the foot of the screw needs a push. The steeper ramp should help.

### In the castle
**Roads are too shallow.** If steel balls also need 7 degrees, these do not have enough height:

| Road | Average slope now | Extra height needed for 7 degrees |
|---|---|---|
| High bridge | 3.3 degrees | 13 mm |
| Screw to camshaft | 6.2 degrees | 15 mm |
| Camshaft to screw | 4.7 degrees | 39 mm |
| Return bridge | 5.4 degrees | 3 mm |

**Still to carry over from the tests**
- Fits: bearing seats 24.16 mm, posts 8.92 mm, shaft holes, dowel holes 2.2 mm (press) and 2.4 mm (swing)
- Shafts: flats instead of plain round, a head at one end and a clip at the other
- Gears: real teeth; the worm pair with 30 degree flanks
- Screw: new shape, steeper last step, side walls at the top that run all the way up and round to the back wall
- Camshaft: sloped cam edges and step feet, 45 degree undersides on the steps, room for the hubs between cams
- Wheels: new hand-off rails, plain 3.8 mm wheels, wheel 2 set 2 degrees ahead, funnel at the way in, clearance for the arms
- Tipping arms: fork tongues that run to the top face, so the forks print flat

**Not solved or not checked yet**
- The hand-off between wheels 2 and 3 has not been simulated with the new shape.
- The roads have a dip 0.17 mm deep where a ball could settle.
- The motor's real load with the whole machine running is unknown.
- Nothing protects the gears if something jams. A slip clutch is planned.
- The 8 V inlet, lid screws, brims and wider windows are not designed yet.
- After all these changes, the unsupported spots need checking again.

### In our checks
- The simulations do not cover bending, clip strength, wear or print accuracy.
- The assembly check does not cover the castle or the first screw entry parts.
- Nothing has been sliced yet to get print times or supports for the castle.

## Parts
| Part | Amount | Notes |
|---|---|---|
| Bearing 609 (ours are labelled 2609) | 10 | measured 23.99 x 8.97 x 6.99 mm |
| Steel dowel, 2 x 12 mm | on hand | pivots |
| Steel ball, 8 mm | ordered | the finished machine runs on these |
| CyberBrick motor LA024 with the 1:48 gear kit | 1 | 8 V rated, 5 to 9 V |
| CyberBrick receiver with core, and power switch | 1 each | in the base |
| CyberBrick M2.5 x 6 screw | a few | |
| 8 V adapter | 1 | still to buy |

## Downloads and links
**Needed to rebuild the castle**
- Bambu's CyberBrick CAD models (zip, 40 MB): <https://store.bblcdn.com/s1/default/d4a65c7026ab4038b35513fe1d138095/CyberBrick_Module_CAD_Models.zip>. Unpack it so the path is `cad_dl/x/CyberBrick Module CAD Models/`. These are Bambu's files and stay out of this public repo.
- A copy on Bambu's Google Drive, in case the first link stops working: <https://drive.google.com/file/d/1cOuW3hiaE4ULG-tPWJI0KAo6Waj0AjeK/view>

**Needed only for the 3D previews**
- three.js 0.128.0: <https://registry.npmjs.org/three/-/three-0.128.0.tgz>, unpacked in `view/`

**Software:** Python 3.13 with `manifold3d trimesh shapely mujoco python-fcl numpy scipy networkx rtree matplotlib opencv-python-headless`, plus `cadquery fast-simplification` to read Bambu's CAD. The ball simulators need `g++`.

**Shop and reference pages**
- CyberBrick hardware kit (we use the Ultimate kit, ZK003): <https://us.store.bambulab.com/products/cyberbrick-hardware-kit>
- Motor LA024: <https://us.store.bambulab.com/products/030-micro-dc-motor-with-sh1-0>
- 1:48 gear kit: <https://us.store.bambulab.com/products/single-axis-plastic-reduction-gear-kit>
- CyberBrick component list: <https://wiki.bambulab.com/en/makerworld/cyberbrick/component-list>
- Notes on programming the CyberBrick core: <https://forum.bambulab.com/t/things-to-keep-in-mind-when-developing-with-cyberbrick-core/173009>

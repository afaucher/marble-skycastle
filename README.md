# Marble sky castle

A desktop kinetic marble machine in the shape of a sky castle, made to be 3D printed on a Bambu P1S (256 mm).
Three lifting wheels, a screw, a camshaft staircase and four tipping arms move 8 mm balls round two loops, all from one motor.

**Status:** design in progress. The castle has not been printed yet. Mechanisms are being tested one at a time.

**[PLAN.md](PLAN.md)** has the current plan, where each test stands, known issues, parts and download links.

## Folders
| Folder | What is in it |
|---|---|
| `src/` | Python that builds everything (manifold3d, trimesh, shapely). `all.sh` rebuilds the castle, `entry_rig.py` the screw test rig |
| `sim/` | Ball physics simulator (`balls2.cpp`, C++) and the test runs |
| `testpiece/` | Print files for the test rigs |
| `style/castle.json` | The current castle, as meshes |
| `out/` | Track lines and other inputs the build needs |

`testpiece/needs_support_now.png` shows where the castle still has unsupported spots (none that hang free at the moment).

## Test prints
The current files are in `prints/`, with a version number in each name; `prints/VERSIONS.md` lists them and what changed. `src/release.py` gives a file its next number. The names below leave the number out.

**Assembly check.** `src/check_rigs.py` runs before a camshaft, wheel, motor or tipping arm file gets a number, and `release.py` refuses the file if it fails:
1. No two parts of a rig may overlap, whichever parts they are.
2. Every part on a shaft is pushed both ways with no friction. Something solid must stop it within its limit.
3. The pieces in the STL must be the pieces that were checked.

It also tests itself on the camshaft that slipped out of its frame (`cam_parts` v4) and must refuse it for both faults. A new rig needs an entry in `RIGS`. Not covered: the castle, the first screw entry parts (only the hood is checked), bending, clip strength and print accuracy.

1. Screw entry: `screw_v3.stl`, `shaft_v2.stl`, and `steeper_ramp.stl`, which drops into the printed body, and `screw_hood.stl`. Turned fast, the screw threw balls out sideways beside itself near the top (seen on the bench, repeated in `sim/fast_screw.py` with the rig rocked 10 degrees at 240 rpm). To carry over to the castle: side walls at the screw's top that run all the way up and round to the back wall
2. Road slopes: `road_slopes.stl`, lanes at 3, 5, 7 and 9 degrees with two groove shapes
3. Tipping arms: `tip_stand.stl`, `tip_forks.stl`, `tip_arms.stl` (small supports for the arms only), with 8 mm steel balls and two 2 x 12 mm dowels
4. Fits plate: `fits.stl`, bearing seats, shafts, dowels, keys and the screw's bearing ring at several gaps (more dots = looser)
   - Measured on the fits plate (P1S, PLA): 609 bearing seat 24.16 mm (1 dot); post through the bearing 8.92 mm; flat-sided shaft hole +0.15 mm a side is a friction fit (3 dots), +0.20 used where it only has to pass; round hole a 5 mm shaft spins in 5.4 mm (2 dots); C-clips hold but have too much end play (1.6 mm clip in a 1.9 mm notch). Real 2 mm dowel: upright hole 2.30 mm is a very tight press; hole lying down 2.20 mm is a press with a tool, 2.30 mm falls out (so 2.40 mm to swing freely). Bow-tie key +0.10 mm a side is a light push that then stays, +0.15 no effort; square plug +0.10 mm firm, +0.15 falls out. The castle still has its old sizes.
5. Camshaft and steps: `cam_frame.stl`, `cam_parts.stl` (`cam_rig.py`, `sim/crank_sim.py` drives it only by a push on the crank handle)
6. Lifting wheels: `wheel_frame.stl`, `wheel_parts.stl` (`wheel_rig.py`; `sim/wheel_crank.py` drives it only by a push on the crank handle). To carry over to the castle: hand-off rails 2.6 mm from centre at radius 33.7 (the old shape jams with rough plastic), plain 3.8 mm wheels, wheel 2 set 2 degrees ahead, funnel at the way in, no arm closer than 5.6 mm to the centre plane where balls pass. The same shape between wheels 2 and 3 is not simulated yet
7. Motor and base gears: `drive_frame.stl`, `drive_parts.stl` (`drive_rig.py`; `sim/drive_sim.py` drives it from the crank or the motor pinion). To carry over to the castle: bearing seats 24.16 mm across, C-clips with real snap lips, the worm pair's 30 degree flanks and shorter teeth

The machine runs on steel balls. To carry over to the castle: fork tongues that run to the top face (as in `tip_rig.py`), so the forks print flat.

## Not in this repository
Bambu's CyberBrick CAD models, and files that contain them (`out/cad.json`, `out/mach.json`, `out/mach_full.json`, `out/env.pkl`, `pub/index.html`).
The castle build needs these, so a fresh clone cannot rebuild it by itself. `out/mach_own.json` and `out/mach_full_own.json` hold the same data without Bambu's meshes.
The paths in the scripts assume the folder is `/home/user/marble`.

## Still a stand-in in the castle model
The castle was first drawn as a moving picture, so some parts look right but would not work in plastic. Each needs its real version carried over from the test prints:
- Gear teeth, the worm and the crown wheel: real ones are in `gears.py`, checked by `mesh_sim.py`.
- How gears and cams grip their shafts: the castle has plain round shafts. The camshaft test uses two unequal flats.
- Cams pushing the steps: the castle moves them by formula. The test's steps have a narrower foot, which leaves room for the hubs between the cams.
- Motor load and friction: not modelled in the castle.

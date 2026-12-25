# Marble sky castle

A desktop kinetic marble machine in the shape of a sky castle, made to be 3D printed on a Bambu P1S (256 mm).
Three lifting wheels, a screw, a camshaft staircase and four tipping arms move 8 mm balls round two loops, all from one motor.

**Status:** design in progress. The castle has not been printed yet. Mechanisms are being tested one at a time.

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
1. Screw entry: `screw_v3.stl`, `shaft_v2.stl`, and `steeper_ramp.stl`, which drops into the printed body
2. Road slopes: `road_slopes.stl`, lanes at 3, 5, 7 and 9 degrees with two groove shapes
3. Tipping arms: `tip_stand.stl`, `tip_forks.stl`, `tip_arms.stl` (small supports for the arms only), with 8 mm steel balls and two 2 x 12 mm dowels
4. Camshaft and steps, 5. lifting wheels, 6. motor and base gears, 7. pins, keys and bearing seats: to do

The machine runs on steel balls. To carry over to the castle: fork tongues that run to the top face (as in `tip_rig.py`), so the forks print flat.

## Not in this repository
Bambu's CyberBrick CAD models, and files that contain them (`out/cad.json`, `out/mach.json`, `out/mach_full.json`, `out/env.pkl`, `pub/index.html`).
The castle build needs these, so a fresh clone cannot rebuild it by itself. `out/mach_own.json` and `out/mach_full_own.json` hold the same data without Bambu's meshes.
The paths in the scripts assume the folder is `/home/user/marble`.

# gcoder

gcoder turns two 3D models, the stock as it sits on the machine and the finished part, into a
GRBL gcode program, and checks that program by simulating it. It was written for milling small
carbon plates (1.5 to 3 mm) on a hobby CNC, modelled in Fusion 360. There is no CAM package
involved: gcoder works out the toolpaths itself, and `--view` replays the program in a 3D player
that removes material as the tool goes, so you can inspect a cut before the cutter touches a part.

It is a command-line tool written in C. macOS is the reference platform; Linux and Windows
(MinGW-w64) are built and tested automatically but have seen no real use yet.

**Safety.** Carbon fibre dust is hazardous to breathe and abrasive to your machine. Use dust
extraction and a respirator, and keep the dust out of linear rails and screws.

## Contents

- [Build and install](#build-and-install)
- [Quick start](#quick-start)
- [Preparing the models](#preparing-the-models)
- [Zero: where the machine origin goes](#zero-where-the-machine-origin-goes)
- [conf.yml reference](#confyml-reference)
- [What the tool cuts](#what-the-tool-cuts)
- [Reading the output](#reading-the-output)
- [Warnings and errors](#warnings-and-errors)
- [The player](#the-player)
- [What v1 does not do](#what-v1-does-not-do)

## Build and install

You need CMake 3.28 or newer, a C11 and a C++17 compiler (Xcode command line tools on macOS) and
a network connection for the first configure: the dependencies (raylib 6.2, libyaml 0.2.7,
miniz 3.1.1, Clipper2 1.5.4) are downloaded as pinned, checksummed tarballs and built with the
project. Nothing else is needed.

```sh
cmake -B build
cmake --build build
ctest --test-dir build --output-on-failure     # optional: run the test suite
cmake --install build --prefix ~/.local        # installs only bin/gcoder
```

Without `--install` the program is `build/gcoder`. Installing to `/usr/local` (the default
prefix) needs `sudo`. The install copies just the `gcoder` executable, not the dependencies. If you update from an
older checkout, configure again in a clean build directory (`rm -rf build`): a build directory
configured before this behaviour also installs the dependencies' libraries and headers.

### Linux

Install the development packages raylib needs for its window first. On Debian or Ubuntu:

```sh
sudo apt-get install build-essential cmake libx11-dev libxrandr-dev libxinerama-dev \
    libxcursor-dev libxi-dev libgl1-mesa-dev libwayland-dev libxkbcommon-dev
```

Then build as above.

### Windows

gcoder builds natively with MinGW-w64 (GCC); WSL is not needed. The Microsoft compiler (MSVC) is
not supported.

1. Install [MSYS2](https://www.msys2.org) and open its **UCRT64** terminal (not the plain
   "MSYS" one).
2. Install the tools:
   ```sh
   pacman -S --needed git mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-cmake mingw-w64-ucrt-x86_64-ninja
   ```
3. Build in that terminal, from the folder of the sources:
   ```sh
   cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
   cmake --build build
   ctest --test-dir build --output-on-failure     # optional
   ```

The result is `build/gcoder.exe`, a single self-contained program: copy it anywhere and run it
from any terminal (PowerShell, cmd), for example `gcoder.exe C:\jobs\plate\conf.yml --view`.
Paths may be written with `\` or `/`, in the config file too.

## Quick start

`examples/` holds a complete job: an 80 x 50 x 3 mm plate with a 10 mm bore, a 2 mm hole, a slot
open to the edge and a trimmed corner, plus a clamp on the stock.

```sh
gcoder inspect examples/stock.stl        # size of every body in a model file
gcoder examples/conf.yml                 # plan the job, verify it, write examples/plate.nc
gcoder examples/conf.yml --view          # same, then open the player
gcoder examples/conf.yml --screenshot plate.png --at 5    # player image at t = 5 s, then exit
gcoder -h, --help                        # every option and every config key, with defaults
```

Running the example prints this (the estimate may differ slightly):

```
   0  drill   X   12.000  Y   12.000  diameter 2.000  Z 0.000..-3.000
   1  bore    X   25.000  Y   30.000  diameter 10.000  Z 0.000..-3.000
   2  contour X   53.500  Y   14.000  size 19.000 x 4.000  Z 0.000..-3.000
   3  contour X   76.000  Y   46.000  size 11.965 x 11.965  Z 0.000..-3.000
Estimated time: 3:58
Extent: X 0.000..81.000  Y 0.000..51.000  Z -3.300..10.000 mm
warning: loose piece 6.0 x 6.0 mm near (25.000, 30.000) will come free (at X 25.000, Y 30.000)
warning: loose piece 9.2 x 9.2 mm near (76.942, 46.942) will come free (at X 76.942, Y 46.942)
Wrote /path/to/examples/plate.nc
```

`examples/collision.yml` is the same job with a clamp placed over the bore; it ends with
`error: bore at (29.000, 30.000) hits fixture 'clamp_on_bore' (at X 29.000, Y 30.000)`, exit
status 1, and no gcode file.
The generated `plate.nc` is not kept in the repository (`*.nc` is git-ignored) because it would go
stale whenever the tool changes; run the command above to produce it.

`gcoder <conf.yml>` always reads the config, builds and verifies the job and writes the gcode
file. The viewer never changes the program. `--at` is only valid together with `--screenshot`,
which implies `--view`.

## Preparing the models

gcoder compares two bodies: the **stock** (the raw material as clamped on the machine) and the
**target** (the finished part). Whatever is in the stock and not in the target is removed. Both
bodies must be modelled **in place, in the same design**, overlapping where the part sits inside
the stock. If they are placed side by side, gcoder stops with
`target has material outside the stock`, because the part would have to be made of material that
is not there. This is what happens with the sample 3MF in `tests/data/fusion_naming.3mf`, whose
bodies sit next to each other.

**Fixtures** are extra bodies for anything the tool must not hit: clamps, screws, a vise jaw.
They are never cut; the tool path is checked against them and the safe travel height is raised
above the tallest of them.

### Model rules

- The **stock** is usually **2.5D with vertical walls**: every face horizontal or vertical (within
  a fraction of a degree), like a plate. It may also be a **3D body**, with sloped faces, hollows
  and overhangs: a moulded part to be trimmed, for instance (see "A 3D stock" below).
- The sloped faces the **target** shares with the stock are left alone. Its **other sloped faces
  must look up**: a ramp, a chamfer, a taper. They are
  cut as `slope` features (see below). A sloped face that looks down is an overhang the cutter
  cannot reach: `undercut: a sloped target face looks down near (x, y)`. Walls stay vertical; a
  wall within about half a degree of vertical counts as vertical and is kept over its whole
  footprint, so up to 0.01 mm per millimetre of its height is left on it, unreported.
- Every body, fixtures included, must be a **closed solid** (walls and the horizontal faces
  between them), so that a horizontal section is made of closed outlines and the body seen from
  above covers its footprint. Otherwise: `target section is not closed near (x, y)`, or a body
  exported as walls only: `target body '<name>' has no footprint; export it as a closed solid`
  (`fixture '<name>' has no footprint; ...` for a fixture).
- Features must be **reachable from above**. A cavity that widens under a lid, or a ledge
  underneath, is an `undercut` error.
- The target must lie **inside the stock**, in plan and in height. Material outside it, above
  the stock's top or below its bottom (by more than `cut.tolerance`) is an error. The target's top
  may be lower than the stock's (the stock is then faced down), but its bottom must be the stock's
  bottom: a part thinner than the stock, floating above the bed, cannot be cut from one side.
- Several bodies may share a name pattern (`part_*`): each is sliced on its own and they are
  united, so bodies that overlap make one solid, never a hole where they overlap.
- A feature cut deeper than the tool's `flute_length` is an error. Through features count the
  extra depth cut below the stock (`cut.through_extra`).
- A round hole narrower than the tool is an error: the tool cannot make it.

### Fusion 360 and 3MF

A 3MF file exported from Fusion 360 was verified with a real sample
(`tests/data/fusion_naming.3mf`). It contains **one object per body, carrying the body's name**,
declares **millimetres**, uses the **design origin as its origin**, and has **Z up**. These are
the defaults gcoder expects; you reference the bodies by name in `conf.yml`. Give the bodies clear
names in Fusion (for example `Stock`, `Finished`, `Clamp`).

This README does not describe Fusion's menus or export dialog, since only the resulting file was
verified. To check any export, list what is inside it:

```
$ gcoder inspect tests/data/fusion_naming.3mf
final  13.433 x 13.216 x 10.000 mm  unit: millimeter
grezzo  14.299 x 12.674 x 10.000 mm  unit: millimeter
ingombro  7.800 x 12.674 x 10.000 mm  unit: millimeter
```

The names are the ones to put in `models.stock`, `models.target` and `models.fixtures`; the sizes
tell you whether the right bodies were exported, and the unit should read `millimeter`. For STL
files, `inspect` shows one body and `unit: unknown`, since STL carries no unit.

Nested components are not supported: export bodies, not components
(`3MF components are not supported; export bodies, not nested components`). STL files (binary or
ASCII) are supported as one file per body; each is read as given, so set `models.units` and
`models.up_axis` for them if they are not millimetres, Z up. A 3MF declares its own unit, and
that wins over `models.units`.

### Mesh quality and curves

Curves reach gcoder as polylines, so the export's mesh refinement matters.

- **Bores are exempt.** A round hole that becomes a bore (see "What the tool cuts") is fitted to an
  exact circle and cut with `G2`/`G3` arcs; a drilled hole is a plunge at the fitted centre.
- **Every other curved edge is cut as modelled**, as straight `G1` segments: contour and pocket
  walls, and also blind round holes wider than two tool diameters (those are pockets). Refine the
  export until the
  chord error is smaller than the precision you want on that edge.
- If the stock and the target tessellate **the same curve differently**, a thin sliver of
  stock can appear along an edge that should not be cut. A sliver at least `cut.tolerance` thick
  shows up as a phantom feature there. Fix it with a finer export or a larger `cut.tolerance`.
- `cut.tolerance` is the **thinnest difference** between stock and target that is cut: a
  difference thinner than that, in plan or in height, is treated as noise and not cut. When such a
  difference covers more than 0.001 mm², a warning
  `difference thinner than T mm ignored near (x, y) (A mm2)` says so, one for each separate
  spot and with that spot's own position, unless the cutter removes that spot anyway while
  cutting a feature beside it. It is reported because it may be a real
  change you made too small (enlarging a 3 mm hole to 3.04 mm, for example). A difference of
  exactly the tolerance is cut but may also be reported by that warning.

For contours and pocket walls, the tool-centre path is within **0.005 mm** of one tool radius from
the outline as modelled (the mesh). Bores and drills are positioned on the fitted circle.
The gcode is written with three decimals.

## Zero: where the machine origin goes

You set zero by hand with the cutter, so the program has to know where that is.

- **X and Y.** Machine `X0 Y0` is the **design origin of the model**, moved by `origin.offset`
  if you give one. In Fusion this is the origin of the design, so choose a point on or beside the
  stock that you can reach with the tool and place the design origin there (or give
  `origin.offset: [x, y]`, the coordinates of the point you touch off on, in millimetres).
  The header of the gcode states the zero it assumed.
- **Z.** `origin.z_zero` picks where `Z0` is:
  - `model` (the default): `Z0` is the design origin plane, the same origin X and Y use. Place
    the design origin at the height you touch off on, for example on the top face of the stock.
  - `stock_top`: `Z0` is the top of the stock, wherever the stock sits in the design. The stock
    then spans `Z0` down to its negative thickness, and the cut goes below zero.
  - `stock_bottom`: `Z0` is the underside of the stock (for example the spoilboard).

All motion is in millimetres, absolute. The program starts by lifting to the safe height and
ends back at it with `M5` and `M2`. It never homes, probes or selects a work coordinate system:
set zero yourself before starting it. Through cuts go `cut.through_extra` (0.3 mm) below the stock
bottom, so the work must sit on a sacrificial board; do not cut into the machine bed.

The **safe height** for travel is the top of the tallest of stock and fixtures plus
`cut.safe_clearance`. Every move between features happens there, and rapid descents stop 1 mm
above the stock.

## conf.yml reference

A YAML file. Unknown keys and invalid values are errors, not silently ignored. All relative
paths are resolved against the folder of the config file. Only `models.stock`, `models.target`
and `tool.diameter` are required. `conf.yml.example` lists every key with its default and is
meant to be copied and edited; `examples/conf.yml` is a small job that runs as it is.

```yaml
models:
  file: part.3mf          # optional: a 3MF; then stock/target/fixtures are body names
  stock: Stock            # required: a body name (with file) or an STL path
  target: Finished        # required
  fixtures: [Clamp*]      # optional: a name, a path or a list of up to 16
  units: mm               # mm | cm | m | in
  up_axis: z              # z | y
origin:
  offset: [0, 0]
  z_zero: model           # model | stock_top | stock_bottom
tool:
  diameter: 2             # required
  flute_length: 8
machine:
  spindle_rpm: 10000
  feed_xy: 300
  feed_z: 100
  rapid_rate: 1500
cut:
  depth_per_pass: 0.5
  through_extra: 0.3
  stepover: 0.4
  direction: climb        # climb | conventional
  safe_clearance: 5
  fixture_clearance: 1
  tolerance: 0.05
  max_residue: 0.5        # default: tool.diameter / 4
output: part.nc           # default: the config path with .nc
```

| Key | Default | Meaning |
| --- | --- | --- |
| `models.file` | none | A 3MF file. With it, `stock`, `target` and `fixtures` are body names. Without it they are paths to STL files. |
| `models.stock` | required | The raw material. With a 3MF it is a name or a pattern (`*`, `?`); every matching body is sliced on its own and the results united, so overlapping bodies make one solid. |
| `models.target` | required | The finished part, matched the same way. |
| `models.fixtures` | none | One name or path, or a list of at most 16. In a 3MF each entry is a pattern, and every body it matches is a fixture, reported by its own name. Each must be a closed solid. |
| `models.units` | `mm` | Unit of STL files: `mm`, `cm`, `m` or `in`. Ignored for a 3MF, which declares its own unit. A warning appears if the stock ends up thinner than 0.2 mm or thicker than 50 mm, which usually means the wrong unit. |
| `models.up_axis` | `z` | `y` for a model with Y up: it is turned so that the model's Y becomes the vertical axis. |
| `origin.offset` | `[0, 0]` | Two numbers: the X and Y (mm) that become machine `X0 Y0`. Applied after `up_axis: y` is turned, so it is in machine axes. |
| `origin.z_zero` | `model` | `model`, `stock_top` or `stock_bottom`; see above. |
| `tool.diameter` | required | Diameter of the flat end mill, mm, greater than 0. |
| `tool.flute_length` | `8` | Cutting length, mm. A feature that needs a deeper cut is an error. |
| `machine.spindle_rpm` | `10000` | Whole number; written as `M3 S...`. |
| `machine.spindle_delay` | `3` | Seconds to wait after `M3` before the first move, written as `G4 P...`. GRBL does not wait for the spindle to reach its speed by itself. `0` writes no wait: use it when the spindle is switched on by hand. |
| `machine.feed_xy` | `300` | mm/min for moves in the cutting plane. |
| `machine.feed_z` | `100` | mm/min for moves that go down. |
| `machine.rapid_rate` | `1500` | mm/min. Used only for the time estimate and the player's timing; the gcode uses `G0`, which runs at the machine's own rapid rate. |
| `cut.depth_per_pass` | `0.5` | mm removed per pass, at least 0.01. |
| `cut.through_extra` | `0.3` | mm cut below the stock bottom on through features, 0 or more. |
| `cut.stepover` | `0.4` | Pocket stepover as a fraction of the tool diameter, 0.01 to 1. |
| `cut.direction` | `climb` | `climb` or `conventional`, relative to the part being kept (walls of a pocket, outline of a contour, rim of a bore). |
| `cut.safe_clearance` | `5` | mm above the tallest of stock and fixtures for travel moves, 0 or more. |
| `cut.fixture_clearance` | `1` | mm of free space required between the cutter and a fixture, 0 or more. |
| `cut.tolerance` | `0.05` | mm. A difference between stock and target thinner than this is not cut (with a warning when it is not negligible, see mesh quality); a leftover is only flagged beyond it, and a gouge beyond it plus half a simulation cell. Greater than 0. |
| `cut.max_residue` | tool diameter / 4 | mm of leftover material (typically left in a sharp inside corner) that is reported as a warning. More than this, plus one verification cell, is an error. |
| `output` | config path with `.nc` | Where the gcode is written. It must not be the config file or a model file (that is a config error), since a failing job removes it. |

Numbers must be plain numbers; a value of the wrong type or outside its range gives, for example,
`error: config: 'tool.diameter' must be a number greater than 0`. A key given twice in the same
section is an error too (`config: duplicate key 'tool.diameter'`), not "the first one wins".

## What the tool cuts

gcoder looks at the difference between stock and target, layer by layer, and classifies each
connected region of waste as one feature. The feature list printed on every run shows the kind,
position and depth of each:

| Kind | What it is | How it is cut |
| --- | --- | --- |
| `drill` | A round hole whose diameter equals the tool's, within 0.01 mm. | Pecks at the centre, one `depth_per_pass` at a time, retracting 1 mm above the work between pecks. |
| `bore` | A round hole larger than the tool, either through (any size), or blind and no wider than two tool diameters. | A helix of `G2`/`G3` arcs along the wall, one turn per pass, then a flat circle at the bottom. The tool follows the wall only: up to two tool diameters this clears the hole, wider than that it leaves a core (see below). |
| `pocket` | A blind recess, or a blind round hole wider than two tool diameters. | Cleared completely: concentric offsets from the middle outwards, then a finishing ring along the wall, at every depth. The tool centre may run in empty space beside the recess (a hole the stock already has, or the outside of the stock), so a recess narrower than the tool next to such a space, like a counterbore around an existing hole, is still cut. |
| `contour` | A **through** region that is not a round hole: a window, a slot, a trim of the outline. | Only the outline is cut, at every depth. |
| `slope` | A connected sloped part of the target's top: a ramp, a chamfer, a faceted curve. | Straight passes along the slope, back and forth, with the tool moving in XY and Z together and resting on the surface; then a pass along the walls around it. Repeated one `depth_per_pass` deeper each time until the surface is reached everywhere. |

Features are cut in a fixed order: `drill`, then `bore`, then `pocket`, then `slope`, then the
contours, inner windows before outer trims. Cuts that separate material come last, so the part stays supported
as long as possible. Inside each group the nearest feature comes next, starting from the origin;
a feature that lies under another one waits for it. Arcs are used only for bores; every pocket wall and every contour is a `G1` polyline.

### Slopes

A slope is cut with the flat end of the tool, so the tool tip is held at the highest point of the
surface under it and never cuts into the part. What that means in practice:

- **Passes run along the slope**, up and down it. That way a flat tool leaves only a faint ridge
  between two passes; the distance between passes is chosen so that the ridge stays within
  0.005 mm, and is never more than `cut.stepover`. On a plain ramp that is about a quarter of the
  tool diameter. The faces of a surface are grouped by the direction they fall in, in sectors of
  15 degrees, and each group gets its own passes: a chamfer all round a part is cut side by side.
  A surface that curves across the passes (a cone, a dome) needs them much closer together, down
  to 0.05 mm apart; it takes correspondingly long, and at that limit the ridges can be higher
  than 0.005 mm.
- **Beside a wall the slope is left slightly high**, because the tool cannot get closer to a wall
  than its radius while its flat end rests on the highest point under it. Along a wall that runs
  up the slope a wedge stays, as wide as the tool radius and as high as the slope rises over one
  radius (0.16 mm for a 2 mm tool on a 9 degree ramp). Against a wall, a pin or a boss at the
  **foot** of a slope the strip is a whole tool diameter wide and twice as high, which with the
  default `max_residue` is an error. The same goes for the bottom of a V or of a concave curve
  narrower than the tool. The run reports all of these as `material left`. Where the slope ends
  in open air, at the edge of the stock or on a floor below it, nothing is left.
- **Downhill moves are slowed** so that their vertical part does not exceed `machine.feed_z`.
- The region of a slope counts as part of the target down to the slope's top edge: a pocket or a
  step above a slope is cut first as usual, and the slope starts from there.
- Holes through a slope are bored first and the passes then run over them.

### A 3D stock

The stock may be a 3D body instead of a plate: a moulded chassis to be trimmed, drilled or
relieved. The cuts themselves are the usual ones, with vertical walls and flat floors; what
changes is that the stock is not the same at every height.

- **Faces the target shares with the stock are not machined**, sloped or not, looking up or down.
  A face of the target counts as shared when it lies within `cut.tolerance` of the stock's faces.
- **A cut that goes all the way** (a trim, a hole, a slot: nothing of the target under it at any
  height) is one `contour`, `bore` or `drill`, from the highest material to cut to
  `through_extra` below the lowest, wherever the stock's own top and bottom are. The outline
  followed at each depth is that of the target **above the tool tip**: a part of the target that
  ends lower down is no wall higher up, so a thin skin beside it can still be cut off. Extra
  passes are added at the height of the target's horizontal faces beside the cut.
- **Air is cut as little as possible.** At each depth a through cut follows only the stretches of
  outline with material beside them, and a pocket only the stretches of its rings that pass some. Material that an
  earlier feature has cleared away does not count. On re-entry the tool comes down fast to just
  above the depth it reached before (on a plate no rapid ever ends below the stock top).
- **Passes start at the top of the material the cutter can reach**, which may stand higher than
  the feature's own, so that no pass takes more than `depth_per_pass` of it. Material that an
  earlier feature has cleared away does not count.
- **`tool.flute_length` must cover the whole height of a cut**: from the top of that material, or
  of the part's wall right beside the cut if that is higher (the tool runs along it), down to the
  bottom of the cut. On a tall part that is easily more than the default 8 mm.
- Where a sloped face of the stock crosses a layer, the layer is as wide as the body gets in it:
  the tool keeps off the widest outline, and the cut passes run wherever there is material at
  any height of the layer.
- The summary says `3D stock: N Z levels` when the stock is taken as 3D.
- **Verification knows the hollows.** When a cut breaks through into a cavity of the stock, the
  simulated surface drops to the material below it.
- **Material to cut that lies under the target** cannot be reached:
  `undercut: material to cut lies under the part near (x, y)`.
- Stock and target seldom share the tessellation of a curved face, so a 3D stock gives hundreds of
  differences thinner than the tolerance. Past ten they are reported as one warning.

Planning takes longer than for a plate (tens of seconds for a body with a few hundred Z levels),
and so does the cut: a 2 mm tool taking 0.5 mm at a time around a tall part is slow.

Limits: a floor that is not flat (material removed down to a curved face of the stock) is cut in
steps, one feature per level. Sloped faces of the target's own on a 3D stock have not been tried:
the run warns about it. The simulation holds 12 more bytes per hollow under each cell.

A drill, or a bore of at most two tool diameters, is cleared completely. A through hole wider than
that, and any through window, is **contoured, not cleared**: the tool follows the edge and the
waste falls out as one loose piece on the last pass. The summary warns
about each one, with size and position. gcoder never cuts tabs, so **holding that piece (for
example with double-sided tape under the stock) is your job**, or it will be thrown by the
cutter. The player shows the end state with the loose pieces removed. When you cut a part out of a
larger blank, the outline is a trim and the warning names the outer frame as the loose piece;
on the machine the frame stays clamped and it is **the part** that comes free.

The program is a GRBL dialect: `G21 G90 G17 G94`, `G0`, `G1`, `G2`, `G3`, `M3 S`, `M5`, `M2`.
No canned cycles, no tool change, no spindle or coolant tricks.

## Reading the output

Every run prints the feature table, the estimated machining time (`m:ss`), the extent of the
toolpath, then the warnings. If the job is rejected, the errors follow the warnings. The exit
status is `0` when the program was written or there was nothing to cut, and `1` when the job was
rejected or failed, the command line was wrong, the program could not be written, or the player
failed.

The gcode file is written **only when there are no errors**, and it is replaced atomically. If the
job is rejected, fails, finds nothing to cut, or the new program cannot be written (for example a
full disk), any existing output file is removed, so an old program is not left behind to be run by
mistake. When the config itself cannot be loaded, the configured `output` is unknown: gcoder then
removes the default output, the config's path with `.nc` (`conf.nc` for `conf.yml`), and a file
named by `output:` stays where it is. A command-line error removes nothing. Check the exit status
before using the file.

With nothing to cut the run prints `Nothing to cut: target matches stock.`, or, when stock and
target differ only by less than `cut.tolerance`, the `difference thinner than ...` warnings and
`Nothing to cut: every difference between stock and target is thinner than cut.tolerance.`

Messages that have a position end with it as printed, for example
`error: bore at (29.000, 30.000) hits fixture 'clamp_on_bore' (at X 29.000, Y 30.000)`. The tables
below show the message without that suffix.

The estimate and the player run the toolpath at `feed_xy` and `feed_z`, and rapids at
`rapid_rate`.

## Warnings and errors

Errors stop the job: nothing is written. Warnings are printed in the summary, not written into the
gcode file, and the program is still produced, so read each one before you cut.

### Errors found while reading the models

| Message | Meaning |
| --- | --- |
| `config: unknown key '...'`, `config: duplicate key '...'`, `config: '...' must be ...`, `config: missing required key ...` | A mistake in `conf.yml`. |
| `config: 'output' (...) is the config file itself`, `config: 'output' (...) is the model file ...` | The output would overwrite an input. |
| `no body matches stock "..."; available: ...` | A name in the config is not in the 3MF. The message lists what is. (The same for `target` and `fixture`.) |
| `3MF components are not supported ...` | Export bodies, not components. |
| `undercut: material to cut lies under the part near (x, y)` | 3D stock: something to remove sits under a part of the target that stays. |
| `undercut: a sloped target face looks down near (x, y)` | A sloped face of the target faces downwards: an overhang, which cannot be cut from above. |
| `undercut: target is not reachable from above near (x, y)` | Part of the target hangs over something lower, a sloped face included. |
| `stock section is not closed near (x, y)` (or `target`) | The body is not a closed solid, or has a stray face; the position points at the opening. |
| `target has material outside the stock near (x, y)` | The target is not inside the stock. Usually the two bodies are not overlapping in place. |
| `target has material above the stock (target z max ..., stock z max ...)` (or `below`, with z min) | The target is taller than the stock, or sits lower; usually the bodies are not in place in Z. |
| `target does not reach the bottom of the stock (...)` | The part is thinner than the stock and floats above the bed; it cannot be cut from the top only. |
| `target body '<name>' has no footprint; export it as a closed solid` | The body is walls only (no top or bottom faces). |
| `internal check failed: target slicing disagrees with the model near (x, y)` | The target used for verification, built from the slices, does not match the target body seen from above. This is a gcoder defect or a broken mesh (for example a body with only some of its faces): the job is refused rather than risk a wrong program. |
| `undercut: stock is not reachable from above near (x, y)` (or `target`) | Something is hidden under an overhang; a top-down tool cannot make it. |
| `hole at (x, y) has diameter d, smaller than the t-mm tool` | The tool is too big for that hole. |
| `<feature> at (x, y) needs d mm of cutting depth, more than the t-mm flute length` | The cut is deeper than the tool can reach. |
| `the stock (...) is too large to verify ...` | See the memory limit below. |

### Errors found by planning and verification

| Message | Meaning |
| --- | --- |
| `fixture '<name>' has no footprint; export it as a closed solid` | The fixture projects to nothing seen from above (walls only), so collisions with it could not be checked. |
| `<feature> at (x, y) hits fixture '<name>'` | A cutting move of that feature comes closer than the tool radius plus `cut.fixture_clearance` to a fixture. The check uses the fixture's footprint seen from above, whatever its height. Travel at the safe height is above every fixture. |
| `gouge N mm deep into the finished part near (x, y)` | The simulation shows the program cutting into the finished part by more than `cut.tolerance` plus half a simulation cell. The largest area is reported. |
| `material left, up to N mm thick, near (x, y): more than max_residue M` | Stock that should have gone is still there, and more than `max_residue`. Read as the thickness of a skin along a wall; if the region is not a thin skin the message gives its height and its area. |
| `rapid move on gcode line N goes through material near (x, y)` | A `G0` move would run into stock. |
| `one pass takes D mm of material near (x, y): more than depth_per_pass P` | A cutting move takes off more than `cut.depth_per_pass` (plus the tolerance) at once. The planner never means to: report it. |

### Warnings

| Message | Meaning |
| --- | --- |
| `stock is N mm thick after scaling, which is implausible; check models.units` | The stock is under 0.2 mm or over 50 mm thick. The unit is probably wrong. |
| `loose piece W x H mm near (x, y) will come free` | A piece of waste, here an inner window, a trim, or a through hole wider than two tool diameters, is cut free and is held by nothing. Secure it. W x H is the size of the piece in the plane, measured after the cutter's own width is removed (the 10 mm bore in the example leaves a 6 mm core). When the part is cut out of a larger blank, the warning names the outer frame of the blank as the loose piece, but in practice the frame stays clamped and **the part is what comes free**: hold the part. |
| `difference thinner than T mm ignored near (x, y) (A mm2)` | Stock and target differ there by less than `cut.tolerance`, over more than 0.001 mm²; that difference is not cut. Each separate spot gets one warning, whatever its depth. A spot the cutter passes over at full depth while cutting a neighbouring feature is not reported: only differences that really stay uncut are. Check it is noise and not an edit made too small. |
| `material left, up to N mm thick, near (x, y)` | Some stock remains, not more than `max_residue`: typically a corner a round cutter cannot reach, which is a radius of the tool. Beyond ten of these they are summarized as `material left in N places, up to M mm thick (worst near ...)`. |

### How verification works

After the program is generated it is parsed back as text and run on a model of the stock, with
the tool as a cylinder, cutting what it moves through. The result is compared to the target.
It checks the program as written, not the plan that produced it. The grid for this is
`tool.diameter / 40` per cell, kept between 0.02 and 0.05 mm: finer than that is not needed, since
the checks tolerate one cell. Because a flat cutter has a round tip, an inside corner always
leaves a radius; a corner closer than the tool radius leaves a bit of material, reported as a
`material left` warning up to `max_residue`.

**Memory.** The grid holds the whole stock plus a margin, and a run needs about 47 bytes of RAM per
cell at its peak: measured 1.23 GB for a 150 x 100 mm stock with a 1 mm tool and 1.91 GB with a
0.6 mm tool. Stock is refused above 48 million cells (about 2.3 GB), which is about 340 x 340 mm
with a 2 mm tool, 168 x 168 mm with a 1 mm tool and 134 x 134 mm with a 0.8 mm tool or smaller. A
larger tool only helps up to 2 mm (the cell is capped at 0.05 mm); beyond that, only a smaller
stock area helps.

## The player

`gcoder job.yml --view` opens a window after the job is planned. It opens even when verification rejected the job, so
you can see where the problem is; it does not open when there is nothing to cut or planning
failed. It shows the stock being cut by the real program, the finished part, the
fixtures, the toolpath and the warnings.

| Control | Action |
| --- | --- |
| Left drag | Orbit the camera |
| Right drag | Pan |
| Mouse wheel | Zoom |
| Space or the play button | Play and pause; at the end it restarts from the beginning |
| Left and Right arrow keys | Step one move backwards or forwards (hold to repeat) |
| Timeline | Click or drag to jump to any moment, forwards or back |
| Speed slider | Playback speed |
| `W` or the warnings button | Show or hide the warnings, with their positions |
| Check boxes | Show or hide `Target`, `Fixtures`, `Path`; `Compare` colours the surface |

The panel shows the current line of gcode and the tool position. `Compare` colours the material
as `Within tolerance`, `Material left` or `Gouged`. When playback reaches the end, the display
switches to the final result with loose pieces removed. `--screenshot file.png --at <seconds>`
renders one frame at that moment and exits.

## What v1 does not do

- Sloped faces are cut with the flat end of the tool only: no ball-nose tool, so a slope is left
  slightly high beside a wall, and curved 3D surfaces are slow. No overhangs.
- One flat-end cylindrical tool; no tool change and no V-bits.
- No machining from both sides, no flipping the part.
- No tabs or bridges to hold the part.
- No full clearing of through waste (windows, trims, big holes): they are contoured, and the
  waste has to be held.
- No adaptive or trochoidal strategies, and no calculation of feeds and speeds: you give them.
- Arcs (`G2`/`G3`) only for bores (through round holes of any size, blind round holes up to two
  tool diameters); drilled holes are plunges, and every pocket wall, contour and slope is straight
  `G1` segments.
- It does not send the gcode to the machine, home it, probe or set work offsets. You load the
  file in your sender and zero the machine by hand.

# NIST loco-manipulation apparatus in MuJoCo

A ready-to-load MuJoCo model of the official testbed of the IEEE-RAS Humanoids 2026 Loco-Manipulation Challenge
(NIST Mobility Challenge). The manipulation tasks are articulated, and the surfaces are textured from scans of the real
apparatus at the competition.

![The apparatus](docs/preview.png)

**Walk-through along the challenge route** (preview at 3x; [full video, 35 s](docs/walkthrough.mp4)):

[![Walk-through](docs/walkthrough.gif)](docs/walkthrough.mp4)

**Every station worked** (keypad, door, task buttons, bulbs, can crusher, cans, counter, tote, crate; preview at 5x; [full video, 110 s](docs/stations.mp4)):

[![Stations](docs/stations.gif)](docs/stations.mp4)

![In the hall, from the top of the stairs](docs/hall.png)

## Run

```bash
pip install mujoco
python view.py      # press 4 to show the route, 1 to hide the hall walls and ceiling
```

Or load `nist_apparatus.xml` in any MuJoCo tool (MuJoCo 3.x; tested with 3.7). Reset to keyframe `start` for the
competition start state. No robot is included: add your own with `<include>` or `mjSpec.attach`.

## What is in it

| Station | What moves |
|---|---|
| Door | Hinge with closing spring and latch; the lever must be turned to open it |
| Keypad | 9 sprung buttons on a grid-marked board, each press toggles its white light on / off; the handwritten code sheet above (31425, as on the day) |
| Button boards | 5 wall and 5 floor (45 deg) sprung push buttons, each press toggles its white light on / off |
| Bulbs | 20 threaded holders (5 wall, 5 floor, 10 tray); a bulb twists out in 2 turns and catches again in any empty holder |
| Counter | Drawers, cabinet doors and sliding doors with limits; a grey lidded tote and the blue milk crate on the countertop, a tape line between them |
| Can crusher | Lever; the can is shown crushed once the lever is pulled down |
| Loose objects | Cans, crate, drill, tote |
| Terrain | Ramps, wedges, steps, 4x4 beams, stairs and rails (all lumber in the pine of our photos); all solid collision |
| Hall | The competition hall round the apparatus: our photos' carpet on the ground, beige partition walls and a wood-slat ceiling 7 m up (walls and ceiling in geom group 1: press 1 in the viewer to hide them) |
| Light | Four ceiling spot lights under the hall ceiling casting shadows, a soft side light and a low fill for contrast |
| Markings | Pink tape from the scans; yellow-black safety tape where the real apparatus has it (the start line and start mark, floor lines at the stair foot, across the landing, along the top of the upper 4x4) |

## Route

`nist_route.json` is the challenge route: start, through the door, over both
4x4s to the A1 and A2 stops, along and across the ramps (B1, B2), around the small wall (C1, C2), up the stairs to
the landing (D). Station centres follow the competition rules' picture (about +-0.2 m). It holds the waypoints and a
line sampled every 4 cm with surface heights, in this scene's frame. The scene draws it as a magenta line with yellow
discs at the stops in geom group 4, hidden by default so camera images match the real course; in the viewer press 4
to show it.

![The route](docs/route.png)

`tasks.py` runs the task logic next to the physics: latch, button toggles and code check, bulb threads (enforced
exactly each step), tightened bulbs, crushed can and tote crossings. Call `Tasks(model).update(data)` after each
`mj_step`; it returns the task state as a dict.

Collision uses convex pieces of each part (simple shapes for bulbs and cans). The official CAD has no physical data,
so masses, springs, damping and friction are estimates, kept at the low end of realistic so the tasks are no harder than
on the real apparatus:

| Part | Friction | Other |
|---|---|---|
| Keypad keys, task buttons | 0.1 N | Spring: 1.2 N to light, 5 mm travel |
| Door hinge | 0.1 N m | Closing spring 6 N m/rad; the lever must turn 0.5 rad to unlatch |
| Door lever | 0.02 N m | Return spring 1.5 N m/rad |
| Cabinet doors (lower, upper) | 0.05 N m | |
| Drawers, sliding doors | 0.5 N | |
| Crusher lever | 0.1 N m | Return spring 3 N m/rad |
| Bulb thread | 0.02 N m | 2.5 mm per turn, 2 turns to free a bulb |
| Tote on the countertop | contact friction 0.3 | 1.5 kg |
| Everything else | MuJoCo's default contact friction 1.0 | Crate 1.2 kg, drill 1.3 kg, bulb 40 g |

## Sources

- **Geometry:** the organisers' CAD, [peterso/ieee-humanoids-2026-loco-manipulation-challenge](https://github.com/peterso/ieee-humanoids-2026-loco-manipulation-challenge)
  (`CAD-Files/LocoManipulationTestbed.dae`, commit `5312b6d`). That repository has no license file; the geometry here
  is derived from it, and all credit for the apparatus design goes to the organisers.
- **Textures:** our phone scans of the real apparatus at the competition, baked onto the CAD surfaces, plus colours
  taken from our photos of the stations; the two button boards carry the plywood from our photo of the real board. Tape lines appear only where the scans caught them.
- **Joints, physics, task logic, keypad digits and code screen:** ours.

## License

The joints, physics, task logic, scripts and textures made by us are under the MIT License (`LICENSE`). The apparatus
geometry is derived from the organisers' CAD and is subject to their terms.

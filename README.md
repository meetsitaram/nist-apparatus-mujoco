# NIST loco-manipulation apparatus in MuJoCo

A ready-to-load MuJoCo model of the official testbed of the IEEE-RAS Humanoids 2026 Loco-Manipulation Challenge
(NIST Mobility Challenge). The manipulation tasks are articulated, and the surfaces are textured from scans of the real
apparatus at the competition.

![The apparatus](docs/preview.png)

## Run

```bash
pip install mujoco
python view.py
```

Or load `nist_apparatus.xml` in any MuJoCo tool (MuJoCo 3.x; tested with 3.7). Reset to keyframe `start` for the
competition start state. No robot is included: add your own with `<include>` or `mjSpec.attach`.

## What is in it

| Station | What moves |
|---|---|
| Door | Hinge with closing spring and latch; the lever must be turned to open it |
| Keypad | 9 sprung buttons, each press toggles it green / off; a screen shows the 5-digit code (47195) |
| Button boards | 5 wall and 5 floor (45 deg) sprung push buttons, toggled green / off |
| Bulbs | 20 threaded holders (5 wall, 5 floor, 10 tray); a bulb twists out in 2 turns and catches again in any empty holder |
| Counter | Drawers, cabinet doors and sliding doors with limits; a white tote on the countertop with a tape line |
| Can crusher | Lever; the can is shown crushed once the lever is pulled down |
| Loose objects | Cans, crate, drill |
| Terrain | Ramps, wedges, steps, 4x4 beams, stairs and rails as solid collision |

`tasks.py` runs the task logic next to the physics: latch, button toggles and code check, bulb threads (enforced
exactly each step), tightened bulbs, crushed can and tote crossings. Call `Tasks(model).update(data)` after each
`mj_step`; it returns the task state as a dict.

Collision uses convex pieces of each part (simple shapes for bulbs and cans). Masses, springs, damping and friction are
chosen to behave plausibly, not measured: the official CAD has no physical data (tote 1.5 kg, crate 1.2 kg, drill
1.3 kg, bulb 40 g, MuJoCo's default friction 1.0).

## Sources

- **Geometry:** the organisers' CAD, [peterso/ieee-humanoids-2026-loco-manipulation-challenge](https://github.com/peterso/ieee-humanoids-2026-loco-manipulation-challenge)
  (`CAD-Files/LocoManipulationTestbed.dae`, commit `5312b6d`). That repository has no license file; the geometry here
  is derived from it, and all credit for the apparatus design goes to the organisers.
- **Textures:** our phone scans of the real apparatus at the competition, baked onto the CAD surfaces, plus colours
  taken from our photos of the stations. Tape lines appear only where the scans caught them.
- **Joints, physics, task logic, keypad digits and code screen:** ours.

## License

The joints, physics, task logic, scripts and textures made by us are under the MIT License (`LICENSE`). The apparatus
geometry is derived from the organisers' CAD and is subject to their terms.

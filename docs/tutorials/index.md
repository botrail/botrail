# Tutorials

Each tutorial walks through one of the repository's example scripts — the same
files that ship in `examples/` and run in this project's CI. The code shown is
included from those files, and the printed numbers are real output.

Most of them use NVIDIA's official Isaac Sim Franka asset; the first run
downloads it (~10 MB) into the botrail cache, once. Two tutorials run on a
primitive-geometry arm straight from the checkout, with no downloads at all.

| Tutorial | What it teaches | Downloads |
| --- | --- | --- |
| [Pose and plan](pose-and-plan.md) | A USD robot in a USD cell, teaching grasps by IK, the studio | Franka |
| [Pick from a moving belt](sequence-cell.md) | Conveyor tracking, guarded ramps, grasping, a full PLC sequence | Franka |
| [Verify the cell in CI](verify-in-ci.md) | Turning a bake into a pytest regression suite | none |
| [Two arms, one belt](two-robots.md) | Multiple robots, zone interlocks, tick-checked arm-vs-arm collision | Franka |
| [Two arms, one robot](dual-arm.md) | A dual-arm robot: planning groups, one program per arm, a handover, a two-handed carry, a script per arm | UR5e from the catalog (or none, with `--robot simple`) |
| [A semi-humanoid picks a shelf](semi-humanoid.md) | A humanoid upper body on wheels as its own vehicle: torso ramped then arm planned, the head camera gating each pick, the fold on the move, working heights in the requirements | G1-D from the catalog (or none, with `--robot semi`) |
| [Parameter sweeps](parameter-sweep.md) | The cell as a function of its layout: `bt.sweep` tables it, `bt.optimize` searches it | none |
| [Export and replay USD](replay-usd.md) | Baking animations for usdview/Omniverse/Blender, and playing them back | Franka |
| [Hand over the cell](hand-over.md) | The whole document set — layout sheet, BOM, I/O list, program, USD, report — from one script | none |
| [Bolt a cover down](assembly.md) | A bolted joint as data, the screwdriver's program beside the arm's, the tightening sheet, the interlocks and the FAT rows in the hand-over set | UR5e, RG6, stand and control box from the catalog; OnRobot dual tooling references |
| [Four stations, one takt](connector-line.md) | A line built of one dual-arm station four times: one table of who sets what, the takt as a loop, the order the gripper allows measured and refused at teaching, a sweep over the table, scenery in and out of collision, the FAT | YuMi, Smart Gripper and emergency stop from the catalog |

If you haven't yet, do the [Getting started](../getting-started/installation.md)
pages first — they introduce the vocabulary (scenes, motions, sequences,
timelines) these tutorials build on.

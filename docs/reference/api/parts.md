# Standard parts (`bt.parts`)

Generators for the structures every cell has — fences, walls, tables,
pedestals, aluminium frame units cut from a maker's profile system
(`frame_unit`, `FrameUnit`), racks, conveyor bodies, pallets, light curtains, stairs, a
machining centre with its door and panel, a die casting machine with its
platens, tie bars and axes (`die_casting_machine`), a screw presenter with its
magazine, the [air cylinders](../../guides/pneumatics.md) and
[linear units](../../guides/linear-motion.md) a station is built from
(`cylinder`, `stopper`, `actuator`, `linear_guide`), screws and compound solids, the shape library (`appearance`,
`shaped_box`) and the props drawn from it (trays, stages, cartons, bins, roll cages,
the racks a goods-to-person drive unit carries, stock on pallets, floor markings, a person, a gantry), catalog objects set down
as they ship (`prop` — the scanned YCB objects) and [SimReady Central](simready.md)
assets (`simready`) — built from ordinary residents
(boxes, frames, a device or a sensor) with their [part](../../guides/parts-and-bom.md)
identity pinned, so the BOM counts them and the layout sheet labels them.
See [Standard parts and CAD geometry](../../guides/standard-parts.md).

```python
bt.parts.fence(scene, "fence", path=[(-2, -2), (2, -2), (2, 2), (-2, 2)],
               height=2.0, panel_pitch=1.0, door=(0, 2), model="ST20")
ped = bt.parts.pedestal(scene, "pedestal", height=0.5, position=(0, 0))
scene.set_robot_base_pose(*scene.frame(ped.frames[0]))
```

::: botrail.parts

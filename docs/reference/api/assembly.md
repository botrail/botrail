# Assembly and fastening (`bt.assembly`)

Bolted joints as a drawing states them, the screwdriver's program, and
what a bake says about every screw — and the joints a cell is *built*
with (`bolt_on`), from which a made plate's hole table and the
fabrication sheet follow. See [Assembly and fastening](../../guides/assembly.md).
`check_guides` holds a linear guide's rail against the axis that moves its
blocks — see [Linear units](../../guides/linear-motion.md#a-guide-how-far-its-blocks-can-run).
`frame_loads` and `check_frames` rate the loaded members of an aluminium
frame against the deflection guide its maker publishes — see
[Rating a rail against the maker's guide](../../guides/standard-parts.md#rating-a-rail-against-the-makers-guide).

```python
screw = bt.assembly.iso4762(5, 20)
joint = bt.assembly.joint(scene, "cover_joint", a="housing", b="cover", pattern_a=threads,
                          pattern_b=clearances, fastener=screw, seat=seat, thickness=0.010,
                          torque_nm=(4.0, 5.0), min_engagement_mm=10)
driver = bt.assembly.driver(scene, "driver", robot="arm", bit="drv_bit", shank="drv_shank",
                            stroke=0.055, fastener=screw, torque_nm=4.5, cycles=7)
fastening = bt.assembly.fasten(sq, joint, driver, feeder, motions={...})

bt.assembly.bolt_on(scene, "base/arm_mount", "arm", onto="base/top", pattern=arm_base,
                    fastener=bt.assembly.iso4762(8, 30), torque_nm=20.0)
bt.assembly.hole_table(scene, "base/top")
bt.assembly.export_fabrication_sheet("fabrication.md", scene)
bt.assembly.check_guides(scene)               # a stroke the rail is too short for
bt.assembly.check_frames(scene)               # a frame rail bent past its maker's guide
```

::: botrail.assembly

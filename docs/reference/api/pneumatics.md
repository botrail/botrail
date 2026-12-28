# Pneumatics (`bt.pneumatics`)

What a cell's air cylinders are rated by: the load each moves against the
thrust its bore gives at the supply pressure, and the air the baked cycle
uses — read from the record [`bt.parts.cylinder`][botrail.parts.cylinder]
leaves on its part and from the timeline's end-switch lanes. See
[Air cylinders: the set and its rating](../../guides/pneumatics.md).

```python
bt.parts.cylinder(scene, "lift", (0.4, 0.0, 0.3), stroke=0.2, time=0.8, catalog="smc/cm2/z1",
                  load_kg=3.0, tube=(6, 4, 1.5))
tl = scene.simulate_sequence("cycle")

bt.pneumatics.check(scene, supply_mpa=0.5)               # load ratio, supply range, stroke
bt.pneumatics.air_consumption(scene, tl, supply_mpa=0.5)  # litres (ANR) from the strokes counted
bt.pneumatics.report_section(scene, tl, supply_mpa=0.5)   # for scene.cell_report(sections=[...])
```

::: botrail.pneumatics

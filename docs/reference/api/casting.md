# Die casting (`bt.casting`)

A cold-chamber die casting machine's side of its cell, derived from a
casting conditions sheet: the die and the shot measured off their meshes
and sized against the machine — what the clamp holds, how full the
sleeve is, how fast the metal passes the gate — and the machine's own
program written from the conditions (die shut, pour, the shot's profile
on the plunger, cooling, die open, ejection, spray), with the handshake
its ladle, its extractor and its sprayer answer. The machine itself is
[`bt.parts.die_casting_machine`](parts.md): the envelopes a cell
verifies against, and the moving platen, the ejector and the plunger as
the joints of a mechanism.

```python
dcm = bt.parts.die_casting_machine(scene, "dcm", die=(0.290, 0.250), tip=0.100,
                                   catalog="ube_machinery/ub-is2/ub850is2")
shot = bt.casting.Shot.from_meshes("shot.obj", "as_cast.obj", gate_mm2=565.0)
conditions = bt.casting.Conditions(
    pressure_mpa=40.0, slow_mps=0.3, fast_at_m=0.505, fast_mps=3.0, decel_at_m=0.615, decel_mps=1.0,
    cooling_s=10.0, open_m=0.76, close_s=2.8, open_s=3.3, eject_m=0.10)
print(bt.casting.check(bt.casting.Machine.of(dcm), shot, conditions).summary())    # sized first
hs = bt.casting.sequence(scene, dcm, conditions, source="caster", castings=["shot"],
                         biscuit=0.033, shot=shot, clearance=0.70)                  # the machine's program
tl = scene.simulate_sequences([hs.program, "ladle", "extract", "spray", "operator"])
print(bt.casting.sheet(dcm, conditions, shot, biscuit=0.033, steps=bt.casting.cycle(tl, hs)))
```

The cell's programs wait on the machine's signals by role —
`hs.signal("die_open")`, `hs.signal("pour_req")` — and answer on theirs
(`poured`, `extract_ready`, `taken`, `extract_out`, `sprayed`,
`spray_out`). Two more of the cell's answers stand up unless the cell
takes them down, and the die closes only with them: `part_ok` (the last
casting came out whole) and `melt_ok` (there is metal to pour); with
`warm_up` up, the machine marks the first `Conditions.warmup` shots
`scrap`. The casting is a feeder's (`scene.add_source` at the cavity):
it appears when the plunger stops on the biscuit, and the die holds it
until the extractor says it has it. The guide is
[Die casting](../../guides/die-casting.md); the worked cell is
`examples/casting/diecast_cell_demo.py`.

What comes off the die is hot. `cool` takes a casting as one lump of
metal — its skin and its mass off its own mesh (`measure`), the shop's
air and the quench tank's water with a film coefficient each
(`Cooling`) — and gives its `Temperature` over the baked cycle from
where the cell has it when; `show_temperature` draws the casting in the
colour of the band it is in (`HEAT_SCALE`), with the key beside the
viewport, until it is cool enough to hold:

```python
lump = bt.casting.measure("trimmed.obj")
heat = bt.casting.cool(lump, 350.0, [(opened, "die"), (ejected, "air"), (dipped, "water"), (lifted, "air")])
shown = bt.casting.show_temperature(scene, tl, "part/0", heat)
```

::: botrail.casting

# Air cylinders: the set and its rating

A cylinder in a cell is never one part. Choose it and a list follows: the
stroke it is ordered by, an auto switch for each end and the band each sits
in, a speed controller on each port, a valve — and, on the controller, a
coil or two and two switches. `bt.parts.cylinder(catalog=)` builds that set
from one call, and [`bt.pneumatics`][botrail.pneumatics] says whether the
cylinder is the right size and what air the cycle uses.

## A cylinder you can order

```python
bt.parts.cylinder(
    scene, "shutter", (-0.435, -0.865, 0.728),   # the rod's exit on the front face
    stroke=0.350, time=1.4,                      # 250 mm/s
    catalog="smc/cm2/z1", bore=0.020, mounting="L", switch="M9BW", switch_lead_m=3,
    stops=("closed", "open"), carries=["guard/door"], pad=(0.03, 0.03, 0.006),
    load_kg=2.15, tube=(6, 4, 1.5),
    speed_controller="smc/as-fs/as2-elbow",
    valve={"catalog": "smc/sy/body-ported", "port": "C6"},
)
```

The catalog reference is a cylinder *series* — a spec pack, as a fence or a
frame system is. The bore and the stroke are matched against what the
series is made in, the other axes are chosen by name, and the model number
is composed from the choice:

| on the bill | what it is |
|---|---|
| `shutter` — `CDM2L20-350Z1` | the cylinder: magnet built in, axial foot, 20 mm bore, 350 mm stroke; its mass from the series' table (0.29 kg and 0.04 kg for every 50 mm) |
| `shutter/switches` — `D-M9BWL` × 2 | one auto switch for each end, with a 3 m lead |
| `shutter/switch_brackets` — `BM5-020` × 2 | the band and holder each switch sits in, by bore |
| `shutter/speed_controllers` — `AS2201FS-01-06S` × 2 | one for each port: R 1/8 into the cylinder's Rc 1/8, a 6 mm tube |
| `shutter/valve` — `SY3220-5LZ-C6` | double solenoid, 24 VDC, 6 mm one-touch fittings |

The cylinder is the device and has a body — the series' own tube and rod,
by bore. Everything under it is an [item](parts-and-bom.md#items-what-is-bought-but-has-no-body):
a line with no body that leaves with the cylinder. The switches are their
own lines on purpose: the cylinder is ordered with its magnet and no switch
suffix, so the same switch across a cell is one line of the order.

What the series does not make is refused where it is asked for — a bore it
has no tube for, a stroke off its 1 mm grid or over what the bore is made
to, a stroke too short for two switches, and a stroke time that puts the
piston outside the speed the series runs at:

```text
ValueError: smc/cm2/z1/r2: 350 mm in 0.3 s is 1167 mm/s — the piston runs at 50 to 750 mm/s
```

`speed_controller=` and `valve=` each name an *item* pack (or a mapping
with `catalog` and the pack's own axes). The cylinder passes on what it
decides — the port's size and thread, the tube, the number of solenoids —
and the pack answers with a model number, or refuses a combination it does
not sell. An article with no pack is named outright:
`valve={"model": "VQZ1220-5L1-C6", "manufacturer": "SMC"}`. The same
packs stand on their own with [`bt.parts.item`][botrail.parts.item]:

```python
bt.parts.item(scene, "manifold/valves", catalog="smc/sy/body-ported", qty=4, actuation="double")
```

A guided series — a block with its guide rods and its own plate, the form
a stopper or a lifter takes — is the same call with another pack
(`catalog="smc/mgp/z"`), and a cylinder that points up can carry what its
plate meets: see [Linear units](linear-motion.md).

## The rod, what it carries, and the I/O

The cylinder is a linear axis with a stop at each end. `stops=` names the
two ends by what they mean for the machine (`closed` and `open` rather
than `retracted` and `extended`), and `carries=` lists what rides the rod
besides its own end plate — a shutter's leaf, a lifted nest. A program
drives it by stop and reads the switch:

```python
sq.step("close_shutter", actions=[bt.seq.move_to("shutter", "closed")],
        transition=bt.seq.device_done("shutter"))
sq.step("guarded", transition=bt.seq.signal("shutter/closed"))
```

The [I/O map](io-map.md) derives exactly what the valve and the switches
wire: `shutter/extend` and `shutter/retract` as outputs (one coil,
`shutter/extend`, with `solenoid="single"`), `shutter/closed` and
`shutter/open` as inputs. There is no position word to find a channel for.

A switch has a wire, so a [scenario](io-map.md#faults-the-fourth-delta)
can break it: the rod still arrives, and the program that reads the switch
never sees it.

```python
scene.add_scenario("shutter_jammed", faults=[bt.io.stuck("shutter/closed", False)])
# refused — timed out …; programs waiting at: assemble/guarded — forced: shutter/closed=false
```

## Is it the right size

```python
for finding in bt.pneumatics.check(scene, supply_mpa=0.5):
    print(finding.severity, finding.code, finding.message)
# warning stroke_over_standard shutter: a 350 mm stroke is over the series' standard strokes
#         (to 300 mm) — made to order, deflection to be confirmed with the maker
```

`load_kg=` is what the rod moves, and `friction=` the coefficient it slides
with where the stroke is not vertical. The thrust is the piston's area
times the supply pressure — the full bore going out, the bore less the rod
coming back — and the **load ratio** is the force the load needs over that
thrust. The load is its weight along the stroke (all of it on a vertical
axis, none on a horizontal one) and its friction across it. What the ratio
is held to is the practice cylinder makers publish
([`LOAD_RATIO`][botrail.pneumatics]): 0.5 for a load the cylinder moves,
1.0 where the stroke is horizontal and the load rides a guide.

| finding | says |
|---|---|
| `load_over_thrust` (error) | the load asks for more than the bore gives at this pressure |
| `load_ratio_high` (warning) | it moves, over the ratio a cylinder is selected to |
| `supply_out_of_range` (error) | the supply is outside what the cylinder, its valve or its speed controllers are made for |
| `stroke_over_standard` (warning) | longer than the series' standard strokes: made to order, and the maker's to confirm |
| `stroke_made_to_order` (info) | between the standard strokes |
| `load_unknown`, `friction_unknown` (info) | nothing was declared to rate |

A cylinder built without a pack is rated the same way from its `bore=` —
its rod is then unknown and is not taken off the way back.

## The air a cycle uses

```python
tl = scene.simulate_sequences(["assemble"])
air = bt.pneumatics.air_consumption(scene, tl, supply_mpa=0.5)
air["total_l"]              # 1.40 — litres of free air (ANR) over the timeline
air["rows"][0]["out"]       # 1 — strokes counted where the timeline has the rod arrive
```

One stroke fills the swept volume to the supply pressure, and the tube
between the valve and the port with it: `area x stroke x (P + 0.1) / 0.1`
for the cylinder and `area x length x P / 0.1` for the tube, in litres of
free air with `P` in MPa. The strokes are the timeline's own — every
arrival at an end switch — so the figure is this cycle's, not a duty
assumed. `tube=(outside, inside, length_m)` gives the tube its volume;
with the outside diameter alone the fittings are still chosen by it and
the tube is not counted. Each row also says what the faster stroke draws
while it runs (`required_l_min`), which is what the valve and the supply
ahead of it must pass.

`bt.pneumatics.report_section(scene, tl, supply_mpa=0.5)` is the rating,
the air and the findings as a section of the
[cell report](layout-and-report.md).

## What is not rated

The kinetic energy the cushion has to take, buckling and side load on a
long rod, and whether the valve and the speed controllers pass the flow
the stroke time asks for are the maker's selection tools' business, and
are not checked here. Manifolds, the filter-regulator ahead of them,
fittings and silencers are not counted either; a [route](routing.md) says
how long each tube is.

The cell this is taken from is
[`examples/assembly/misumi_frame_cell_demo.py`](https://github.com/botrail/botrail/blob/main/examples/assembly/misumi_frame_cell_demo.py).

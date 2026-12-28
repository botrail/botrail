# Linear units: lift, slide, guide, sense

A station that stops a pallet, lifts it onto pins and runs a camera over it
is not one product. It is a guided cylinder with a blade, two more with
plates, a slider on a side plate, a rail opposite it and a sensor on a
bracket — each ordered by a model number, each with a stroke that has to
fit the next. This page is the generators that build those from catalog
packs, and the check that holds a guide against the axis that moves it:

| | generator | what the pack decides |
|---|---|---|
| a cylinder that carries | [`cylinder(lifts=)`][botrail.parts.cylinder] | — (it is the scene's rule) |
| a guided cylinder | [`cylinder(catalog=)`][botrail.parts.cylinder] | the block, its plate and guide rods, the strokes, what may stop parts |
| a slider | [`actuator`][botrail.parts.actuator] | the stroke, the speed over it, the load, the positions it holds |
| a rail and its blocks | [`linear_guide`][botrail.parts.linear_guide] | the sections, the rail lengths, the load ratings — and so the travel |
| a sensor's bracket | [`photoelectric(bracket=)`][botrail.parts.photoelectric] | the angle's figures |

## A lifter: the plate takes up what it meets

A cylinder that points up can carry. `lifts=` gives it a tray — an upright
box over its working face — and the scene's rule does the rest:

```python
for side, y in (("left", 0.145), ("right", -0.145)):
    bt.parts.cylinder(
        # the plate's top, 8 mm under the pallet
        scene, f"lift/{side}", (0.10, y, 0.742),
        stroke=0.030, time=0.3, datum="plate", stops=("down", "up"),
        # the tray: the pallet's footprint, over its middle
        lifts=(0.30, 0.34, 0.08), lifts_at=(0.10, 0.0),
    )
```

The tray's floor is the plate's top, and it is a *seat*: of the loose parts
whose origin lies in the tray, the lowest is raised once the floor reaches
its underside, and set down again at the height it was taken from. So the
plates wait under the pallet while it travels, take it up 8 mm into their
stroke, lift it the other 22, and leave it on the belt on the way down.

- **Two lifters, one pallet.** Each has the same tray. The pallet stands on
  the higher floor; it is not moved twice.
- **What stands on it rides it.** The rest of the tray follows the seated
  part — the workpiece goes up with its pallet, and one a robot sets on
  the raised pallet comes down with it.
- **Off the belt.** A conveyor that keeps running under a raised pallet
  does not carry it, and carries it again once it is set down. Nor does a
  raised pallet hold back the one behind it: a line keeps the next pallet
  out of the station with a stopper of its own.

`datum="plate"` reads `position` as the working face rather than the
cylinder's front face — the outer face of the pad, of a guided cylinder's
own plate, or of the rod's end — so a lifter, a stopper or a clamp is set
where it acts, whatever the series' rod stands off its body. The tray is
the device's own ([`add_linear_axis(tray_position=, tray_size=)`](sensors-and-devices.md#a-lifter-the-tray)),
so it is in the project file, the generated Python and a cell placed in a
[line](../reference/api/line.md). A horizontal cylinder has none: pushing
is not modelled.

## A guided cylinder

With a guided series the same generator draws what the series is — a block
of a body, the piston rod between two guide rods, and the plate they end
in:

```python
bt.parts.cylinder(scene, "lift/left", (0.10, 0.145, 0.742), datum="plate",
                  catalog="smc/mgp/z", bore=0.020, bearing="L", stroke=0.030, time=0.3,
                  switch="M9BW", switch_lead_m=3, load_kg=2.28, tube=(6, 4, 1.5),
                  speed_controller="smc/as-fs/as2-elbow",
                  valve={"catalog": "smc/sy/body-ported", "port": "C6"})
```

| | |
|---|---|
| `lift/left/barrel` | the body: 83 × 36 mm, 37 mm and the stroke long |
| `lift/left/rod`, `guide_a`, `guide_b` | the Ø10 piston rod and the two guide rods 54 mm apart (Ø10 on ball bushings, Ø12 on slide bearings) |
| `lift/left/plate` | the series' own end plate, 81 × 30 × 8 mm — a `pad=` is then what is bolted on it |
| on the bill | `MGPL20-30Z` (0.66 kg, from the series' table), `D-M9BWL` × 2 — the switches sit in the body's grooves, so there is no bracket line — and the speed controllers and the valve as [for any cylinder](pneumatics.md) |

`yaw=` turns the body's width about a vertical axis, so the plate's long
side lies along the line or across it.

A stroke between the standard ones is made the way the series makes it. MGP
fits a spacer in the next standard cylinder, so a 39 mm stroke is
`MGPM20-39Z` in the 40 mm body — its length and its mass — and
`stroke_order` on the part says `spacer`.

What the series does not allow is refused where it is asked for:

```text
ValueError: smc/mgp/z/r2: bearing L cannot be used as a stopper (M can)
ValueError: smc/mgp/z/r2: a 20 mm bore stops parts with a stroke of 30 mm or less, not 50
```

## A stopper beside the belt

[`stopper`][botrail.parts.stopper] is that cylinder with a blade, set by
the blade's top when it is down:

```python
bt.parts.stopper(scene, "stopper", (0.2905, 0.145, 0.745), catalog="smc/mgp/z",
                 bore=0.020, stroke=0.020, blade=(0.081, 0.03, 0.013), raised=True)
```

A pallet wider than its belt overhangs the frame, and that is where the
blade stands: outside the belt, under the overhang. It stops what runs into
it wherever it stands, and what stands on the pallet stops with it — the
workpiece is carried by the pallet, not by the belt.

The blade here is a block as long as the series' own plate. That plate
rides 13 mm under the blade's top: with the stopper up it stands 2 mm over
the pallet's underside, and under a shorter blade it would be in the
pallet's way. Nothing in a scene that stands still says so — the
[station](#the-station) finds it in its baked cycle.

## A slider: stroke, speed and load from the model number

A single-axis electric actuator is guide, screw, motor and table in one
body. [`actuator`][botrail.parts.actuator] builds it as a linear axis with
named positions:

```python
bt.parts.actuator(
    # on the side plate, under the table at the origin
    scene, "gantry/scan", (0.025, 0.30, 0.975),
    # along the line; the table faces the line
    axis=(1, 0, 0), normal=(0, -1, 0),
    catalog="smc/lefs/f", size=16, lead="A", stroke=0.150, speed=0.30,
    positions={"home": 0.0, "p1": 0.035, "p2": 0.075, "p3": 0.115},
    load_kg=1.63, carries=["gantry/beam", "gantry/camera", "gantry/guide/block_1"],
    cable="S3", controller="parallel_npn",
)
```

It lies along `axis` on a seat that faces `normal`, the motor behind the
origin; `datum="table"` sets it by the centre of the table's top instead.
The pack decides the rest:

- the **stroke** is one the size is made in (50 mm steps), and the body is
  that long;
- the **speed** is held to what the lead runs at over that stroke — a long
  screw whips, so the same lead is slower over a long stroke — and is the
  top speed unless given;
- a **load** over what the lead carries, lying or standing by `axis`, is
  refused;
- the controller holds 64 **positions**.

```text
ValueError: smc/lefs/f/r2: 800 mm/s — a size 25 lead B runs 6 to 500 mm/s over 200 mm
ValueError: smc/lefs/f/r2: 5 kg is over the 3 kg a size 16 lead A carries standing
```

The row is one line — `LEFS16FA-150-S3C5H7`, the maker's whole order with
its cable and controller — carrying the lead, the speed range, the work
load and the mass. A program drives it by position and reads the
in-position signal, and the controller's I/O is those signals and the
position word:

```python
sq.step("to_p2", actions=[bt.seq.move_to("gantry/scan", "p2")],
        transition=bt.seq.device_done("gantry/scan"))
```

## A guide: how far its blocks can run

A linear guide carries and does not drive. [`linear_guide`][botrail.parts.linear_guide]
places the rail and its blocks, and says how far they can run:

```python
guide = bt.parts.linear_guide(scene, "gantry/guide", (0.0, -0.30, 0.975),
                              axis=(1, 0, 0), normal=(0, 1, 0),
                              catalog="iko/lwl/b", size=12, length=0.200, at=0.008)
```

The set is one article on the group `gantry/guide` — `LWL 12 C1 R200 B H`:
the rail by its length, the blocks by their count, with the load ratings
and the mass (blocks and rail by the metre). Its `travel_mm` is the rail
less the blocks' span: 200 − 34 = 166 mm here.

The blocks are what a table is bolted to, so they go to the axis that moves
it (`carries=[...]` above). Then
[`bt.assembly.check_guides`][botrail.assembly.check_guides] holds that axis
against the rail, from where the blocks stand, over the axis's whole range:

```python
bt.parts.rebuild(scene, "gantry/scan", stroke=0.200,
                 positions={"home": 0.0, "far": 0.2})
bt.assembly.check_guides(scene)
# error guide_overrun: gantry/guide: gantry/scan runs its blocks
#   from 8 to 242 mm along a 200 mm rail
```

It also finds an axis that does not run along the rail
(`guide_misaligned`), one that moves some of the blocks and leaves the
others standing (`guide_blocks_split`), and blocks nothing moves
(`guide_not_driven`). An axis that carries the rail as well — the axis
under a cross slide — moves the whole guide, and is not held against it.

## A sensor on its bracket

`bracket=` stands a photoelectric sensor on its mounting bracket and puts
the bracket on the bill:

```python
bt.parts.photoelectric(scene, "present", (0.245, 0.25, 0.756), (0.245, -0.25, 0.756),
                       catalog="omron/e3z/standard", sensing="through_beam",
                       sensing_range_mm=10000, watch=["pallet"],
                       bracket="omron/e39-l/e3z")
```

The bracket is an angle: an upright the body is screwed to by its side and
a foot turned out from it. Its underside is the seat — 22.7 mm under the
beam for an E39-L104 — so a post or a plate goes under
`scene.obstacle_bounds("present/bracket")`. A through-beam pair takes two
(`E39-L104` × 2). A bracket with no pack is named with its figures:
`bracket={"model": "BK-1", "thickness_mm": 2, "axis_height_mm": 30}`.
[`proximity(bracket=)`][botrail.parts.proximity] holds a barrel in a plate
it passes through.

## The station

`examples/assembly/pallet_station_demo.py` puts these together around a
belt conveyor: a stopper, two lifters with a locating pin each, a
through-beam sensor on posts, and a gantry — the slider on one side plate,
the guide on the other, a beam and the camera — on a frame of profiles.

```bash
python examples/assembly/pallet_station_demo.py station.usdc --studio
```

```text
pallet station: cycle 7.60s, the pallet lifted 22.0 mm, its bores 0.00 mm off the pins
linear units:
  stopper      MGPM20-20Z             stroke 20 mm, bore 20 mm, 0.59 kg
  lift/left    MGPL20-30Z             stroke 30 mm, bore 20 mm, 0.66 kg
  lift/right   MGPL20-30Z             stroke 30 mm, bore 20 mm, 0.66 kg
  gantry/guide LWL 12 C1 R200 B H     rail 200 mm, travel 166 mm, C 3330 N, 0.17 kg
  gantry/scan  LEFS16FA-150-S3C5H7    stroke 150 mm, lead 10 mm, 10 to 800 mm/s, carries 14 kg, 1.00 kg
controller: 12 DI, 7 DO, 2 words
  scenario sensor_dead       refused — timed out after 27.6s waiting in step 1 (`arrive`) — forced: present=false
  scenario lift_switch_dead  refused — timed out after 27.6s waiting in step 3 (`lift`) — forced: lift/left/up=false
  scenario stopper_not_up    refused — timed out after 27.6s waiting in step 0 (`ready`) — forced: stopper/extended=false
```

The same source writes the bill by unit, the I/O list, the PLCopen program,
the interlock table, the layout and the report with the air a cycle uses.
The acceptance rows are faults the cycle has to refuse: a sensor that never
sees the pallet, a lifter whose upper switch never makes, a stopper that is
not up.

The baked cycle is also what checks the design. The sensor's beam stands
5 mm behind the front edge of a pallet at the blade; put it 50 mm earlier
and the lifters take the pallet on its way, short of the pins:

```text
ValueError: the pallet is lifted off its pins: lift/left/pin_round 11.0 mm off its bore, …
```

So is where the station stands. This conveyor's drive unit hangs under the
middle of its belt, and the station is built between that and the infeed
stand; the demo holds every unit's boxes against the others' (`clashes`),
so a station moved over the drive is refused before anything runs:

```text
ValueError: lift/right/barrel stands 36.0 mm into line/drive; …
```

And the same sweep runs over the baked cycle (`swept_clashes`): what moves
is held, where it is at each instant, against the other units. That is
where a stopper is found that comes back up under the tail of the pallet it
has just released — the beam clears 86 mm before the tail has passed the
blade, so the cycle waits that long — and a blade too short for its plate:

```text
ValueError: pallet runs 2.0 mm into stopper/plate at 2.16 s
```

## What is not modelled

- **Pushing.** A horizontal axis moves what it `carries`, not what it runs
  into; a tray needs an axis that points up.
- **Locating.** The pins are parts on the lifters' plates; a pallet is not
  drawn onto them. The check is where the pallet stands when it is lifted.
- **The slider's parallel I/O.** The controller sees a position word and an
  in-position signal per position, not step-number bits.
- **Life and stiffness.** The guide's load ratings and the slider's work
  load are on the bill; rated life, moments and inertia ratios are not
  worked out.
- **A camera on the axis.** The camera is a body the table carries; a
  scene camera cannot ride an obstacle yet.

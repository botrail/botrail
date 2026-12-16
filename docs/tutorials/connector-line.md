# Four stations, one takt

*Walks through [`examples/assembly/tht_insertion_line_demo.py`](https://github.com/botrail/botrail/blob/main/examples/assembly/tht_insertion_line_demo.py)
— a line built of one station four times: the table of who sets what, the
takt read off it, the order the gripper's fingers allow, the acceptance
test, and what stands round the robots. Fetches the ABB IRB 14000 "YuMi",
its Smart Gripper (both reference models) and the emergency-stop station
from the catalog (cached after the first run).*

Panels of nine single-board computers ride an edge conveyor past four
dual-arm robots. Between them the robots set every tall connector a reflow
oven cannot place — 45 a panel: the small header for power over the network
cable, the network jack, the two USB stacks and the 40-pin header of each
board — and the panel goes on to be soldered from below. The scene follows
a published factory tour of such a line; who sets what, the panel, the
trays and the timing are the example's own. The board's dimensions are
read off the mechanical drawing its maker publishes for any use — the
Raspberry Pi 4 Model B's — and collected in
[`_sbc_board.py`](https://github.com/botrail/botrail/blob/main/examples/assembly/_sbc_board.py).
The surface-mount packages and traces are illustrative. Raspberry Pi is a
trademark of Raspberry Pi Ltd.

One station of it is [`tht_insertion_demo.py`](https://github.com/botrail/botrail/blob/main/examples/assembly/tht_insertion_demo.py):
one robot of two arms, a program an arm, both setting into the same panel
in turn ([two arms, one mate](../guides/assembly.md#two-arms-one-mate)).
This tutorial is about what a line adds to it.

```bash
python examples/assembly/tht_insertion_line_demo.py line.usdc
```

```text
line: 4 stations 1.20 m apart, 45 connectors a panel set by the robots (9 + 12 + 12 + 12), 0 left to the operator
takt 38.65s a panel — the index 4.81s, then the slowest station's work (st3, 33.82s)
  a board every 4.29s; the plant's published rate, one every 3.14s, is 1.37 of this line
  st1  left 5, right 4: done  29.51s, moving 59% / 45%  — PoE header (2 x 2) x9
  st2  left 6, right 6: done  36.09s, moving 72% / 72%  — network jack (RJ45) x9, 40-pin header x3
  st3  left 6, right 6: done  38.64s, moving 76% / 77%  — USB 3.0 stack x9, 40-pin header x3
  st4  left 6, right 6: done  38.53s, moving 77% / 76%  — USB 2.0 stack x9, 40-pin header x3
fit: 45 of 45 connectors within 0.15 mm and 0.3° of their holes (worst st4/usb2_3: off 0.018 mm)
closest a robot comes to the work, the connector in hand apart: 1.9 mm to `panel/2` at 22.92s
wrote line.usdc
wrote 14 documents to tht_insertion_line_deliverables/
FAT: ok — 8 pass
```

The times are the simulator's — the catalog's axis speeds and botrail's own
default for acceleration, which a URDF does not state. Read them for what
moves the takt rather than for the figure.

![Four dual-arm robots along an edge conveyor under a portal of lights and monitors, a lane per arm in the timeline](../assets/studio/connector_line.png)

## A station is a value

The station module does not build *a cell*: it builds, teaches and programs
a `Station` — where its robot stands along the line, what its things are
called, what each arm sets. A line is that four times, each with its own
robot of the same model:

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:183:187"
```

`key` is what the station's names begin with: its trays are
`st2/tray/left_rj45`, its signals `st2/left/grant`, its arms' programs
`st2_left` and `st2_right`. Two stations each set down a `header_1`; a
fit's report is read at the release of the program it was appended to
([`Placement.program`][botrail.assembly.Placement]), so the two do not
answer for one another.

## One table

What goes in where is two constants:

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:85:90"
```

`plan` makes each station's jobs of them, and `share` deals a station's
jobs to its two arms — the boards at an end of the panel to the arm on that
side, the column between to whichever has less. Everything after reads the
table: the trays that are built, the poses that are taught, the programs,
the bill.

## One takt, recorded as a loop

The recording is one takt of the line in steady state. The scene is built
as a takt *begins*: a panel in front of every robot with the work of the
stations before it standing in it, an empty one waiting up the line. Each
station is then taught against the panel it is about to receive — the one
a station up the line, moved under it for the teaching and put back:

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:239:245"
```

The conveyor's program is the takt. It indexes only with every emergency
stop released and no arm low over a panel, lets the arms work once every
panel is in place, and is done when every station is:

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:291:301"
```

An arm's program waits for a stocked tray and a safe line, sets its
connectors — each carry admitted by the station's arbiter, the panel in
place and `line/work` — and goes back to where it stood by:

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:268:277"
```

The last step is what makes it a loop. A straight line ends at the taught
pose, not at the taught joints — a seven-axis arm arrives a few hundredths
of a radian off — so a quarter-second ramp settles the arm into the posture
it began in. The takt then ends as it started, a panel
on: every panel 1200 mm down the line, every joint where it was.

A panel leaves the line every index plus the slowest station's work:
4.81 s and station 3's 33.82 s.

## What the fingers allow

A gripper's fingers need room beside the connector they hold, and what
already stands in the board takes it. Which connector has to go in before
which is not typed in; `--order` measures it, the gripper open at every
seat of the panel with each other kind standing in every board:

```bash
python examples/assembly/tht_insertion_line_demo.py --order
```

```text
network jack (RJ45)  taken by its sides          goes in before: USB 3.0 stack, USB 2.0 stack
USB 3.0 stack        taken by its front and back goes in whenever
USB 2.0 stack        taken by its front and back goes in whenever
40-pin header        taken by its sides          goes in whenever
PoE header (2 x 2)   taken by its front and back goes in before: network jack (RJ45), 40-pin header
```

A table that breaks it is not baked into a line that scrapes: teaching
takes the first solution that touches nothing, and where there is none it
names the finger and the connector that meet —

```text
RuntimeError: the left arm of `yumi2` cannot be taught at (0.362, 1.273, 0.964): it touches left_gripper_right_finger x fitted/1/rj45_20
```

## The takt, table by table

Because the line is a function of its table, [`bt.sweep`][botrail.study.sweep]
bakes it for one table after another ([parameter sweeps](parameter-sweep.md)).
The nine 40-pin headers can go in at any station after the first; the sweep
shares them out one way and another, leaves them to the operator, and tries
two orders the fingers do not allow:

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:393:401"
```

```bash
python examples/assembly/tht_insertion_line_demo.py --sweep
```

```text
| order | headers | set | takt_s | slowest | st1_s | st2_s | st3_s | st4_s | lines_for_rate | ok | error |
|---|---|---|---|---|---|---|---|---|---|---|---|
| poe-rj45-usb3-usb2 | 3-3-3 | 45.00 | 38.65 | st3 | 29.51 | 36.09 | 38.64 | 38.53 | 1.37 | True |  |
| poe-rj45-usb3-usb2 | 9-0-0 | 45.00 | 52.49 | st2 | 29.51 | 52.48 | 30.16 | 30.41 | 1.86 | True |  |
| poe-rj45-usb3-usb2 | 0-9-0 | 45.00 | 55.39 | st3 | 29.51 | 29.84 | 55.38 | 30.41 | 1.96 | True |  |
| poe-rj45-usb3-usb2 | 0-0-9 | 45.00 | 55.57 | st4 | 29.51 | 29.84 | 30.16 | 55.56 | 1.97 | True |  |
| poe-rj45-usb3-usb2 | 5-4-0 | 45.00 | 43.75 | st3 | 29.51 | 41.79 | 43.74 | 30.41 | 1.55 | True |  |
| poe-rj45-usb3-usb2 | 0-4-5 | 45.00 | 44.48 | st3 | 29.51 | 29.84 | 44.47 | 44.20 | 1.57 | True |  |
| poe-rj45-usb3-usb2 | 0-0-0 | 36.00 | 30.42 | st4 | 29.51 | 29.84 | 30.16 | 30.41 | 1.08 | True |  |
| rj45-poe-usb3-usb2 | 3-3-3 | — | — | — | — | — | — | — | — | False | RuntimeError: the left arm of `yumi2` cannot be taught at ...: it touches left_gripper_right_finger x fitted/1/rj45_20 |
| poe-usb3-rj45-usb2 | 3-3-3 | — | — | — | — | — | — | — | — | False | RuntimeError: the left arm of `yumi3` cannot be taught at ...: it touches left_gripper_right_finger x fitted/2/usb3_20 |
```

Shared three ways the headers cost 8 s a panel over leaving them to the
operator; put on one station they cost 22 to 25 s, and that station is the
takt. The two last rows are the teaching's refusal, in the `error` column.

## What stands round the robots

The cover, the portal, the operator and the machine downstream are built in
Python beside the line
([`_tht_line_scenery.py`](https://github.com/botrail/botrail/blob/main/examples/assembly/_tht_line_scenery.py)),
sized by eye from the tour — none of it is a figure the line is checked
for. What matters is which of it the robots can meet:

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:199:203"
```

The conveyor's cover and the portal's frame stand where an arm passes, so
they are obstacles like the trays: the line is taught and baked with them
there, and over the takt the robots clear the cover by 37 mm and the portal
by 76 mm. The touch panels, the labels, the lights and monitors, the hall's
floor and walls are pictures — a box taken out of collision
([`set_obstacle_enabled`](../guides/scene-and-obstacles.md#posing-recoloring-removing)),
or a shape of [the library](../guides/standard-parts.md#shapes-a-box-cannot-draw-the-shape-library)
over one:

```python
--8<-- "examples/assembly/_tht_line_scenery.py:47:51"
```

The trays are full: the connectors an arm does not take this panel stand in
their places beside the ones it does, in collision, and the fingers pass
them by 2 mm. The conveyor carries a panel with nine populated boards.
Slots between the boards leave narrow breakaway tabs visible at the outfeed.
One box spanning the panel supplies the collision surface for insertion.

The operator displays show the station's primary connector and highlight its
footprint in amber.

![A station close to: two arms low over a panel, trays of connectors at the robot's sides, a touch panel and an emergency stop on the conveyor's cover](../assets/studio/connector_station.png)

(The red slab over the panel is the studio drawing a sensor: the zone of the
robot's controller that says an arm is low over the panel — on, here, for
both arms, each at its own end.)

On the panel at the outfeed, the blue and black tongues distinguish the two
USB stacks. Behind them, the long header has two rows of twenty pins.

![Completed panel at the outfeed, showing the populated boards, open network jacks, stacked USB sockets and pin headers](../assets/studio/connector_panel.png)

What is built for the line is on the bill beside what is bought
([`set_part`][botrail.Scene.set_part]): four robots, eight grippers and
four emergency-stop stations by catalog id, and the conveyor, its cover,
the portal, the benches, the trays by kind, the reject bins as lines of
their own with a count.

## The acceptance test

The FAT is four rows the example writes and four more, one for each
condition of the conveyor's own program, derived from its interlock table
([rows nobody writes](../guides/virtual-commissioning.md#rows-nobody-writes)):

```python
--8<-- "examples/assembly/tht_insertion_line_demo.py:434:450"
```

| # | case | setup | checks | verdict |
|---|---|---|---|---|
| 1 | the takt: every connector set, every panel a station on | — | ✓ line completes within 48.60 s — done at 38.65 s (+38.65 s)<br>✓ every connector within 0.15 mm and 0.3° of its holes — 45 of 45<br>✓ every panel 1200 mm on — moved 1200.0 to 1200.0 mm | **pass** |
| 2 | a tray is empty<br><sub>the left tray of st2: its arm waits where it stands and the tower calls the operator</sub> | scenario tray_empty | ✓ st2/call rises within 1.00 s — at 0.00 s (+0.00 s)<br>✓ st2_left stalls at ready — waiting at st2_left/ready at 20.00 s<br>✓ never step line/done — not entered 0.00 s–20.00 s<br>✓ the other arm's connectors in their holes — 4 set by the other arm, in their holes | **pass** |
| 3 | no panel comes in<br><sub>the arms take their first connectors and wait with them at their gates</sub> | scenario no_panel | ✓ line stalls at index — waiting at line/index at 15.00 s<br>✓ never line/work — low 0.00 s–15.00 s<br>✓ no arm low over the line — no arm low over the line | **pass** |
| 4 | an emergency stop is held in<br><sub>the stop at st2: the stops are in series, no arm of the line leaves where it stands</sub> | st2/stop/estop stuck high | ✓ no robot moves — still 0.00 s–8.00 s<br>✓ never step line/index — not entered 0.00 s–8.00 s<br>✓ line/safe low — held 0.00 s–8.00 s | **pass** |
| 6 | IL-02 work: line/work := TRUE<br><sub>`line/work := TRUE` only after `(INPOS(conveyor) AND st1/panel/in_place AND st2/panel/in_place AND st3/panel/in_place AND st4/panel/in_place)`</sub> | st1/panel/in_place stuck low | ✓ line/index reached — entered index at 0.01 s (+0.01 s)<br>✓ never step line/work — not entered 0.00 s–12.00 s | **pass** |

The sheet is written with the rest of the hand-over set into
`tht_insertion_line_deliverables/` — the fits and the takt as they were
baked, the interlock tables, the handshake, the bill, the I/O list, the
layout, the line's and the stations' programs as Structured Text, the
project and the report that hashes them
([hand over the cell](hand-over.md)).

## Looking at it

`--studio` opens the baked takt in the studio. To film it the way the tour
does — from the aisle, without the studio's sensor volumes — add a scene
camera and record it
([camera video](../guides/export.md#camera-video)):

```python
import tht_insertion_line_demo as demo
from botrail import capture

line, tl = demo.bake()
line.scene.add_camera("tour", position=(0.98, -1.00, 1.42), look_at=(0.12, 1.75, 1.12), fov=44.0)
capture.record_camera(line.scene, "tour", "line.mp4")
```

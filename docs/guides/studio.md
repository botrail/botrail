# The studio

`bt.studio(scene)` serves a 3D workbench for the scene on `127.0.0.1` and
opens your browser. The studio and your Python session hold **the same
scene**: drag the TCP gizmo and IK runs live with the result visible from
Python; call `scene.set_tcp_target(...)` and the browser's robot moves.
Everything the UI does, the API does — the two are one operation model over
one wire protocol.

```python
bt.studio(scene)                          # blocks until Ctrl-C
server = bt.studio(scene, block=False)    # keep the prompt (REPL / notebook)
server.url
server.stop()
```

A studio that opens after a headless bake replays it: the demos bake the
cycle, write the USD, and only then open the studio with `--studio`, and
the dock has the cycle to play. It is the **last** bake that is replayed,
so a script that bakes more afterwards — a scenario matrix for the
report, a sweep — names the one to show:

```python
tl = scene.simulate_sequence("cycle")
runs = scene.simulate_scenarios(["cycle"])   # the FAT rows; the last is now "latest"
scene.show_timeline(tl)                      # the nominal cycle again
bt.studio(scene)
```

![The studio](../assets/studio/overview.png)

The header names the robot (a dropdown when several share the scene, driving
every panel), holds the project buttons — **Save** / **Load** are `.botrail`
[projects](projects.md), **Export .py** is `generate_python()` — and shows
the connection dot. The viewport is a full orbit camera over the cell, with
the TCP gizmo on the end-effector and the active TCP link named in the
corner badge.

The sidebar is three workflow tabs. **LAYOUT** builds the world: robot
placement, the scene tree, obstacles, sensors & devices. **MOTION** poses
and teaches the selected robot: TCP, joints, waypoints — the things used
together. **SEQUENCE** programs the cell and runs it. Sections collapse
from their headers, and the studio remembers the open tab and the sections
you keep closed. Picking in the viewport follows along — clicking an arm
raises MOTION, clicking an obstacle raises LAYOUT — except while SEQUENCE
is up, since picking a part or an arm there is how grasp steps are
authored.

## Placing the robot — ROBOT

The base pose, editable two ways: **Place base** for dragging it, or the
*place at frame* dropdown to snap it onto any named frame — the studio form of
`scene.set_robot_base_pose(*scene.frame(...))`.

## The cell inventory — SCENE

The scene tree: robots, then the world's obstacles as imported (the counter
reads e.g. *147 obj · 5 frames*), then sensors and devices. The tree is
*the* list — click an obstacle (here or in the viewport), a sensor, or a
device and its editor opens in the section below, inspector style.
Colliding obstacles read red right in the tree. Per obstacle, the eye
toggles display and the checkbox includes/excludes it from collision
checking (`set_obstacle_enabled`); removal sits in the editor form (and on
sensor/device rows).

Every row that is a line of the [bill of materials](parts-and-bom.md)
wears what it is: the model badge on a catalog arm (`UR5e`), on the tool
welded to it and the controller it needs — two rows under the arm, since
the bill names them (`arm/tool`, `arm/controller`) though nothing in the
scene draws them — on a generated conveyor, a pinned group, an I/O node.
An [item](parts-and-bom.md#items-what-is-bought-but-has-no-body) — the
bolts of a frame, a fitting — is a row too, where its name puts it
(🔩 `bolts` under `guard › hardware`): a line of the bill with nothing to
move, so selecting it opens its PART card and no gizmo.
The badges are read off `scene.bom()` as the host derives it, never
guessed from the tree, so they cannot disagree with the exported BOM; a
line nobody has identified yet wears an amber **?** — the rows
`bom.unidentified()` lists, the purchasing to-do read at a glance. The
chip at the bottom-left of the viewport names the selection's product
too (`obstacle · conv/belt · botrail BCU-400-3800`), through the group a
clicked prim belongs to.

## What it is — PART

Under the tree, **PART** is the line of the bill behind whatever is
selected — a robot, an object or the group it sits in, a sensor, a
device, a camera, a scanner, an I/O node, one of the derived rows —
read off `scene.bom()`: model and maker, the catalog reference
(`universal_robots/ur/ur5e/r2 @1d6bfc1`; click copies it, ↗ opens the
product in the catalog viewer), quantity and purchase unit, and the
specs the cell would ask of that kind of line first (payload and reach
of an arm, stroke of a gripper, length, width, speed and load of a
conveyor), with every attribute a fold away. A catalog arm's card lists
its **stack** — the tool welded on, the controller it needs or the
control box its set includes — each a card of its own; a prim inside a
pinned group reads *one of 12 — fence/east*. A line nobody has
identified says so, with the `scene.set_part(...)` that would.

![The PART section and the focus card for a catalog light curtain](../assets/studio/part.png)

A catalog line has a second layer, read from the
[catalog](robots.md#the-model-catalog) itself at the dataset revision the
cell resolved the package at — the same bytes the cell was taught on:
the product's picture (a spec pack shows its plan), the maker's page,
the datasheets and repositories the package was built from, the licence
of each set of files and whether they may be redistributed, with the
maker's note where there is one (a CAD disclaimer lives nowhere else),
the validation level (`V2`) and who reviewed it, and — for a reference
model — what its geometry is and is not. The hub is read once per
product and never waited for: with no network the card is the scene's
part alone, and *↻* tries again. A package built locally
(`Robot.from_package`) has nothing on the hub to read.

The same card sits in the viewport: the chip at the bottom-left opens
into a **focus card** with the selection's name, reference and headline
specs and a *details ▸* to this section — so a click on the arm, which
raises MOTION, still says what the arm is. Fold it with ▾ or Esc; the
studio remembers which shape you keep. Resting the pointer on a body
names it beside the cursor (`sensor · gate_curtain · KEYENCE GL-R22L`),
through the group a prim belongs to, and never over what is already
selected. On a robot it names the article under the pointer rather than
the machine as a whole: the gripper on an arm's flange reads
`tool · arm/tool · Robotiq 2F-85` — the line the bill gives it, cups
and fingers bolted onto it each their own — even while the arm it hangs
off is the selection.

### Following

The **◎** on the chip — and on the card's head — keeps the view on what
is selected, an obstacle or a robot, as it moves: play a cycle and the
part stays in the middle of the picture from its feeder to its pallet,
through hands, belts and vehicles, while the orbit and the zoom stay
yours. The chip at the viewport's top-left says what the view is on, and
lets go of it — the follow outlives the selection that began it, so
something else can be looked up meanwhile.

![The view staying on a box as the arm carries it: the follow chip at the top-left, the ◎ lit on the focus card](../assets/studio/follow.png)

Where the thing is comes from what moves it — the baked cycle's own
track while one is played or sought — so a part a display stands in for
(one drawn as an operation leaves it, or in the colour of its
temperature) is followed all the same. While it waits unseen in a
feeder the view holds, and goes to it where it comes out. From Python,
`bt.studio(scene, follow="part/7")` opens that way.

## Posing — TCP and JOINTS

The TCP panel picks the IK link (the dropdown defaults to the model's TCP
link — on the Franka that is a fingertip, so pick the hand link for grasp
work) and switches the gizmo between **Move** and **Rotate**. Dragging solves
IK continuously; collision turns the offending geometry red as you go. The
JOINTS panel is the other door into the same state: one slider per joint.

## Teaching motions — MOTION

The panel lists every motion in the scene — Python-authored ones included —
with owner and waypoint count. Pick one to edit it (picking another robot's
motion also switches the robot, so waypoints always fit), or **+ new
motion** to start another; it is created the moment its first waypoint
lands. The **×** at the end of a motion's row deletes it, name and all
([`remove_motion`](motion-planning.md#named-motions-waypoint-segments)) — a
sequence step that still starts it says so when the cell is checked. Below
sits the waypoint-segment editor, mirroring
[`add_segment`](motion-planning.md#named-motions-waypoint-segments): pose the
robot, then **+ Joint** or **+ Line** appends a segment ending at this
configuration (`upright` adds the orientation-cone constraint that keeps the
tool vertical). **Plan motion** solves the whole list rest-to-rest and plays
the preview in the timeline dock, with a tick at each segment boundary:

![A planned motion previewing in the timeline dock](../assets/studio/plan.png)

The green readout is the plan: duration, segment count, planning time. A
quick A→B check is a one-waypoint motion — pose the goal, **+ Joint**,
**Plan motion**. Trajectories planned from Python against a live session
(`plan_to_pose`) preview in the same dock.

## The process — SEQUENCE and RUN

Steps accumulate here the way `sq.step(...)` writes them: add a motion step
from a named motion, a one-second timer step, a grasp/release step for the
selected obstacle. The **RUN** section below holds everything about the
next run: with several programs authored (one per station, PLC style), its
checkboxes pick which roll together; the dropdown picks the world —
`baseline` or a Python-authored scenario delta (`add_scenario`);
the **cap** beside the button is the bake's time limit in seconds (the
engine's 120 s by default — raise it for a longer cycle; a run still
waiting past it comes back as *timed out*, which is also how a stall under
a fault scenario surfaces); **Simulate** bakes the cycle and broadcasts the
timeline to the dock:

![A baked sequence with the timeline dock](../assets/studio/sequence.png)

**⚛ physics** (beside Simulate, and on the dock) is the physics toggle. On,
the same bake runs again under the host's physics — the whole cell: every
obstacle a rigid body unless it is bolted down, every robot an articulated
body, a ground plane at z = 0 — and playback restarts from the top; off,
it runs again kinematically and restarts. A physics bake *streams*: the
host sends the tracks as they grow and playback follows, the step bands
drawing themselves as the programs advance, so a slow or long bake is
watched rather than waited for. When the programs end, the world runs on
live from where they left it, in step with the clock — the dock reads
`cycle 3.00s · world 8.25s` — until you switch the toggle off, which stops
it and bakes the programs kinematically again; the bake kept for export is
the programs' alone. The live world is watched, not kept: neither the host
nor the studio records it, so it can run for as long as you like — to see
it again, run it again. With no program baked yet, on streams the world
under gravity the same way, live from the start: whatever is unsupported
falls while an unpowered machine folds. Once playback reaches the live part, **a
body can be taken in hand** — press on a crate, a part, the wall of a
tote, a link of a folded arm and drag: a spring pulls the whole body after
the mouse (amber line and dot; red when the body is bolted down and cannot
move) until you let go. A click on the dock's bar before the live part
pauses there to review what happened, and the hand is off while you do; a
click on the live part, or ▶, follows the live world again. The world with
no program runs until you switch the toggle off, which stops it where it
stands; nothing of it is kept to replay or export. Switching on again
starts a fresh stream from the cell as authored. What "on" means is the
host's choice: `bt.studio(scene,
physics=bt.Physics(world=True, powered=False))` makes it a power cut,
`physics=False` serves the studio without physics (the toggle says so). The
label on the dock names the engine the playing bake ran under; the
browser-only session has no thread to stream from and bakes in one go (a
fixed ten seconds for the world with no program).

## The chart — SFC

**◫ SFC chart** (in RUN, or the `sfc` button on the dock) overlays the
programs on the viewport in the notation PLC programmers already read —
and everyone else reads as a flowchart: one column per program, step
boxes joined by transition bars with the condition beside each, a ◇ step
fanning into one lane per arm and rejoining below. After a Simulate the
chart is the bake's story: steps that ran are outlined, arms the world
never took are dashed out, and the guard that won is green — so a
[scenario](sequences.md) that flips a verdict shows up as the other arm
lighting up on the next Simulate.

![The SFC chart paused on an edge wait](../assets/studio/sfc.png)

During playback a token rides each program's active step, and the live
condition beside it answers *why is it waiting*: each contact turns green
as it becomes true, timers count up (`0.29/5.00s`), and edge conditions
(`↑part_at_pick`) underline while the signal is high. Just after the
token hops, the condition that released it keeps glowing at the old spot
for a beat, so the cause of every transition stays readable at playback
speed. Clicking any baked step seeks the transport to the moment it
began; the chart stays up across reloads until closed.

The chart, the ladder, the I/O table, the topology, the bill of
materials and — in a cell with a machine tool — its control are views of
**one panel** over the viewport — each is wide, and stacked they hid each
other — so opening one closes the others, and the panel's tab strip
(SFC · LD · I/O · TOPOLOGY · BOM · ROUTING · NC) switches between them.

Once the cell is wired, every atom that reads an I/O point carries the
point's address after it (`↑part_at_pick %IX100.1`), and a click on it puts
that point [in focus](#the-io-tags-tags).

## The ladder — ☰ LD

**☰ Ladder** (in RUN, or the `ld` button on the dock) is the same
programs as the SET/RST step ladder a PLC engineer would write them
into: one internal relay per step (`S0, S1, …`, each rung group under
its `S3 · pick` comment), one rung per transition — the step's contact
in series with its condition network, ending in `(S)` the next step and
`(R)` itself — entry actions as output rungs, and `elapsed` waits as
TON timers driven by the step relay. Signals are NO/NC contacts, edges
`|P|`/`|N|` contacts, `all_of`/`any_of` series/parallel contact
networks; a ◇ selection becomes one rung per guard, and rung order *is*
its priority — the scan-order first-wins the rollout implements.

![The ladder view at a routing decision](../assets/studio/ld.png)

After a Simulate the ladder is a monitor mode: the token frames the
active step's whole rung group — comment row down to its last rung, so
the box says exactly which rungs the step owns — contacts light green
while they conduct at the playhead, TON blocks count up in place
(`1.47/2.00s`), and the instant a transition fires its SET/RST coils
flash — while the rungs of arms the bake never took stay dimmed.
Clicking a step's comment row seeks the transport to the moment that
step became active.

A program's own [rungs](sequences.md#rungs-and-gates) follow its step
ladder, one group per rung (`R1 · run`): the network straight off the
rail as it was written — series, parallel, NC contacts for `not_`, a step
relay for `step_active` — and its outputs: coils, `(S)` / `(R)`, `TON` and
`CTU` blocks. On a bake a contact is lit while it conducts and a coil while
what it drives is on; the gates of the step chain are named over it
(`enable advance=1 · reset pb_reset=1 · cycles`).

A [word](sequences.md#words-and-analog-inputs) comparison is a box on the
rung with its text over it (`dp >= dp_warn`) and, on a bake, the values it
compares under it (`54.5 / 60`), green while it holds; a transfer or an
arithmetic instruction is a box output (`←`) named by its word with the
expression under it and the word's value beside it, lit while its rung
conducts.

![The filter unit's rungs: comparisons against setpoints, a millisecond count, the values at the playhead](../assets/studio/words.png)

Once the cell is wired, a contact or a coil that reads or writes an I/O
point shows the address on the wire (`%IX100.1`, `X20`) with the point's
name as its comment under it — the way a PLC's ladder reads with device
comments on — and a click on it puts that point in focus: outlined here,
in the I/O table, on its lane and on its 3D tag.

## The I/O table — ⚡ I/O

**⚡ I/O** (in RUN, or the `io` button on the dock) overlays the
[I/O map](io-map.md) the programs derive: one row per point — direction,
kind, the rule that produced it, its host, the channel it is bound to
(`UR.DI2 · %IX0.2` once bound), tag, status, the steps that write and wait
on it — and, while a bake is loaded, the **live** level of the lane behind
it at the playhead. The report's findings sit under the table; *unbound*
filters to what still needs a channel, and the magazine rows (cosmetic)
stay folded. Clicking a row puts its point [in focus](#the-io-tags-tags)
everywhere (the row, the ladder's contacts, the SFC chart's atoms, the
lane, the 3D tag) and, for a sensor or a device, selects it in the scene
tree. The assignment layer is edited here: the channel cell is a select
over the channels the point's host (and the stations uplinked to it)
offer — used ones named and greyed — **auto-assign** gives every unbound
point the first free compatible channel, and the footer declares and
undeclares points (role, kind, safety, pair). Nodes are made in Layout:
the **I/O nodes** inspector adds a PLC / robot controller / remote I/O /
safety PLC, and for the node selected in the tree edits its robots,
programs, uplink and model, and its channel table through templates
(`+ DI×8` … `+ UR standard`, with a base address that counts up). Every
edit is one message the server validates the way the Python API does, and
`generate_python` writes it all back as `add_io_node` / `bind_input` /
`declare_io`. While a [plant session](virtual-commissioning.md) streams to
the studio, the table also carries the controllers' chips and a **force**
column — `1` / `0` pin a lane like a PLC force, `×` releases it, and a
forced row is marked. A force on a belt's or a feeder's run coil holds the
device itself, as a forced output would: the belt stops (or runs) whatever
the program or the controller writes meanwhile, and the release hands it
back to their last word. A word's row shows its value in the live
column — an analog input its whole loop, `54.5 kPa · 12.72 mA · 2180`
(scaled value, loop current, module counts; `open` when the wire is
broken) — and on a live plant a number field: **W** keys the value into a
defined word once (a setpoint), **F** pins the word to it — on an analog
input, what its transmitter measures — and `×` releases the pin.

![The I/O table over the viewport, a fault scenario's stall on the dock](../assets/studio/io.png)

The scene tree lists the I/O nodes (🔌 `UR · robot controller`, with
bound / declared channel counts); selecting one opens a read-only inspector
in Layout — kind, programs, robots, uplink, and the channel table with the
point on each channel. In RUN, choosing a scenario shows what it changes;
a scenario with **faults** (`bt.io.stuck`, `bt.io.open`) lists them, and a
run under it that stalls is that scenario's answer, not a broken cell: the
last good bake stays on the dock and the diagnosis — the step that stopped
and the forced point — is shown beside it, in the same words
`simulate_scenarios` collects in `runs.errors`.

## The topology — ⌗ Topology

**⌗ Topology** (in RUN, or `topo` on the dock) draws the electrical
topology over the viewport: one lane per controller — its programs, the
stations hanging off it (`RIO1 · PROFINET`), one row per point with its
channel and address — the field side on the right (sensors, devices,
robots, field terminals), the wires between them, and the handshake
signals between controllers as vertical buses in the gutter, one per
signal, a writer tap (■) and a tap (●) per reader. Implicit hosts
(`<cell>`, `<robot>`) draw dashed; unbound rows and their wires amber and
dotted, with a count in the lane header. The layer chips filter the way
`export_topology(layers=...)` does — *functional* adds program → program
routes on the left, *io* / *network* / *wiring* / *safety* pick the
edges — and while a bake plays, every wire with a lane behind it colours
green / grey with its live level. Clicking a field node selects it in the
scene tree, a lane header selects the node, and a row lights its lane on
the dock. The layout is deterministic and never saved: the graph is the
one `export_topology` writes as DOT / Mermaid, so the figure in a design
document and this overlay cannot disagree.

![The topology of the weld line, third placement, mid-cycle](../assets/studio/topology.png)

## The bill — ▤ BOM

**▤** on the SCENE section's head (or the BOM tab of the panel) lays the
[bill of materials](parts-and-bom.md) over the viewport: every line
`scene.bom()` derives, identified or not, merged by product, in the
columns the CSV writes — category, maker, model, catalog reference,
quantity, the names it stands for — plus the attributes that have a
total, summed in the footer. Lines nobody has identified read amber;
*unidentified* cuts the table to them (the purchasing to-do,
`bom.unidentified()`), *derived* to the lines nothing in the scene draws
(tools, the controller an arm needs). Clicking a row selects what it
stands for in the scene tree, and the PART card follows. **⤓ csv**
downloads the bill as `Scene.export_bom` writes it — the same bytes.

![The bill of materials over the viewport, the arm's tool selected](../assets/studio/bom.png)

## The control — NC

A cell with a machining centre built with its axes
([machine tending](machine-tending.md#a-machine-that-runs-its-program))
has an **NC** tab, and an `nc` button on the dock after a Simulate: the
machine's control, the way its own screen shows it.

![The NC panel: the part program at the M code it waits on, the position page, the offset and tool tables](../assets/studio/nc_panel.png)

* **The program**, with the line the control is running kept in view
  (green). While it runs none it stands at a **machine function** — an M
  code the machine answers, a door, a vise, a relay that calls a robot —
  and that line is marked instead (amber) with what it waits for; an
  alarm marks it red. The lines that call the machine carry what the
  code does at their end.
* **The position page**: the axes in machine coordinates, the tool in
  the spindle, the speed, the coolant, and where the program stands —
  the block running, or the step of the machine's program that answers
  the M code.
* **The tables** an operator fills in at setup — the work offsets and the
  tools, a pocket whose entry is not the tool's own length flagged with
  the difference — and the machine's M-code table.

Scrub the timeline and the panel follows; without a baked cycle it is
the setup as it stands. Several machines get a selector.

## The I/O tags — tags

Once the cell is wired (any point bound to a channel), each sensor,
device, lamp and robot carries a **tag** in the viewport: one line per
point it owns, the address on the wire and the point's name
(`%IX100.1 part_at_pick`), the address chip green while the point is on, a
word with its value, an amber `F` while it is forced. An analog input
hangs on the obstacle named as its transmitter (`add_analog(...,
place=)`) and reads its scaled value in its unit and the loop current
(`%IW100 dp 54.5 kPa 12.72mA`). A cell with no
wiring yet shows nothing until **tags** on the dock switches them on (names
only). The tags follow what carries them — a cylinder's rod, a vehicle —
stay readable at any distance, and stack instead of overprinting their
neighbours.

![The OpenPLC pick cell waiting for its part: the 3D tags, the beam in focus, the dock's waiting line](../assets/studio/io_tags.png)

One point at a time is **in focus**: picked in the I/O table, on a ladder
contact or coil, on an SFC atom, on the dock's waiting line or in the
topology, it is outlined in all of them, on its lane and on its tag, so
`%IX100.1` reads as one thing from five views. The tags are annotations:
a camera's picture never shows them, except a video export that asks
(`bt.capture.record_camera(..., labels=True)`, and the dock's **⤓ cam**
while the tags show), and they show in a [headset](#vr-the-cell-in-a-headset)
as on the desktop.

## The timeline dock

The bottom dock is the one transport bar: every playback — a motion
preview, a baked cycle, a loaded recording — plays and scrubs here. For a
baked sequence it is a timing chart: the cycle time (*cycle 16.69s* above),
one colored band per step, and one lane per signal — internal relays,
sensors, device running-states — each lane wearing the channel chip of the
point bound to it, so the chart doubles as the addressed I/O waveform
sheet. The playback cursor drives the viewport. Under the step bar a
**waiting line** says what every program is waiting for at the playhead:
the step it stands in, the contacts of its exits that do not conduct yet
— with the address of the point each reads (`pick › arrival  %IX100.1
↑part_at_pick | 2.36/8.00s`) — and how long it has stood there; then the
bound points that are on, as address chips. **Σ waits** folds out where
the cycle's time went: each program's stays summed per exit that released
them (`3.94s ↑part_at_pick`, `2.94s done ▶place`, …) — the same rows
`tl.waits()` returns. Recordings loaded with
`play_usd_animation` — including two-robot bakes and Isaac captures — play
through the same dock.

A line's bake can carry a hundred lanes, so they never take the viewport
over: they scroll inside an area capped at a quarter of the view, and a row of
chips — *robots*, *signals*, *sensors*, *devices*, each with its count —
folds a group in or out (device outputs start folded, and sensors do too once
a cell has more than twelve). **lanes** in the dock's header hides them all,
leaving the step bar; drag the dock's top edge to size the lane area
(double-click it for the default). The browser remembers these choices.

When the cell runs as the **plant** of a controller
([virtual commissioning](virtual-commissioning.md)), the dock follows the
live plant and a **plant bar** sits over the transport: the run and its
controllers, the pace and the lag, and the hand on it — **❚❚ hold** /
**▶ run**, **⏭ scan**, the realtime **speed**, **● rec** for a clip that
lands on the dock when stopped (**live** follows the plant again). A
right-click on a lane's name sets a breakpoint on its rising edge (shift:
falling), a click on a panel button in the viewport presses it, and the
panel's lamps light with their signals. The bar counts the plant's scans
(`scan 355 · 10 ms`), and the waiting line follows the live head.

When the timeline carries a controller's **readings** — a machine's log
replayed, or a running PLC [monitored](monitoring.md) — a line over the
lanes says where they came from and how they sit against the model
(`PLC1 read from log line_io.csv · ±0.10 s · 4 deviations`), with a chip
per deviation: a click seeks there and puts the point in focus. Under each
compared lane a thin trace is what the controller read, and a red band is
where it parted from the model; the lane's name wears `≠`. The tags and the
I/O table show the read value, marked `≠` while the model says otherwise.
A live monitor's bar reads **MONITOR · read only**: the hold / scan /
speed controls, the force column and the lane breakpoints are not there,
and a command the session refused is named on the bar.

## VR — the cell in a headset

When the browser can run WebXR, a **VR** button appears at the right of the
header. It enters the cell in a headset at real scale: you stand on the floor
1.5 m from the view's target, facing it — the `view=` the studio opened with
decides where a headset wearer starts, as it decides the orbit camera. The
desktop page keeps running underneath, so a cycle playing there plays in the
headset, and **Exit VR** (the header button, or the panel's) brings the
desktop view back.

| In the headset | What it does |
|---|---|
| point the right ray at a robot or an obstacle | the label over the controller names it — kind, name, product — as the hover chip does |
| trigger | selects it; the label's second line is the selection and its product |
| left thumbstick | walks you across the floor the way you face — forward, back and sideways, as fast as the stick is pushed (up to 2 m/s), easing in and out |
| right thumbstick forward, hold, let go | throws a teleport arc; letting go lands you on the green ring (red: nothing to stand on) |
| right thumbstick left / right | snap-turns 45° about you |
| right grip near the TCP handle, hold | takes the focused robot's TCP target: the arm follows your hand (the server's IK), the handle turns red out of reach, and letting go drops it back on the real TCP |
| either grip on a thing of the cell, hold | takes it in hand: it follows the hand, turns with it, comes along as you walk, and stays where you let go. A workpiece comes alone; a piece of a part the bill of materials knows — a board of a pallet, a lamp of a stack light, a panel of a fence run — brings the whole part; what is selected comes as it is selected (the group whole, the obstacle alone) |
| either grip on a door, a drawer or a rack, hold | works it: a thing on a [hinge or a slide](scene-and-obstacles.md#doors-and-drawers) — a fence door, a refrigerator door, a dishwasher rack — swings about its axis or runs along it with the hand, as far as its range goes, and stays as you leave it. To carry the appliance, take it by its body |
| right **A** / **B** | play ⇄ pause the baked cycle / speed 1× → 2× → 4× → 8× |
| left **X** / **Y** | recenter on the launch stance / teach the pose: a joint waypoint of the motion the MOTION panel shows (its **upright** toggle applies) |
| the panel on the left controller | the playhead; play / pause, speed, **+ point**, recenter and exit VR under the trigger. Where colours mean something — a film map's microns, a casting's temperature — their key stands on the panel's top edge, the card the desktop shows in its corner |

WebXR needs a secure context. On the desktop `http://localhost` already is
one (a headset emulator in the browser works as is). A **Meta Quest** on a
USB cable needs no network between it and the PC: with developer mode on and
`adb` installed,

```bash
python examples/basics/sequence_demo.py --studio   # prints http://127.0.0.1:PORT
adb reverse tcp:PORT tcp:PORT
```

then `http://localhost:PORT/` in the headset's browser shows the VR button.
The tunnel carries the page and its websocket; it lasts one connection, so
run it again after replugging (on Linux, `no permissions` from `adb devices`
wants a udev rule for vendor `2833`). Without a cable the page has to be
HTTPS: the studio's own server speaks plain HTTP, so put a TLS proxy
(caddy's `tls internal`, or mkcert) in front of
`botrail studio cell.botrail --host 0.0.0.0 --port PORT` and accept the
certificate once in the headset. The [browser-only build](browser-only.md)
is HTTPS already on its Pages host.

The headset's budget is 13.9 ms for both eyes at 72 Hz. A one-robot cell is
comfortable; a line of multi-material cartons (thousands of draw calls) is
not yet. In VR the shadow map halves; nothing else about the picture
changes. The TCP handle is the same object the mouse gizmo drags, so a
pose taught in the headset lands in the same motion list as one taught at
the desk. A view that [follows](#following) something at the desk leaves
the headset alone — its wearer stands where they stand — and is on the
thing again after the session.

A thing in the hand is the move the gizmo makes: the scene, the collision
check (what it is pushed into turns red) and every other studio on the
cell follow it, and nothing drops — it stays where the hand left it,
turned as it was. The hand has to be on the thing, within 10 cm; the right
grip within reach of the TCP handle takes the handle instead, and what a
robot holds is not taken from it. Taking a part the recorded cycle moves
ends the replay and takes the part from where it was drawn; the recording
is still of the cell as it was, so simulate again to see the new layout
run. While a bake streams (a physics run), nothing is taken.

A door or a drawer within reach comes before the body behind it, so a hand
pressed a little into a refrigerator door still opens the door. A hinge
reads the hand's sweep about its axis and a slide its travel along it;
pulled past a stop the door waits there until the hand is back. At the
desk the same joints are sliders: select the door — or the appliance, for
all of its doors and drawers — and they appear under **Obstacles** in
LAYOUT.

## Serving details

```python
bt.studio(scene, host="127.0.0.1", port=0, open_browser=True, block=True)
```

`botrail studio cell.botrail --host 0.0.0.0 --port 8765` does the same from
the command line.

Use `view=((5.9, 4.7, 4.0), (1.25, 0.0, 0.65))` to open at a chosen
eye position and orbit target, in world metres. This sets the initial view
in the printed/opened browser URL; orbit controls remain interactive, and
`server.url` remains the base endpoint. `follow="part/7"` opens with the
view [following](#following) that obstacle or robot — the eye where `view`
has it from its target — and rides the same URL.

`port=0` picks a free port. The server binds localhost and serves the bundled
UI; in a source checkout build it first (`./scripts/build_studio.sh`) or point
`BOTRAIL_STUDIO_DIR` at a built studio `dist/`. Several browsers can connect
to one scene — they all see the same state, live. And the studio also runs
[with no server at all](browser-only.md).

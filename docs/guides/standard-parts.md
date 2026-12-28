# Standard parts and CAD geometry

Every cell has scenery nobody wants to model: the fence, the tables, the
pedestal under the robot, the racks, the conveyor's body, the pallets. `bt.parts`
generates them from parameters — as ordinary residents (boxes under a name
prefix, a frame where the next thing mounts, a device or a sensor where one
belongs) with their [part identity](parts-and-bom.md) already pinned, so the
BOM counts them and the [layout sheet](layout-and-report.md) labels each
assembly once. Change a parameter and the geometry, the BOM line and the
drawing change together.

```python
fence = bt.parts.fence(scene, "fence", path=[(-2, -2), (2, -2), (2, 2), (-2, 2)],
                       height=2.0, panel_pitch=1.0, door=(0, 2),
                       model="ST20", manufacturer="TROAX", mass_kg=12)
ped = bt.parts.pedestal(scene, "pedestal", height=0.5, position=(0, 0), model="PD-500")
scene.set_robot_base_pose(*scene.frame("pedestal/mount"))
conv = bt.parts.conveyor(scene, "conv", length=2.0, width=0.4, position=(0, 1.2, 0.7),
                         direction=(1, 0), speed=0.2, model="GVL-2000")
bt.parts.table(scene, "table", size=(1.2, 0.8, 0.75), position=(1.0, 0.0), model="HFS8-1200")
bt.parts.pallet(scene, "pallet", position=(-1.2, 0.0))
rack = bt.parts.rack(scene, "rack", size=(1.2, 0.6, 1.8), position=(-1.2, 1.2), levels=4)
bt.parts.light_curtain(scene, "lc", frm=(-1, -2), to=(1, -2), model="SL-V")
bt.parts.photoelectric(scene, "eye", frm=(0.0, 1.0, 0.75), to=(0.0, 1.4, 0.75),
                       watch=["part"], model="E3Z-D62")
```

## What each generator makes

| generator | obstacles | frame | device / sensor | parts pinned |
|---|---|---|---|---|
| [`fence`][botrail.parts.fence] | panels under `<name>/panels/`, posts under `<name>/posts/`, the door as `<name>/door` — hung on a [hinge](scene-and-obstacles.md#doors-and-drawers) of the same name, so it swings | — | — | `<name>` (`structure.fence`, qty = panels), `<name>/posts` (`structure.fence.post`, qty = posts), the door (`structure.door`) |
| [`table`][botrail.parts.table] | `<name>/top`, four legs | `<name>/top` (centre of the top face) | — | `<name>` (`structure.table`), and with a catalog `<name>/top` (the board, where the maker sells it as its own article) |
| [`pedestal`][botrail.parts.pedestal] | `<name>/base`, `<name>/column`, `<name>/top` | `<name>/mount` (the robot's base pose) | — | `<name>` (`structure.pedestal`) |
| [`frame_unit`][botrail.parts.frame_unit] | the profiles under `<name>/profiles/<section>/l<length>/` (they collide; `l800-frm` where an end is tapped), the brackets, caps and feet under `<name>/hardware/` (decoration, drawn in full detail; a pack that sells bracket sets keeps a group per article — `brackets/set`, `set_wide`, `set_tapped`; caps sold per section under `<name>/hardware/caps/<section>/`, feet per section under `feet/<section>/`), a board `<name>/top` when one is asked for; an enclosure's panels under `<name>/panels/<material>-<w>x<h>/` and its door leaf `<name>/door` (they collide) | `<name>/top` (centre of the top face), `<name>/door` (the leaf's centre) | — | `<name>` (`structure.frame`: the template and size), one line per profile length and end machining (`structure.frame.profile`, qty = members of that cut), one per hardware article (`structure.frame.hardware`: brackets counted from the joints — as sets, or with their bolts and nuts on lines of their own — caps per section, feet, panel screws), one per panel size (`structure.frame.panel`: the maker's article where the pack sells the sheet with its holes) and the door (`structure.door`) |
| [`conveyor`][botrail.parts.conveyor] | `<name>/belt`, side rails, legs | `<name>/infeed`, `<name>/outfeed` | the conveyor device `<name>`, its zone on the belt | the *device* (`conveyor`) — the body is its geometry, not a second product |
| [`rack`][botrail.parts.rack] | four uprights under `<name>/uprights/`, a board per level under `<name>/shelves/` | `<name>/level0` … upwards (the centre of each deck) | — | `<name>` (`structure.rack`), and with a catalog `<name>/shelves` (`structure.rack.shelf`, qty = levels) |
| [`cabinet`][botrail.parts.cabinet] | `<name>/body`, its plinth as `<name>/base`, the mounting plate standing inside as `<name>/plate` | `<name>/front` (centre of the door face at floor level — where an operator stands) | — | `<name>` (`structure.cabinet`), and with a catalog `<name>/base` and `<name>/plate` (`structure.cabinet.base` / `.plate` — the plinth and the plate are articles of their own) |
| [`controller`][botrail.parts.controller] | the box `<name>/body` | `<name>/front` (centre of the door face at the box's level — where somebody stands to service it) | the `robot_controller` I/O node `<name>` driving `robots=`, its `place` the box (a node the cell wired first is adopted, wiring kept) | the *node* (`robot_controller`, carrying `mount` and the robot cable length `cable_m`) — one line for the box, the node and the [controller every arm needs](parts-and-bom.md#the-bill-of-materials); with a catalog the enclosure variant's part number, mass and the maker's service clearance |
| [`pallet`][botrail.parts.pallet] | bottom boards along the length, blocks, stringers, deck boards (the EPAL 1 layout: a fork or a pallet truck enters the short side) | `<name>/top` | — | `<name>` (`pallet`, `EPAL 1` by default) |
| [`light_curtain`][botrail.parts.light_curtain] | two columns, `<name>/column_a|b` | — | the beam sensor `<name>`, spanning the gap between the lens faces (trips on anything in the field) | the *sensor* (`sensor.light_curtain`) — with a catalog the emitter/receiver pair's model number, and the range of the resolution chosen |
| [`photoelectric`][botrail.parts.photoelectric] | the sensor body `<name>/body` behind its lens; a through-beam pair adds `<name>/receiver`, a retroreflective one `<name>/reflector`; with `bracket=` the angle it stands on, `<name>/bracket` (and `<name>/receiver_bracket`) | — | the beam sensor `<name>` (trips on `watch`, and on the robot if asked) | the *sensor* (`sensor.photoelectric`), and with a catalog the reflector where the maker sells it separately; the bracket (`sensor.hardware`) as a line of its own |
| [`proximity`][botrail.parts.proximity] | the threaded barrel `<name>/body` behind the sensing face; with `bracket=` the plate it passes through, `<name>/bracket` | — | the beam sensor `<name>`, as long as the switch's sensing range (a few millimetres) | the *sensor* (`sensor.proximity`) — with a catalog the model of the size, shield and output chosen, and its range |
| [`duct`][botrail.parts.duct] | a box per straight run of the centerline under `<name>/run{i}` (runs overlap at the corners); with `catalog=` (a `cable.duct` pack) the pack's inner section sets the size | — | the routing support `<name>` — a [route](routing.md) passes it with `via=[name]`: its centerline at mid height inside, the inner section less the wall | `<name>` (`cable.duct`, carrying `length_m`, the section and the pack's identity) |
| [`power_supply`][botrail.parts.power_supply] | the box `<name>/body` on its rail | — | — | `<name>` (`power_supply`, carrying `output_v` / `output_a` — what the `current_a` of the parts at its voltage is checked against) |
| [`remote_io`][botrail.parts.remote_io] | the coupler `<name>/coupler`, a box per terminal unit `<name>/di{i}` / `<name>/do{i}` | — | the I/O node `<name>` (`remote_io`, a channel per point, hung off `uplink=`) | the coupler (`io.remote`, with `di` / `do` counts), and every unit as a line of its own |
| [`wall`][botrail.parts.wall] | a pier per solid stretch under `<name>/e{edge}_{i}`, the wall over each opening under `<name>/head/`, a column at each shared corner | `<name>/opening{edge}_{i}` (on the floor at each doorway, facing along the wall) | — | `<name>` (`structure.wall`, carrying the run's length, height and thickness) |
| [`machine_tool`][botrail.parts.machine_tool] | the enclosure under `<name>/shell/`, `<name>/bed`, `<name>/column`, `<name>/saddle`, `<name>/table`, `<name>/head`, the door leaves under `<name>/side_door/` and `<name>/front_door/`, the panel's plate | `<name>/table`, `<name>/entry`, `<name>/door/side/handle`, the panel's | the side door as a linear axis `<name>/side_door` (servo / air) with the stops `closed` / `open` as lanes, a zone per button | `<name>` (`machine_tool.vmc`), `<name>/side_door` (`machine_tool.door`, drive and stroke), the panel and its buttons — with a catalog the pack's envelope, options, door times and interface |
| [`cylinder`][botrail.parts.cylinder] | the barrel `<name>/barrel`, the rod `<name>/rod` and, with `pad=`, the plate on its tip `<name>/pad` (the rod and the pad ride the axis, and so does what it `carries=`); a guided series is a block with its guide rods `<name>/guide_a|b` and its own plate `<name>/plate`; `datum="plate"` sets it by its working face, and `lifts=` makes a cylinder that points up [carry what its plate meets](linear-motion.md#a-lifter-the-plate-takes-up-what-it-meets) | — | the linear axis `<name>` with the stops `retracted` / `extended` (each a limit-switch lane `<name>/<stop>`; `stops=("closed", "open")` names them for the machine) and the valve's coils `<name>/extend` (+ `<name>/retract` for a double solenoid) — `move_to(name, "extended")` drives it, `device_done` waits on the switch; with `encoder=True` the word lane `<name>.encoder` | the device `<name>` (`actuator.cylinder`: bore, stroke, solenoid) — one article, one line; the barrel and the rod are its body. With a catalog [the set](pneumatics.md): the model number of the bore, stroke and mounting chosen, and under it the auto switches, their brackets, the speed controllers and the valve as lines with no body |
| [`item`][botrail.parts.item] | nothing — an article with no body in the scene | — | — | `<name>` (an [item](parts-and-bom.md#items-what-is-bought-but-has-no-body)); with a catalog (an `item` pack — a speed controller, a valve) the model number of the axes chosen, its mass and its datasheet figures |
| [`stopper`][botrail.parts.stopper] | a vertical `cylinder` whose `<name>/pad` is the blade — under the belt, or beside it under a pallet's overhang — flagged a *stopper*: conveyed parts stop against it and queue (`scene.set_obstacle_stopper`), with what stands on them | — | the cylinder's axis and coil (single solenoid: `<name>/extend` raises it, dropped it falls) and switches | the device `<name>` (`actuator.stopper`) |
| [`actuator`][botrail.parts.actuator] | a single-axis electric slider: `<name>/body`, `<name>/motor` behind the origin, `<name>/table` (the table rides the axis, and so does what it `carries=`); it lies along `axis` on a seat that faces `normal` | — | the linear axis `<name>` with a stop per named position (`positions={"load": 0.0, "inspect": 0.12}`, each an in-position lane `<name>/<position>`), a position word and, with `encoder` (the default), `<name>.encoder` | the device `<name>` (`actuator.electric`) — with a catalog the stroke the size is made in, the speed the lead runs at over it, the load it carries lying or standing, and the maker's whole order as one model number |
| [`linear_guide`][botrail.parts.linear_guide] | the rail `<name>/rail` along `axis`, standing off its seat along `normal`, and the blocks `<name>/block_1` … (hand them to the axis that moves the table: `carries=`) | — | — (a guide carries; [`check_guides`][botrail.assembly.check_guides] holds the axis that moves its blocks against the rail) | the group `<name>` (`linear_motion.guide`): one set — with a catalog the size's sections, the model number by rail length and block count, the load ratings, the mass and the `travel_mm` |
| [`tower_lamp`][botrail.parts.tower_lamp] | `<name>/base`, `<name>/pole`, a lens per tier `<name>/<colour>` (`tiers={"red": "fault", "green": "running"}`, each lit while its signal is on), `<name>/cap` | — | a lamp per tier (`scene.add_lamp`) | the base (`hmi.tower_lamp`: tiers and colours) |
| [`operator_panel`][botrail.parts.operator_panel] | `<name>/plate`, a cap per button, a lens per lamp (`lamps={"fault": "red"}`, lit while its signal is on) | `<name>`, `<name>/<button>`, `<name>/<button>/press` (+Z into the panel) | a zone sensor `<name>/<button>` inside each cap, as deep as the stroke | `<name>` (`hmi.panel`), each button (`hmi.button`, head, travel, force), each lamp (`hmi.lamp`) — with a catalog the box by its positions, the buttons and the E-stop by article |
| [`vise`][botrail.parts.vise] | `<name>/body`, `<name>/jaw_fixed`, `<name>/jaw_moving` | `<name>/jaw` (the jaw floor between the jaws) | — | `<name>` (`fixture.vise`, jaw width and opening) — with a catalog the jaw width matched against the ones sold, the maximum opening from the pack |
| [`lathe`][botrail.parts.lathe] | the enclosure under `<name>/shell/`, `<name>/bed`, `<name>/rear`, `<name>/headstock`, `<name>/turret` (and `<name>/tailstock`), the front door leaf under `<name>/front_door/`, the panel's plate | `<name>/spindle` (the nose, +Z along the axis toward the tailstock), `<name>/entry`, `<name>/door/front/handle`, the panel's | the front door as a linear axis `<name>/front_door` (servo / air) with the stops `closed` / `open`, or a loose leaf with two limit switches; a zone per button | `<name>` (`machine_tool.lathe`), `<name>/front_door` (`machine_tool.door`, drive and stroke), the panel and its buttons |
| [`chuck`][botrail.parts.chuck] | `<name>/body`, `<name>/jaw0` … (proud of the face around the gripping diameter) | `<name>/face` (the face centre, +Z out along the spindle axis — a load comes in along -Z) | — | `<name>` (`fixture.chuck`, diameter, opening and jaw count) — with a catalog the diameter matched against the ones sold, the maximum opening from the pack |
| [`pallet_stand`][botrail.parts.pallet_stand] | two sections either side of the vehicle's path: `<name>/rail_l|r`, posts `<name>/post_{l|r}{f|b}`, the far-end stops `<name>/stop_l|r` | `<name>/pallet` (the seat, `support` over the floor), `<name>/entry` (on the floor at the open end, +X into the stand — a docking heading) | — | `<name>` (`structure.pallet_stand`, support and inner width; with a catalog the maker's article and the pallet it takes) |
| [`charging_station`][botrail.parts.charging_station] | `<name>/housing`, the charging plate on the floor `<name>/plate` | `<name>/dock` (on the floor at the plate's edge, +X away from the housing — where the vehicle's charging face stands) | — | `<name>` (`vehicle.charger`; with a catalog the article, mass and the current at the supply chosen) |
| [`pallet_rack`][botrail.parts.pallet_rack] | posts and beams under `<name>/unit/` (the first bay) and `<name>/ext/{i}/` (each further bay) | `<name>/bay{i}/level{j}` (the centre of every pallet seat: j = 0 the floor, then each beam top) | — | `<name>` (`structure.rack`); with a catalog `<name>/unit` (the 単体 article) and `<name>/ext` (the 連結 extensions, qty = bays − 1) |
| [`stairs`][botrail.parts.stairs] | a walkable checker-plate tread per step under `<name>/tread…`, a plate stringer and support leg each side, the handrail under `<name>/handrails/` | `<name>/foot`, `<name>/top` (author the vehicle path's z between them) | — | `<name>` (`structure.stairs`), and with a catalog `<name>/handrails` (`structure.stairs.rail`, qty = 2 sides) |
| [`tray`][botrail.parts.tray] | the tray `<name>` (collides), its foam insert `<name>/insert` (a picture), and in full detail a bent grip each side under `<name>/trim/` | `<name>/seat` (the insert's top centre — where a part sets down) | — | `<name>` (`tray`) |
| [`stage`][botrail.parts.stage] | the block `<name>` (collides; hidden in full detail behind the plate and legs under `<name>/trim/`), `<name>/insert` | `<name>/seat` | — | `<name>` (`fixture`) |
| [`carton`][botrail.parts.carton] | one box `<name>`, drawn as the library's carton | — | — | `<name>` (`workpiece`, the RSC size as its model, `mass_kg` when given) |
| [`bin`][botrail.parts.bin] | a small-load container: the floor `<name>/floor` between four walls `<name>/wall0..3` (all collide), and in full detail the library's sleeve round them under `<name>/trim/` — a KLT's ribbed `tote`, or a folding container's `orikon` (`sleeve=`, or the pack's) | `<name>/floor` (the floor's top centre — where a part sets down) | — | `<name>` (`bin`, one part on the group so a physics bake carries the five boxes as one unit; with a catalog the type number, mass and inside dimensions — `botrail/bin/klt-vda4500`, `sanko/oricon/oricon`) |
| [`roll_container`][botrail.parts.roll_container] | a roll cage (two-sided roll box pallet): the base `<name>/base` from the floor to the deck's top and the end frames `<name>/side0|1` (all collide, hidden in full detail inside the library's cage under `<name>/trim/`) — the long faces open | `<name>/deck` (the deck's top centre — where the first layer sets down) | — | `<name>` (`vehicle.cart`; with a catalog the type number, mass and load — `makitech/roll-box-pallet/mrc-s`) |
| [`mobile_rack`][botrail.parts.mobile_rack] | a goods-to-person rack a drive unit carries: four uprights `<name>/upright0..3` floor to top and nothing else under its `clearance` (a drive unit's room); `style="bins"` the inventory pod — its storage `<name>/storage` one block, drawn as the library's `pod` bins — or `"open"` a case rack — the deck `<name>/deck` with its tray, rails `<name>/rail_*` round three sides, the +x face open; `lift` raises it (carried, its feet off the floor) | `<name>/deck` (`"open"`: the tray's top centre — where a load sits) | — | `<name>` (`structure.rack`) |
| [`unit_load`][botrail.parts.unit_load] | the envelopes `<name>/pallet` and `<name>/load` (collide, hidden in full detail), the timber, cartons, film and labels under `<name>/visual/` | — | — | nothing: stock is not a purchase |
| [`marking`][botrail.parts.marking] | paint out of collision — `<name>/0`…`<name>/3` round a rect, `<name>` for a line, `<name>/0`… for its dashes | — | — | nothing (the layout sheet draws them on its ground layer) |
| [`person`][botrail.parts.person] | one box `<name>` (collides), drawn in full detail as the library's figure in `pose` (`stand`, `reach`, `pick`), scaled to `height` by its own proportions | — | — | nothing |
| [`gantry`][botrail.parts.gantry] | `<name>/post_l`, `<name>/post_r`, `<name>/beam` (collide) | `<name>/beam` (the beam's centre underside — a camera's mount) | — | `<name>` (`structure.gantry`) |
| [`prop`][botrail.parts.prop] | one mesh `<name>`: a catalog object's model (a scanned YCB object) drawn with its textures, colliding as its convex decomposition, dynamic at the pack's mass | — | — | `<name>` (the pack's category, name and maker, the catalog id, `mass_kg`) |
| [`simready`][botrail.parts.simready] | a [SimReady Central](usd-import.md#simready-central-assets) package's stage under `<name>/` — one obstacle per visible prim, drawn as it ships (textures and MDL), colliding as each prim's convex decomposition, weighing what the package authored; dynamic on request | the package's own frames (a `Grasp` scope, a mount point), moved with it | — | `<name>` (`prop` unless told otherwise, the publisher as the maker, the asset as the model, `source` = the URL at its commit, `license`, `mass_kg`) |

The rest of the table are *props*: the generic things a cell is full of and nobody
orders by part number — the tray a part waits in, the stage under a camera,
the carton, the bin, the roll cage, the rack a goods-to-person drive unit
brings, the stock on a pallet, the paint on the floor, the person a scenario
stands in the gate, the portal a camera hangs from, and the goods and scenery
a library already modelled (`prop`, `simready`). The generated ones
are built from their dimensions like everything else, drawn from the
[shape library](#shapes-a-box-cannot-draw-the-shape-library) where a box
cannot draw the thing, and `detail="plain"` keeps just the massing. The bin
is the one of them you can also order: with `catalog="botrail/bin/klt-vda4500"`
it is a VDA 4500 R-KLT — the size is matched against the seven the standard
names (300 × 200 × 147 up to 600 × 400 × 280), the walls and floor are as
thick as the inside dimensions leave, and the row carries the type number
and the mass; `catalog="sanko/oricon/oricon"` is a 三甲 folding container
(オリコン 30B / 40B / 50B / 75B), its thicker folding walls from the inside
dimensions and the pack choosing the `orikon` sleeve. So is the roll cage: with
`catalog="makitech/roll-box-pallet/mrc-s"` it is a Makitech MRC-S (800 × 600
up to 1100 × 800, 1700 tall), the deck at the maker's 243 mm.
`prop` is the other way round: the thing *is* a catalog product — one of
the YCB objects under `ycb/objects/*`, a scan with its texture and its
measured mass — and the generator only sets it down, the middle of its
footprint on the point and its underside on the face, turned by `yaw`.
The obstacle is coloured with the pack's mean albedo for the consumers
that draw no texture (the rollout's colour pictures, a USD without
materials); in the studio an authored colour never paints over a
texture.

Every generator takes `model=`, `manufacturer=` and free attributes
(`mass_kg=…`) for the part it pins — or `catalog=`, the id of a spec pack, and
then the dimensions, part numbers and mass come from the catalog and the
generator refuses a size nobody sells (see
[the model catalog](robots.md#the-model-catalog)). Each returns a
[`Built`][botrail.parts.Built] naming what it made — `built.frames`,
`built.devices`, `built.obstacles` — with `built.remove(scene)` to take the
whole thing down again.

## Drawn, and what it hits

The machining centre, vise, operator panel, table and pedestal assign simple
surface finishes by role: painted covers, exposed metal, plastic buttons and
rubber feet. Conveyor belts and rails also have separate finishes. These are
authored visual defaults, not measured manufacturer data or friction values.
Colours and geometry stay independent of the finish. Override a surface with
`scene.set_obstacle_material(name, metalness=..., roughness=...)`; overrides
survive project save/load and generated Python. A named pattern goes on the
same call — `finish="wood"`, `"checker_plate"` or `"plastic"` — and the
studio draws it over the colour at its real pitch (timber grain along a
board's length, the raised bars of tread plate, the pebble of a moulded
bin); stair treads and a bin's walls carry theirs already. Pictures a
rollout renders and a USD export keep the colour and the two knobs and
ignore the pattern. These defaults do not override
imported catalog trim; its appearance follows the existing
[import path](scene-and-obstacles.md). In `machine_tool(detail="full")`, the
doors have framed transparent panes; the hidden full leaves remain the
collision and switch-sensing envelopes, and all moving trim belongs to
`door_objects`. The skirt, the accent band, the stack light and the
operator panel's bezel are authored visual details that scale with the
generator's dimensions. They do not claim manufacturer CAD accuracy.

A catalog part is drawn the way it looks: a mesh panel as a tube frame with a
grid of wire in it, a conveyor with its rollers and drive, a rack with its
beams and braces. All of that is **decoration** — added with collision off,
under `<name>/trim/` — while the massing underneath (the panel slab, the belt,
the uprights) keeps collision and stops being drawn where the detail stands in
for it. Changing `detail` therefore never changes what a robot can hit, what
the BOM says, or what a plan gives you; it costs scene entries and nothing
else. `detail="plain"` is the bare massing, and is what a generator called
without a catalog does — there are no real sections to draw from.
[`examples/engineering/equipment_cell_demo.py`](https://github.com/botrail/botrail/blob/main/examples/engineering/equipment_cell_demo.py)
builds a cell whose fence, conveyor and rack all come from the catalog, and
prints the bill it can be ordered from;
[`examples/basics/demo.py`](https://github.com/botrail/botrail/blob/main/examples/basics/demo.py)
equips the tutorial cell the same way, next to a USD layer that keeps the
layout and the teach frames.

Where the drawing comes from is the product's business, not the generator's: a
pack can name a file of primitives and/or meshes per part (`components[].trim`, a URDF or
xacro), and the generator expands it to the size at hand with
[`load_urdf`][botrail._core.Scene.load_urdf] instead of drawing its own
shapes. One parametric file covers every size a product is sold in, so making
a fence look like *that* maker's fence is an edit to the catalog, not to
botrail. Parts the pack says nothing about keep the built-in look.

A fence's edge is split into panels of *about* `panel_pitch` (stretched so an
edge takes a whole number of them) with a post at every corner and between
panels; `door=(edge, panel)` makes that panel the door. Because the counts
come from the geometry, `panel_pitch=0.5` on the same path is twice the
panels on the BOM and twice the panels on the sheet — the same edit, seen
by every document.

Names live under the generator's `name`, so a device and its body share
one name (`conv` the device, `conv/belt` the slab): `scene.set_part("conv",
…)` then needs `kind="device"` to say which — the generators do this for
you.

## Aluminium frames from a system pack

A maker's aluminium profile system — MISUMI's HFS series, SUS's SF, item,
Bosch Rexroth — is not a product but a parts bin: profiles cut to the
millimetre, the bracket that joins two of them, the bolts and nuts a bracket
takes, caps, adjuster feet. The catalog carries it as a *frame system pack*
(`kind: spec`, generator `frame_unit`): each profile with the range and step
it is cut in and its kg/m, each piece of hardware with its article number.
What botrail adds is the arrangement.

[`frame_unit`][botrail.parts.frame_unit] builds a template from it — `table`
for now: four legs under a ring of rails, a lower ring, feet, a board if you
ask — and the BOM is the **cut list**: the unit on the group line, one line
per profile length (`HFS6-3030-1140` x2, `HFS6-3030-740` x4 …), one per
hardware article, counted from the joints. The rule is the one the makers'
own standard units follow: the two width rails on top run the full width and
sit on the legs, every other rail is butt-jointed between them two sections
short, the legs are a section shorter than the height, and every 3-member
corner is three bracketed joints. For a 620 x 480 x 570 frame on a 30 mm
section that is exactly MISUMI's published set for
`HAUBA6-3030-W620-D480-H570` — 620 x2, 560 x2, 420 x4, 540 x4, 24 brackets
and 4 caps. How the brackets are counted is the pack's: MISUMI's design
tool lists a bracket with its two bolts and two nuts as one set
(`HBLFSN6-SET`), which is the default — one line of 24 here;
`hardware="loose"` lists what the standard unit ships — the plain
bracket, 48 bolts and 48 nuts.

```python
stand = bt.parts.frame_unit(scene, "stand", (1.2, 0.8, 0.75), (1.0, 0.0),
                            catalog="misumi/hfs/6-series", finish="black")
scene.set_robot_base_pose(*scene.frame("stand/top"))
```

A length the pack does not cut is refused with the nearest one on its grid
(`length_mm=1140.3 is off the 0.5 step — nearest is 1140.5`), and a size that
leaves no room for the rails is refused before anything is placed.
[`frame_unit_plan`][botrail.parts.frame_unit_plan] is the template's
arithmetic on its own — the cut list as data, without a scene.

A rectangular profile (MISUMI's 30 x 60, `dimensions_mm: {w: 30, d: 60}`)
goes into the same template: `rails="3060"` stands the rails on edge (the
`d` side up — the legs are cut a rail's height shorter, the depth rails a
rail's width shorter each end), `legs="3060"` turns the legs' wide side
along the width, and the cut list names both profiles
(`HFS6-3060-620` x2 … `HFS6-3030-510` x4). Caps follow the section: a pack
that sells them per section (`cap_3030`, `cap_3060` …) gets one BOM line per
section (`<name>/hardware/caps/3060`), a pack with one `cap` gets one line.

The second template is the machine guard that stands on such a base:
`template="enclosure"` is the same box of twelve members with its lower
ring flush with the bottom (no feet unless asked), clad with a sheet over
every bay on the faces `panels` names (`front` −y, `back`, `left`, `right`,
`top`; default all five). `openings` cuts one opening in a face, given in
the unit's own coordinates along the face's two axes, `None` for a side
that runs to the edge; every side that stops short gets a mid-post or a
mid-rail, butt-jointed and bracketed like the rest, and the bays left
around the opening get panels. `door` hangs a leaf over a face's opening,
lapping half a member over every edge and standing 10 mm proud of the face
so it can slide over the panels beside it — `<name>/door`, with a frame of
the same name, standing closed:

```python
base = bt.parts.frame_unit(scene, "base", (1.1, 1.0, 0.74), catalog="misumi/hfs/6-series",
                           legs="6060", rails="3060", top=0.02, finish="black")
(_x, _y, top), _ = scene.frame("base/top")
guard = bt.parts.frame_unit(scene, "guard", (1.1, 1.0, 1.0), (0.0, 0.0, top),
                            catalog="misumi/hfs/6-series", template="enclosure", finish="black",
                            openings={"front": ((None, None), (None, 0.45))}, door="front")
scene.add_linear_axis("shutter", objects=["guard/door"], axis=(0, 0, 1), speed=0.25,
                      range=(0.0, 0.45), stops={"closed": 0.0, "open": 0.45})
```

The window across the front takes one mid-rail (a third `HFSB6-3030-1040`
and two more brackets), and the sheets join the bill after the frame —
one line per size, the door one line (`PC door 1070x450 t5`). `panel=` is
the thickness, `panel_material=` the sheet (PC, acrylic and PET are drawn
see-through), `door_model=` the leaf's name. How the leaf opens is the
cell's: a linear axis lifts it (as above) or slides it, and its stops are
the limit switches an interlock waits on.

How a sheet is held is `panel_mount`. `"slot"` sets it into the slots of
the members around its bay — 6 mm into each, on their centre line — and
its line is the sheet by size (`PC panel 1052x952 t5` x2: the back and the
top are the same sheet), with no part number. `"bracket"` bolts it to the
brackets in the corners of its bay, which is how a frame joined with
brackets takes a panel: the sheet is a millimetre short of the bay on every
side, stands outside the brackets flush with the frame's face, and takes
four screws into brackets tapped for them. Where the pack sells the sheet
drilled to order, the line is that article — and the default is `"bracket"`
for a sheet the pack sells, `"slot"` otherwise:

```python
guard = bt.parts.frame_unit(scene, "guard", (0.96, 1.0, 0.76), (0.0, 0.0, top),
                            catalog="misumi/hfs/6-series", template="enclosure", panel_material="PET")
# PYA4H-898-698-5-F876-G676-N5 x2, PYA4H-938-698-5-F916-G676-N5 x2, PYA4H-938-898-5-F916-G876-N5 x1
# HBLFSN6-C-SET x20 (the joints in the sheets' corners, tapped), HBLFSN6-SET x4, HCBM5-8 x20
```

The part number is the sheet: PET, long side x short side, thickness, and
the pitch of its four holes — each 11 mm in from the edge, where the
brackets' taps are. The joints in a sheet's corners become the tapped
bracket; a corner two sheets share, or one where no joint was declared,
takes a bracket of its own. A sheet the pack does not list at that size —
a strip beside a window, a wall of two metres — is still bolted, and its
line says so instead of naming an article (`PET panel 118x698 t5, 4 holes
(not a size … lists)`), the way a frame design tool marks a panel that is
outside the standard.
`examples/assembly/misumi_frame_cell_demo.py` builds a screwdriving cell
this way and sizes its guard to the program, face by face, with
[`min_clearance(to=...)`](timeline-assertions.md#clearance). Its base plate
is a [made part](parts-and-bom.md#made-parts-a-plate-has-no-part-number)
whose holes come from [what is bolted to it](assembly.md#joints-the-cell-is-built-with),
and its shutter is lifted by [an air cylinder ordered by model number](pneumatics.md)
— `cylinder(catalog=, carries=["guard/door"])` — with its switches, speed
controllers and valve on the bill under it.

For a shape no template has, [`FrameUnit`][botrail.parts.FrameUnit] takes
the members one by one — `member(tag, frm, to, section=, wide=)` in the
unit's own frame (`wide` is the axis across a rectangular member its `d`
side runs along; left out, a horizontal member stands on edge and a vertical
one turns it along x), `joint(a, b)` for every bracketed pair, `cap`, `foot`,
`panel(tag, size, at, material=)`, `door(size, at)`, `frame` — and `build()`
cuts and counts the same way.

### The bill a frame design tool gives

A frame is usually drawn in its maker's design tool, and what that tool
exports is the order: MISUMI FRAMES writes a parts list of part numbers
and counts. The frame generators aim at the same list from the same frame
— not at importing the tool's file. Three things in it are not cut
lengths:

**Brackets come as sets, and there are three of them.** `joint(a, b)` puts
one bracket in the corner the two members make that faces the middle of
the unit; `joint(a, b, toward=point)` faces it elsewhere, so a cross member
in the middle of a rail takes one either side. Where the two members share
a face of two slot rows (60 mm), the bracket is the two-row one
(`HBLFSD6-SET`); where the bracket holds a panel, the tapped one.

**End machining is part of the profile's number.** `member(..., tap="frm")`
or `tap(tag, "to")` threads an end — the hole a screw-in foot or a caster
goes into — and the article says so: `HFS6-3030-800-LTP` (the first end),
`-RTP` (the second), `-LTP-RTP`. Members of one length are separate lines
when their machining differs.

**Feet are articles too**, chosen by kind and by the leg's section:
`frame_unit(..., feet="adjuster_unit", foot=0.06)` stands the legs 60 mm
off the floor on plate adjusters (`HAJPS6` under a 30 mm leg, `HAJPS6060`
under a 60 mm one), `"caster_unit"` on caster plates, `"adjuster_pad"` on
pads that screw into the legs — which are then ordered tapped. A
combination the pack does not list is refused (a screw-in pad under a
60 mm leg, any foot under a 30 x 60 one), and `foot=` is how high the feet
hold the legs where the pack does not state it. Under a frame that stands on its lower ring, `foot(tag, end="frm")`
puts a foot under the end of a horizontal member.

MISUMI publishes the parts lists of its design cases, and they are the
yardstick. Case 041, a storage shelf of 630 x 280 x 625 — two rings of two
rails and six cross members, four posts, an adjuster under each corner —
is `HFS6-3030-220` x12, `-440` x4, `-630` x4, `HBLFSN6-SET` x56 and
`HAJPS6` x4; declared member by member, the same frame orders exactly
that. So does MISUMI's worked example of a panel on brackets: two 400 mm
and two 340 mm profiles, `HBLFSN6-C-SET` x4, `HCBM5-8` x4 and
`ACAE4H-338-338-5-F316-G316-N5`.
[`examples/assembly/frame_parts_list.py`](https://github.com/botrail/botrail/blob/main/examples/assembly/frame_parts_list.py)
builds both and prints them beside MISUMI's lists, line by line.

What a pack does not know it does not print. The current MISUMI pack
carries no height, load rating or mass for the feet and the bracket sets,
and lists panels only at sizes MISUMI's own published examples show;
polycarbonate with holes is not in it.

### Rating a rail against the maker's guide

A frame maker rates a profile by the load that bends it a set fraction of
its length — MISUMI: a thousandth, "the practical maximum load" — and its
design tool shows that load for a member you click. Say what a horizontal
member carries and botrail holds it to the same figure:

```python
base = bt.parts.frame_unit(scene, "base", (0.945, 1.0, 0.74), catalog="misumi/hfs/6-series",
                           legs="6060", rails="3060", foot=0.06,
                           loads={"rail_top_x0": {"kg": 62.5, "spread": True},
                                  "rail_top_x1": {"kg": 62.5, "spread": True}})
bt.assembly.frame_loads(scene)
# [{"unit": "base", "member": "rail_top_x0", "model": "HFS6-3060-945", "length_mm": 945.0,
#   "load_kg": 62.5, "load": "spread", "ends": "supported",
#   "deflection_mm": 0.47, "limit_mm": 0.945, "allowable_kg": 126.0}, …]
bt.assembly.check_frames(scene)     # frame_deflection_over (warning) when a rail bends past the limit
```

A load is `kg` at the member's middle, or `{"kg": …, "spread": True}`
along it; `"ends": "fixed"` rates it the way MISUMI rates a member of a
bracketed unit rather than a single profile
([`FrameUnit.load`][botrail.parts.FrameUnit.load] is the same declaration
member by member). The stiffness is the pack's — Young's modulus and the
second moment of each section, for the side that stands upright — and the
formula is the published one, so the result is the maker's guide table:
a 30 x 30 profile a metre long carries 95 N at its middle with its ends
supported. It is one member under one load. The joints, the legs and the
frame as a whole are not rated, and a unit nobody declared a load for
reports `frame_load_unknown`.

The members are the massing: boxes at the real section, which a robot can
hit. In full detail each member is drawn as an extrusion over its box, the
way a carton is drawn over its box, so the picture travels with the member
and the collision stays the box: the pack's own profile where it ships one
(a `visual` authored at the maker's real cross-section, one metre long along
+Z and centred, marked `visual_scale: length` — the generator stretches the
length to the cut and turns it along the member), and the shape library's
generic `tslot` (`tslot_2` for a 1 : 2 section) otherwise, its section
scaled to the profile's as well. Either is tinted clear or black for the
finish. Brackets, caps and feet are drawn in full detail and never
collided: a bracket sits in the inside corner of its joint, its two flanges
along the two members — the pack's own article where it ships a `visual`
for it (authored with the fold corner at the origin, one flange along +X,
the other along +Y, the width centred on Z; `dimensions_mm: {leg, width,
thickness}` size its resident), the shape library's `bracket` otherwise — and
a cap is a plate just past the cut end, the pack's own where it ships one
(authored in the section's frame, x along `w`, y along `d`, centred, the
outer face toward +Z and the pegs going −Z), a plain black plate otherwise.
Bolts and nuts sit inside the slots and are not drawn at all, but they are
still counted — as [items](parts-and-bom.md#items-what-is-bought-but-has-no-body)
of the unit (`<name>/hardware/bolts`), lines of the bill with no body in the
scene. `detail` changes what you see and nothing else. A pack's `bracket`, `cap` and `foot`
components can also name a `trim` of their own.

### Building a unit again

`frame_unit` and `FrameUnit` record themselves on the unit's part — the
template's call, or for a frame placed member by member, what was placed —
and the record travels with the project file. ([`plate`][botrail.parts.plate],
a [made part](parts-and-bom.md#made-parts-a-plate-has-no-part-number),
records itself the same way, and so do [`cylinder`][botrail.parts.cylinder],
[`actuator`][botrail.parts.actuator] and
[`linear_guide`][botrail.parts.linear_guide] — a longer stroke or a longer
rail is one `rebuild`.) So a cell that was saved and
opened again still knows that its base is a `frame_unit` of this size, not
sixty boxes:

```python
scene = bt.Scene.load_project("cell.botrail")
scene.part("base")["generator"]            # {"name": "frame_unit", "args": {"size": [0.8, 0.6, 0.72], …}}
bt.parts.rebuild(scene, "base", size=(0.9, 0.6, 0.72))
```

[`rebuild`][botrail.parts.rebuild] takes everything under the name out
([`remove`][botrail.parts.remove]) and calls the same generator with the
recorded arguments and your changes: the members, the cut list and the
bill follow. What was done to the unit after it was generated — a part
re-pinned, a door hooked to an axis — is the generator's output again, so
apply it afterwards by name, the way botrail's own state is re-applied
after a USD import. A change the pack refuses (a length it does not cut)
leaves the unit as it was. The generated Python still lists the boxes one
by one and writes the record back beside them; it does not fold them into
the generator's call, so nothing done to them since is lost.

## Bringing shapes from CAD — the Geometry Provider pattern

botrail does not model shapes, and will not: no sketches, no features, no
CAD kernel. A fence is *panels of a pitch along a path* and a table is *a
top on legs* — the meaning is what a cell verifies and what its documents
need, and the few centimetres a real profile differs by change nothing the
verifier measures.

Anything with a shape of its own comes in from the tool that owns it. The
pattern is always the same three steps:

1. **Generate or export the shape elsewhere** — CadQuery, FreeCAD, Blender,
   the vendor's CAD — as a mesh (OBJ / STL) or a USD stage.
2. **Load it as geometry** — `scene.add_mesh(name, path, position=…)`
   for one body, `scene.load_usd(stage, prefix=…)` for an assembly (its
   prims become obstacles under the prefix, its Xforms named frames).
3. **Pin what it is** — `scene.set_part(name, manufacturer=…, model=…,
   catalog=…)`, on the mesh or on the group the stage came in as.

```python
# CadQuery makes the bracket; botrail places it and knows what it is.
import cadquery as cq
bracket = cq.Workplane("XY").box(0.12, 0.08, 0.01).faces(">Z").hole(0.008)
cq.exporters.export(bracket, "bracket.obj")

scene.add_mesh("bracket", "bracket.obj", position=(0.4, 0.2, 0.75))
scene.set_part("bracket", model="BR-120", manufacturer="ACME", mass_kg=0.35)
```

The mesh collides (a cached convex decomposition), draws in the studio with
its `mtllib` colours, projects onto the layout sheet as its bounding
rectangle, and lands on the BOM as one identified line — exactly like a
generated part. What botrail keeps is the *meaning* (this is a bracket,
model BR-120, one of them, 0.35 kg, standing there); the shape stays the
provider's business, and can be regenerated there without the cell
noticing anything but the geometry.

A whole machine out of a mechanical CAD — a STEP assembly of hundreds of
parts — is the same pattern with the three steps in one call:
[`bt.cad.load_step`](step-import.md) reads the file with a CAD kernel,
stands it in the scene as a few pictures, and leaves a record for every
part under the CAD's own names.

The [model catalog](robots.md#the-model-catalog) is the same pattern with
the identity already attached: `Robot.from_catalog` (and
`catalog_package()` for non-robot packages) brings the maker's mesh *and*
its manifest, so the BOM line writes itself.

## Shapes a box cannot draw — the shape library

Some of what every cell has is neither a product nor a box: a carton with
its folded lids and tape, a pressed tray, a perforated basket, the rubber
foot under a bench leg, a bent handle, a drain hose, a machined part with
its bores, a person. botrail ships a small library of these forms — `bt.parts.SHAPES`,
unit-box USD layers under `botrail/_shapes/`, authored in
[botrail-assets](https://github.com/botrail/botrail-assets) (`workshop-shapes/`)
and vendored by `scripts/sync_shapes.py` — and two ways to use them:

```python
scene.add_box("part", (0.06, 0.06, 0.04), (0.4, 0.2, 0.9))
bt.parts.appearance(scene, "part", "workpiece", (0.06, 0.06, 0.04))   # drawn as the machined blank
bt.parts.shaped_box(scene, "tray/grip", "handle", (0.09, 0.012, 0.045),
                    (0.4, 0.34, 0.8), quaternion=q)                   # decoration, out of collision
```

[`appearance`][botrail.parts.appearance] binds the layer's mesh to an
existing obstacle, scaled to `size` — the box the shape fills — so the
collision stays the box the cell was taught against while the picture
moves, attaches, saves and exports with the resident
([an appearance over a box](scene-and-obstacles.md#an-appearance-over-a-box)).
The layer's own finishes (kraft, tape, brushed steel, rubber …) are used;
`tint=True` paints the whole shape the obstacle's colour instead, which is
what the plain `panel` is for. [`shaped_box`][botrail.parts.shaped_box] is
`add_box` out of collision plus `appearance`: the picture of a handle or a
foot beside a resident that keeps its own massing.

A shape is a form, never a dimension: the same file draws a 200 mm tray and
a 600 mm one, and nothing a cell verifies — a set-down height, a grip — lives
in it. Scale it anisotropically within reason (a tube's thickness is its
smallest side) and keep `workpiece` for near-cubic boxes, since its bores
scale with the box. A person is the exception that is never stretched:
[`person`][botrail.parts.person] scales the figure by its own proportions to
the height it is given.

| shape | draws | finishes |
|---|---|---|
| `carton` | a shipping carton: folded lids, seam, tape, label and barcode | kraft, packing tape, label paper and ink |
| `workpiece` | a chamfered machined blank with a stepped through-bore and four mounting bores | machined aluminium |
| `tray` | a pressed tray with drawn sides | brushed steel |
| `rim` | the rolled rim of a tank (open inside) | brushed steel |
| `basket` | a perforated sheet, its holes real (you see through it) | brushed steel |
| `adjuster` | a levelling foot: rubber pad, disc and threaded stem | rubber, brushed steel |
| `panel` | a laminate board with rounded corners — tint it | laminate |
| `handle` | a bent-tube grip, its opening along −Z | brushed steel |
| `hose` | a hanging drain hose | rubber |
| `tote` | the ribbed sleeve of a small-load container (a KLT): outer skin, vertical ribs, stacking rim and base band, a grip on each end, a card pocket — open inside and below, drawn a little past the plain boxes that are its walls and floor | polypropylene (tint it) |
| `tslot` | a T-slot aluminium extrusion: square section, one slot per face, a hollow core — x and y are the section, z the cut length, scaled apart so a 30 mm and a 60 mm member look alike; `frame_unit` turns z along each member | machined aluminium (tint it for the anodising) |
| `tslot_2` | the 1 : 2 rectangular member of the same family (a 30 x 60): one slot in each short face, two in each long face, a bore behind each pair and a pocket between them — x the short side, y the long one, z the cut length | machined aluminium (tint it for the anodising) |
| `bracket` | the die-cast corner bracket of a T-slot frame: two flanges at right angles with a bolt hole each and a rib down either side — the fold corner at the box's (−x, −y) corner, the flanges along +x and +y, the width on z; `frame_unit` scales it to (leg, leg, width) and sets that corner where two members meet | machined aluminium |
| `orikon` | the sleeve of a folding container (オリコン), drawn at a 50B's proportions: four folding walls with the hinge bead along the bottom, a rib frame on each long wall and a hand hole through each end wall under the rim (real holes), rounded corners, the stacking rim and an inset base band — open inside and below like `tote`; `bin(sleeve="orikon")` | polypropylene (tint it) |
| `roll_cage` | a two-sided roll cage (カゴ台車) 1.10 wide, 0.80 deep, 1.70 tall: a ribbed deck at 0.243 on a square-tube base and four 150 mm casters, a mesh frame at each end of the width (a bent tube, four rungs, vertical wires), both long faces open — `roll_container` keeps its deck proportion | zinc-plated steel, rubber |
| `pod` | the storage of a goods-to-person inventory pod, drawn 0.956 square by 1.822 tall: six tiers of fabric bins on all four faces (three to five a tier, a label on each lip) running back to an X partition, and the cap — the frame is `mobile_rack`'s, so this stretches between its base and top frames | lime-yellow fabric, labels |
| `waste_bin` | a grey waste bin 0.35 × 0.30 × 0.55: walls widening to the top, a rolled rim, a black liner folded over it — open at the top | grey plastic, liner |
| `highbay` | a round LED high-bay luminaire Ø 0.44 × 0.164: a dark housing stepping in to its driver can, the diffuser underneath — emissive, its face at the bottom of the box | housing, lit diffuser |
| `person`, `person_reach`, `person_pick` | a man in a knit top, jeans and leather shoes, facing +x: standing at ease, handling something before the hips with both hands, reaching into a bin at chest height half a metre ahead — `person` draws them at their own proportions | knit, denim, leather, skin, hair |

## Series-specific equipment trims

A catalog fence's `height` / `height_mm` is the **panel** height; a pack's
`configuration.rules.floor_gap_mm` lifts the panel off the floor and the
posts reach panel height plus that gap — in the collision slabs, the
full-detail trims and the built-in frame-and-wire fallback alike. Fence,
conveyor and cabinet trims are handed the resolved pack parameters
(including string choices such as `post_finish`) on top of their metre
arguments; a fence panel trim's origin is its **bottom centre**, already
raised, and a post trim gets the installed height.

A pack's `components[].dimensions_mm` can add conservative collision
envelopes, in both detail modes and without touching the BOM:

| Component | Fields | Effect |
| --- | --- | --- |
| conveyor `unit` | `rail_rise` | Rise above belt top; default 40, use 0 for a flat standard frame |
| conveyor `unit` | `drive_length`, `drive_drop`, `drive_overhang` | Center-drive box below the frame, overhang on local -Y; declare all three together |
| conveyor `unit` | `mid_tension_after_length`, `mid_tension_length`, `mid_tension_drop` | Long-run tension box at local X = length/4, after the declared length threshold |
| conveyor `stand` | `inset` | Distance from each belt end to the first/last support center |
| cabinet `body` | `lifting_eye_height` | Conservative top slab above the enclosure, including any base offset |
| table `frame` | `inset_length`, `inset_width` | The leg centres this far in from the board's edge, the way a maker's frame is inset; the collision legs move with them |
| table `frame` | `top_thickness` | The board that comes with the frame (a `top` component is a board sold separately) |

A field left out keeps the generator's own massing; handles, fasteners,
wire openings and foot covers need no colliders of their own.
`detail="plain"` hides the trim but keeps these envelopes, the chosen
dimensions and the BOM.

A `table` frame trim that draws the board names it `top`, and the
generator hides its own board massing behind it. An `operator_panel` pack
can ship a `box` trim, drawn in place of the plate (the operators are still
the generator's, so a press stays a press), and an operator the pack sells
no article for — a complete station's E-stop — gets no BOM line of its own.
A `screw_feeder` pack can ship a `feeder` trim, drawn in place of the body
box; its rail and nest stay the generator's.

A part that is *carried* — a workpiece — is one resident, collision and
all, so its look is not decoration beside it but a picture bound to it:
`components[].visual` names one USD prim (`<layer>#<prim path>`, authored
in the part's own frame at its size) and [`workpiece`][botrail.parts.workpiece]
binds it to the housing and the cover the way
[an appearance over a box](scene-and-obstacles.md#an-appearance-over-a-box)
is bound. The picture moves, attaches, saves and exports with the part;
`detail="plain"` keeps the generator's massing.

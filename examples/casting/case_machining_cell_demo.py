"""A machining cell: castings in on a pallet, machined and washed parts out on a belt.

The cell that takes what the die casting cell makes (`diecast_cell_demo.py`:
the CC-320 converter case, 1,964 g as cast and deburred) and makes the
part of it, in two operations and a wash:

* two Haas VF-2 (catalog pack `haas/vf/vf-2`, drawn as its reference
  model) with their automatic side windows facing each other 2.7 m apart
  — the second one turned round, because the window is sold for the
  right side only. Each is a mechanism: its table and its head are the
  joints an NC program runs on;
* between them a FANUC M-20iD/25 on a 0.30 m riser, with a **double
  hand**: two SMC MHL2-32D wide-opening air grippers back to back on
  one flange. It goes in under a raised window leaf with the next
  casting in one gripper, takes the finished one out with the other,
  turns the hand half round and sets the next one down — so a machine
  stands for one exchange, not for two trips;
* the fixtures (designs of this example). In the first the casting
  stands opening up on four rests, against three stops, held by three
  edge clamps; in the second it stands turned over on its sealing face
  on six rests, located by two dowel pins in the holes the first
  operation drilled, held by two clamps;
* a turn-over unit between the two, a rotor between two posts: the arm
  sets the part in opening up and takes it up again opening down;
* a Sugino Machine JCC 104 WIDE, a CNC high-pressure parts washer, loaded
  through an automatic front door. Its outline and mass are the maker's;
  the door, the wash room and the table are not published and are design
  values — the catalog pack's (`sugino/jcc/jcc-104-wide`) where the
  catalog has it, the same ones typed in here where it has not;
* the pallet the castings come on, a tray of six on a pallet rack behind
  a Keyence light curtain; a belt the finished parts leave on; Axelent
  fence between the machines; and the arm's R-30iB Plus cabinet, which
  also runs the turn-over unit and the belt.

**The machines' programs are G-code.** `op10` faces the sealing flange
with a 20 mm end mill, spot-faces the six board bosses, and drills the
fourteen M6 pilots, the two dowel holes and the M4 pilots; `op20`
spot-faces the four mounting pads and the two ports and drills them. Each ends by
running the cell, the way a Haas does it with M-codes and M-FIN
(`bt.tending.haas_mfin`): `M71` clamps open, `M180` window open, `M21`
call the arm (the finished part out, the next one in and held), `M70`
clamps shut, `M22` the arm lets go and leaves, `M181` window shut, `M99`
and over again. The washer speaks the generic request/acknowledge
handshake (`bt.tending.generic`), part after part. Tapping is not
modelled — the holes are their pilots — nor the washer's nozzle program,
nor coolant and chips; a clamp is a box that does not stroke, and its
time is the M-code's.

**The part is cut.** Before anything else moves, each program is run
alone on its machine (`bt.nc.check`) and the part compared with its own
drawing — the casting as cast for the first operation, the first
operation's part as drawn for the second (`examples/assets/converter_case`:
`as_cast`, `op10`, `design`) — to ±0.05 mm. Then, in the bake, the first
casting off the pallet is followed: cut on the first machine where the
arm really put it, in the stretch that machine held it (`window=`),
carried over the rotor, cut on the second starting from what the first
left (`shape=`), and compared with the design. The other castings change
shape where a machine lets go of them (`scene.show_shapes`). 59 g of the
1,964 g go as chips.

**The takt** is the first machine's: its program (68 s) and one exchange
(10 s) — a part every 78 s, against the 86 s the casting cell takes to
make a casting. The second machine and the washer wait for it.

`--setup g54_high` stands the first machine's work zero 2 mm high, as an
edge finder misread would: the face mill passes over the flange in the
air and every hole is 2 mm short. Nothing crashes, the cell runs as
before — and the dry run, the setup sheet and the part that comes out
say how much metal is left on.

The documents come out of the same source: the two part programs and
their setup sheets, the interlock tables of the machines and the washer,
the handshake as it was baked, the bill, the I/O list, the layout, the
project file — and the acceptance test (the run; the first machine's
cell-safe wire broken; a row for every row of the machines' interlock
tables) with the cell report that binds them.

Run with:  python examples/casting/case_machining_cell_demo.py [out.usdc] [--studio]
                 [--catalog-root DIR] [--setup g54_high] [--no-fat]
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from dataclasses import dataclass, field
from pathlib import Path

import botrail as bt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import _converter_case as case  # noqa: E402
import _diecast_equipment as equipment  # noqa: E402
import _machining_equipment as tooling  # noqa: E402

MM = 1e-3
Quat = tuple[float, float, float, float]
_mul, _turn = equipment._qmul, equipment._qturn

# --------------------------------------------------------------- products
MACHINE = "haas/vf/vf-2/r2"
MACHINE_SHAPE = "haas/vf/vf-2-reference/r1"
ARM = "fanuc/m20id/m20id-25/r1"
CONTROLLER = "fanuc/r-30ib-plus/cabinet/r1"
BELT = "botrail/conveyor/belt-unit/r1"
STAND = "nord_modules/pallet-rack/eu/r1"
FENCE = "axelent/fence/x-guard-classic/r2"
CURTAIN = "keyence/gl-r/series/r1"
ROBOT = "arm"
FLIP = "flip/rotor"              # the turn-over unit's mechanism
ARM_SPEEDS = [math.radians(v) for v in (210, 210, 265, 420, 420, 720)]      # M-20iD/25
SHARE, TOOL_SPEED, SETTLE = 0.7, 2.0, 0.15
STRAIGHT = 0.02                  # a straight move is cut until its joint ramps stay this near the line
FINE = 0.0005                    # ... and this near, down into a fixture and up out of it

# ------------------------------------------------------------------ cell
EXCHANGE = (0.381, 0.050)        # where a VF-2's program parks its table for the arm
OUT = 0.200                      # a fixture's middle from the table's, toward the window
GAP = 2.70                       # between the two machines' window leaves
STAND_H = 0.30                   # the arm's riser: its forearm goes in 27 mm under a raised window leaf
BASE_YAW = math.radians(-60.0)
LIFT = 0.090                     # the hand above a seat before it comes down, and where it turns
#: Sugino Machine JCC 104 WIDE (JCC-W6750F): 1,600 x 2,700 x 2,500 mm and
#: 4,300 kg as published. The door, the wash room's depth and the table
#: are not: design values — the catalog pack's, and the same ones here for
#: where the catalog cannot be reached.
WASHER_PACK = "sugino/jcc/jcc-104-wide"
WASHER = {"manufacturer": "Sugino Machine", "model": "JCC 104 WIDE", "size": (1.60, 2.70, 2.50), "mass_kg": 4300,
          "door": (0.70, 0.78, 0.74), "chamber": 1.30, "table": (0.60, 0.45, 0.78), "head": 0.75}
WASHER_FACE = 1.35               # the washer's door wall, north of the arm: as far as a machine's window
FLIP_AT = (0.26, -0.95)          # the turn-over unit from the arm's base
TRAY_AT = (-0.62, -1.20)         # the pallet's middle from the arm's base
BELT_AT = (0.74, -1.00)          # where a part is set on the belt, from the arm's base
SLOTS, SLOT_PITCH, TRAY = (3, 2), (0.36, 0.26), 0.030
BELT_SIZE, BELT_SPEED = (2.85, 0.50), 0.20
RUN = 4
# A setup stood wrong, to see what the cell says: the first machine's work
# zero entered 2 mm too high.
SETUPS = ("g54_high",)


def _yaw(angle: float) -> Quat:
    return (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def local_pack(pack: str, catalog_root: str | None = None) -> Path | None:
    configured = catalog_root or os.environ.get("BOTRAIL_CATALOG_BUILD")
    if configured:
        root = Path(configured).expanduser()
        for local in (root / pack, *sorted(root.glob(f"{pack}/r*"), reverse=True)):
            if (local / "manifest.yaml").is_file():
                return local
    return None


def pack(ref: str, catalog_root: str | None = None):
    return local_pack(ref, catalog_root) or ref


def washer_pack(catalog_root: str | None = None):
    """The washer's pack: out of a local catalog build where there is one,
    the published catalog otherwise — and `None` where neither has it:
    the washer then stands on the same figures, typed in here."""
    local = local_pack(WASHER_PACK, catalog_root)
    if local is not None:
        return local
    try:
        bt.catalog_package(WASHER_PACK)
    except (ValueError, OSError, ImportError):
        return None
    return WASHER_PACK


def machine_shape(catalog_root: str | None = None):
    local = local_pack(MACHINE_SHAPE, catalog_root)
    if local is not None:
        return local
    try:
        bt.catalog_package(MACHINE_SHAPE)
    except (ValueError, OSError, ImportError):
        return None
    return MACHINE_SHAPE


@dataclass
class Line:
    """How the cell stands in a line (`build(line=)`; on its own it has
    none). The castings go by the names the line gives them: `present`
    are the three in the cell as the run begins — in the washer, on the
    second machine, on the first — `pallet` the ones on the pallet that
    stands there, by seat, and `coming` the ones the line brings on the
    pallets after it. `picks` says where each round takes its casting
    from: (pallet, seat), the pallet that stands there counted 1. The
    rack stands with its open end to the gate, for an AMR to drive under
    it; the cell says when the last casting is off it
    (`in/empty`) and waits for the line to have stood the next one there
    (the line's word `pallets`). The pallet lies across the rack's rails as
    it does on the cell's own. The belt runs `belt_run` with each part:
    off its end, onto the line's conveyor."""

    present: tuple                               # (in the washer, on the second machine, on the first)
    pallet: dict                                 # seat -> casting, on the pallet as the run begins
    coming: tuple                                # castings the line brings later
    picks: tuple                                 # (pallet, seat) a round
    pallets: str = "line/in.pallets"             # the line's word: the pallets it has stood here
    belt_run: float = 2.60


@dataclass
class Cell:
    scene: bt.Scene
    catalog_root: str | None
    machines: dict = field(default_factory=dict)       # "a" / "b": the two VF-2
    washer: object = None
    seats: dict = field(default_factory=dict)          # station -> (origin, quat) of a casting standing there
    fixtures: dict = field(default_factory=dict)       # station -> the pieces of what it stands in
    parts: list = field(default_factory=list)
    taught: dict = field(default_factory=dict)
    base: tuple = (0.0, 0.0, 0.0)
    setup: str | None = None
    hs: dict = field(default_factory=dict)
    programs: list = field(default_factory=list)
    belt: object = None
    line: Line | None = None
    rounds: int = RUN                                  # castings the arm takes off the pallet
    first: dict = field(default_factory=dict)          # station -> the casting there as the run begins


def build(*, catalog_root: str | None = None, shape: bool = True, setup: str | None = None,
          line: Line | None = None) -> Cell:
    if setup is not None and setup not in SETUPS:
        raise ValueError(f"setup is one of {SETUPS}, not {setup!r}")
    arm_ = (bt.Robot.from_package(str(local_pack(ARM, catalog_root))) if local_pack(ARM, catalog_root)
            else bt.Robot.from_catalog(ARM))
    robot = arm_.attach_tool(tooling.double_hand(), mount="mount", tcp="axis", prefix="hand_")
    scene = bt.Scene()
    cell = Cell(scene, catalog_root, setup=setup, line=line)
    if line is not None:
        cell.rounds = len(line.picks)
    drawn = machine_shape(catalog_root) if shape else None

    # -- the two machines, their windows facing each other ---------------------
    a = bt.parts.machine_tool(scene, "vf_a", catalog=pack(MACHINE, catalog_root), exchange=EXCHANGE, axes=True,
                              shape=drawn)
    (ex, ey, ez), _ = scene.frame("vf_a/entry")
    wall = scene.obstacle_bounds("vf_a/side_door/leaf")[1][0]
    rx = wall + GAP / 2
    b = bt.parts.machine_tool(scene, "vf_b", position=(2 * rx, 2 * ey), yaw=math.pi, catalog=pack(MACHINE, catalog_root),
                              exchange=EXCHANGE, axes=True, shape=drawn)
    cell.machines = {"a": a, "b": b}
    cell.base = (rx, ey, STAND_H)

    # -- the arm ----------------------------------------------------------------
    stand = bt.parts.pedestal(scene, "stand", STAND_H, (rx, ey), model="arm riser",
                              description="riser for the tending arm (design of this example)")
    scene.add_robot(robot, name=ROBOT, base_position=cell.base, base_quaternion=_yaw(BASE_YAW))
    for name in stand.obstacles:
        scene.allow_link_obstacle_contact("base_link", name, robot=ROBOT)

    # -- the fixtures: a casting's frame on each table ---------------------------
    for tag, machine, turned in (("a", a, False), ("b", b, True)):
        (tx, ty, tz), tq = scene.frame(f"{machine.name}/table")
        middle = _add((tx, ty, tz), _turn(tq, (OUT, 0.0, 0.0)))
        # The casting's long side along the arm's reach: its x away from the arm.
        away = _mul(tq, _yaw(math.pi))
        if turned:
            origin, quat = _add(middle, (0.0, 0.0, tooling.OP20_SEAT)), tooling.turned(away)
            pieces = tooling.seat_on_face(scene, "fix_b", origin, quat)
        else:
            origin, quat = _add(middle, (0.0, 0.0, tooling.OP10_SEAT)), away
            pieces = tooling.op10_fixture(scene, "fix_a", origin, quat)
        for piece in pieces:
            scene.attach(piece, link=machine.table_link, touch_links=[machine.table_link], robot=machine.axes)
        cell.seats[tag] = (origin, quat)
        cell.fixtures[tag] = pieces

    # -- the turn-over unit -------------------------------------------------------
    fx, fy = rx + FLIP_AT[0], ey + FLIP_AT[1]
    scene.add_box("flip/base", tooling.FLIP_BASE, (fx, fy, tooling.FLIP_BASE[2] / 2), quaternion=_yaw(-math.pi / 2),
                  color=equipment.DARK)
    scene.add_robot(tooling.flip_unit(), name=FLIP, base_position=(fx, fy, 0.0), base_quaternion=_yaw(-math.pi / 2))
    scene.allow_link_obstacle_contact("frame", "flip/base", robot=FLIP)
    cell.seats["flip"] = scene.link_pose("seat", robot=FLIP)

    # -- the washer -----------------------------------------------------------------
    # Front on to the arm, loaded through its automatic front door: the wash
    # room at the front, the pump and tank unit behind it.
    ww, wl, wh = WASHER["size"]
    stands = (rx, ey + WASHER_FACE + wl / 2)
    sold = washer_pack(catalog_root)
    if sold is not None:
        washer = bt.parts.machine_tool(scene, "washer", position=stands, catalog=sold, exchange=(0.0, -0.25),
                                       panel=None)
    else:
        washer = bt.parts.machine_tool(
            scene, "washer", (ww, wl, wh), stands, door=None, front_door=WASHER["door"], front_drive="air",
            chamber=WASHER["chamber"], table=WASHER["table"], exchange=(0.0, -0.25), head_clearance=WASHER["head"],
            panel=None, detail="full", model=WASHER["model"], manufacturer=WASHER["manufacturer"],
            mass_kg=WASHER["mass_kg"])
        scene.set_part("washer", kind="group", category="machine.washer", qty=1, model=WASHER["model"],
                       manufacturer=WASHER["manufacturer"], mass_kg=WASHER["mass_kg"],
                       description="CNC high-pressure parts washing machine")
        for leaf in washer.front_doors:
            scene.set_part(leaf, kind="device", category="machine_tool.door", manufacturer=WASHER["manufacturer"],
                           model="Auto slide door", description="automatic front door, one leaf")
    cell.washer = washer
    (tx, ty, tz), tq = scene.frame("washer/table")
    # The casting's long side along the arm's reach, its x away from the arm.
    origin, quat = (tx, ty, tz + tooling.OP20_SEAT), tooling.turned(_mul(tq, _yaw(math.pi / 2)))
    cell.fixtures["wash"] = tooling.seat_on_face(scene, "wash_nest", origin, quat, clamps=False)
    cell.seats["wash"] = (origin, quat)

    # -- the pallet the castings come on -----------------------------------------------
    px, py = rx + TRAY_AT[0], ey + TRAY_AT[1]
    # In a line the rack's open end is to the gate, south, for the AMR that
    # drives under it; the pallet lies across its two rails either way.
    rack = bt.parts.pallet_stand(scene, "in_stand", (px, py), catalog=pack(STAND, catalog_root),
                                 yaw=0.0 if line is None else -math.pi / 2)
    (_, _, deck), _ = scene.frame(rack.frames[0])
    bt.parts.pallet(scene, "in_pallet", (px, py, deck), size=(1.2, 0.8, 0.144))
    scene.add_box("in_tray", (1.14, 0.74, TRAY), (px, py, deck + 0.144 + TRAY / 2), color=(0.20, 0.36, 0.55))
    seat = deck + 0.144 + TRAY + tooling.LOW + 0.001
    nx, ny = SLOTS
    slots = [(px + ((nx - 1) / 2 - i) * SLOT_PITCH[0], py + ((ny - 1) / 2 - j) * SLOT_PITCH[1], seat)
             for j in range(ny) for i in range(nx)]
    for k, slot in enumerate(slots):
        cell.seats[f"slot_{k}"] = (slot, _yaw(math.pi))

    # -- the belt the finished parts leave on ---------------------------------------------
    bx, by = rx + BELT_AT[0], ey + BELT_AT[1]
    length, width = BELT_SIZE
    belt = bt.parts.conveyor(scene, "out_belt", length, width, (bx, by - (length / 2 - 0.35)),
                             catalog=pack(BELT, catalog_root), direction=(0.0, -1.0), speed=BELT_SPEED)
    top = scene.obstacle_bounds("out_belt/belt")[1][2] if "out_belt/belt" in scene.obstacle_names else 0.9
    # Let go 3 mm over the belt: the casting's collision shape is the casting
    # as cast, 0.8 mm proud of the face it now stands on.
    cell.seats["belt"] = ((bx, by, top + 0.003), tooling.turned(_yaw(-math.pi / 2)))
    cell.belt = belt

    # -- the castings ------------------------------------------------------------------
    if line is None:
        standing = {station: f"part/{k}"
                    for k, station in enumerate(["wash", "b", "a", *(f"slot_{k}" for k in range(len(slots)))])}
        coming = []
    else:
        standing = dict(zip(("wash", "b", "a"), line.present))
        standing.update({f"slot_{seat_}": name for seat_, name in line.pallet.items()})
        coming = list(line.coming)
    cell.first = standing
    for station, name in standing.items():
        origin, quat = cell.seats[station]
        scene.add_mesh(name, case.asset("as_cast"), origin, quaternion=quat)
        cell.parts.append(name)
    for k, name in enumerate(coming):
        # The line's to bring: under the floor until it does.
        scene.add_mesh(name, case.asset("as_cast"), (float(k), 2.0, -1.0))
        cell.parts.append(name)
    for link in ("hand_" + jaw for jaw in tooling.JAWS):
        for name in cell.parts:
            scene.allow_link_obstacle_contact(link, name, robot=ROBOT)
    identify(cell)
    # A casting stands on its rests, against its stops, on its pins and in its
    # clamps: said, not found. (Its collision shape is convex pieces: under the
    # flange it is fatter than the casting.)
    for pieces in cell.fixtures.values():
        for piece in pieces:
            if piece.rsplit("/", 1)[1].split("_")[0] in ("rest", "stop", "pin", "clamp"):
                for name in cell.parts:
                    scene.allow_object_obstacle_contact(name, piece)
                    scene.allow_object_obstacle_contact(piece, name)
    return cell



def identify(cell: Cell) -> None:
    """What each thing is on the bill: the bought-in articles by their
    makers' names, what an integrator makes for the cell said as such."""
    scene = cell.scene
    g = tooling.GRIPPER
    scene.set_part(f"{ROBOT}/tool", kind="tool", category="gripper.parallel", manufacturer=g["manufacturer"],
                   model=g["model"], qty=2, mass_kg=g["mass_kg"], stroke_mm=g["stroke"] * 1e3,
                   description="two wide-opening air grippers back to back on one flange, 228 N a finger at 0.5 MPa; "
                               "the plate between them and the prongs are a design of this example")
    made = "design of this example"
    scene.set_part("flip", kind="group", category="machine.turnover", qty=1, model="turn-over unit",
                   description=f"rotor between two posts, turns the casting over between the operations ({made})")
    scene.set_part("fix_a", kind="group", category="fixture.machining", qty=1, model="CC-320 OP10 fixture",
                   description=f"plate, four rests, three stops, three edge clamps ({made})")
    scene.set_part("fix_b", kind="group", category="fixture.machining", qty=1, model="CC-320 OP20 fixture",
                   description=f"plate, six rests, two dowel pins, two edge clamps ({made})")
    scene.set_part("wash_nest", kind="group", category="fixture.machining", qty=1, model="CC-320 wash nest",
                   description=f"plate, six rests, two dowel pins ({made})")
    scene.set_part("in_tray", kind="obstacle", category="carrier.tray", model="divider tray, 6 castings",
                   description=f"tray the castings come on from the casting cell ({made})")
    scene.set_part("part", kind="group", category="workpiece", qty=len(cell.parts), model="CC-320 casting",
                   mass_kg=round(bt.casting.measure(case.asset("as_cast")).mass(case.DENSITY), 3),
                   description="converter case as cast and deburred: to be machined in two operations and washed")


def guarding(cell: Cell) -> None:
    """What is placed once the arm is taught: the fence that closes the
    cell between the machines, the light curtain where the pallet comes
    and goes, and the arm's controller — which also runs the turn-over
    unit and the belt."""
    scene, root = cell.scene, cell.catalog_root
    rx, ry, _ = cell.base
    a_wall = scene.obstacle_bounds("vf_a/side_door/leaf")[1][0]
    b_wall = 2 * rx - a_wall
    ww = WASHER["size"][0]
    north = ry + WASHER_FACE + 0.03
    south = ry - 1.95
    px, bx = rx + TRAY_AT[0], rx + BELT_AT[0]
    west, east = px - 0.80, b_wall + 0.10
    fence = pack(FENCE, root)
    # North: between each machine and the washer, and down to the second
    # machine's front.
    bt.parts.fence(scene, "fence_nw", [(a_wall, north), (rx - ww / 2, north)], catalog=fence, closed=False)
    bt.parts.fence(scene, "fence_ne", [(rx + ww / 2, north), (east, north), (east, ry + 0.70)], catalog=fence,
                   closed=False)
    # South: down from the first machine's front to the pallet's bay, on
    # from the bay to the belt, and from the belt round to the second
    # machine's back. The bay is a light curtain, not a panel; the belt
    # goes out between two posts.
    bt.parts.fence(scene, "fence_sw", [(west, ry - 0.65), (west, south)], catalog=fence, closed=False)
    bt.parts.fence(scene, "fence_s", [(px + 0.80, south), (bx - 0.26, south)], catalog=fence, closed=False)
    bt.parts.fence(scene, "fence_se", [(bx + 0.26, south), (east, south), (east, ry - 1.35)], catalog=fence,
                   closed=False)
    bt.parts.light_curtain(scene, "pallet_gate", (px - 0.72, south), (px + 0.72, south), catalog=pack(CURTAIN, root),
                           height=1.225, watch_robot=True, watch=[])
    bt.parts.controller(scene, "arm_ctrl", [ROBOT], (east + 0.60, south - 0.40), catalog=pack(CONTROLLER, root),
                        variant="a-cabinet", programs=["tend", "flip", "outfeed"], yaw=math.pi)
    # The machines' own controls: each runs its machine's side of the handshake.
    for tag in ("a", "b"):
        scene.set_part(cell.hs[tag].node, kind="io_node", category="plc", manufacturer="Haas Automation",
                       model="Next Generation Control", description="the machine's own control (part of it)")
    scene.set_part(cell.hs["wash"].node, kind="io_node", category="plc", manufacturer="FANUC", model="0i-MF Plus",
                   description="the washer's own CNC (part of it)")


# ------------------------------------------------------------------- teach
def _unwind(q: list, seed: list, limits) -> list:
    out = []
    for value, want, limit in zip(q, seed, limits):
        lo, hi = limit or (-math.inf, math.inf)
        best = value
        for turn in (-1, 1):
            other = value + turn * 2 * math.pi
            if lo - 1e-9 <= other <= hi + 1e-9 and abs(other - want) < abs(best - want):
                best = other
        out.append(best)
    return out


def solver(cell: Cell):
    scene = cell.scene
    model = scene.robot_of(ROBOT)
    limits, tool = model.joint_limits, model.tcp_link
    fingers = [tooling.OPEN, tooling.OPEN]

    def solve(name: str, pose, seed: list, *, check: bool = True) -> list:
        target, quat = pose
        scene.set_joint_positions([*seed[:6], *fingers], robot=ROBOT)
        ik = scene.set_tcp_target(target, quat, robot=ROBOT)
        if not ik.converged:
            raise RuntimeError(f"the arm cannot reach `{name}` at {tuple(round(v, 3) for v in target)}: "
                               f"{ik.pos_error * 1e3:.0f} mm short")
        q = _unwind(list(scene.joint_positions_of(ROBOT))[:6], seed, limits)
        scene.set_joint_positions([*q, *fingers], robot=ROBOT)
        if check and (hits := [f"{a[1]} x {b[1]}" for a, b in scene.check_collisions()]):
            raise RuntimeError(f"the arm fouls at `{name}`: {', '.join(hits[:6])}")
        return q

    def straight(name: str, a, b, qa: list, qb: list, within: float = STRAIGHT, depth: int = 0) -> list:
        mid_q = [(x + y) / 2 for x, y in zip(qa, qb)]
        at, _ = scene.link_pose_at(tool, [*mid_q, *fingers], robot=ROBOT)
        mid = tuple((x + y) / 2 for x, y in zip(a[0], b[0]))
        if math.dist(at, mid) <= within or depth >= 5:
            return [qb]
        middle = (mid, a[1])
        qm = solve(name, middle, mid_q)
        return (straight(name, a, middle, qa, qm, within, depth + 1)
                + straight(name, middle, b, qm, qb, within, depth + 1))

    return solve, straight


def first_of(solve, name: str, pose, seeds: list) -> list:
    failed = None
    for seed in seeds:
        try:
            return solve(name, pose, seed)
        except RuntimeError as error:
            failed = error
    raise failed


def _door(scene: bt.Scene, machine, home: dict, fraction: float) -> None:
    """Puts the door the arm comes through at `fraction` of its stroke: a
    side window's leaf, or the two leaves of a front door."""
    if machine.door is not None:
        moves = [(machine.door_objects, machine.door_axis, machine.door_travel)]
    else:
        moves = [(objects, axis, machine.front_door_travel)
                 for objects, axis in zip(machine.front_door_objects, machine.front_door_axes)]
    for objects, (ax, ay, az), travel in moves:
        d = fraction * travel
        for name in objects:
            (x, y, z), q = scene.obstacle_pose(name)
            x0, y0, z0 = home.setdefault(name, (x, y, z))
            scene.set_obstacle_pose(name, (x0 + ax * d, y0 + ay * d, z0 + az * d), q)


LEVEL = math.pi / 2              # a quarter turn about the hand's axis: both grippers level
WAIT_OUT = 0.45                  # the hand's wait, off a door's leaf
CARRY = 0.25                     # over an open seat (the pallet, the rotor, the belt) before coming down


def bearing_seeds(cell: Cell, at) -> list:
    """Joint seeds turned toward `at`: the arm forward, elbow up, the wrist a little bent."""
    world = math.atan2(at[1] - cell.base[1], at[0] - cell.base[0])
    j1 = (world - BASE_YAW + math.pi) % (2 * math.pi) - math.pi
    return [[j1, j2, j3, 0.0, j5, 0.0] for j2 in (1.0, 0.7, 0.4, 1.3) for j3 in (0.6, 0.3, 0.0, 0.9, -0.3)
            for j5 in (0.3, 0.1, 0.6, -0.2)]


def teach(cell: Cell) -> None:
    """Every pose the arm works from, solved from the seats' frames."""
    scene, taught = cell.scene, cell.taught
    solve, straight = solver(cell)
    home: dict = {}

    def enclosed(station: str, machine, take: str, place: str) -> None:
        """A machine entered through its door: wait outside with the hand
        level, in over the seat, a gripper down, onto the part and back,
        half a turn, the other gripper down, and out the same way."""
        origin, quat = cell.seats[station]
        seeds = bearing_seeds(cell, origin)
        _door(scene, machine, home, 1.0)
        over_take = tooling.hub_pose(origin, quat, take, LIFT)
        over_place = tooling.hub_pose(origin, quat, place, LIFT)
        level = (over_take[0], _mul(over_take[1], tooling.about_x(-LEVEL)))
        on_take, on_place = tooling.hub_pose(origin, quat, take), tooling.hub_pose(origin, quat, place)
        q_take = first_of(solve, f"{station}: on the part", on_take, seeds)
        q_over = solve(f"{station}: over the part", over_take, q_take)
        q_level = solve(f"{station}: in, level", level, q_over)
        q_turned = solve(f"{station}: the other gripper down", over_place, [*q_over[:5], q_over[5] + math.pi])
        q_place = solve(f"{station}: setting the next one", on_place, q_turned)
        # Outside: on the door's own line — the hand's axis — off its leaf.
        entry = "entry" if machine.door is not None else "front_entry"
        (ex, ey, _), _ = scene.frame(f"{machine.name}/{entry}")
        out = tuple(-v for v in _turn(quat, (1.0, 0.0, 0.0))[:2])       # back along the casting's long side
        along = (origin[0] - ex) * out[0] + (origin[1] - ey) * out[1]
        wait = ((origin[0] - (along - WAIT_OUT) * out[0], origin[1] - (along - WAIT_OUT) * out[1], level[0][2]), level[1])
        q_wait = solve(f"{station}: at the door", wait, q_level)
        taught[f"{station}/wait"] = q_wait
        taught[f"{station}/in"] = straight(f"{station}: through the door", wait, level, q_wait, q_level)
        taught[f"{station}/over_take"], taught[f"{station}/over_place"] = q_over, q_turned
        # Straight down into the fixture and straight up out of it: its clamps stand 2 mm off.
        taught[f"{station}/take"] = straight(f"{station}: onto the part", over_take, on_take, q_over, q_take, FINE)
        taught[f"{station}/lift"] = straight(f"{station}: the part out", on_take, over_take, q_take, q_over, FINE)
        taught[f"{station}/place"] = straight(f"{station}: the next one in", over_place, on_place, q_turned, q_place, FINE)
        taught[f"{station}/off"] = straight(f"{station}: off it", on_place, over_place, q_place, q_turned, FINE)
        taught[f"{station}/level"] = q_level
        taught[f"{station}/out"] = straight(f"{station}: out of the door", level, wait, q_level, q_wait)
        _door(scene, machine, home, 0.0)

    enclosed("a", cell.machines["a"], "b_up", "a_up")
    enclosed("b", cell.machines["b"], "a_down", "b_down")
    enclosed("wash", cell.washer, "b_down", "a_down")

    def open_seat(name: str, origin, quat, grip: str, seed: list | None = None, lift: float = CARRY) -> None:
        seeds = [seed] if seed else bearing_seeds(cell, origin)
        q_on = first_of(solve, f"{name}: on it", tooling.hub_pose(origin, quat, grip), seeds)
        taught[f"{name}/on"] = q_on
        taught[f"{name}/over"] = solve(f"{name}: over it", tooling.hub_pose(origin, quat, grip, lift), q_on)

    used = list(range(RUN)) if cell.line is None else sorted({seat_ for _, seat_ in cell.line.picks})
    for k in used:
        origin, quat = cell.seats[f"slot_{k}"]
        # One wrist for every seat of the pallet: the first one's. And high
        # over it: the hand comes across from over the rotor.
        open_seat(f"slot_{k}", origin, quat, "a_up", taught[f"slot_{used[0]}/on"] if k != used[0] else None, lift=0.62)
    # The rotor: set down the opening up, taken up again turned over.
    origin, quat = cell.seats["flip"]
    open_seat("flip_in", origin, quat, "b_up")
    scene.set_joint_positions([math.pi], robot=FLIP)
    cell.seats["flip_turned"] = scene.link_pose("seat", robot=FLIP)
    scene.set_joint_positions([0.0], robot=FLIP)
    origin, quat = cell.seats["flip_turned"]
    open_seat("flip_out", origin, quat, "b_down", taught["flip_in/over"])
    origin, quat = cell.seats["belt"]
    open_seat("belt", origin, quat, "b_down")
    taught["home"] = taught[f"slot_{used[0] if cell.line is None else cell.line.picks[0][1]}/over"]
    scene.set_joint_positions([*taught["home"], tooling.OPEN, tooling.OPEN], robot=ROBOT)



# ---------------------------------------------------------------- programs
HOLDER = bt.nc.Holder(diameter=0.040, length=0.075)
SLIM = bt.nc.Holder(diameter=0.020, length=0.130)
TOOLS = {
    "a": {1: bt.nc.end_mill(0.020, flutes=0.030, stickout=0.080, holder=HOLDER),
          2: bt.nc.drill(0.005, flutes=0.030, stickout=0.045, holder=HOLDER),
          3: bt.nc.drill(0.006, flutes=0.025, stickout=0.040, holder=HOLDER),
          4: bt.nc.drill(0.0033, flutes=0.020, stickout=0.040, holder=SLIM)},
    "b": {1: bt.nc.end_mill(0.020, flutes=0.030, stickout=0.045, holder=HOLDER),
          2: bt.nc.drill(0.0068, flutes=0.035, stickout=0.050, holder=HOLDER),
          3: bt.nc.drill(0.0105, flutes=0.045, stickout=0.060, holder=HOLDER)},
}
CALL, LEAVE = 21, 22
CELL_LINES = ["(THE NEXT PART)", "N900 M71 (CLAMPS OPEN)", "N905 M180 (WINDOW OPEN)",
              "N910 M21 (ARM - PART OUT, THE NEXT ONE IN AND HELD)", "N915 M70 (CLAMPS CLOSED)",
              "N920 M22 (ARM - LET GO AND LEAVE)", "N925 M181 (WINDOW CLOSED)", "N930 M99", "%"]
CLAMP_S = 0.6
GRIP_S = 0.3
WASH_S = 55.0
BELT_PITCH = 0.45                # the belt takes each part this far on: the next one's room


def op10(park: tuple[float, float]) -> str:
    half_x = case.LENGTH / 2 - (case.FLANGE_W + case.WALL) / 2
    half_y = case.WIDTH / 2 - (case.FLANGE_W + case.WALL) / 2
    top = case.pcb_top()
    out = ["%", "O01010 (CC-320 OP10 - SEALING FACE, BOLT AND DOWEL HOLES, BOARD BOSSES)",
           "(T1 D=20. FLAT END MILL)", "(T2 D=5. DRILL - M6 PILOT)", "(T3 D=6. DOWEL)", "(T4 D=3.3 DRILL - M4 PILOT)",
           "N10 G90 G94 G17", "N15 G21", "N20 G53 G0 Z0.",
           "(FACE THE FLANGE - ONE LAP ON ITS CENTRE LINE)",
           "N30 T1 M6", "N35 S8000 M3", "N40 G54",
           f"N45 G0 X{-half_x:.2f} Y{-case.WIDTH / 2 - 12:.2f}", "N50 G43 Z15. H1", "N55 M8", "N60 G0 Z2.",
           "N65 G1 Z0. F1500.",
           f"N70 Y{half_y:.2f} F4800.", f"N75 X{half_x:.2f}", f"N80 Y{-half_y:.2f}",
           f"N85 X{-case.LENGTH / 2 - 12:.2f}", "N90 G0 Z5.",
           "(SPOT-FACE THE BOARD BOSSES)"]
    bosses = sorted(case.pcb_bosses(), key=lambda p: (p[1], p[0] if p[1] < 0 else -p[0]))
    n = 100
    for i, (x, y) in enumerate(bosses):
        out += [f"N{n} G0 X{x:.1f} Y{y:.1f}"] + ([f"N{n + 2} G0 Z{top + 4:.1f}"] if i == 0 else [])
        out += [f"N{n + 4} G1 Z{top:.1f} F800.", f"N{n + 6} G0 Z{top + 4:.1f}"]
        n += 10
    out += [f"N{n} G0 Z15.", f"N{n + 2} M5", f"N{n + 4} G53 G0 Z0.",
            "(DRILL THE BOLT PILOTS)",
            "N200 T2 M6", "N205 S8000 M3", "N210 G54"]
    ring = sorted(case.bolts(), key=lambda p: math.atan2(p[1], p[0]))
    out += [f"N215 G0 X{ring[0][0]:.2f} Y{ring[0][1]:.2f}", "N220 G43 Z15. H2",
            f"N225 G99 G81 X{ring[0][0]:.2f} Y{ring[0][1]:.2f} Z{-case.BOLT['depth']:.1f} R2. F2000."]
    out += [f"N{230 + 2 * i} X{x:.2f} Y{y:.2f}" for i, (x, y) in enumerate(ring[1:])]
    out += ["N270 G80", "N272 G0 Z15.", "N274 M5", "N276 G53 G0 Z0.",
            "(DOWEL HOLES)",
            "N300 T3 M6", "N305 S6000 M3", "N310 G54"]
    d = case.dowels()
    out += [f"N315 G0 X{d[0][0]:.2f} Y{d[0][1]:.2f}", "N320 G43 Z15. H3",
            f"N325 G99 G81 X{d[0][0]:.2f} Y{d[0][1]:.2f} Z{-case.DOWEL['depth']:.1f} R2. F900.",
            f"N330 X{d[1][0]:.2f} Y{d[1][1]:.2f}", "N335 G80", "N340 G0 Z15.", "N345 M5", "N350 G53 G0 Z0.",
            "(DRILL THE BOARD BOSSES)",
            "N400 T4 M6", "N405 S8000 M3", "N410 G54",
            f"N415 G0 X{bosses[0][0]:.1f} Y{bosses[0][1]:.1f}", "N420 G43 Z15. H4",
            f"N425 G99 G81 X{bosses[0][0]:.1f} Y{bosses[0][1]:.1f} Z{top - case.PCB['depth']:.1f} R{top + 3.5:.1f} F800."]
    out += [f"N{430 + 2 * i} X{x:.1f} Y{y:.1f}" for i, (x, y) in enumerate(bosses[1:])]
    out += ["N450 G80", "N455 G0 Z15.", "N460 M5", "N465 M9", "N470 G53 G0 Z0.",
            f"N475 G53 G0 X{park[0] * 1e3:.1f} Y{park[1] * 1e3:.1f}", *CELL_LINES]
    return "\n".join(out) + "\n"


def op20(park: tuple[float, float]) -> str:
    seats = [(-130.0, 68.0), (-133.0, 0.0), (-130.0, -68.0), (130.0, -68.0), (133.0, 0.0), (130.0, 68.0)]
    pads = [p for p in seats if abs(p[1]) > 1]
    ports = [p for p in seats if abs(p[1]) < 1]
    floor = case.DEPTH - case.body_depth() + case.FLOOR
    out = ["%", "O01020 (CC-320 OP20 - MOUNTING PADS AND PORTS)",
           "(T1 D=20. FLAT END MILL)", "(T2 D=6.8 DRILL - M8 PILOT)", "(T3 D=10.5 DRILL - M12X1.5 PILOT)",
           "N10 G90 G94 G17", "N15 G21", "N20 G53 G0 Z0.",
           "(SPOT-FACE THE PADS AND THE PORTS)",
           "N30 T1 M6", "N35 S8000 M3", "N40 G54",
           f"N45 G0 X{seats[0][0]:.1f} Y{-seats[0][1]:.1f}", "N50 G43 Z15. H1", "N55 M8"]
    n = 60
    for x, y in seats:
        out += [f"N{n} G0 X{x:.1f} Y{-y:.1f}", f"N{n + 2} G0 Z2.", f"N{n + 4} G1 Z0. F800.", f"N{n + 6} G0 Z2."]
        n += 10
    out += [f"N{n} G0 Z15.", f"N{n + 2} M5", f"N{n + 4} G53 G0 Z0.",
            "(DRILL THE PADS)",
            "N200 T2 M6", "N205 S8000 M3", "N210 G54",
            f"N215 G0 X{pads[0][0]:.1f} Y{-pads[0][1]:.1f}", "N220 G43 Z15. H2",
            f"N225 G99 G81 X{pads[0][0]:.1f} Y{-pads[0][1]:.1f} Z{-case.PAD['depth']:.1f} R2. F1200."]
    out += [f"N{230 + 2 * i} X{x:.1f} Y{-y:.1f}" for i, (x, y) in enumerate(pads[1:])]
    out += ["N250 G80", "N252 G0 Z15.", "N254 M5", "N256 G53 G0 Z0.",
            "(DRILL THE PORTS THROUGH)",
            "N300 T3 M6", "N305 S6000 M3", "N310 G54",
            f"N315 G0 X{ports[0][0]:.1f} Y{-ports[0][1]:.1f}", "N320 G43 Z15. H3",
            f"N325 G99 G81 X{ports[0][0]:.1f} Y{-ports[0][1]:.1f} Z{-floor - 2.0:.1f} R2. F900.",
            f"N330 X{ports[1][0]:.1f} Y{-ports[1][1]:.1f}", "N335 G80", "N340 G0 Z15.", "N345 M5", "N350 M9",
            "N355 G53 G0 Z0.", f"N360 G53 G0 X{park[0] * 1e3:.1f} Y{park[1] * 1e3:.1f}", *CELL_LINES]
    return "\n".join(out) + "\n"


def seconds(scene: bt.Scene, frm: list, to: list) -> float:
    tool = scene.robot_of(ROBOT).tcp_link
    points = [scene.link_pose_at(tool, [*(a + (b - a) * i / 12 for a, b in zip(frm, to)), 0.0, 0.0], robot=ROBOT)[0]
              for i in range(13)]
    path = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    joint = max(abs(b - a) / (SHARE * v) for a, b, v in zip(frm, to, ARM_SPEEDS))
    return round(max(joint, path / TOOL_SPEED) + SETTLE, 2)


def program(cell: Cell) -> None:
    scene, taught = cell.scene, cell.taught
    S = bt.seq
    a, b, washer = cell.machines["a"], cell.machines["b"], cell.washer
    joints = scene.robot_of(ROBOT).joint_names[:6]
    grip = {"a": "hand_a_grip", "b": "hand_b_grip"}

    # -- the setups: work zero on each casting as it stands, the tools, the programs --------
    origin, _ = cell.seats["a"]
    zero = bt.nc.set_work_offset(scene, a, "G54", at=origin)
    if cell.setup == "g54_high":       # an edge finder read 2 mm above the face
        bt.nc.set_work_offset(scene, a, "G54", xyz=(zero[0], zero[1], zero[2] + 0.002))
    origin, _ = cell.seats["b"]
    bt.nc.set_work_offset(scene, b, "G54", at=_add(origin, (0.0, 0.0, case.DEPTH * MM)))
    for tag, machine in (("a", a), ("b", b)):
        for number, body in TOOLS[tag].items():
            bt.nc.set_tool(scene, machine, number, body)
    bt.nc.program(scene, "op10", op10(a.park))
    bt.nc.program(scene, "op20", op20(b.park))

    # -- the machines' side: their part programs' own, and the washer's ------------------
    in_a = [cell.first["a"], *(n for n in cell.parts if n != cell.first["a"])]
    in_b = [cell.first["b"], *(n for n in cell.parts if n != cell.first["b"])]
    relays = {CALL: "arm: part out, the next one in", LEAVE: "arm: let go and leave"}
    hs = {"a": bt.tending.haas_mfin(scene, a, "op10", parts=in_a, clamp_s=CLAMP_S, relays=relays),
          "b": bt.tending.haas_mfin(scene, b, "op20", parts=in_b, clamp_s=CLAMP_S, relays=relays),
          "wash": bt.tending.generic(scene, washer, cycle_s=WASH_S, clamp_s=CLAMP_S, cycle=True)}
    cell.hs = hs

    # -- the hand, the rotor: what each holds while its coil is on --------------------------
    for tag in ("a", "b"):
        scene.define_signal(f"hand/{tag}")
        scene.bind_grasp(f"hand/{tag}", robot=ROBOT, parts=list(cell.parts), link=f"hand_{tag}_jaw_l", reach_m=0.03,
                         touch_links=[f"hand_{tag}_jaw_l", f"hand_{tag}_jaw_r"])
    for signal in ("flip/load", "flip/clamp", "flip/go", "flip/turned", "out/placed"):
        scene.define_signal(signal)
    scene.bind_grasp("flip/clamp", robot=FLIP, parts=list(cell.parts), link="rotor", reach_m=0.03)
    for name in cell.parts:
        scene.allow_link_obstacle_contact("rotor", name, robot=FLIP)

    flip = scene.sequence("flip")
    flip.step("empty", transition=S.signal("flip/load"))
    flip.step("clamp", actions=[S.set_signal("flip/clamp")], transition=S.elapsed(GRIP_S))
    flip.step("held", transition=S.signal("flip/go"))
    flip.step("turn over", actions=[S.ramp({"turn": math.pi}, tooling.FLIP_S, robot=FLIP)])
    flip.step("turned", actions=[S.set_signal("flip/turned")], transition=S.signal("flip/load", False))
    flip.step("let go", actions=[S.set_signal("flip/clamp", False)], transition=S.elapsed(GRIP_S))
    flip.step("free", transition=S.signal("flip/go", False))
    flip.step("turn back", actions=[S.set_signal("flip/turned", False), S.ramp({"turn": 0.0}, tooling.FLIP_S, robot=FLIP)])
    flip.gates(cycle=True)

    line = cell.line
    belt = scene.sequence("outfeed")
    belt.step("wait", transition=S.signal("out/placed"))
    if line is None:
        belt.step("index", actions=[S.start("out_belt")], transition=S.elapsed(BELT_PITCH / BELT_SPEED))
        belt.step("stop", actions=[S.stop("out_belt")], transition=S.signal("out/placed", False))
    else:
        # In a line the part goes on: off the belt's end, onto the line's conveyor.
        belt.step("send", actions=[S.advance("out_belt", line.belt_run)], transition=S.device_done("out_belt"))
        belt.step("sent", transition=S.signal("out/placed", False))
    belt.gates(cycle=True)
    if line is not None:
        scene.define_word(line.pallets, 1, integer=True)
        scene.define_signal("in/empty")

    # -- the arm --------------------------------------------------------------------------
    sq = scene.sequence("tend")
    at = {"q": taught["home"]}

    def go(name: str, points, first: tuple = ()) -> None:
        points = points if isinstance(points[0], list) else [points]
        for i, q in enumerate(points):
            ramp = S.ramp(dict(zip(joints, q)), seconds(scene, at["q"], q), robot=ROBOT, check=True)
            sq.step(name if len(points) == 1 else f"{name} {i + 1}/{len(points)}",
                    actions=[*(first if i == 0 else ()), ramp])
            at["q"] = q

    def take(name: str, tag: str, value: float) -> None:
        """The jaws close, and only then is the part the hand's: a part
        taken while they still move would ride a jaw in."""
        sq.step(name, actions=[S.ramp({grip[tag]: value}, GRIP_S, robot=ROBOT)])
        sq.step(f"{name}: held", actions=[S.set_signal(f"hand/{tag}")], transition=S.immediately())

    def let_go(name: str, tag: str) -> None:
        sq.step(name, actions=[S.set_signal(f"hand/{tag}", False), S.ramp({grip[tag]: tooling.OPEN}, GRIP_S, robot=ROBOT)])

    def machine(k: int, tag: str, grip_out: str, grip_in: str, up: bool) -> None:
        """One visit to a VF-2: the finished part out with gripper `grip_out`, the next in with `grip_in`."""
        h = hs[tag]
        call, leave, fin = h.signal(f"m{CALL}"), h.signal(f"m{LEAVE}"), h.signal("m_fin")
        closed = tooling.GRIP_UP if up else tooling.GRIP_DOWN
        go(f"{k}: to {tag}", taught[f"{tag}/wait"])
        sq.step(f"{k}: wait for {tag}", transition=S.signal(call))
        go(f"{k}: into {tag}", taught[f"{tag}/in"])
        go(f"{k}: {tag} gripper down", taught[f"{tag}/over_take"])
        go(f"{k}: {tag} onto the part", taught[f"{tag}/take"])
        take(f"{k}: {tag} grip the part", grip_out, closed)
        go(f"{k}: {tag} lift the part", taught[f"{tag}/lift"])
        go(f"{k}: {tag} half a turn", taught[f"{tag}/over_place"])
        go(f"{k}: {tag} set the next one", taught[f"{tag}/place"])
        sq.step(f"{k}: {tag} loaded", actions=[S.set_signal(fin)], transition=S.signal(call, False))
        sq.step(f"{k}: {tag} wait for the clamps", actions=[S.set_signal(fin, False)], transition=S.signal(leave))
        let_go(f"{k}: {tag} let go", grip_in)
        go(f"{k}: {tag} off it", taught[f"{tag}/off"])
        go(f"{k}: {tag} level", taught[f"{tag}/level"])
        go(f"{k}: out of {tag}", taught[f"{tag}/out"])
        sq.step(f"{k}: {tag} clear", actions=[S.set_signal(fin)], transition=S.signal(leave, False))
        sq.step(f"{k}: {tag} closing", actions=[S.set_signal(fin, False)], transition=S.immediately())

    w = hs["wash"]
    sq.step("start", actions=[S.set_signal(hs["a"].signal("cell_safe")), S.set_signal(hs["b"].signal("cell_safe"))],
            transition=S.immediately())
    picks = [(1, k) for k in range(RUN)] if line is None else list(line.picks)
    for k, (pallet, seat) in enumerate(picks):
        # the pallet: the next casting, with gripper a
        if k:
            # From the belt the hand goes back over the rotor, not through it.
            go(f"{k}: back over the rotor", taught["flip_in/over"])
        if line is not None and pallet > 1:
            # The line's to bring: the arm waits clear of the gate for it.
            sq.step(f"{k}: wait for pallet {pallet}", actions=[S.set_signal("out/placed", False)],
                    transition=S.word(line.pallets) >= pallet)
        go(f"{k}: over the casting", taught[f"slot_{seat}/over"],
           first=(S.set_signal("out/placed", False), *((S.set_signal("in/empty", False),) if line is not None else ())))
        go(f"{k}: onto the casting", taught[f"slot_{seat}/on"])
        take(f"{k}: grip the casting", "a", tooling.GRIP_UP)
        go(f"{k}: lift the casting", taught[f"slot_{seat}/over"])
        if line is not None and k + 1 < len(picks) and picks[k + 1][0] != pallet:
            # The last one off this pallet: it may go.
            sq.step(f"{k}: pallet {pallet} is empty", actions=[S.set_signal("in/empty")], transition=S.immediately())
        # the first machine: OP10's part out with b, the casting in with a
        machine(k, "a", "b", "a", True)
        # the rotor: set down the opening up, taken up again turned over
        go(f"{k}: over the rotor", taught["flip_in/over"])
        go(f"{k}: into the rotor", taught["flip_in/on"])
        sq.step(f"{k}: rotor, take it", actions=[S.set_signal("flip/load")], transition=S.signal("flip/clamp"))
        let_go(f"{k}: let the rotor have it", "b")
        go(f"{k}: clear of the rotor", taught["flip_in/over"])
        sq.step(f"{k}: rotor, turn", actions=[S.set_signal("flip/go")], transition=S.signal("flip/turned"))
        go(f"{k}: onto the turned part", taught["flip_out/on"])
        take(f"{k}: grip the turned part", "b", tooling.GRIP_DOWN)
        sq.step(f"{k}: rotor, let go", actions=[S.set_signal("flip/load", False)], transition=S.signal("flip/clamp", False))
        go(f"{k}: lift it off the rotor", taught["flip_out/over"])
        sq.step(f"{k}: rotor, back", actions=[S.set_signal("flip/go", False)], transition=S.immediately())
        # the second machine: OP20's part out with a, the turned one in with b
        machine(k, "b", "a", "b", False)
        # the washer: the washed part out with b, OP20's part in with a
        go(f"{k}: to the washer", taught["wash/wait"])
        sq.step(f"{k}: wait for the washer", transition=S.signal(w.signal("ready")))
        go(f"{k}: into the washer", taught["wash/in"])
        go(f"{k}: washer, gripper down", taught["wash/over_take"])
        go(f"{k}: washer, onto the part", taught["wash/take"])
        take(f"{k}: washer, grip the part", "b", tooling.GRIP_DOWN)
        go(f"{k}: washer, lift the part", taught["wash/lift"])
        go(f"{k}: washer, half a turn", taught["wash/over_place"])
        go(f"{k}: washer, set the next one", taught["wash/place"])
        let_go(f"{k}: washer, let go", "a")
        go(f"{k}: washer, off it", taught["wash/off"])
        go(f"{k}: washer, level", taught["wash/level"])
        go(f"{k}: out of the washer", taught["wash/out"])
        sq.step(f"{k}: washer, loaded", actions=[S.set_signal(w.signal("clamp_req")), S.set_signal(w.signal("exchange_done"))],
                transition=S.signal(w.signal("ready"), False))
        sq.step(f"{k}: washer, running", actions=[S.set_signal(w.signal("clamp_req"), False),
                                                 S.set_signal(w.signal("exchange_done"), False)],
                transition=S.immediately())
        # the belt: the washed part
        go(f"{k}: over the belt", taught["belt/over"])
        go(f"{k}: onto the belt", taught["belt/on"])
        let_go(f"{k}: let the belt have it", "b")
        go(f"{k}: clear of the belt", taught["belt/over"], )
        sq.step(f"{k}: belt, take it away", actions=[S.set_signal("out/placed")], transition=S.immediately())
    go("back over the rotor", taught["flip_in/over"])
    go("home", taught["home"])
    cell.programs = ["tend", hs["a"].program, hs["b"].program, hs["wash"].program, "flip", "outfeed"]
    guarding(cell)
    scene.add_scenario("a_not_safe", faults=[bt.io.stuck(hs["a"].signal("cell_safe"), False)])


def bake(cell: Cell, max_duration: float = 600.0):
    return cell.scene.simulate_sequences(cell.programs, max_duration=max_duration)



# ----------------------------------------------------------------- the cut
HERO = "part/3"                  # the first casting off the pallet: followed cut by cut
TOLERANCE = 5e-5
#: Which casting each machine holds, clamp after clamp, and which the
#: washer washes, cycle after cycle — the order the arm brings them in.
ON_A = ["part/2", "part/3", "part/4", "part/5", "part/6"]
ON_B = ["part/1", "part/2", "part/3", "part/4", "part/5"]


def clamps(cell: Cell, tl, tag: str) -> list[tuple[float, float]]:
    """The stretches machine `tag` holds a casting for, in order."""
    return tl.signal(cell.hs[tag].signal("clamp")).high_spans()


def loaded(cell: Cell) -> tuple[list, list]:
    """Which casting each machine holds, clamp after clamp: the one that
    stands on it as the run begins, then the ones the arm brings, in the
    order it takes them (on a line: off the pallet that stands there, then
    off the ones the line brings)."""
    first, line = cell.first, cell.line
    if line is None:
        taken = [first[f"slot_{k}"] for k in range(cell.rounds)]
    else:
        seats = SLOTS[0] * SLOTS[1]
        taken = [first[f"slot_{seat_}"] if pallet == 1 else line.coming[(pallet - 2) * seats + seat_]
                 for pallet, seat_ in line.picks]
    return [first["a"], *taken], [first["b"], first["a"], *taken]


def cut(cell: Cell, tl, *, picture: bool = True, hero: str | None = None, scene: bt.Scene | None = None, own=str,
        shapes: tuple | None = None):
    """The bake with its castings machined: the hero cut stage by stage on
    both machines, measured against the drawing after each — and every
    other casting drawn as each operation leaves it. Returns the timeline
    to play, and the two operations' results for the hero.

    The hero is the first casting the arm takes, or the one said. On a
    line the cell is one of several in the line's `scene`, where what is
    its own goes by another name (`own`: the cell's name -> the line's);
    and a cell that has no hero of its own draws its castings with the
    two results another cell's hero gave (`shapes`)."""
    scene = cell.scene if scene is None else scene
    a, b = own(cell.machines["a"].axes), own(cell.machines["b"].axes)
    fixtures = {tag: [own(piece) for piece in cell.fixtures[tag]] for tag in "ab"}
    in_a, in_b = loaded(cell)
    on_a, on_b = (tl.signal(own(cell.hs[tag].signal("clamp"))).high_spans() for tag in "ab")
    if shapes is not None:
        shown, (first, second) = tl, shapes
    else:
        hero = in_a[1] if hero is None else hero
        win_a, win_b = on_a[in_a.index(hero)], on_b[in_b.index(hero)]
        if not picture:
            first = bt.nc.cut(tl, a, hero, fixtures=fixtures["a"], shape=case.asset("as_cast"), window=win_a)
            second = bt.nc.cut(tl, b, hero, fixtures=fixtures["b"], shape=first, window=win_b,
                               design=case.asset("design"), tolerance=TOLERANCE)
            return tl, first, second
        shown, first = bt.nc.animate(scene, tl, a, hero, fixtures=fixtures["a"], shape=case.asset("as_cast"),
                                     window=win_a)
        shown, second = bt.nc.animate(scene, shown, b, hero, fixtures=fixtures["b"], shape=first, window=win_b,
                                      design=case.asset("design"), tolerance=TOLERANCE)
    # The others: as cast until the first machine lets go of them, the first
    # operation's part until the second does, the finished part from there.
    washed, on_second = cell.first["wash"], cell.first["b"]
    for name in dict.fromkeys([washed, *in_b, *in_a]):
        if name == hero:
            continue
        stages = []
        if name in in_a and in_a.index(name) < len(on_a) and on_a[in_a.index(name)][1] < tl.duration - 1e-6:
            stages.append((on_a[in_a.index(name)][1], first.part))
        elif name in (washed, on_second):
            stages.append((0.0, first.part))          # machined before the bake begins
        if name in in_b and in_b.index(name) < len(on_b) and on_b[in_b.index(name)][1] < tl.duration - 1e-6:
            stages.append((on_b[in_b.index(name)][1], second.part))
        elif name == washed:
            stages = [(0.0, second.part)]
        if stages:
            shown = scene.show_shapes(shown, name, stages)
    return shown, first, second



# -------------------------------------------------------------- the setups
def dry_runs(cell: Cell) -> dict:
    """Each part program on its machine alone, before anything else in the
    cell moves: timed, cut and measured against its own drawing — the
    first operation on the casting as cast, the second on the first
    operation's part as drawn."""
    scene = cell.scene
    a, b = cell.machines["a"], cell.machines["b"]
    return {
        "op10": bt.nc.check(scene, a, "op10", stock=ON_A[0], fixtures=cell.fixtures["a"], shape=case.asset("as_cast"),
                            design=case.asset("op10"), tolerance=TOLERANCE),
        "op20": bt.nc.check(scene, b, "op20", stock=ON_B[0], fixtures=cell.fixtures["b"], shape=case.asset("op10"),
                            design=case.asset("design"), tolerance=TOLERANCE),
    }


def setup_sheets(cell: Cell, runs: dict) -> dict:
    """The two setup sheets, written up from the dry runs."""
    scene = cell.scene
    a, b = cell.machines["a"], cell.machines["b"]
    return {
        "op10": bt.nc.setup_sheet(scene, a, "op10", stock=ON_A[0], fixtures=cell.fixtures["a"], run=runs["op10"],
                                  title="VF-2 (first machine) — CC-320 converter case, OP10"),
        "op20": bt.nc.setup_sheet(scene, b, "op20", stock=ON_B[0], fixtures=cell.fixtures["b"], run=runs["op20"],
                                  title="VF-2 (second machine) — CC-320 converter case, OP20"),
    }


def takt(tl, machine: str = "vf_a") -> float:
    """The cell's takt: from one call of the arm by the first machine to the next."""
    calls = sorted(a for name, a, _ in tl.step_spans if name.startswith(f"{machine}/N910 M21") and "done" not in name)
    gaps = [b - a for a, b in zip(calls, calls[1:])]
    return sum(gaps) / len(gaps) if gaps else float("nan")


def on_the_belt(cell: Cell, tl) -> list[str]:
    """The parts the bake leaves on the belt."""
    lo, hi = cell.scene.obstacle_bounds("out_belt/belt")
    out = []
    for name in cell.parts:
        try:
            (x, y, z), _ = tl.object_pose(name, tl.duration)
        except ValueError:
            continue
        if lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1]:
            out.append(name)
    return out


# ------------------------------------------------------------- hand-over
NOT_SAFE = "N905 M180 door open ALARM — the cell is not safe or the front door is open"
GATE_S = 110.0                   # an interlock's row: one takt and a half at its gate


def fat_cases(cell: Cell, horizon: float) -> list:
    """The cell's acceptance test: the run as it should go, the first
    machine's cell-safe wire broken, and a row for every row of the two
    machines' interlock tables."""
    scene, V = cell.scene, bt.vc
    hs = cell.hs

    def four_out(tl, t0, t1):
        out = on_the_belt(cell, tl)
        return len(out) == RUN, f"{len(out)} parts on the belt ({', '.join(out)})"

    def in_takt(tl, t0, t1):
        got = takt(tl)
        return got <= 86.0, f"takt {got:.1f} s"

    gates = [gate for tag in ("a", "b") for gate in V.interlock_tests(scene, hs[tag].program, sequences=cell.programs)]
    for gate in gates:
        gate.for_ = GATE_S
    return [
        V.TestCase("the run: a part a takt", expect=[V.cycle_within(horizon, program="tend"),
                                                      V.check(four_out, f"{RUN} parts out on the belt"),
                                                      V.check(in_takt, "a part every 86 s or sooner")]),
        V.TestCase("the first machine's cell-safe wire broken", scenario="a_not_safe", for_=GATE_S,
                   expect=[V.stalls(hs["a"].program, at=NOT_SAFE), V.stalls("tend")],
                   notes="M180 alarms, the window stays shut, the arm waits at it with the casting in hand"),
        *gates,
    ]


def deliver(cell: Cell, tl, out: Path, runs: dict, *, fat: bool = True):
    """The cell's documents, written into `out` from the one source: both
    part programs and their setup sheets, the bill, the I/O list, the
    handshake as it was baked, the interlock tables of the machines and
    the washer, the drawing, the project — and the acceptance test with
    the report that binds them. Returns the files and the FAT."""
    out.mkdir(parents=True, exist_ok=True)
    scene, hs = cell.scene, cell.hs
    files: list[Path] = []

    def write(name: str, fn) -> Path:
        path = out / name
        fn(path)
        files.append(path)
        return path

    sheets = setup_sheets(cell, runs)
    for op in ("op10", "op20"):
        write(f"case_machining_{op}.nc", lambda p, op=op: p.write_text(scene.nc_program(op)))
        write(f"case_machining_{op}_setup.md", lambda p, op=op: p.write_text(sheets[op]))
    write("case_machining_interlocks.md",
          lambda p: scene.export_interlocks(p, [hs["a"].program, hs["b"].program, hs["wash"].program]))
    write("case_machining_handshake.md", tl.export_handshake_spec)
    write("case_machining_bom.md", scene.export_bom)
    write("case_machining_bom.csv", scene.export_bom)
    write("case_machining_io.csv", scene.export_io_list)
    write("case_machining_layout.svg", lambda p: scene.export_layout(p, scale=60, title="Converter case machining cell"))
    write("case_machining.botrail", scene.save_project)
    sheet = None
    if fat:
        horizon = round(tl.duration + 20.0, 1)
        sheet = bt.vc.run_fat(scene, fat_cases(cell, horizon), cell.programs, horizon=horizon,
                              title="Converter case machining cell FAT")
        write("case_machining_fat.md", sheet.save)
        report = scene.cell_report({"baseline": tl}, deliverables=files, title="Converter case machining cell",
                                   sections=[sheet.section()])
        report.save(out / "case_machining_report.md")
        files.append(out / "case_machining_report.md")
    return files, sheet


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", nargs="?", default=str(HERE / "case_machining_cell.usdc"))
    parser.add_argument("--catalog-root", default=None,
                        help="a local catalog build to read the machines, the arm and the cell's articles from, "
                             "instead of the published catalog")
    parser.add_argument("--setup", choices=SETUPS, default=None,
                        help="stand the setup wrong: the first machine's work zero 2 mm high")
    parser.add_argument("--no-fat", action="store_true", help="leave the acceptance test out of the documents")
    parser.add_argument("--studio", action="store_true")
    args = parser.parse_args()

    cell = build(catalog_root=args.catalog_root, setup=args.setup)
    teach(cell)
    program(cell)
    scene = cell.scene
    # The dry runs come first, as they do at the machines: each program
    # alone, timed, cut and measured against its own drawing.
    runs = dry_runs(cell)
    for op, run in runs.items():
        print(f"  {run.summary()}")
        print("  " + run.machining.summary().replace("\n", "\n  "))

    tl = bake(cell)
    print(f"baked {tl.duration:.1f} s: takt {takt(tl):.1f} s, {len(on_the_belt(cell, tl))} parts out on the belt")
    for robot, label in ((ROBOT, "arm"), (cell.machines["a"].axes, "first machine"),
                         (cell.machines["b"].axes, "second machine")):
        print(f"  {label}: {tl.utilization(robot) * 100:.0f} % moving")
    washing = sum(b - a for a, b in tl.signal(cell.hs["wash"].signal("running")).high_spans()) / tl.duration
    print(f"  washer: {washing * 100:.0f} % running")
    clearance = tl.min_clearance(dt=0.05)
    pair = f" ({clearance.pair[0]} x {clearance.pair[1]})" if clearance.pair else ""
    print(f"min clearance over the run: {float(clearance) * 1e3:.1f} mm at {clearance.t:.2f}s{pair}")

    out_dir = Path(args.out).with_name("case_machining_cell_deliverables")
    files, sheet = deliver(cell, tl, out_dir, runs, fat=not args.no_fat)
    print(f"wrote {len(files)} documents to {out_dir}/")
    if sheet is not None:
        print(f"FAT: {'ok' if sheet.ok else 'FAILED'}")

    # The same run with the castings machined in it: the first one off the
    # pallet cut stage by stage on both machines, where the arm put it.
    shown, first, second = cut(cell, tl)
    print("  " + first.summary().replace("\n", "\n  "))
    print("  " + second.summary().replace("\n", "\n  "))
    # Five and a half minutes of the cell, a casting cut stage by stage: 30
    # frames a second keeps the recording to some 70 MB.
    warnings = shown.export_usd(args.out, fps=30)
    print(f"wrote {args.out}" + (f" ({warnings})" if warnings else ""))
    if args.studio:
        scene.show_timeline(shown)
        bt.studio(scene)


if __name__ == "__main__":
    main()

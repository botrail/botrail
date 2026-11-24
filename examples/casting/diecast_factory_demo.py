"""A die casting line: the three cells of these examples on one floor.

    ingots in ─► casting cell ─► [pallet, AMR] ─► machining cell ×2 ─► [belts] ─► packing cell ─► [pallet, truck] ─► dock

Each cell is the one its own demo builds, bakes and tests alone
(`diecast_cell_demo`, `case_machining_cell_demo`, `inspection_cell_demo`),
stood on the floor by `bt.line.assemble` — the machining cell twice. What
is the line's own is authored here, on the scene that comes back:

* belts from the two machining cells to the packing cell's belt (the
  second cell's parts go south, west across the floor and onto the
  first's line, lying as they lay), held when that cell's belt stands
  with a part at its head;
* two MiR1350 with the EU pallet lift, which change the cells' pallets
  when a cell calls: a full one from the casting cell to a machining cell
  (or onto the rack, while nobody has called for it), an empty one back.
  One aisle, two dead-end lanes: the machine with the full pallet waits
  while the other fetches the empty one out of the lane;
* a Toyota SAE160 pallet stacker, which brings the next bundle of ingots
  to the casting cell as the run begins and then changes the packing
  cell's pallet: the full one to the dock, the next one in its place;
* a board over the aisle with the cells' calls on it, and the shift.

The run begins in the middle of a shift, every cell with work in it. One
casting is followed — shot 4124, the first the die makes: sixth on the
casting cell's pallet, by AMR to the first machining cell, two machines
and the washer, down the belts, leak tested, marked, the eighth part on
the second shipping pallet, and by truck to the dock. It is machined
where the line put it, and measured against its drawing.

What comes out, beside the USD: the run written up (`factory_line.md` —
the hero's way, seconds a part by cell against the takt, every machine's
share of the run, work in progress by area, where each machine waits and
for what), the floor's bill, I/O list, drawing and project, and the
line's acceptance test: the run, and the run with an AMR held up
(`--scenario amr_late`) — the casting cell backs up to the machine
standing with its die open, and the line still ships.

Run with:  python examples/casting/diecast_factory_demo.py [out.usdc] [--studio]
           [--catalog-root DIR] [--scenario amr_late] [--no-fat]

Not here: the I/O is not assigned to addresses; the AMRs' and the truck's
ways are this run's itinerary, not a dispatcher; a late truck is not a
scenario (the belts hold, but the machining cells do not wait for them).
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import botrail as bt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "vehicles"))

import _converter_case as case  # noqa: E402
import _diecast_equipment as equipment  # noqa: E402
import case_machining_cell_demo as machining  # noqa: E402
import diecast_cell_demo as casting  # noqa: E402
import forklift_demo as forklift  # noqa: E402
import inspection_cell_demo as inspection  # noqa: E402
import warehouse_demo as warehouse  # noqa: E402

BELT = "botrail/conveyor/belt-unit/r1"

# ------------------------------------------------------------------ the floor
# The first machining cell stands at the origin as it was built, +Y north.
# Each machining cell has its pallet's gate and its belt on its south side:
# the AMR comes to the gate along the cell's south side from the lane to its
# west, and ends there — short of the belt, which runs on south.
CUT_A = ((0.0, 0.0), 0.0)
CUT_B = ((10.0, 0.0), 0.0)
#: The inspection cell south of the first machining cell, turned so that its
#: belt in is that cell's belt out, run on: one line, the trunk.
INSPECT = ((3.298, -9.05), -math.pi / 2)
#: The casting cell north of the main aisle, turned so that its pallet's
#: gate faces the aisle.
CAST = ((3.95, 15.25), math.pi)
TRUNK_X = 3.298                  # the line the parts run south on
CROSS_Y = -5.0                   # ... and the one the second cell's parts come west on to join it
LINE_SPEED = 0.20
CROSS_SPEED = 0.26               # the cross belt: its parts reach the trunk half a takt after the first cell's
# -- the AMRs' ways: the main aisle between the casting cell and the machining cells, the lane west of the
#    first machining cell, and the dead end along that cell's south side to its pallet's gate
AISLE_Y = 5.0                    # the line they drive along the aisle on
LANE_W = -2.4                    # the lane west of the first machining cell
LANE_M = 7.6                     # ... and the one between the two cells, to the second's gate
SPUR_Y = -3.6                    # ... and the way east from it along that cell's south side
HOLD_Y = -7.0                    # where the lane ends: a full pallet waits here for its stand to be free
HOME_1, HOME_2 = (1.2, 6.4), (5.2, 6.4)      # where each AMR waits, off the aisle's line
BUFFER_AT = (-5.0, AISLE_Y)      # the rack full pallets wait on that no cell has called for yet
LATE_S = 90.0                    # `amr_late`: the second AMR sets out this much later
ANDON_AT = (7.6, 6.9)            # the board of calls, over the aisle
# -- the truck's ways: round the east of the floor to the packing cell, and its turning spot out of that cell's way
AGF_MAST = "dx"                  # the SAE160 with the duplex mast: floor to floor asks for no more
AGF_SPEED = 1.5                  # the plant's limit for a truck among people; the sheet says 2.22 m/s
DOCK_OFF = 3.85                  # the truck turns this far out from the pallet: its tail (1.78 m) clears the fence's end
SIDE = 2.60                      # a pallet's place beside the turning spot, clear of that tail
RECEIVING = (10.0, 18.85)        # where a bundle of ingots is set down: outside the casting cell's fence, by its stand
SEATS = 8                        # parts to a shipping pallet
TAKT = 43.0                      # s a part: what the plan asks of the line
EXPANSION = 21e-6                # ADC12, per K: what a warm casting is longer by
SCENARIOS = {"amr_late": f"the second AMR is held up {LATE_S:.0f} s as it sets out with the first empty pallet"}

# ---------------------------------------------------------------- the parts
# A part goes by the number of the shot that cast it. The run begins in the
# middle of a shift: the oldest parts are packed already, the next are in
# the machines, and the casting cell's pallet wants one more casting.
PACKED = (4101, 4102, 4103)                      # in the shipping pallet's first seats
A_PRESENT = (4104, 4106, 4108)                   # first machining cell: in the washer, on the second machine, on the first
B_PRESENT = (4105, 4107, 4109)
A_PALLET = {3: 4110, 4: 4111, 5: 4112}           # ... and what is left on its pallet, by seat
B_PALLET = {k: 4113 + k for k in range(6)}       # the second cell's pallet is full
WAITING = (4119, 4120, 4121, 4122, 4123)         # on the casting cell's pallet
CASTS = tuple(range(4124, 4139))                 # what the casting cell makes in this run
HERO = 4124                                      # the first of them: followed from the die to the dock
#: Where each round of a machining cell takes its casting from: (pallet,
#: seat), the pallet that stands there as the run begins counted 1. The
#: first cell has three left on its pallet, and then the hero's pallet —
#: the hero first; the second cell empties a full one and goes on with
#: the next the casting cell filled.
A_PICKS = ((1, 3), (1, 4), (1, 5), (2, 5), (2, 0), (2, 1), (2, 2), (2, 3), (2, 4))
B_PICKS = (*((1, seat) for seat in range(6)), (2, 0), (2, 1), (2, 2))


def part(shot: int) -> str:
    return f"part/{shot}"


@dataclass
class Factory:
    scene: bt.Scene
    cells: dict = field(default_factory=dict)        # name -> the cell as it was built on its own
    programs: list = field(default_factory=list)
    arriving: list = field(default_factory=list)     # the parts that reach the packing cell in this run, in order
    belts: list = field(default_factory=list)        # the line's own belts
    calls: dict = field(default_factory=dict)        # what a cell asks of the line -> its lamp on the board
    amr: dict = field(default_factory=dict)
    agf: dict = field(default_factory=dict)


def to_world(at, point):
    """A cell's own point on the floor."""
    (x, y), yaw = at
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * point[0] - s * point[1], y + s * point[0] + c * point[1], *point[2:])


def build(*, catalog_root: str | None = None) -> Factory:
    """The floor: the four cells stood on it, the line's belts and control,
    the two AMRs and the truck — and every program that runs it."""
    if catalog_root is not None:
        warehouse.CATALOG_ROOT = forklift.CATALOG_ROOT = Path(catalog_root)
    cast = casting.build(catalog_root=catalog_root,
                         line=casting.Line(parts=[part(n) for n in CASTS], waiting=tuple(part(n) for n in WAITING)))
    # The pallet the AMR brings to the first machining cell travels
    # unturned, and the casting cell stands turned half round: its seat k is
    # that cell's seat k. The hero is the sixth on it, and the first off.
    hero_pallet = {k: part(n) for k, n in enumerate((*WAITING, HERO))}
    next_pallet = {k: part(n) for k, n in enumerate(CASTS[1:7])}          # the one the casting cell fills next
    cut_a = machining.build(catalog_root=catalog_root, line=machining.Line(
        present=tuple(part(n) for n in A_PRESENT), pallet={seat: part(n) for seat, n in A_PALLET.items()},
        coming=tuple(hero_pallet[k] for k in sorted(hero_pallet)), picks=A_PICKS, pallets="line/cut_a.pallets"))
    cut_b = machining.build(catalog_root=catalog_root, line=machining.Line(
        present=tuple(part(n) for n in B_PRESENT), pallet={seat: part(n) for seat, n in B_PALLET.items()},
        coming=tuple(next_pallet[k] for k in sorted(next_pallet)), picks=B_PICKS, pallets="line/cut_b.pallets"))
    for cell in (cut_a, cut_b):
        machining.teach(cell)
        machining.program(cell)
    # What reaches the packing cell in this run, in the order it does: each
    # round of a machining cell sends on the part three rounds ahead of the
    # one it takes — what was in its washer first — and the two cells' parts
    # come turn about, the first cell's first.
    def sent(present, pallet, coming, rounds) -> list:
        taken = [pallet[seat] if which == 1 else coming[seat] for which, seat in rounds]
        return [*present, *taken][:len(rounds)]

    out_a = sent(A_PRESENT, A_PALLET, {k: n for k, n in enumerate((*WAITING, HERO))}, A_PICKS)
    out_b = sent(B_PRESENT, B_PALLET, {k: n for k, n in enumerate(CASTS[1:7])}, B_PICKS)
    arriving = [n for pair in zip(out_a, out_b) for n in pair] + out_a[len(out_b):] + out_b[len(out_a):]
    insp = inspection.build(catalog_root=catalog_root, line=inspection.Line(
        parts=[part(n) for n in arriving], shots={part(n): n for n in (*PACKED, *arriving)},
        packed=tuple(part(n) for n in PACKED)))
    inspection.teach(insp)
    inspection.program(insp)

    scene = bt.line.assemble([
        bt.line.Placed("cast", cast.scene, *CAST),
        bt.line.Placed("cut_a", cut_a.scene, *CUT_A),
        bt.line.Placed("cut_b", cut_b.scene, *CUT_B),
        bt.line.Placed("insp", insp.scene, *INSPECT),
    ], shared=("part/", "line/"))
    factory = Factory(scene, cells={"cast": cast, "cut_a": cut_a, "cut_b": cut_b, "insp": insp})
    # Each cell knows the part by what it is there; on the line's bill it is the one article, every one of them.
    scene.set_part("part", kind="group", category="workpiece", qty=len(parts_of(factory)), model="CC-320 converter case",
                   description="converter case: cast, trimmed and deburred, machined, washed, tested, marked and packed")
    factory.arriving = [part(n) for n in arriving]
    conveyors(factory, catalog_root)
    # (The packing cell's own shift counts a run's parts out; on the line the line's does.)
    factory.programs = [f"{name}/{program}" for name, cell in factory.cells.items() for program in cell.programs
                        if (name, program) != ("insp", "shift")]
    factory.programs += control(factory) + vehicles(factory, catalog_root) + shipping(factory, catalog_root)
    return factory


def conveyors(factory: Factory, catalog_root: str | None) -> None:
    """The line's own belts: the trunk from the first machining cell's belt
    to the inspection cell's, and the second cell's way to it — on south,
    then west across the floor, and onto the trunk. They run all the time;
    a part keeps the way it lies (a right-angle transfer, not a bend)."""
    scene = factory.scene
    belt = inspection.pack(BELT, catalog_root)
    top = scene.obstacle_bounds("cut_a/out_belt/belt")[1][2]
    a_end = scene.obstacle_bounds("cut_a/out_belt/belt")[0][1]          # the first cell's belt ends here, going south
    head = scene.obstacle_bounds("insp/in_belt/belt")[1][1]             # ... and the inspection cell's begins here
    over = 0.02                                                          # one belt's zone reaches this far onto the next

    def run(name: str, a, b, width: float = 0.50, speed: float = LINE_SPEED) -> None:
        """Belts from `a` to `b` (floor points), end to end — a unit is sold
        up to 5 m, in 50 mm steps — each one's zone reaching `over` onto
        the next."""
        whole = math.dist(a, b)
        ux, uy = (b[0] - a[0]) / whole, (b[1] - a[1]) / whole
        units = math.ceil(whole / 4.8)
        for k in range(units):
            start, end = whole * k / units, whole * (k + 1) / units
            length = math.ceil((end - start + 2 * over) / 0.05 - 1e-9) * 0.05
            middle = (start + end) / 2
            made = bt.parts.conveyor(scene, name if units == 1 else f"{name}_{k + 1}", round(length, 3), width,
                                     (a[0] + ux * middle, a[1] + uy * middle, top), catalog=belt, direction=(ux, uy),
                                     speed=speed, running=True)
            factory.belts += made.devices

    run("line/trunk", (TRUNK_X, a_end), (TRUNK_X, head))
    bx = scene.obstacle_bounds("cut_b/out_belt/belt")
    b_x, b_end = (bx[0][0] + bx[1][0]) / 2, bx[0][1]
    run("line/drop", (b_x, b_end), (b_x, CROSS_Y))
    # The cross belt ends on the trunk's middle: there the trunk has the part.
    run("line/cross", (b_x, CROSS_Y), (TRUNK_X, CROSS_Y), speed=CROSS_SPEED)


# ------------------------------------------------------------------ vehicles
def vehicles(factory: Factory, catalog_root: str | None) -> list[str]:
    """Two MiR1350 with the EU pallet lift, and what they do in this run.

    AMR-1 carries full pallets away from the casting cell; AMR-2 brings it
    the empty one that takes their place, and fetches empties from the
    machining cells. Each waits at its own place off the aisle's line.
    They share one aisle, one lane and one dead end, and never meet in
    them: each leg that could meet the other machine waits for the other
    to say where it is — AMR-1 at the lane's end with the full pallet
    before AMR-2 comes down the lane, AMR-2 back up it before AMR-1 comes
    out of the end. Returns the two programs' names."""
    scene, S = factory.scene, bt.seq
    machine = warehouse.PalletAmr()
    (cx, cy, deck), _ = scene.frame("cast/wip_stand/pallet")
    (ax, ay, _), _ = scene.frame("cut_a/in_stand/pallet")
    bx, by = BUFFER_AT
    stand = inspection.pack(warehouse.STAND, catalog_root)
    rack = bt.parts.pallet_stand(scene, "line/buffer", (bx, by), catalog=stand)        # its open end east, to the aisle
    j, w_top, w_spur, hold, gate = (cx, AISLE_Y), (LANE_W, AISLE_Y), (LANE_W, SPUR_Y), (LANE_W, HOLD_Y), (ax, SPUR_Y)

    def route(name: str, home, legs: list) -> dict:
        """A machine at `home`, its way the `legs` in order: (station or None, point)."""
        path, stations = [home], {"home": 0}
        for station, point in legs:
            path.append(point)
            if station:
                stations[station] = len(path) - 1
        heading = math.atan2(path[1][1] - home[1], path[1][0] - home[0])
        lift = machine.add(scene, name, home, heading)
        scene.add_vehicle(name, body=[name], path=path, stations=stations, speed=warehouse.SPEED, turn_speed=warehouse.TURN,
                          start="home", allow_reverse=True)
        machine.mount(scene, name, lift)
        return {"name": name, "lift": lift}

    lane_in = [(None, w_top), (None, w_spur)]
    lane_out = [(None, w_spur), ("w_top_back", w_top)]
    # The second machining cell's gate, the same way: down the lane between the two cells and along its south side.
    (qx, qy, _), _ = scene.frame("cut_b/in_stand/pallet")
    m_top, m_spur, gate_b = (LANE_M, AISLE_Y), (LANE_M, SPUR_Y), (qx, SPUR_Y)
    m_wait, park = (LANE_M - 2.0, AISLE_Y), (LANE_M + 1.8, HOME_2[1])
    h1, h2 = (HOME_1[0], AISLE_Y), (HOME_2[0], AISLE_Y)
    one = route("line/amr1", HOME_1, [
        (None, h1), (None, j), ("cast", (cx, cy)), (None, j), ("w_top", w_top), (None, w_spur),
        ("hold", hold), (None, w_spur), (None, gate), ("cut_a", (ax, ay)), (None, gate), *lane_out,
        (None, h1), ("home_1", HOME_1),
        # the second pallet: to the buffer rack
        (None, h1), (None, j), ("cast_2", (cx, cy)), (None, j), ("buffer", (bx, by)), (None, h1), ("home_2", HOME_1),
        # ... and from the rack to the second machining cell when that calls
        (None, h1), ("buffer_out", (bx, by)), ("m_wait", m_wait), (None, m_top), (None, m_spur), (None, gate_b),
        ("cut_b", (qx, qy)), (None, gate_b), (None, m_spur), (None, m_top), (None, h1), ("home_3", HOME_1),
        # the third pallet: to the rack
        (None, h1), (None, j), ("cast_3", (cx, cy)), (None, j), ("buffer_3", (bx, by)), (None, h1), ("home_4", HOME_1)])
    two = route("line/amr2", HOME_2, [
        (None, h2), (None, j), ("cast", (cx, cy)), ("aisle", j), *lane_in, ("gate", gate),
        ("cut_a", (ax, ay)), (None, gate), *lane_out, (None, h2), ("home_1", HOME_2),
        # the second pallet: the empty from the first machining cell to the casting cell, and on to the second's gate
        (None, h2), (None, j), ("cast_2", (cx, cy)), (None, j), (None, m_top), (None, m_spur), ("gate_b", gate_b),
        ("cut_b", (qx, qy)), (None, gate_b), (None, m_spur), (None, m_top), (None, (park[0], AISLE_Y)),
        ("park", park),
        # the third: that cell's empty to the casting cell
        (None, (park[0], AISLE_Y)), (None, j), ("cast_3", (cx, cy)), (None, j), (None, h2), ("home_3", HOME_2)])

    # -- the spare empty pallet AMR-2 starts with, up on its lift -----------------------
    # A pallet on a rack stands a little over the lowered rails: the lift
    # comes up to it, takes it, and goes on up; and down the same way.
    joint, stroke = machine.lift_joint, machine.stroke
    touch = deck - machine.lowered
    scene.set_joint_positions([stroke], robot=two["lift"])
    seat = machine.lowered + stroke
    bt.parts.pallet(scene, "line/spare", (HOME_2[0], HOME_2[1], seat), size=(1.2, 0.8, 0.144))
    scene.add_box("line/spare_tray", (1.14, 0.74, machining.TRAY), (HOME_2[0], HOME_2[1], seat + 0.144 + machining.TRAY / 2),
                  color=(0.20, 0.36, 0.55))
    scene.set_part("line/spare_tray", kind="obstacle", category="carrier.tray", model="divider tray, 6 castings",
                   description="tray the castings travel on (design of this example)")
    pallets = {
        "hero": [*warehouse.group_of(scene, "cast/wip_pallet"), "cast/wip_tray", *(part(n) for n in (*WAITING, HERO))],
        "a_empty": [*warehouse.group_of(scene, "cut_a/in_pallet"), "cut_a/in_tray"],
        "b_empty": [*warehouse.group_of(scene, "cut_b/in_pallet"), "cut_b/in_tray"],
        "spare": [*warehouse.group_of(scene, "line/spare"), "line/spare_tray"],
    }
    # What the casting cell fills them with: six to a pallet, the hero the last on the first.
    pallets["second"] = [*pallets["spare"], *(part(n) for n in CASTS[1:7])]
    pallets["third"] = [*pallets["a_empty"], *(part(n) for n in CASTS[7:13])]
    for signal in ("line/amr1/away", "line/amr1/at_hold", "line/amr2/up", "line/amr1/away_2", "line/amr2/held",
                   "line/amr2/up_b", "line/amr1/away_3"):
        scene.define_signal(signal)

    def drive(sq, machine_: dict, station: str, *, then=()) -> None:
        sq.step(f"to {station}", actions=[S.goto(machine_["name"], station)], transition=S.device_done(machine_["name"]))
        if then:
            sq.step(f"at {station}", actions=list(then), transition=S.immediately())

    up, down = warehouse.LIFT_UP / stroke, warehouse.LIFT_DOWN / stroke          # s per metre

    def take(sq, machine_: dict, what: str, pieces: list) -> None:
        sq.step(f"up to {what}", actions=[S.ramp({joint: touch}, touch * up, robot=machine_["lift"])])
        sq.step(f"hold {what}", actions=[S.attach(p, link="pallet", robot=machine_["lift"]) for p in pieces],
                transition=S.immediately())
        sq.step(f"lift {what}", actions=[S.ramp({joint: stroke}, (stroke - touch) * up, robot=machine_["lift"])])

    def set_down(sq, machine_: dict, what: str, pieces: list, then=()) -> None:
        sq.step(f"lower {what}", actions=[S.ramp({joint: touch}, (stroke - touch) * down, robot=machine_["lift"])])
        sq.step(f"let go of {what}", actions=[*(S.detach(p) for p in pieces), *then], transition=S.immediately())
        sq.step(f"down from {what}", actions=[S.ramp({joint: 0.0}, touch * down, robot=machine_["lift"])])

    W = S.word
    full = S.signal("cast/wip/full")
    a1 = scene.sequence("line/amr1")
    # -- the hero's pallet: from the casting cell to the first machining cell
    a1.step("wait for a full pallet", transition=full)
    drive(a1, one, "cast")
    take(a1, one, "the full pallet", pallets["hero"])
    drive(a1, one, "w_top", then=[S.set_signal("line/amr1/away")])
    drive(a1, one, "hold", then=[S.set_signal("line/amr1/at_hold")])
    a1.step("wait for the stand to be free", transition=S.signal("line/amr2/up"))
    drive(a1, one, "cut_a")
    set_down(a1, one, "the full pallet", pallets["hero"], then=[S.set_word("line/cut_a.pallets", 2)])
    drive(a1, one, "home_1", then=[S.set_signal("line/amr1/away", False)])
    # -- the second: nobody has called for it yet — onto the rack
    a1.step("wait for the next full pallet", transition=S.all_of(full, W("cast/pallet.used") >= 2))
    drive(a1, one, "cast_2")
    take(a1, one, "the second full pallet", pallets["second"])
    drive(a1, one, "buffer", then=[S.set_signal("line/amr1/away_2")])
    set_down(a1, one, "the second full pallet", pallets["second"])
    drive(a1, one, "home_2")
    # -- ... and from the rack to the second machining cell, when its pallet is empty
    a1.step("wait for the second machining cell to call", transition=S.signal("cut_b/in/empty"))
    drive(a1, one, "buffer_out")
    take(a1, one, "the pallet on the rack", pallets["second"])
    drive(a1, one, "m_wait")
    a1.step("wait for that cell's stand to be free", transition=S.signal("line/amr2/up_b"))
    drive(a1, one, "cut_b")
    set_down(a1, one, "the pallet from the rack", pallets["second"], then=[S.set_word("line/cut_b.pallets", 2)])
    drive(a1, one, "home_3")
    # -- the third: onto the rack again
    a1.step("wait for the third full pallet", transition=S.all_of(full, W("cast/pallet.used") >= 3))
    drive(a1, one, "cast_3")
    take(a1, one, "the third full pallet", pallets["third"])
    drive(a1, one, "buffer_3", then=[S.set_signal("line/amr1/away_3")])
    set_down(a1, one, "the third full pallet", pallets["third"])
    drive(a1, one, "home_4")

    a2 = scene.sequence("line/amr2")
    # (The spare is held from the first scan, not as the scene stands: AMR-1 carries this pallet later, and a
    # program may only take what it — not the scene — has seen let go.)
    a2.step("hold the spare pallet", actions=[S.attach(p, link="pallet", robot=two["lift"]) for p in pallets["spare"]],
            transition=S.immediately())
    a2.step("wait for the full pallet to be away", transition=S.signal("line/amr1/away"))
    # What `amr_late` holds it up by: something in its way as it sets out.
    a2.step("the way is clear", transition=S.any_of(S.signal("line/amr2/held", False), S.elapsed(LATE_S)))
    drive(a2, two, "cast")
    set_down(a2, two, "the empty pallet", pallets["spare"], then=[S.set_word("line/wip.pallets", 2)])
    drive(a2, two, "aisle")
    a2.step("wait for the lane", transition=S.signal("line/amr1/at_hold"))
    drive(a2, two, "gate")
    a2.step("wait for the last casting off the pallet", transition=S.signal("cut_a/in/empty"))
    drive(a2, two, "cut_a")
    take(a2, two, "the emptied pallet", pallets["a_empty"])
    drive(a2, two, "w_top_back", then=[S.set_signal("line/amr2/up")])
    drive(a2, two, "home_1")
    a2.step("wait for the second full pallet to be away", transition=S.signal("line/amr1/away_2"))
    drive(a2, two, "cast_2")
    set_down(a2, two, "the emptied pallet", pallets["a_empty"], then=[S.set_word("line/wip.pallets", 3)])
    # -- the second machining cell's pallet, the same way
    drive(a2, two, "gate_b")
    a2.step("wait for the last casting off that pallet", transition=S.signal("cut_b/in/empty"))
    drive(a2, two, "cut_b")
    take(a2, two, "the second emptied pallet", pallets["b_empty"])
    # (Out of the lane's mouth before it says so: the other machine waits a length short of it.)
    drive(a2, two, "park", then=[S.set_signal("line/amr2/up_b")])
    a2.step("wait for the third full pallet to be away", transition=S.signal("line/amr1/away_3"))
    drive(a2, two, "cast_3")
    set_down(a2, two, "the second emptied pallet", pallets["b_empty"], then=[S.set_word("line/wip.pallets", 4)])
    drive(a2, two, "home_3")
    scene.add_scenario("amr_late", signals={"line/amr2/held": True})
    factory.amr = {"one": one, "two": two, "machine": machine, "rack": rack, "pallets": pallets}
    return ["line/amr1", "line/amr2"]


def shipping(factory: Factory, catalog_root: str | None) -> list[str]:
    """The truck: a Toyota SAE160 pallet stacker. It brings the next bundle
    of ingots to the casting cell as the run begins, drives round to the
    packing cell, and from there on changes that cell's pallet: the full
    one out to the dock, the next one — its bins empty — in.

    It goes into the cell forks first, at the sheet's 0.31 m/s, and turns
    only on the spot `DOCK_OFF` out of the fence's end, where its tail
    (1.78 m from the axle) swings clear of the fence and of the pallets
    standing either side. Returns its program's name."""
    scene, S = factory.scene, bt.seq
    truck = forklift.Truck(forklift.TRUCKS[AGF_MAST])
    name, base = "line/agf", "line/agf_base"
    off = forklift.PALLET[0] / 2 - truck.x + forklift.PALLET_GAP        # a pallet's middle ahead of the axle
    north, south, east, west = (0.0, 1.0), (0.0, -1.0), (1.0, 0.0), (-1.0, 0.0)

    def stop(centre, forks) -> tuple[float, float]:
        """Where the axle stands with a pallet at `centre` on forks that point along `forks`."""
        return (centre[0] - off * forks[0], centre[1] - off * forks[1])

    def spot(tag: str, centre, forks) -> None:
        across = (0.75, 0.55) if forks[0] else (0.55, 0.75)
        bt.parts.marking(scene, f"line/marking/{tag}", rect=(centre[0] - across[0], centre[1] - across[1],
                                                               centre[0] + across[0], centre[1] + across[1]))

    px, py = to_world(INSPECT, inspection.PALLET_AT)[:2]                # the pallet in the packing cell
    turn = (px, py - DOCK_OFF)
    dock_1, dock_2, empty = (px - SIDE, turn[1]), (px + SIDE, turn[1]), (px, turn[1] - SIDE)
    recv = RECEIVING
    start = (recv[0] + 4.0, recv[1])
    # Round the east of the second machining cell, west along the belts' south side, and south again where its
    # tail, turning, clears the packing cell's corner post.
    east_lane, south_lane, mid_lane = 17.5, -7.5, 8.0
    path = [
        start, stop(recv, west), start, (east_lane, recv[1]), (east_lane, south_lane), (mid_lane, south_lane),            # 0–5
        (mid_lane, turn[1]),                                                                                                # 6
        turn, stop((px, py), north), turn, stop(dock_1, west), turn, stop(empty, south), turn,                              # 7–13
        stop((px, py), north), turn, stop((px, py), north), turn, stop(dock_2, east), turn,                                 # 14–19
    ]
    stations = {"start": 0, "recv": 1, "wait": 7, "cell_1": 8, "out_1": 9, "dock_1": 10, "back_1": 11, "empty": 12,
                "back_e": 13, "cell_in": 14, "wait_2": 15, "cell_2": 16, "out_2": 17, "dock_2": 18, "end": 19}
    arrive = {station: "forward" for station in ("recv", "cell_1", "dock_1", "empty", "cell_in", "cell_2", "dock_2")}
    scene.add_robot(truck.model, name=name)
    scene.add_vehicle(base, body=[], path=path, stations=stations, start="start", speed=truck.speed_forks,
                      reverse_speed=min(truck.speed_drive, AGF_SPEED), turn_speed=forklift.TURN, allow_reverse=True,
                      prefer="reverse", arrive=arrive)
    scene.mount_robot(base, robot=name, wheels=truck.wheels)
    scene.set_part(name, kind="robot", catalog=truck.id, manufacturer=truck.maker, model=truck.product,
                   category="vehicle.agf", payload_kg=truck.specs["payload_kg"], mass_kg=truck.specs["mass_kg"])
    for tag, centre, forks in (("receiving", recv, west), ("dock_1", dock_1, west), ("dock_2", dock_2, east),
                               ("empties", empty, south)):
        spot(tag, centre, forks)

    # -- the ingots it comes in with: a bundle as delivered, on its forks ---------------
    carry = forklift.TRAVEL_TOP
    joints = list(truck.model.joint_names)
    q = [0.0] * len(joints)
    for joint, value in truck.pose(carry).items():
        q[joints.index(joint)] = value
    scene.set_joint_positions(q, robot=name)
    il, iw, ih = equipment.INGOT_SIZE
    ix, iy, iz = start[0] + off * west[0], start[1], carry - forklift.STRINGER
    ingots = list(bt.parts.pallet(scene, "line/ingots/pallet", (ix, iy, iz), size=forklift.PALLET).obstacles)
    layers, row = 8, 6
    scene.add_box("line/ingots/bundle", (2 * il + 0.01, row * (iw + 0.04), layers * ih), (ix, iy, iz + 0.144 + layers * ih / 2),
                  color=equipment.INGOT)
    scene.set_obstacle_material("line/ingots/bundle", metalness=0.9, roughness=0.45)
    scene.set_part("line/ingots/bundle", kind="obstacle", category="material.ingot", model="ADC12 ingot bundle",
                   mass_kg=2 * row * layers * equipment.INGOT_KG,
                   description=f"{2 * row * layers} ingots of {equipment.INGOT_KG:g} kg as delivered: the next bundle for the tower")
    ingots.append("line/ingots/bundle")

    # -- the pallets it changes -----------------------------------------------------------
    arriving = factory.arriving
    first = [*warehouse.group_of(scene, "insp/out_pallet"), *(piece for k in range(4) for piece in warehouse.group_of(scene, f"insp/bin_{k}")),
             *(f"insp/bin_{k}_pad" for k in range(4)), *(part(n) for n in PACKED), *arriving[:SEATS - len(PACKED)]]
    # The next one stands where the truck fetches it, turned as it will ride in.
    cell_yaw = INSPECT[1]
    stood = inspection.pallet_of_bins(scene, empty, yaw=cell_yaw + math.pi, prefix="line/ship2/", parts=arriving,
                                      catalog_root=catalog_root)
    for pad in stood["pads"]:
        scene.set_part(pad, kind="obstacle", category="carrier.insert", model="bin pad, 2 parts",
                       description="pad in the bin's floor the sealing faces rest on (design of this example)")
    second = [*stood["pieces"], *arriving[SEATS - len(PACKED):2 * SEATS - len(PACKED)]]
    scene.define_signal("line/agf/in_cell")
    scene.define_word("line/dock.pallets", 0, integer=True)

    sq = scene.sequence(name)
    fork = {"top": carry}

    def drive(station: str, *, then=()) -> None:
        sq.step(f"to {station}", actions=[S.goto(base, station)], transition=S.device_done(base))
        if then:
            sq.step(f"at {station}", actions=list(then), transition=S.immediately())

    def lift(what: str, top: float, laden: bool) -> None:
        rising = top > fork["top"]
        speed = ((truck.lift_laden if laden else forklift.UNLADEN_UP) if rising
                 else (truck.lower_laden if laden else forklift.UNLADEN_DOWN))
        sq.step(what, actions=[S.ramp(truck.pose(top), max(abs(top - fork["top"]) / speed, 0.05), robot=name)])
        fork["top"] = top

    def take(what: str, pieces: list) -> None:
        lift(f"forks up to {what}", forklift.STRINGER, laden=False)
        sq.step(f"hold {what}", actions=[S.attach(p, link="forks", robot=name) for p in pieces], transition=S.immediately())
        lift(f"lift {what}", carry, laden=True)

    def set_down(what: str, pieces: list, then=()) -> None:
        lift(f"land {what}", forklift.STRINGER, laden=True)
        sq.step(f"let go of {what}", actions=[*(S.detach(p) for p in pieces), *then], transition=S.immediately())
        lift(f"forks down from {what}", truck.h13, laden=False)

    W = S.word
    sq.step("hold the ingots", actions=[S.attach(p, link="forks", robot=name) for p in ingots], transition=S.immediately())
    drive("recv")
    set_down("the ingots", ingots)
    drive("wait")
    sq.step("wait for a full pallet", transition=S.signal("insp/ship/full"))
    drive("cell_1", then=[S.set_signal("line/agf/in_cell")])
    take("the full pallet", first)
    drive("out_1", then=[S.set_signal("line/agf/in_cell", False)])
    drive("dock_1")
    set_down("the full pallet", first, then=[S.set_word("line/dock.pallets", W("line/dock.pallets") + 1)])
    drive("back_1")
    drive("empty")
    take("the next pallet", stood["pieces"])
    drive("back_e")
    drive("cell_in", then=[S.set_signal("line/agf/in_cell")])
    set_down("the next pallet", stood["pieces"])
    drive("wait_2", then=[S.set_signal("line/agf/in_cell", False), S.set_word("line/ship.pallets", 2)])
    sq.step("wait for the next full pallet", transition=S.all_of(S.signal("insp/ship/full"), W("insp/pallet.used") >= 2))
    drive("cell_2", then=[S.set_signal("line/agf/in_cell")])
    take("the hero's pallet", second)
    drive("out_2", then=[S.set_signal("line/agf/in_cell", False)])
    drive("dock_2")
    set_down("the hero's pallet", second, then=[S.set_word("line/dock.pallets", W("line/dock.pallets") + 1)])
    drive("end", then=[S.set_signal("line/shipped")])
    factory.agf = {"truck": truck, "name": name, "base": base, "first": first, "second": second, "ingots": ingots,
                   "spots": {"recv": recv, "dock_1": dock_1, "dock_2": dock_2, "empty": empty, "turn": turn}}
    return [name]


def control(factory: Factory) -> list[str]:
    """The line's own control: its belts hold when the packing cell's belt
    has a part at its head and stands (the part at the pick not yet
    taken), and run on when it runs — and the calls the cells make of the
    line, lit on a board at the aisle: a full pallet to fetch, an empty
    stand to fill, a full pallet at packing, the belts held."""
    scene, S = factory.scene, bt.seq
    scene.define_signal("line/belts/held")
    belts = scene.sequence("line/belts")
    belts.step("run", actions=[*(S.start(belt) for belt in factory.belts), S.set_signal("line/belts/held", False)],
               transition=S.all_of(S.signal("insp/in/at_head"), S.signal("insp/in/ready")))
    belts.step("held", actions=[*(S.stop(belt) for belt in factory.belts), S.set_signal("line/belts/held")],
               transition=S.signal("insp/in/ready", False))
    belts.gates(cycle=True)

    calls = {"casting": ("cast/wip/full", "casting: a full pallet to fetch"),
             "cut_a": ("cut_a/in/empty", "machining 1: its pallet is empty"),
             "cut_b": ("cut_b/in/empty", "machining 2: its pallet is empty"),
             "packing": ("insp/ship/full", "packing: a full pallet to fetch"),
             "belts": ("line/belts/held", "the belts are held")}
    x, y = ANDON_AT
    scene.add_box("line/andon/post", (0.08, 0.08, 2.2), (x, y, 1.1), color=(0.30, 0.31, 0.33))
    scene.add_box("line/andon/board", (1.30, 0.06, 0.40), (x, y - 0.07, 2.30), color=(0.08, 0.09, 0.10))
    andon = scene.sequence("line/andon")
    for k, (tag, (signal, said)) in enumerate(calls.items()):
        lamp = f"line/andon/{tag}"
        scene.define_signal(lamp)
        scene.add_box(f"{lamp}/lens", (0.18, 0.02, 0.18), (x + (k - 2) * 0.25, y - 0.11, 2.30), color=(0.35, 0.28, 0.05))
        scene.add_lamp(lamp, lamp, f"{lamp}/lens", color=(1.0, 0.75, 0.05))
        andon.rung(S.signal(signal), comment=said).coil(lamp)
    andon.gates(cycle=True)
    scene.set_part("line/andon", kind="group", category="indicator.andon", qty=1, model="andon board, 5 calls",
                   description="the calls the cells make of the line, lit over the aisle (design of this example)")
    factory.calls = {tag: f"line/andon/{tag}" for tag in calls}
    # The shift: every cell runs till the hero's pallet stands on the dock.
    scene.define_signal("line/shipped")
    shift = scene.sequence("line/shift")
    shift.step("run", actions=[S.set_signal("insp/desk/run")], transition=S.signal("line/shipped"))
    shift.step("over", actions=[S.set_signal("insp/desk/run", False)], transition=S.immediately())
    return ["line/belts", "line/andon", "line/shift"]


def bake(factory: Factory, max_duration: float = 1200.0, scenario: str | None = None):
    return factory.scene.simulate_sequences(factory.programs, max_duration=max_duration, scenario=scenario)


# ------------------------------------------------------------- what happened
def parts_of(factory: Factory) -> list[str]:
    return [part(n) for n in (*PACKED, *A_PRESENT, *B_PRESENT, *A_PALLET.values(), *B_PALLET.values(), *WAITING, *CASTS)]


def floor_areas(factory: Factory) -> list[tuple[str, tuple]]:
    """The floor by area, for saying where a part is: (name, (x0, y0, x1,
    y1)), the first that holds it. Whatever is in none of them is between
    cells — on an AMR, or on the rack."""
    scene = factory.scene

    def extent(*prefixes: str, pad: float = 0.0) -> tuple:
        boxes = [scene.obstacle_bounds(n) for n in scene.obstacle_names if n.startswith(prefixes)]
        boxes = [(lo, hi) for lo, hi in boxes if lo[2] > -0.5]
        return (min(lo[0] for lo, _ in boxes) - pad, min(lo[1] for lo, _ in boxes) - pad,
                max(hi[0] for _, hi in boxes) + pad, max(hi[1] for _, hi in boxes) + pad)

    spots = factory.agf["spots"]
    dock = (min(spots[k][0] for k in ("dock_1", "dock_2")) - 1.0, spots["dock_1"][1] - 1.0,
            max(spots[k][0] for k in ("dock_1", "dock_2")) + 1.0, spots["dock_1"][1] + 1.0)
    return [("packing cell", extent("insp/")), ("casting cell", extent("cast/")), ("machining 1", extent("cut_a/")),
            ("machining 2", extent("cut_b/")), ("the belts between", extent("line/trunk", "line/drop", "line/cross", pad=0.1)),
            ("shipping dock", dock)]


BETWEEN = "between cells"


def where_at(areas: list, tl, name: str, t: float) -> str | None:
    """The area part `name` is in at `t`; `None` before it is cast."""
    (x, y, z), _ = tl.object_pose(name, t)
    if z < -0.5:
        return None
    return next((area for area, (x0, y0, x1, y1) in areas if x0 <= x <= x1 and y0 <= y <= y1), BETWEEN)


def journey(factory: Factory, tl, name: str | None = None, dt: float = 0.5) -> list[tuple[str, float, float]]:
    """Where the hero was, from the die to the dock: (area, from, to)."""
    name, areas = name or part(HERO), floor_areas(factory)
    legs: list[list] = []
    steps = int(tl.duration / dt)
    for k in range(steps + 1):
        t = min(k * dt, tl.duration)
        area = where_at(areas, tl, name, t)
        if area is None:
            continue
        if legs and legs[-1][0] == area:
            legs[-1][2] = t
        else:
            legs.append([area, t, t])
    return [tuple(leg) for leg in legs]


def wip(factory: Factory, tl, dt: float = 2.0) -> dict[str, dict]:
    """Work in progress by area over the run: how many parts stand there as
    it begins, on average, at the most, and as it ends."""
    areas, names = floor_areas(factory), parts_of(factory)
    labels = [*(area for area, _ in areas), BETWEEN]
    counts = {label: [] for label in labels}
    steps = int(tl.duration / dt)
    for k in range(steps + 1):
        t = min(k * dt, tl.duration)
        now = dict.fromkeys(labels, 0)
        for name in names:
            area = where_at(areas, tl, name, t)
            if area is not None:
                now[area] += 1
        for label in labels:
            counts[label].append(now[label])
    return {label: {"start": row[0], "mean": sum(row) / len(row), "max": max(row), "end": row[-1]}
            for label, row in counts.items()}


def _median_gap(times: list[float]) -> float:
    gaps = sorted(b - a for a, b in zip(times, times[1:]))
    return gaps[len(gaps) // 2] if gaps else float("nan")


def takts(factory: Factory, tl) -> dict[str, float]:
    """Seconds a part, cell by cell: the die casting machine from one
    ejection to the next; a machining cell from one casting clamped on its
    first machine to the next (two cells share the castings: half of it a
    part); the packing cell from one part written down to the next."""
    out = {"casting": _median_gap(tl.signal("cast/dcm/ejected").rising_edges())}
    for tag, cell in (("machining 1", "cut_a"), ("machining 2", "cut_b")):
        clamp = f"{cell}/" + factory.cells[cell].hs["a"].signal("clamp")
        out[tag] = _median_gap([a for a, _ in tl.signal(clamp).high_spans() if a > 0.0])
    out["machining"] = 1.0 / sum(1.0 / out[tag] for tag in ("machining 1", "machining 2"))
    out["packing"] = _median_gap(tl.signal("insp/log/strobe").rising_edges())
    return out


#: What stands on the floor, by the program that runs it — and for an arm,
#: the robot whose moving is counted.
EQUIPMENT = (
    ("casting cell", "die casting machine", "cast/dcm", None),
    ("casting cell", "ladle", "cast/ladle", None),
    ("casting cell", "extraction arm", "cast/extract", "cast/extract"),
    ("casting cell", "spray arm", "cast/spray", "cast/spray"),
    ("casting cell", "trim press", "cast/trim", None),
    ("casting cell", "deburring arm", "cast/deburr", "cast/deburr"),
    ("casting cell", "charging arm", "cast/loader", "cast/loader"),
    *((f"machining {k}", label, f"{cell}/{program}", f"{cell}/{robot}" if robot else None)
      for k, cell in ((1, "cut_a"), (2, "cut_b"))
      for label, program, robot in (("VF-2, first operation", "vf_a", None), ("VF-2, second operation", "vf_b", None),
                                    ("washer", "washer", None), ("tending arm", "tend", "arm"))),
    ("packing cell", "arm", "insp/arm", "insp/arm"),
    ("packing cell", "leak fixture A", "insp/leak_a", None),
    ("packing cell", "leak fixture B", "insp/leak_b", None),
    ("packing cell", "marking station", "insp/mark", None),
    ("the line", "AMR 1", "line/amr1", None),
    ("the line", "AMR 2", "line/amr2", None),
    ("the line", "truck", "line/agf", None),
)


def _for_others(wait: dict) -> bool:
    """Whether a step stood waiting for something outside itself — a
    signal, a count — not for its own motion (`done …`), its own timer
    (a time first) or nothing at all (`→`)."""
    said = wait.get("released_by")
    # (`done` as a word of its own: a signal may be named `…/done`.)
    return bool(said) and "→" not in said and not said[0].isdigit() and not re.search(r"(?:^|\s)done(?:\s|$)", said)


def held_up(tl, *, to_the_end: bool = True) -> dict[tuple[str, str], dict]:
    """Where the line waits: (program, step) -> the seconds it stood there
    for something outside itself, how often, the longest, and what let it
    go. A program still waiting as the run ends counts to the end, unless
    only the waits that ended are asked for (two runs of different length
    are compared by those)."""
    out: dict[tuple[str, str], dict] = {}
    conditional = {(w["program"], w["step"]) for w in tl.waits() if _for_others(w)}
    for w in tl.waits():
        key = (w["program"], w["step"])
        if not (_for_others(w) or (to_the_end and w.get("released_by") is None and key in conditional)):
            continue
        row = out.setdefault(key, {"seconds": 0.0, "times": 0, "longest": 0.0, "released_by": None})
        row["seconds"] += w["waited"]
        row["times"] += 1
        row["longest"] = max(row["longest"], w["waited"])
        row["released_by"] = w.get("released_by") or row["released_by"]
    return out


def machines(factory: Factory, tl) -> list[dict]:
    """Each machine over the run: the share of it it worked — all of it
    but what it stood waiting for something outside itself — and, for an
    arm, the share it moved."""
    waiting: dict[str, float] = {}
    for (program, _), row in held_up(tl).items():
        waiting[program] = waiting.get(program, 0.0) + row["seconds"]
    ends: dict[str, float] = {}
    for step, _, end in tl.step_spans:
        program = step.rsplit("/", 1)[0]
        ends[program] = max(ends.get(program, 0.0), end)
    rows = []
    for area, label, program, robot in EQUIPMENT:
        # A program that ends before the run does stands idle from there.
        idle = waiting.get(program, 0.0) + (tl.duration - ends.get(program, tl.duration))
        rows.append({"area": area, "label": label, "program": program, "working": 1.0 - idle / tl.duration,
                     "waiting_s": idle, "moving": tl.utilization(robot) if robot else None})
    return rows


def shipped(tl) -> dict:
    """What the packing cell wrote down, and what stands on the dock."""
    rows = []
    for edge in tl.signal("insp/log/strobe").rising_edges():
        at = edge + 0.02
        rows.append({"t": edge, "shot": int(tl.word("insp/log.shot").value_at(at)),
                     "result": int(tl.word("insp/log.result").value_at(at)), "seat": int(tl.word("insp/log.slot").value_at(at)),
                     "pa": tl.word("insp/log.pa").value_at(at)})
    on_dock = tl.signal("line/shipped").rising_edges()
    return {"rows": rows, "pallets": int(tl.word("line/dock.pallets").final_value()),
            "hero_on_dock": on_dock[0] if on_dock else None}


def line_sheet(factory: Factory, tl, late=None, hero_cut: tuple | None = None) -> str:
    """The line's run, written up: the hero from the die to the dock, each
    cell's seconds a part against the takt, every machine's share of the
    run, the work in progress by area, and where the line waits — beside
    the same run with an AMR held up, where one was baked (`late`)."""
    hero, ships = part(HERO), shipped(tl)
    cast_at = tl.signal("cast/dcm/ejected").rising_edges()[0]
    row = next((r for r in ships["rows"] if r["shot"] == HERO), None)
    out = ["# Converter case line — the run", "",
           f"- {tl.duration:.1f} s of plant: {len(tl.signal('cast/dcm/ejected').rising_edges())} shots cast, "
           f"{len(ships['rows'])} parts tested, marked and packed, {ships['pallets']} pallets of {SEATS} on the dock",
           f"- The line is asked for a part every {TAKT:.0f} s", ""]
    out += [f"## The hero, shot {HERO}", "",
            f"- Ejected from the die at {cast_at:.1f} s; " + (
                f"packed at {row['t']:.1f} s on seat {row['seat']} ({row['pa']:.1f} Pa in the leak test); " if row else "not packed; ")
            + (f"on the dock at {ships['hero_on_dock']:.1f} s — {ships['hero_on_dock'] - cast_at:.0f} s from the die"
               if ships["hero_on_dock"] else "not on the dock")]
    if hero_cut is not None:
        first, second = hero_cut
        out.append(f"- Machined where the cell put it: {first.removed_volume * 1e6:.2f} cm³ off in the first operation, "
                   f"{second.removed_volume * 1e6:.2f} cm³ in the second; against the drawing within "
                   f"±{second.tolerance * 1e3:.2f} mm: {'yes' if second.ok else 'NO'}")
    if row is not None:
        hot = hero_heat(factory, tl)
        out.append(f"- As heat (one lump, not a simulation of the metal): {casting.EJECT_C:.0f} °C off the die, "
                   f"{hot['quenched']:.0f} °C out of the quench tank, cool enough to hold "
                   f"{hot['holdable'] - hot['ejected']:.0f} s after the die; {hot['clamped']:.0f} °C as the first "
                   f"operation clamps it — {hot['growth_mm']:.2f} mm longer over its {case.LENGTH:.0f} mm than the "
                   f"drawing's 20 °C, which the cut does not model — and {hot['packed']:.0f} °C when it is packed")
    out += ["", "| where | from [s] | to [s] | for [s] |", "|---|---:|---:|---:|"]
    out += [f"| {area} | {a:.1f} | {b:.1f} | {b - a:.1f} |" for area, a, b in journey(factory, tl, hero)]
    takt = takts(factory, tl)
    out += ["", "## Seconds a part", "", "| cell | measured [s] | asked [s] | |", "|---|---:|---:|---|",
            f"| casting | {takt['casting']:.1f} | {TAKT:.0f} | one ejection to the next |",
            f"| machining (two cells) | {takt['machining']:.1f} | {TAKT:.0f} | each cell {takt['machining 1']:.1f} s a casting |",
            f"| packing | {takt['packing']:.1f} | {TAKT:.0f} | one part written down to the next (as fast as they come) |"]
    out += ["", "## Each machine over the run", "",
            "Working: all of the run but what it stood waiting for something outside itself (a part, a pallet, "
            "another machine's signal). Moving: the share of the run an arm's joints moved.", "",
            "| cell | machine | working | waiting [s] | moving |", "|---|---|---:|---:|---:|"]
    for r in machines(factory, tl):
        moving = "" if r["moving"] is None else f"{r['moving'] * 100:.0f} %"
        out.append(f"| {r['area']} | {r['label']} | {r['working'] * 100:.0f} % | {r['waiting_s']:.0f} | {moving} |")
    out += ["", "## Work in progress", "", "| where | as the run begins | on average | at the most | as it ends |",
            "|---|---:|---:|---:|---:|"]
    out += [f"| {area} | {c['start']} | {c['mean']:.1f} | {c['max']} | {c['end']} |" for area, c in wip(factory, tl).items()]
    out += ["", "## Where the line waits", "", "Each machine's longest stands for something outside itself.", ""]
    out += _waits_table(tl)
    if late is not None:
        machines_ = {program for _, _, program, _ in EQUIPMENT}
        base, held = held_up(tl, to_the_end=False), held_up(late, to_the_end=False)
        held = {key: row for key, row in held.items() if key[0] in machines_}
        more = sorted(((held[key]["seconds"] - base.get(key, {"seconds": 0.0})["seconds"], key) for key in held), reverse=True)
        ships_late = shipped(late)
        out += ["", f"## With an AMR held up ({SCENARIOS['amr_late']})", "",
                f"- The run takes {late.duration:.1f} s (as planned {tl.duration:.1f} s); the hero is on the dock at "
                f"{ships_late['hero_on_dock']:.1f} s (as planned {ships['hero_on_dock']:.1f} s)", "",
                "Which machines wait longer than planned, and for what (the waits that ended):", "",
                "| program | step | waits [s] | as planned [s] | let go by |", "|---|---|---:|---:|---|"]
        for extra, key in more[:12]:
            if extra < 1.0:
                break
            out.append(f"| `{key[0]}` | {key[1]} | {held[key]['seconds']:.0f} | "
                       f"{base.get(key, {'seconds': 0.0})['seconds']:.0f} | `{held[key]['released_by']}` |")
    return "\n".join(out) + "\n"


def _waits_table(tl, rows: int = 16) -> list[str]:
    """The machines' longest stands (not their sensors' and belts', which wait by nature)."""
    machines = {program for _, _, program, _ in EQUIPMENT}
    table = ["| program | step | waits [s] | times | longest [s] | let go by |", "|---|---|---:|---:|---:|---|"]
    held = {key: row for key, row in held_up(tl).items() if key[0] in machines}
    for (program, step), row in sorted(held.items(), key=lambda item: -item[1]["seconds"])[:rows]:
        table.append(f"| `{program}` | {step} | {row['seconds']:.0f} | {row['times']} | {row['longest']:.0f} | "
                     f"`{row['released_by']}` |")
    return table


def in_cast(name: str) -> str:
    """The casting cell's own name for a thing, on the line (a part is the line's)."""
    return name if name.startswith("part/") else f"cast/{name}"


def hero_heat(factory: Factory, tl) -> dict:
    """The hero as heat (`diecast_cell_demo.temperatures`): its
    temperature, and what it is at the moments that matter — out of the
    quench tank, as the first operation clamps it, as it is packed."""
    hero = part(HERO)
    shot = next(shot for shot in casting.temperatures(factory.cells["cast"], tl, own=in_cast) if shot["casting"] == hero)
    cut_a = factory.cells["cut_a"]
    clamps = tl.signal("cut_a/" + cut_a.hs["a"].signal("clamp")).high_spans()
    clamped = clamps[machining.loaded(cut_a)[0].index(hero)][0]
    packed = next((r["t"] for r in shipped(tl)["rows"] if r["shot"] == HERO), None)
    heat = shot["heat"]
    return {"heat": heat, "ejected": shot["ejected"], "sheared": shot["sheared"], "quenched": heat.at(shot["dipped"][1]),
            "clamped": heat.at(clamped), "packed": None if packed is None else heat.at(packed),
            "holdable": heat.when(60.0),
            # What it is longer by at the first cut than at 20 °C, where its drawing is dimensioned.
            "growth_mm": EXPANSION * (heat.at(clamped) - 20.0) * case.LENGTH}


def picture(factory: Factory, tl):
    """The run with its castings drawn as they are: hot off the die, in
    the colour of their temperature, until they can be held; the hero cut
    stage by stage on the first machining cell's two machines — where the
    arm really put it, on tables that really moved — and measured against
    its drawing; every other casting as each operation leaves it; and
    what was packed before the run began, finished. Returns the timeline
    to play and the hero's two operations."""
    scene = factory.scene
    shown = casting.heat(factory.cells["cast"], tl, scene=scene, own=in_cast)
    shown, first, second = machining.cut(factory.cells["cut_a"], shown, hero=part(HERO), scene=scene,
                                         own=lambda name: f"cut_a/{name}")
    shown, _, _ = machining.cut(factory.cells["cut_b"], shown, scene=scene, own=lambda name: f"cut_b/{name}",
                                shapes=(first, second))
    for n in PACKED:
        shown = scene.show_shapes(shown, part(n), [(0.0, second.part)])
    return shown, first, second


# ---------------------------------------------------------------- acceptance
def fat_cases(factory: Factory, horizon: float) -> list:
    """The line's acceptance test: the run as it should go — the hero from
    the die to the dock, every part in takt — and the same run with an AMR
    held up: the casting cell waits for its pallet, back to the machine
    standing with its die open, and the line still ships. (Each cell's
    own interlocks are tested in its own FAT.)"""
    V = bt.vc

    def through(tl, t0, t1):
        ships = shipped(tl)
        row = next((r for r in ships["rows"] if r["shot"] == HERO), None)
        ok = row is not None and row["result"] == 1 and ships["hero_on_dock"] is not None
        cast_at = tl.signal("cast/dcm/ejected").rising_edges()[0]
        return ok, (f"shot {HERO}: ejected {cast_at:.1f} s, packed {row['t']:.1f} s on seat {row['seat']}, on the dock "
                    f"{ships['hero_on_dock']:.1f} s") if ok else "the hero did not reach the dock"

    def all_good(tl, t0, t1):
        ships = shipped(tl)
        want = len(factory.arriving[:2 * SEATS - len(PACKED)])
        ok = (len(ships["rows"]) == want and all(r["result"] == 1 for r in ships["rows"]) and ships["pallets"] == 2)
        return ok, f"{len(ships['rows'])} parts packed, all good; {ships['pallets']} pallets on the dock"

    def in_takt(tl, t0, t1):
        takt = takts(factory, tl)
        ok = all(takt[cell] <= TAKT for cell in ("casting", "machining", "packing"))
        return ok, (f"casting {takt['casting']:.1f} s, machining {takt['machining']:.1f} s, packing {takt['packing']:.1f} s "
                    f"a part (asked {TAKT:.0f} s)")

    def answered(tl, t0, t1):
        calls = {tag: tl.signal(lamp).high_spans() for tag, lamp in factory.calls.items() if tag != "belts"}
        longest = {tag: max((b - a for a, b in spans), default=0.0) for tag, spans in calls.items()}
        open_at_end = [tag for tag, spans in calls.items() if spans and spans[-1][1] >= tl.duration - 1e-6 and tag != "packing"]
        return not open_at_end, "longest call: " + ", ".join(f"{tag} {seconds:.0f} s" for tag, seconds in longest.items())

    def casting_waits(tl, t0, t1):
        held = held_up(tl).get(("cast/deburr", "a seat on the pallet"), {"longest": 0.0})
        return held["longest"] >= LATE_S, f"the deburring arm stands {held['longest']:.0f} s with a casting and no seat for it"

    def machine_waits(tl, t0, t1):
        # The arm kept at the press comes late to the die: the machine stands open for it, and casts on.
        held = held_up(tl).get(("cast/dcm", "die open"), {"longest": 0.0})
        shots = len(tl.signal("cast/dcm/ejected").rising_edges())
        return held["longest"] > 10.0 and shots == len(CASTS), (
            f"the machine stands {held['longest']:.0f} s with its die open for the arm, and casts all {shots} shots")

    run = [V.cycle_within(horizon, program="line/shift"), V.check(through, "the hero cast, machined, packed and on the dock"),
           V.check(all_good, "every part that came packed, two pallets shipped")]
    return [
        V.TestCase("the run: the hero from the die to the dock",
                   expect=[*run, V.check(in_takt, f"every cell a part in {TAKT:.0f} s or sooner"),
                           V.check(answered, "every call for a pallet answered")]),
        V.TestCase("an AMR held up", scenario="amr_late",
                   expect=[*run, V.check(casting_waits, "the casting cell waits for its pallet"),
                           V.check(machine_waits, "the die casting machine waits, and goes on")],
                   notes=SCENARIOS["amr_late"]),
    ]


LATE_CASE = "an AMR held up"


def floor_documents(factory: Factory, out: Path) -> list[Path]:
    """What is written of the floor as it stands: the bill and the I/O of
    the whole of it, its layout, the project. (Before the picture is drawn:
    `picture` stands display shapes in the scene, and they are not the
    plant's.)"""
    out.mkdir(parents=True, exist_ok=True)
    scene = factory.scene
    files = [out / name for name in ("factory_bom.md", "factory_bom.csv", "factory_io.csv", "factory_layout.svg",
                                     "factory.botrail")]
    scene.export_bom(files[0])
    scene.export_bom(files[1])
    scene.export_io_list(files[2])
    scene.export_layout(files[3], scale=30, title="Converter case line")
    scene.save_project(files[4])
    return files


def deliver(factory: Factory, tl, out: Path, *, fat: bool = True, hero_cut: tuple | None = None,
            floor: list | None = None):
    """The line's documents, written into `out` from the one source: the
    run written up, the floor's own (`floor_documents`, written here
    unless they already are) — and the acceptance test with the report
    that binds them. Returns the files and the FAT."""
    out.mkdir(parents=True, exist_ok=True)
    scene = factory.scene
    files: list[Path] = list(floor) if floor is not None else floor_documents(factory, out)
    sheet = None
    if fat:
        horizon = round(tl.duration + 120.0, 1)
        sheet = bt.vc.run_fat(scene, fat_cases(factory, horizon), factory.programs, horizon=horizon,
                              title="Converter case line FAT")
    late = sheet.timelines.get(LATE_CASE) if sheet is not None else None
    (out / "factory_line.md").write_text(line_sheet(factory, tl, late, hero_cut))
    files.insert(0, out / "factory_line.md")
    if sheet is not None:
        sheet.save(out / "factory_fat.md")
        files.append(out / "factory_fat.md")
        report = scene.cell_report({"baseline": tl}, deliverables=files, title="Converter case line",
                                   sections=[sheet.section()])
        report.save(out / "factory_report.md")
        files.append(out / "factory_report.md")
    return files, sheet


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", nargs="?", default=str(HERE / "diecast_factory.usdc"))
    parser.add_argument("--catalog-root", default=None,
                        help="a local catalog build to read the machines from, instead of the published catalog")
    parser.add_argument("--scenario", choices=sorted(SCENARIOS), default=None,
                        help="bake the line with: " + "; ".join(f"{k} — {v}" for k, v in SCENARIOS.items()))
    parser.add_argument("--no-fat", action="store_true",
                        help="leave the acceptance test (and the run with an AMR held up) out of the documents")
    parser.add_argument("--studio", action="store_true")
    args = parser.parse_args()

    factory = build(catalog_root=args.catalog_root)
    scene = factory.scene
    print(f"the floor: {len(scene.robots)} machines with joints, {len(scene.obstacle_names)} things, "
          f"{len(factory.programs)} programs")
    if args.scenario:
        print(f"scenario {args.scenario}: {SCENARIOS[args.scenario]}")
    tl = bake(factory, scenario=args.scenario)
    ships, takt = shipped(tl), takts(factory, tl)
    cast_at = tl.signal("cast/dcm/ejected").rising_edges()
    print(f"baked {tl.duration:.1f} s: {len(cast_at)} shots, {len(ships['rows'])} parts packed, "
          f"{ships['pallets']} pallets on the dock")
    row = next((r for r in ships["rows"] if r["shot"] == HERO), None)
    if row is not None and ships["hero_on_dock"] is not None:
        print(f"  the hero, shot {HERO}: ejected {cast_at[0]:.1f} s, packed {row['t']:.1f} s on seat {row['seat']}, "
              f"on the dock {ships['hero_on_dock']:.1f} s ({ships['hero_on_dock'] - cast_at[0]:.0f} s from the die)")
    print(f"  a part every: casting {takt['casting']:.1f} s, machining {takt['machining']:.1f} s "
          f"(each cell {takt['machining 1']:.1f} s), packing {takt['packing']:.1f} s — asked {TAKT:.0f} s")
    for area, c in wip(factory, tl).items():
        print(f"  {area:18s} {c['start']:2d} parts as the run begins, {c['mean']:4.1f} on average, {c['max']:2d} at the most")
    out_dir = Path(args.out).with_name("diecast_factory_deliverables")
    floor = floor_documents(factory, out_dir)
    shown, first, second = picture(factory, tl)
    print(f"  the hero machined: {first.removed_volume * 1e6:.2f} cm³ + {second.removed_volume * 1e6:.2f} cm³ off, "
          f"within ±{second.tolerance * 1e3:.2f} mm of the drawing: {'yes' if second.ok else 'NO'}")
    hot = hero_heat(factory, tl)
    print(f"  the hero as heat: {casting.EJECT_C:.0f} °C off the die, {hot['quenched']:.0f} °C out of the tank, "
          f"{hot['clamped']:.0f} °C at the first cut ({hot['growth_mm']:.2f} mm long)"
          + ("" if hot["packed"] is None else f", {hot['packed']:.0f} °C packed"))

    files, sheet = deliver(factory, tl, out_dir, fat=not args.no_fat, hero_cut=(first, second), floor=floor)
    print(f"wrote {len(files)} documents to {out_dir}/")
    if sheet is not None:
        print(f"FAT: {'ok' if sheet.ok else 'FAILED'}")
    # Fifteen frames a second: twelve minutes of a floor at thirty is twice the file and no more to see.
    warnings = shown.export_usd(args.out, fps=15)
    print(f"wrote {args.out}" + (f" ({warnings})" if warnings else ""))
    if args.studio:
        # The view stays on the hero from the trim press, where the shot becomes it, to the dock — and
        # opens there: the die behind, the tank beside, the shot on its way.
        scene.show_timeline(shown)
        x, y, z = tl.object_pose(part(HERO), hot["sheared"] + 0.1)[0]
        bt.studio(scene, follow=part(HERO), view=((x - 3.0, y - 3.6, z + 3.4), (x, y, z)))


if __name__ == "__main__":
    main()

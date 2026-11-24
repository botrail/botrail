"""A die casting cell: ingots in, trimmed and deburred castings out.

The cell a die caster runs today, built from public figures. At its
middle stands UBE Machinery's UB850iS2 (8,500 kN, catalog pack
`ube_machinery/ub-is2/ub850is2` — its specification table, its dimension
table and its die-mounting drawing), stood by
`bt.parts.die_casting_machine` as the envelopes a cell verifies against
and as a mechanism: the moving platen, the ejector and the plunger are
three joints of `dcm/axes`. Round it, on the operator's side:

* a melting and holding furnace drawn to Daiki Engineering's SER-300
  (300 kg/h, 1,050 kg): its bath and the charge in its melting tower are
  two numbers the furnace's own program keeps (`furnace`, a plant
  program — what it weighs after each ingot, each ladle, each second of
  melting) and its control reads through a level probe and a
  thermocouple;
* a FANUC M-20iD/25 that takes ingots off the bundle under a 3D camera
  and drops them into the tower when the charge runs low;
* a swing-arm ladle that scoops when the machine says a shot is coming,
  stands over the sleeve as the die locks, and pours;

and on the helper's:

* a FANUC M-710iD/50M with a biscuit chuck, which goes in between the
  tie bars once the die is open, takes the shot off the ejector, holds
  it under two photoelectric sensors that look for its last overflows
  (a shot short of them left metal in the die: the die does not close
  again), quenches it and stands it in the trim press;
* a FANUC M-20iD/25 on the fixed platen with a spray lance;
* a horizontal trimming press drawn to the outline of Suga Machine
  Industry's TPH-3D: its punch shears the gating off and the casting
  stays in the nest; what is cut off falls through to a conveyor and
  rides an enclosed elevator back to the furnace's tower;
* a third M-20iD/25, which takes the casting out of the press from the
  far side, runs its flange round an ATI RCV-250 deburring spindle that
  stands still — the stubs the press left are cut off the casting's
  mesh, in its hand — and sets it on the pallet the next cell takes.

**The machine's program is not written here.** It is derived from the
casting conditions (`CONDITIONS` — UBE's published sheet for a converter
case on this class of machine: 0.3 m/s to 505 mm, 3.0 m/s to 615 mm, then
1.0 m/s; 40 MPa; 10 s of cooling; three warm-up shots) by
`bt.casting.sequence`. So the interlock table and the handshake are the
conditions': the die shuts only with both arms out, the last casting
whole, metal in the furnace, the safety door shut and no E-stop in.

**The casting is the die's.** The die halves, the shot that appears in
the cavity, the casting the press leaves and what it cuts off are the
meshes of `examples/assets/converter_case` — an EV DC-DC converter case
of this example's own design, 1,964 g as cast in a 3,348 g shot. The
metal's flow and its freezing are not simulated: the conditions say when
the casting is there. What it weighs and what it presents to the clamp
are measured off the mesh and sized against the machine before the cell
is built, and what the cell weighs in and out is balanced after it has
run: ingots charged, returns back in the tower, metal ladled, castings
on the pallet.

Three things a cell like this is tested for are its scenarios, and rows
of its acceptance test: the bundle of ingots not delivered (the bath
runs down to the ladle's limit and the machine stands, die open, with
nothing poured dry), an overflow left in the die (the sensors miss it,
the die does not close on it), and a cold start (the first three shots
go back to the furnace whole and never reach the press).

Run with:  python examples/casting/diecast_cell_demo.py [out.usdc] [--studio]
                 [--catalog-root DIR] [--open MM] [--scenario NAME] [--shots N]
"""

from __future__ import annotations

import argparse
import math
import os
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

import botrail as bt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import _converter_case as case
import _diecast_equipment as equipment

MM = 1e-3
MACHINE = "ube_machinery/ub-is2/ub850is2"
MACHINE_SHAPE = "ube_machinery/ub-is2/ub850is2-reference"     # the machine's picture: a reference model of it
EXTRACT_ARM = "fanuc/m710id/m710id-50m/r1"
SPRAY_ARM = "fanuc/m20id/m20id-25/r1"             # the spray, the deburring and the charging arm
CONTROLLER = "fanuc/r-30ib-plus/cabinet/r1"       # every arm runs on an R-30iB Plus; here in its A-cabinet
SPINDLE = "ati/rcv/rcv-250/r1"
SENSOR = "omron/e3z/standard/r1"
CAMERA = "mech_mind/mech-eye/pro-m/r1"
BELT = "botrail/conveyor/belt-unit/r1"
FENCE = "axelent/fence/x-guard-classic/r2"
CURTAIN = "keyence/gl-r/series/r1"
CABINET = "rittal/vx25/base/r1"
STAND = "nord_modules/pallet-rack/eu/r1"
# The signal tower: PATLITE's 60 mm LR6, three tiers, direct mount. 60 mm
# across and 219 mm tall are the published figures; 40 mm a lens is taken.
TOWER = {"manufacturer": "PATLITE", "model": "LR6-302WJNW-RYG", "diameter": 0.060, "height": 0.219, "lens": 0.040}
# The cell's own controller, in the cell cabinet: the relays between the
# machines and the desk — sixteen inputs and sixteen outputs cover them.
CELL_PLC = {"manufacturer": "Mitsubishi Electric", "model": "FX5U-32MT/ES"}
EXTRACT, SPRAY, DEBURR, LOADER = "extract", "spray", "deburr", "loader"

# ------------------------------------------------------------- conditions
# UBE Machinery's published sheet for a converter-case die on the standard
# 850 t machine (technical report 2025, table 7 and the cycle chart of
# figure 4): the shot's profile, the casting pressure, 10 s of cooling,
# and what the machine takes to shut (2.8 s) and open (3.3 s) the die.
# The opening (the machine's whole die stroke), the ejection, the shot
# delay and the warm-up count are this cell's choices.
OPEN = 0.76
EJECT = 0.10
CONDITIONS = bt.casting.Conditions(
    pressure_mpa=40.0, fast_mps=3.0, slow_mps=0.3, fast_at_m=0.505, decel_mps=1.0, decel_at_m=0.615,
    melt_c=660.0, delay_s=0.5, rise_s=0.013, cooling_s=10.0,
    open_m=OPEN, close_s=2.8, open_s=3.3, eject_m=EJECT, eject_s=0.5, retract_s=0.5, return_s=2.0, warmup=3,
)
#: What UBE's chart gives each step of the cycle on the standard machine
#: (s) — a die with cores, which this one has not.
PUBLISHED = {"core in": 2.5, "die close": 2.8, "pour": 4.0, "shot": 2.3, "cooling": 10.0, "die open": 3.3,
             "core out": 2.2, "extraction": 3.0, "spray": 15.0, "cycle": 43.1}
#: What the casting and the hand need between the die faces: the chuck
#: and the arm's wrist behind the biscuit (0.43 m), the shot drawn 0.10 m
#: back off its core, and the fixed half 0.1 m from the wrist.
CLEARANCE = 0.70
SHOTS = 3                      # shots in the feeder: each comes back to it from the press or the hopper
RETURNS = 3                    # ... and gatings: each comes back from the furnace's tower
RUN = 6                        # shots the operator's script casts before it stops the cell

# The ladle's own times: down into the well and out of it, across to the
# sleeve, and the pour — lowered, tilted, drained.
DIP_S, FILL_S, RAISE_S, CARRY_S, LOWER_S, TILT_S, DRAIN_S, LEVEL_S = 1.0, 1.0, 1.0, 2.5, 1.0, 2.5, 0.5, 1.0
POUR_TILT = math.radians(75.0)

# The arms: where they stand in the machine's frame (the fixed die face on
# the centre line at the origin, +X the way the die opens, +Y the helper's
# side), and how fast they are taken: a share of the axis speeds FANUC
# publishes, the tool no faster than `TOOL_SPEED`, and a moment to settle.
EXTRACT_AT = (0.60, 2.15, 0.0)
EXTRACT_SPEEDS = [math.radians(v) for v in (180, 180, 180, 260, 260, 370)]    # M-710iD/50M
SPRAY_SPEEDS = [math.radians(v) for v in (210, 210, 265, 420, 420, 720)]      # M-20iD/25
SHARE, TOOL_SPEED, SETTLE = 0.7, 2.0, 0.15
STRAIGHT = 0.02                # a straight move is cut until its joint ramps stay this near the line
GRIP_S = 0.3
DRAW = 0.10                    # the chuck stands this far back from the biscuit, in and out
OUTSIDE = 1.05                 # ... and this far out of the machine's centre line while it waits
SPRAY_STAND = (0.45, 0.45, 0.25)
STANDOFF = 0.25                # the nozzle plate from a die face
SPRAY_SPAN = (1.80, 1.45)      # the pass down a die face: from and to (m above the floor)
SPRAY_S = 1.5                  # ... and what one pass takes
SPRAY_HOME = (0.60, 2.62)      # the plate parked over the die: x, z

# -- the helper's side: check, quench, trim -----------------------------------
CHECK_TURN = math.radians(40.0)           # the arm's first axis from where it waits to where the sensors look
CHECK_S = 0.3
CHECK_POINTS = ((-0.120, 0.116), (0.120, 0.116))   # the two overflows the sensors look for: x, y in the casting
CHECK_ABOVE = 0.19                         # a sensor's lens above its overflow
TANK_AT = (1.85, 2.15)                     # the quench tank, east of the arm
TANK = (0.70, 0.95, 0.75)                  # ... long the way the arm reaches over it: the wrist stands over the water
TANK_SHOT = 0.22                           # ... behind the shot, which goes in this far off the tank's middle
PRESS_SHIFT = 0.50                         # the press stands this far east of where a half turn would put it:
                                           # the arm's first axis stops 185° either way
QUENCH_S, DRAIN_S_ = 3.0, 1.0              # under water, and over the tank letting it run off
TRIM_S = {"close": 1.2, "shear": 0.3, "open": 1.2}
RETURN_BELT = {"top": 0.90, "width": 0.50, "speed": 0.20, "west": -1.90}
LIFT = {"speed": 0.25, "legs": (3.5, 1.6, -1.05)}

# -- the far side of the press: deburr, pallet ---------------------------------
DEBURR_AT = (0.95, 5.65)                   # north of the nest: its forearm comes in square to the press
DEBURR_STAND = 0.80
DEBURR_SPEEDS = SPRAY_SPEEDS
BUR_AT = (0.05, 6.00, 1.15)                # the bur's tip: it lies level, pointing at the casting
BUR_LEVEL = (case.parting_z() - case.GATE_T / 2) * MM    # the bur's axis in the casting: the middle of a gate's stub
BUR_SKIM = 0.00002                         # the bur's end off the flange's own face: it takes the stubs alone
FEED = 0.06                                # m/s along an edge
LEAD = 0.020                               # the bur starts and ends this far past an edge's ends
PALLET_AT = (0.95, 6.95)
BESIDE = 0.65                              # ... and this far out of the press before it is turned
PULL = 0.115                               # the casting comes this far out of the nest before it goes sideways
SLOTS = (3, 2)                             # castings on the pallet: along X, along Y
SLOT_PITCH = (0.36, 0.26)

# -- the operator's side: furnace, ingots -----------------------------------------
LOADER_AT = (-3.10, -2.60)
LOADER_STAND = 2.00
DROP_PITCH = math.radians(55.0)             # the hand points this far below level as it lets an ingot go:
                                            # the ingot goes in nose up, and the wrist is not folded back
INGOTS_AT = (-3.75, -3.60)
INGOTS = 6                                  # loose ingots on the bundle: what a run can charge
LOADER_REST = math.radians(-110.0)          # the charging arm's first axis as it stands by, over the bundle
#: The furnace as the cell starts, and what its control holds it to: the
#: bath (kg) and the least the ladle still reaches, the charge standing
#: in the tower (kg) and the level below which an ingot is asked for,
#: the bath's temperature (°C) between the holding burner's two limits
#: and the least the machine casts at. The burner's rates are set
#: values, not the furnace's: the maker publishes its capacity (300 kg/h
#: melted, 1,050 kg held), not how fast its bath answers.
FURNACE = {"bath_kg": 900.0, "bath_min_kg": 60.0, "bath_full_kg": 1050.0, "charge_kg": 10.0, "charge_at_kg": 6.0,
           "temp_c": 660.0, "temp_band_c": (655.0, 665.0), "temp_min_c": 650.0, "heat_c_s": 0.05, "loss_c_s": 0.02,
           "low_start_kg": 62.0}
# Where the feeders' pools wait, and what a scenario takes away or brings:
# under the machine and under the floor, a stack each — out of sight, and
# out of the plan the layout draws.
PARKED = {"shot": (0.5, 0.0, -1.0), "part": (1.5, 0.0, -1.0), "returns": (2.5, 0.0, -1.0),
          "scrap": (3.5, 0.0, -1.0), "ingot": (4.5, 0.0, -1.0), "remnant": (5.0, 0.0, -1.0)}
STACKED = (0.0, 0.0, -0.5)
SCAN = 0.01                                 # the bake's scan (s): what a plant rung integrates over
GATING, WHOLE = 1, 2                        # what the counter at the tower reads of a piece: a gating, a whole shot
LAST_RETURNS_S = 45.0                       # what the last gating takes from the hopper to the tower
GATE_S = 60.0                               # what an interlock's row of the acceptance test is run for
CABINETS = {EXTRACT: (-0.60, 3.05), SPRAY: (-1.35, 3.05), DEBURR: (2.45, 6.30), LOADER: (-4.35, -2.30)}


@dataclass
class Line:
    """How the cell stands in a line (`build(line=)`; on its own it has
    none): the castings it makes under the names the line gives them;
    what is on its pallet as the run begins; and the pallet on a rack an
    AMR drives under from the gate (the pallet lies across the rack's two
    rails, its long side to the gate, as it does on the floor). The
    pallet is the line's to change: the cell says when it is full
    (`wip/full`), waits for the line to have stood another one there (the
    line's word `pallets`, the first one counted), and counts from one
    again."""

    parts: list                                  # the castings the cell makes, in the order it makes them
    waiting: tuple = ()                          # castings on the pallet's first seats as the run begins
    pallets: str = "line/wip.pallets"            # the line's word: the pallets it has stood here
    stand: str = STAND                           # the rack the pallet stands on


@dataclass
class Cell:
    scene: bt.Scene
    dcm: bt.parts.DieCastingMachine
    hs: bt.tending.Handshake
    shot: bt.casting.Shot
    ladle: dict
    origin: tuple[float, float, float]
    turned: tuple[float, float, float, float]
    conditions: bt.casting.Conditions = CONDITIONS
    controller: object = CONTROLLER
    catalog_root: str | None = None
    run: int = RUN
    furnace: dict = field(default_factory=dict)
    press: dict = field(default_factory=dict)
    tank: dict = field(default_factory=dict)
    lift: dict = field(default_factory=dict)
    station: dict = field(default_factory=dict)
    stack: dict = field(default_factory=dict)
    slots: list = field(default_factory=list)
    shots: list[str] = field(default_factory=list)
    parts: list[str] = field(default_factory=list)
    returns: list[str] = field(default_factory=list)
    scraps: list[str] = field(default_factory=list)
    masses: dict = field(default_factory=dict)
    taught: dict = field(default_factory=dict)
    programs: list[str] = field(default_factory=list)
    line: Line | None = None


def local_pack(pack: str, catalog_root: str | None = None) -> Path | None:
    """`pack` out of a local catalog build, where one is named
    (`catalog_root`, or `BOTRAIL_CATALOG_BUILD`) and holds it — at the
    revision asked for, or its latest."""
    configured = catalog_root or os.environ.get("BOTRAIL_CATALOG_BUILD")
    if configured:
        root = Path(configured).expanduser()
        for local in (root / pack, *sorted(root.glob(f"{pack}/r*"), reverse=True)):
            if (local / "manifest.yaml").is_file():
                return local
    return None


def pack(ref: str, catalog_root: str | None = None):
    """A catalog article: out of a local catalog build where it is there,
    by its id otherwise."""
    return local_pack(ref, catalog_root) or ref


def machine_pack(catalog_root: str | None = None):
    """The machine's pack: out of a local catalog build where there is one,
    the published catalog otherwise — and `None` where neither has it (no
    network): the machine then stands on the same public figures, which
    `bt.parts` carries."""
    local = local_pack(MACHINE, catalog_root)
    if local is not None:
        return local
    try:
        bt.catalog_package(MACHINE)
    except (ValueError, OSError, ImportError):
        return None
    return MACHINE


def machine_shape(catalog_root: str | None = None):
    """The machine's picture — a reference model drawn from its published
    figures — out of a local catalog build where there is one, the
    published catalog otherwise; `None` where neither has it: the
    machine is then seen as the envelopes it is verified against."""
    local = local_pack(MACHINE_SHAPE, catalog_root)
    if local is not None:
        return local
    try:
        bt.catalog_package(MACHINE_SHAPE)
    except (ValueError, OSError, ImportError):
        return None
    return MACHINE_SHAPE


def arm(ref: str, catalog_root: str | None = None) -> bt.Robot:
    local = local_pack(ref, catalog_root)
    return bt.Robot.from_package(str(local)) if local is not None else bt.Robot.from_catalog(ref)


# ------------------------------------------------------------------ poses
Quat = tuple[float, float, float, float]
HALF_Y: Quat = (0.0, 1.0, 0.0, 0.0)
HALF_Z: Quat = (0.0, 0.0, 1.0, 0.0)
OPENING_DOWN: Quat = (1.0, 0.0, 0.0, 0.0)
LEVEL: Quat = (0.0, 0.0, 0.0, 1.0)
_mul, _turn = equipment._qmul, equipment._qturn


def _yaw(angle: float) -> Quat:
    return (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))


def _add(a, b) -> tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b) -> tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


#: The biscuit's centre in the casting's frame: where the chuck holds it.
BISCUIT = (0.0, case.SHOT_Y * MM, -(case.BISCUIT_T / 2 - case.parting_z()) * MM)
#: The casting's frame from the deburring hand's: the hand goes in through
#: the opening, its pads along the casting's Y.
GRIPPED: Quat = HALF_Y


def parked(pool: str, i: int) -> tuple[float, float, float]:
    """Where the `i`-th of a feeder's `pool` waits its turn."""
    return _add(PARKED[pool], tuple(i * v for v in STACKED))


def held(origin, quat: Quat) -> tuple[float, float, float]:
    """Where the chuck's jaws are with a shot standing at `origin` turned
    `quat`: round its biscuit."""
    return _add(origin, _turn(quat, BISCUIT))


def ladle_pose(ladle: dict, where: str, *, lift: float = 0.0, pour: float = 0.0) -> list[float]:
    """The ladle's joints `[lift, swing, tilt]` with the cup at the
    furnace's `well` or `over` the sleeve, level unless it pours."""
    swing = ladle[where]
    return [lift, swing, -swing - pour]


def machine_pose(cell: Cell, *, clamp: float, eject: float = 0.0, shot: float = 0.0) -> list[float]:
    joints = cell.scene.robot_of(cell.dcm.axes).joint_names
    return [{"clamp": clamp, "eject": eject, "shot": shot}[j] for j in joints]


def press_point(cell: Cell, across: float = 0.0, up: float = 0.0, ahead: float = 0.0):
    """A point given in the frame of a shot seated in the trim press —
    `across` toward the loading side, `up`, `ahead` toward the ram — in
    the cell."""
    return _add(cell.press["seat"], _turn(cell.press["quat"], (across, up, ahead)))


# ------------------------------------------------------------------- build
def build(*, catalog_root: str | None = None, conditions: bt.casting.Conditions = CONDITIONS,
          run: int = RUN, line: Line | None = None) -> Cell:
    """The cell, taught and programmed, for a run of `run` shots — in a
    line (`line`), for as many as the castings the line names."""
    if line is not None:
        run = len(line.parts)
    scene = bt.Scene()

    # -- the machine, set up for this die -----------------------------------
    dcm = bt.parts.die_casting_machine(
        scene, "dcm", die=(case.DIE_FIXED_T * MM, case.DIE_MOVING_T * MM),
        die_size=((case.DIE_X[1] - case.DIE_X[0]) * MM, (case.DIE_Y[1] - case.DIE_Y[0]) * MM),
        tip=case.SLEEVE_D * MM, catalog=machine_pack(catalog_root), shape=machine_shape(catalog_root),
        model="UB850iS2", manufacturer="UBE Machinery")
    # The die is drawn in its part's frame: the parting plane is the
    # sealing face as cast, 0.8 mm outside the finished one.
    (px, py, pz), turned = scene.frame(dcm.parting)
    origin = _add((px, py, pz), _turn(turned, (0.0, 0.0, -case.parting_z() * MM)))
    scene.add_mesh("die/fixed", case.asset("die_fixed"), origin, quaternion=turned)
    scene.add_mesh("die/moving", case.asset("die_moving"), origin, quaternion=turned)
    scene.attach("die/moving", link=dcm.platen_link, touch_links=[dcm.platen_link], robot=dcm.axes)
    for half in ("fixed", "moving"):
        scene.set_part(f"die/{half}", kind="obstacle", category="tooling.die", model=f"CC-320 die, {half} half",
                       description="converter case die (design of this example)")
    # The two halves close on each other, and on the casting between them —
    # on the die's own axis and nowhere else: a casting dragged across a
    # die face is a collision.
    along = (origin, _turn(turned, (0.0, 0.0, 1.0)), 0.02, 0.10)
    scene.allow_object_obstacle_contact("die/moving", "die/fixed", window=along)

    # -- the metal, as the meshes weigh it -------------------------------------
    def weighs(name: str) -> float:
        return bt.casting.measure(case.asset(name)).mass(case.DENSITY)

    masses = {"shot": weighs("shot"), "casting": weighs("trimmed"), "returns": weighs("returns"),
              "as_cast": weighs("as_cast"), "ingot": equipment.INGOT_KG}

    # -- the castings: a feeder at the cavity, one a shot ---------------------
    shots = [f"shot/{i}" for i in range(SHOTS)]
    for i, name in enumerate(shots):
        scene.add_mesh(name, case.asset("shot"), parked("shot", i))
        for half in ("die/fixed", "die/moving"):
            scene.allow_object_obstacle_contact(name, half, window=along)
            scene.allow_object_obstacle_contact(half, name, window=along)
    scene.set_part("shot", kind="group", category="workpiece", model="CC-320 shot", qty=1,
                   mass_kg=round(masses["shot"], 3),
                   description="converter case as it leaves the die: casting, runner, biscuit and overflows")
    scene.add_source("caster", shots, park=PARKED["shot"], position=origin, pitch=STACKED, quaternion=turned)

    # -- sized before anything moves ------------------------------------------
    shot = bt.casting.Shot.from_meshes(case.asset("shot"), case.asset("as_cast"), gate_mm2=case.gate_area_mm2(),
                                       density=case.DENSITY)
    hs = bt.casting.sequence(scene, dcm, conditions, source="caster", castings=["shot"],
                             biscuit=case.BISCUIT_T * MM, shot=shot, clearance=CLEARANCE)

    # -- the ladle, and the furnace it dips in ---------------------------------
    pour, _ = scene.frame(dcm.pour)
    ladle = equipment.ladle(scene, "ladle", tuple(pour))
    wx, wy, wz = ladle["cup_well"]
    furnace = equipment.furnace(scene, "furnace", (wx, wy), rim=round(wz - 0.004, 3))

    cell = Cell(scene, dcm, hs, shot, ladle, tuple(origin), tuple(turned), conditions,
                pack(CONTROLLER, catalog_root), catalog_root, run, furnace=furnace, shots=shots, masses=masses,
                line=line)
    extraction(cell)
    spraying(cell)
    trimming(cell)
    deburring(cell)
    charging(cell)

    # As the cell starts: the die open, the ladle in the well, the arms out.
    scene.set_joint_positions(machine_pose(cell, clamp=conditions.open_m), robot=dcm.axes)
    scene.set_joint_positions(ladle_pose(ladle, "well"), robot=ladle["axes"])
    if hits := [f"{a[1]} x {b[1]}" for a, b in scene.check_collisions()]:
        raise RuntimeError(f"the cell does not stand as it is built: {', '.join(hits)}")
    teach(cell)
    guarding(cell)
    program(cell)
    scenarios(cell)
    return cell


def extraction(cell: Cell) -> None:
    """The extraction arm on the helper's side, its chuck, and the tank
    it quenches in."""
    scene, shots = cell.scene, cell.shots
    extract = arm(EXTRACT_ARM, cell.catalog_root).attach_tool(equipment.chuck(case.SLEEVE_D * MM), mount="mount",
                                                              tcp="tip", prefix="chuck_")
    scene.add_robot(extract, name=EXTRACT, base_position=EXTRACT_AT, base_quaternion=_yaw(-math.pi / 2))
    scene.set_part(f"{EXTRACT}/tool", kind="tool", category="gripper.chuck", model="biscuit chuck",
                   description="two-jaw chuck on the biscuit (design of this example)")
    # The jaws close on the biscuit: declared, not found.
    jaws = [f"chuck_{jaw}" for jaw in equipment.JAWS]
    for jaw in jaws:
        for name in shots:
            scene.allow_link_obstacle_contact(jaw, name, robot=EXTRACT)
    # The chuck's hold follows its coil, with a reach: energised while the
    # die still holds the casting, it takes it the moment the die lets go.
    scene.define_signal("extract/chuck")
    scene.define_signal("extract/next", initial=True)       # the die has closed since the arm came out of it
    scene.bind_grasp("extract/chuck", robot=EXTRACT, parts=["shot"], reach_m=0.03,
                     touch_links=[*jaws, "chuck_palm"])
    cell.tank = equipment.quench_tank(scene, "quench", TANK_AT, size=TANK)


def spraying(cell: Cell) -> None:
    """The spray arm on the fixed platen."""
    scene = cell.scene
    lo, hi = scene.obstacle_bounds("dcm/fixed_platen")
    sx, sy, sh = SPRAY_STAND
    stand = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2])
    scene.add_box("spray_stand", (sx, sy, sh), (stand[0], stand[1], stand[2] + sh / 2), color=equipment.STEEL)
    scene.set_part("spray_stand", kind="obstacle", category="structure.pedestal", model="spray arm riser",
                   description="riser on the fixed platen (design of this example)")
    spray = arm(SPRAY_ARM, cell.catalog_root).attach_tool(equipment.spray_head(), mount="mount", tcp="tip",
                                                          prefix="head_")
    scene.add_robot(spray, name=SPRAY, base_position=(stand[0], stand[1], stand[2] + sh))
    scene.set_part(f"{SPRAY}/tool", kind="tool", category="applicator.spray", model="die spray lance",
                   description="lance and nozzle plate: release agent, air (design of this example)")
    scene.allow_link_obstacle_contact("base_link", "spray_stand", robot=SPRAY)     # bolted to it
    scene.define_signal("spray/on")                 # the release agent's valve, and the air's
    scene.define_signal("spray/air")
    scene.add_spray_cone("spray/mist", "spray/on", SPRAY, length=STANDOFF + 0.05, radius=0.14)


def trimming(cell: Cell) -> None:
    """The trim press — where the extraction arm reaches it turned half
    round from the die — with what goes in and comes out of it: the shot
    back to its feeder as the punch shears it, the casting in the nest,
    the gating on the returns conveyor under the hopper, and that
    conveyor and its elevator to the furnace's tower."""
    scene, c = cell.scene, cell.conditions
    axis = _turn(cell.turned, (0.0, 0.0, 1.0))
    ejected = _add(cell.origin, tuple((c.open_m - c.eject_m) * v for v in axis))
    # The arm takes the shot off the die at `ejected`; half a turn of its
    # first axis later the shot would stand the same way round in the
    # press. The press stands a little short of that half turn.
    seat = (2 * EXTRACT_AT[0] - ejected[0] + PRESS_SHIFT, 2 * EXTRACT_AT[1] - ejected[1], ejected[2])
    quat = equipment.TRIM_QUAT
    scene.add_mesh("trim_die/nest", case.asset("trim_nest"), seat, quaternion=quat)
    scene.set_part("trim_die/nest", kind="obstacle", category="tooling.trim_die", model="CC-320 trim nest",
                   description="converter case trim die, the nest (design of this example)")
    # What the punch reaches over: the side overflows, the top ones with
    # their vents, the runner and the biscuit.
    over = case.OVERFLOW["gate"][2] + case.OVERFLOW["size"][1]
    side = (case.LENGTH / 2 + over) * MM + 0.03
    reach = (side, side, (case.WIDTH / 2 + over + case.CHILL_VENT["size"][1]) * MM + 0.02,
             (-case.SHOT_Y + case.SLEEVE_D / 2) * MM + 0.02)
    press = equipment.trim_press(scene, "trim", seat, "trim_die/nest", nest_depth=(case.FLANGE_T + case.NEST_H) * MM,
                                 flange=(case.LENGTH * MM, case.WIDTH * MM), reach=reach)
    cell.press = press
    press_axes = press["axes"]
    window = (seat, _turn(quat, (0.0, 0.0, 1.0)), 0.02, 0.10)

    # -- the pools: castings (one a good shot), gatings and scrapped shots ------
    cell.parts = list(cell.line.parts) if cell.line is not None else [f"part/{i}" for i in range(cell.run)]
    cell.returns = [f"returns/{i}" for i in range(RETURNS)]
    cell.scraps = [f"scrap/{i}" for i in range(RETURNS)]
    for i, name in enumerate(cell.parts):
        scene.add_mesh(name, case.asset("trimmed"), parked("part", i))
    for i, name in enumerate(cell.returns):
        scene.add_mesh(name, case.asset("returns"), parked("returns", i))
    for i, name in enumerate(cell.scraps):
        scene.add_mesh(name, case.asset("shot"), parked("scrap", i))
    masses = cell.masses
    scene.set_part("part", kind="group", category="workpiece", model="CC-320 casting", qty=1,
                   mass_kg=round(masses["casting"], 3), description="converter case as trimmed: the gates' stubs "
                                                                    "still on its flange until it is deburred")
    scene.set_part("returns", kind="group", category="material.returns", model="CC-320 gating", qty=1,
                   mass_kg=round(masses["returns"], 3),
                   description="what the trim press cuts off: biscuit, runner, overflows — back to the furnace")
    scene.set_part("scrap", kind="group", category="material.returns", model="CC-320 warm-up shot", qty=1,
                   mass_kg=round(masses["shot"], 3), description="a shot not kept, whole, on its way to the furnace")
    # The casting sits in the nest and the shot is seated there — on the
    # nest's own axis; the punch shears past both.
    for name in (*cell.shots, *cell.parts):
        scene.allow_object_obstacle_contact(name, "trim_die/nest", window=window)
        scene.allow_link_obstacle_contact("ram", name, robot=press_axes)
    for signal in ("trim/hold", "trim/keep"):
        scene.define_signal(signal)
    scene.bind_grasp("trim/hold", robot=press_axes, parts=["shot"], link="bed", reach_m=0.06)
    scene.bind_grasp("trim/keep", robot=press_axes, parts=["part"], link="seat", reach_m=0.06)

    # -- the returns conveyor under the hopper, and the elevator ------------------
    belt = RETURN_BELT
    east = round(press["hole"][1] - 0.04, 2)
    length = round((east - belt["west"]) / 0.05) * 0.05
    bt.parts.conveyor(scene, "returns_belt", length, belt["width"], (east - length / 2, seat[1], belt["top"]),
                      catalog=pack(BELT, cell.catalog_root), direction=(-1.0, 0.0), speed=belt["speed"], running=True)
    ox, oy, top = cell.furnace["opening"]
    lift_x = ox - 0.07
    head = (lift_x, oy + 0.10, top + 0.30)
    slope = (head[2] - (belt["top"] - 0.10)) / (seat[1] - head[1])
    foot = (lift_x, seat[1] + 0.30, belt["top"] - 0.10 - 0.30 * slope)
    cell.lift = {"foot": foot, "head": head,
                 **equipment.returns_lift(scene, "returns_lift", foot, head, speed=LIFT["speed"], legs=LIFT["legs"])}
    landing = (seat[0] - 0.15, seat[1], belt["top"])
    cell.press["landing"] = landing

    # The shot goes back to its feeder the moment the press's hold lets go
    # of it — seated, as the punch shears it — and the casting and the
    # gating stand where it was: the one in the nest, the other under the
    # hopper it fell through.
    scene.add_sink("trim/cut", seat, (0.05, 0.05, 0.05), "caster")
    scene.add_source("trimmer", cell.parts, park=PARKED["part"], position=seat, pitch=STACKED, quaternion=quat)
    scene.add_source("gating", cell.returns, park=PARKED["returns"],
                     position=(landing[0], landing[1] + 0.06, landing[2] + (case.BISCUIT_T - case.parting_z()) * MM
                               + 0.002),
                     pitch=STACKED)
    # A shot that is not kept is let go in front of the nest: it falls into
    # the hopper, and lies on the conveyor as the gating does.
    entry = press["entry"]
    deck = press["deck"]
    scene.add_conveyor("trim/drop", zone_position=(entry[0], entry[1], (entry[2] + deck) / 2 + 0.05),
                       zone_size=(0.06, 0.06, entry[2] - deck + 0.10), velocity=(0.0, 0.0, -1.6))
    scene.add_sink("trim/hopper", (entry[0], entry[1], deck + 0.05), (0.10, 0.10, 0.16), "caster")
    scene.add_source("scraps", cell.scraps, park=PARKED["scrap"],
                     position=(landing[0], landing[1] - 0.06, landing[2] + case.parting_z() * MM + 0.002),
                     pitch=STACKED, quaternion=OPENING_DOWN)

    # -- at the tower: counted in, and back to their feeders -----------------------
    lift = cell.lift
    c_, s_ = math.cos(lift["angle"]), math.sin(lift["angle"])

    def on_lift(back: float, lift_: float = 0.15):
        """A point `back` short of the head along the belt, `lift_` off it."""
        return (head[0], head[1] + back * c_ + lift_ * s_, head[2] - back * s_ + lift_ * c_)

    # What comes up the elevator is counted as it passes, and known for
    # what it is: a gating, or a shot sent back whole.
    scene.add_zone_sensor("furnace/charge_in", on_lift(0.55), (0.46, 0.20, 0.30), quaternion=lift["quat"],
                          watch=[*cell.returns, *cell.scraps],
                          ids={**{name: GATING for name in cell.returns}, **{name: WHOLE for name in cell.scraps}})
    counter(cell, "furnace/charge_in", "counts what the elevator brings to the tower")
    scene.set_part("trim/drop", kind="device", category="chute", model="returns hopper",
                   description="hopper under the die space, to the returns conveyor (design of this example)")
    scene.add_sink("furnace/returns_back", on_lift(0.10), (0.46, 0.20, 0.30), "gating", zone_quaternion=lift["quat"])
    scene.add_sink("furnace/scrap_back", on_lift(0.10), (0.46, 0.20, 0.30), "scraps", zone_quaternion=lift["quat"])


def counter(cell: Cell, sensor: str, what: str) -> None:
    """Names a zone the furnace's own program counts by as the article a
    cell would fit there: a through-beam photoelectric pair."""
    from botrail._spec import Spec

    spec = Spec.load(pack(SENSOR, cell.catalog_root))
    chosen = {key: spec.default(key) for key in spec.params()}
    chosen.update(sensing=spec.choose("sensing", "through_beam"),
                  sensing_range_mm=spec.choose("sensing_range_mm", 15000))
    cell.scene.set_part(sensor, kind="sensor", category=spec.category("sensor", "sensor.photoelectric"), qty=1,
                        catalog=spec.catalog_ref, manufacturer=spec.manufacturer,
                        model=spec.part_number("sensor", **chosen), description=f"{spec.name} — {what}")


def deburring(cell: Cell) -> None:
    """The deburring arm beyond the press, its hand, the spindle that
    stands still and the pallet the castings leave on."""
    scene = cell.scene
    x, y = DEBURR_AT
    stand = bt.parts.pedestal(scene, "deburr_stand", DEBURR_STAND, (x, y), model="arm riser",
                              description="riser for the deburring arm (design of this example)")
    inside = (case.WIDTH - 2 * case.FLANGE_W - 2 * case.WALL) * MM
    hand = equipment.casting_gripper(inside)
    robot = arm(SPRAY_ARM, cell.catalog_root).attach_tool(hand, mount="mount", tcp="tip", prefix="hand_")
    scene.add_robot(robot, name=DEBURR, base_position=(x, y, DEBURR_STAND), base_quaternion=_yaw(math.pi))
    for name in stand.obstacles:
        scene.allow_link_obstacle_contact("base_link", name, robot=DEBURR)      # bolted to it
    scene.set_part(f"{DEBURR}/tool", kind="tool", category="gripper.internal", model="casting gripper",
                   description="two pads that press outward inside the casting (design of this example)")
    touch = ["hand_pad_l", "hand_pad_r", "hand_palm"]
    for link in touch:
        for name in cell.parts:
            scene.allow_link_obstacle_contact(link, name, robot=DEBURR)
    scene.define_signal("deburr/grip")
    # The hold is a pad's: the hand's own point is in the casting's hollow, a
    # pad is on its wall.
    scene.bind_grasp("deburr/grip", robot=DEBURR, parts=["part"], link="hand_pad_l", reach_m=0.03,
                     touch_links=touch)

    # -- the spindle, standing still ------------------------------------------
    station = equipment.deburr_station(scene, "deburr_station", BUR_AT, arm(SPINDLE, cell.catalog_root))
    cell.station = station
    scene.set_part(f"{station['robot']}/tool", manufacturer="ATI Industrial Automation", model=equipment.BUR["model"],
                   category="cutting_tool", description="aluminium-cut bur, 9.5 mm, in the spindle's collet")
    for name in cell.parts:
        scene.allow_link_obstacle_contact("bur_cutter", name, robot=station["robot"])
    scene.add_frame("deburr/bur", BUR_AT)
    scene.define_signal("deburr/spindle")
    scene.add_cut_trace("deburring", "deburr/spindle", station["robot"], spin_link="bur_cutter")

    # -- the pallet: a divider tray, six seats ------------------------------------
    px, py = PALLET_AT
    tray = 0.03
    nx, ny = SLOTS
    line = cell.line
    deck = 0.0
    if line is not None:
        # On a rack, its open end to the gate (north): the pallet lies across its two rails.
        rack = bt.parts.pallet_stand(scene, "wip_stand", (px, py), catalog=pack(line.stand, cell.catalog_root),
                                     yaw=math.pi / 2)
        (_, _, deck), _ = scene.frame(rack.frames[0])
    bt.parts.pallet(scene, "wip_pallet", (px, py, deck) if line is not None else (px, py), size=(1.2, 0.8, 0.144))
    scene.add_box("wip_tray", (1.14, 0.74, tray), (px, py, deck + 0.144 + tray / 2), color=(0.20, 0.36, 0.55))
    scene.set_part("wip_tray", kind="obstacle", category="carrier.tray", model="divider tray, 6 castings",
                   description="tray the castings travel on to the machining cell (design of this example)")
    seat = deck + 0.144 + tray + case.DEPTH * MM + case.SEAT_ALLOWANCE * MM + 0.001
    cell.slots = [(px + (i - (nx - 1) / 2) * SLOT_PITCH[0], py + (j - (ny - 1) / 2) * SLOT_PITCH[1], seat)
                  for j in range(ny) for i in range(nx)]
    waiting = list(line.waiting) if line is not None else []
    for k, name in enumerate(waiting):
        # Deburred already: as cast, the opening up, lengthwise on the pallet.
        scene.add_mesh(name, case.asset("as_cast"), cell.slots[k])
    scene.define_word("pallet.count", len(waiting), integer=True)
    if line is not None:
        scene.define_word(line.pallets, 1, integer=True)
        scene.define_word("pallet.used", 1, integer=True)
        scene.define_signal("wip/full")


def charging(cell: Cell) -> None:
    """The charging arm, the ingots it takes under a 3D camera, and the
    way into the tower: what is let go over the opening goes down into
    it, counted as it passes."""
    scene = cell.scene
    x, y = LOADER_AT
    column = bt.parts.pedestal(scene, "loader_stand", LOADER_STAND, (x, y), model="arm column",
                               description="column for the charging arm (design of this example)")
    robot = arm(SPRAY_ARM, cell.catalog_root).attach_tool(equipment.ingot_gripper(), mount="mount", tcp="tip",
                                                          prefix="hand_")
    scene.add_robot(robot, name=LOADER, base_position=(x, y, LOADER_STAND))
    for name in column.obstacles:
        scene.allow_link_obstacle_contact("base_link", name, robot=LOADER)      # bolted to it
    scene.set_joint_positions([LOADER_REST, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], robot=LOADER)
    scene.set_part(f"{LOADER}/tool", kind="tool", category="gripper.parallel", model="ingot gripper",
                   description="two jaws across an ingot (design of this example)")
    ix, iy = INGOTS_AT
    stand = bt.parts.pallet_stand(scene, "ingot_stand", (ix, iy), catalog=pack(STAND, cell.catalog_root))
    deck = scene.frame(stand.frames[0])[0][2]
    cell.stack = equipment.ingot_stack(scene, "ingots", (ix, iy, deck), INGOTS)
    jaws = ["hand_jaw_l", "hand_jaw_r", "hand_palm"]
    for name in cell.stack["ingots"]:
        scene.allow_object_obstacle_contact(name, "ingots/bundle")      # it lies on the bundle
        for link in jaws:
            scene.allow_link_obstacle_contact(link, name, robot=LOADER)
    scene.define_signal("loader/grip")
    scene.bind_grasp("loader/grip", robot=LOADER, parts=["ingot"], reach_m=0.02, touch_links=jaws)
    scene.define_word("loader.count", 0, integer=True)
    # The camera over the bundle: it says there is an ingot to take.
    top = cell.stack["top"]
    scene.add_camera("ingot_camera", position=(ix + 0.30, iy, top + 1.25), look_at=(ix + 0.30, iy, top),
                     from_catalog=CAMERA)
    scene.add_vision_sensor("ingots/seen", "ingot_camera", watch=cell.stack["ingots"])
    # Into the tower: down through the opening, on the side the elevator
    # leaves free.
    ox, oy, tower = cell.furnace["opening"]
    drop = (ox, oy - 0.10)
    cell.furnace["drop"] = (drop[0], drop[1], tower + 0.22)
    scene.add_conveyor("furnace/throat", zone_position=(drop[0], drop[1], tower - 0.25),
                       zone_size=(0.62, 0.16, 1.10), velocity=(0.0, 0.0, -1.6))
    scene.add_zone_sensor("furnace/ingot_in", (drop[0], drop[1], tower + 0.15), (0.62, 0.16, 0.34),
                          watch=cell.stack["ingots"])
    counter(cell, "furnace/ingot_in", "counts the ingots let go into the tower")
    scene.set_part("furnace/throat", kind="device", category="chute", model="charging chute",
                   description="the way down into the tower's opening (design of this example)")


# ------------------------------------------------------------------- teach
def _unwind(q: list, seed: list, limits) -> list:
    """Each joint the short way round from `seed`: an IK hands back an
    angle, not a winding, and these wrists have turns to lose."""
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


def machine_point(cell: Cell, along: float, across: float, height: float) -> tuple[float, float, float]:
    """A point given the way the machine is drawn — `along` the die's
    opening from the fixed platen's face, `across` to the helper's side,
    `height` above the floor — in the cell."""
    (cx, cy, cz), q = cell.scene.frame(cell.dcm.centre)
    return _add((cx, cy, cz), _turn(q, (along, across, height - cell.dcm.centre_height)))


def _offset(point, direction, distance: float):
    return _add(point, tuple(distance * v for v in direction))


def solver(cell: Cell, robot: str, extra: tuple = ()):
    """`solve(name, target, quat, seed)` — the arm's joints with its tool
    at `target` turned `quat`, the short way from `seed` and clear of the
    cell as it stands — and `straight(name, a, b, quat, qa, qb)`: the
    joint poses that take the tool from `a` to `b` within `STRAIGHT` of
    the line. `extra` is the hand's own joint, held."""
    scene = cell.scene
    model = scene.robot_of(robot)
    limits, tool = model.joint_limits, model.tcp_link

    def solve(name: str, target, quat: Quat, seed: list, *, check: bool = True) -> list:
        scene.set_joint_positions([*seed[:6], *extra], robot=robot)
        ik = scene.set_tcp_target(target, quat, robot=robot)
        if not ik.converged:
            raise RuntimeError(f"{robot} cannot reach `{name}` at {tuple(round(v, 3) for v in target)}: "
                               f"{ik.pos_error * 1e3:.0f} mm short")
        q = [*_unwind(list(scene.joint_positions_of(robot))[:6], seed, limits), *extra]
        scene.set_joint_positions(q, robot=robot)
        if check and (hits := [f"{a[1]} x {b[1]}" for a, b in scene.check_collisions()]):
            raise RuntimeError(f"{robot} fouls at `{name}`: {', '.join(hits)}")
        return q

    def straight(name: str, a, b, quat: Quat, qa: list, qb: list, depth: int = 0) -> list:
        mid_q = [(x + y) / 2 for x, y in zip(qa, qb)]
        at, _ = scene.link_pose_at(tool, mid_q, robot=robot)
        mid = tuple((x + y) / 2 for x, y in zip(a, b))
        if math.dist(at, mid) <= STRAIGHT or depth >= 4:
            return [qb]
        qm = solve(name, mid, quat, mid_q)
        return straight(name, a, mid, quat, qa, qm, depth + 1) + straight(name, mid, b, quat, qm, qb, depth + 1)

    return solve, straight


def first_of(solve, name: str, target, quat: Quat, seeds: list) -> list:
    """`solve` from the first of `seeds` that gets there clear."""
    failed = None
    for seed in seeds:
        try:
            return solve(name, target, quat, seed)
        except RuntimeError as error:
            failed = error
    raise failed


def teach(cell: Cell) -> None:
    """Every pose the arms work from, solved against their own kinematics
    from the machines' frames and the casting's — with the cell standing
    as each arm meets it. Nothing but a seed is typed in joints. A
    straight move — in between the tie bars, onto the biscuit, into the
    nest — is cut into as many joint ramps as keep the tool within
    `STRAIGHT` of its line."""
    teach_extraction(cell)
    teach_spray(cell)
    teach_deburring(cell)
    teach_charging(cell)


def teach_extraction(cell: Cell) -> None:
    """The extraction arm: at the die (open, the shot pushed off its
    core), under the sensors, over and in the tank, and at the press —
    where it stands as it does at the die, half a turn round."""
    scene, taught, c = cell.scene, cell.taught, cell.conditions
    axis = _turn(cell.turned, (0.0, 0.0, 1.0))           # the way the die opens
    across = _turn(cell.turned, (1.0, 0.0, 0.0))         # toward the helper's side
    tool = scene.robot_of(EXTRACT).tcp_link

    def fouls(name: str, q: list) -> None:
        scene.set_joint_positions(q, robot=EXTRACT)
        if hits := [f"{a[1]} x {b[1]}" for a, b in scene.check_collisions()]:
            raise RuntimeError(f"{EXTRACT} fouls {name}: {', '.join(hits)}")

    # -- at the die -------------------------------------------------------------
    scene.set_joint_positions(machine_pose(cell, clamp=c.open_m, eject=c.eject_m), robot=cell.dcm.axes)
    ejected = _offset(cell.origin, axis, c.open_m - c.eject_m)
    parked = scene.obstacle_pose("shot/0")
    scene.set_obstacle_pose("shot/0", ejected, cell.turned)
    solve, straight = solver(cell, EXTRACT, (equipment.JAW_OPEN,))
    catch_at = held(ejected, cell.turned)
    in_at = _offset(catch_at, axis, -DRAW)
    wait_at = _offset(in_at, across, OUTSIDE)
    seed = [0.0, 0.7, 0.5, 1.6, 1.6, 0.2]
    catch = solve("catch", catch_at, cell.turned, seed)
    inside = solve("in", in_at, cell.turned, catch)
    wait = solve("wait", wait_at, cell.turned, inside)
    taught["extract/wait"] = wait
    taught["extract/enter"] = straight("enter", wait_at, in_at, cell.turned, wait, inside)
    taught["extract/advance"] = straight("advance", in_at, catch_at, cell.turned, inside, catch)
    taught["extract/draw"] = straight("draw", catch_at, in_at, cell.turned, catch, inside)
    taught["extract/leave"] = straight("leave", in_at, wait_at, cell.turned, inside, wait)
    scene.set_obstacle_pose("shot/0", *parked)
    scene.set_joint_positions(machine_pose(cell, clamp=c.open_m), robot=cell.dcm.axes)

    # -- under the sensors: as it waited, its first axis turned ------------------
    check = [wait[0] + CHECK_TURN, *wait[1:]]
    fouls("under the sensors", check)
    taught["extract/check"] = check
    at, quat = scene.link_pose_at(tool, check, robot=EXTRACT)
    taught["check/shot"] = (_sub(at, _turn(quat, BISCUIT)), tuple(quat))

    # -- the tank: the shot turned over, the casting hanging under the biscuit ----
    tx, ty = TANK_AT
    tank = cell.tank
    hangs = (case.WIDTH / 2 + case.OVERFLOW["gate"][2] + case.OVERFLOW["size"][1]
             + case.CHILL_VENT["size"][1]) * MM          # the shot's far end from its middle
    turn = math.atan2(ty - EXTRACT_AT[1], tx - EXTRACT_AT[0]) - math.atan2(wait_at[1] - EXTRACT_AT[1],
                                                                           wait_at[0] - EXTRACT_AT[0])
    turn = (turn + math.pi) % (2 * math.pi) - math.pi
    hanging = _mul(_mul(_yaw(turn), cell.turned), HALF_Z)
    ty += TANK_SHOT
    over_origin = (tx, ty, tank["rim"] + 0.10 + hangs)
    dip_origin = (tx, ty, tank["water"] - (case.WIDTH / 2 + case.GATE_LAND) * MM)   # the gate at the surface
    flipped = [wait[0] + turn, *wait[1:5], wait[5] + math.pi]
    over = solve("over the tank", held(over_origin, hanging), hanging, flipped)
    dip = solve("in the tank", held(dip_origin, hanging), hanging, over)
    taught["extract/tank_over"], taught["extract/tank_dip"] = over, dip
    taught["quench/over"], taught["quench/dip"] = (over_origin, hanging), (dip_origin, hanging)

    # -- the press: in front of the nest, seated, and the hand's way out -----------
    press = cell.press
    quat = press["quat"]
    ahead = _turn(quat, (0.0, 0.0, 1.0))                 # toward the ram
    loading = _turn(quat, (1.0, 0.0, 0.0))               # toward this arm
    seat, entry = press["seat"], press["entry"]
    half = [catch[0] + math.pi - math.atan2(PRESS_SHIFT, EXTRACT_AT[1]), *catch[1:]]
    scene.set_obstacle_pose("shot/0", seat, quat)        # seated: the hand under the riser, round the biscuit
    seated = solve("seated in the press", held(seat, quat), quat, half)
    back_at = _offset(held(seat, quat), ahead, -(equipment.JAW_LENGTH + 0.01))
    back = solve("back off the biscuit", back_at, quat, seated)
    away_at = _offset(back_at, loading, OUTSIDE)
    away = solve("out under the nest", away_at, quat, back)
    taught["extract/press_back"] = straight("back off the biscuit", held(seat, quat), back_at, quat, seated, back)
    taught["extract/press_away"] = straight("out under the nest", back_at, away_at, quat, back, away)
    scene.set_obstacle_pose("shot/0", *parked)           # carried: the arm against the press
    front = solve("in front of the nest", held(entry, quat), quat, seated)
    outside_at = _offset(held(entry, quat), loading, OUTSIDE)
    outside = solve("outside the press", outside_at, quat, front)
    taught["extract/press_out"] = outside
    taught["extract/press_in"] = straight("into the press", outside_at, held(entry, quat), quat, outside, front)
    taught["extract/press_seat"] = straight("onto the nest", held(entry, quat), held(seat, quat), quat, front, seated)
    taught["extract/press_exit"] = straight("out of the press", held(entry, quat), outside_at, quat, front, outside)
    taught["extract/away"] = away
    scene.set_joint_positions(wait, robot=EXTRACT)


def teach_spray(cell: Cell) -> None:
    """The spray arm: the die open and empty."""
    scene, taught, c = cell.scene, cell.taught, cell.conditions
    die_fixed = cell.dcm.die[0]
    scene.set_joint_positions(machine_pose(cell, clamp=c.open_m), robot=cell.dcm.axes)
    solve, _ = solver(cell, SPRAY)
    to_fixed, to_moving = _mul(cell.turned, HALF_Y), cell.turned
    high, low = SPRAY_SPAN
    seed = [0.0, 0.0, 0.0, 0.0, -1.5, 0.0]
    home = solve("home", machine_point(cell, SPRAY_HOME[0], 0.0, SPRAY_HOME[1]), to_fixed, seed)
    fixed_top = solve("fixed half, top", machine_point(cell, die_fixed + STANDOFF, 0.0, high), to_fixed, home)
    fixed_low = solve("fixed half, bottom", machine_point(cell, die_fixed + STANDOFF, 0.0, low), to_fixed, fixed_top)
    moving_top = solve("moving half, top", machine_point(cell, die_fixed + c.open_m - STANDOFF, 0.0, high),
                       to_moving, fixed_top)
    moving_low = solve("moving half, bottom", machine_point(cell, die_fixed + c.open_m - STANDOFF, 0.0, low),
                       to_moving, moving_top)
    taught.update({"spray/home": home, "spray/fixed_top": fixed_top, "spray/fixed_low": fixed_low,
                   "spray/moving_top": moving_top, "spray/moving_low": moving_low})
    scene.set_joint_positions(home, robot=SPRAY)


#: The casting's flange edge by edge, in the order the hand turns it under
#: the bur: the edge's outward normal in the casting's frame, its distance
#: from the casting's middle, and half its length. The bur runs the whole
#: edge and `LEAD` past each end: it comes up to the flange's face out in
#: the air and meets the metal sideways — an arm that turns a corner at
#: the face runs half a millimetre past it.
EDGES = (
    ("the gate's edge", (0.0, -1.0), case.WIDTH / 2 * MM, case.LENGTH / 2 * MM),
    ("the far end", (-1.0, 0.0), case.LENGTH / 2 * MM, case.WIDTH / 2 * MM),
    ("the overflows' edge", (0.0, 1.0), case.WIDTH / 2 * MM, case.LENGTH / 2 * MM),
    ("the near end", (1.0, 0.0), case.LENGTH / 2 * MM, case.WIDTH / 2 * MM),
)
CLEAR = 0.20                               # the casting stands this far off the bur between two edges


def edge_pass(cell: Cell, k: int) -> dict:
    """The `k`-th edge under the bur: how the casting is turned (`yaw`,
    its frame about the vertical, and `spin`, the hand's about its own
    axis as a toolpath gives it), and where its origin stands in the
    bur's frame — `clear` before the pass, `start` and `end` of it, and
    `off` after. The bur's end runs `BUR_SKIM` off the flange's face,
    its axis at the height of the gates' stubs."""
    name, (nx, ny), reach, half = EDGES[k]
    yaw = (k - 1) * math.pi / 2                          # a quarter turn an edge: its normal toward the bur's side
    assert math.isclose(math.cos(yaw) * nx - math.sin(yaw) * ny, -1.0, abs_tol=1e-9), name
    out = reach + BUR_SKIM
    run = half + LEAD
    return {"name": name, "yaw": yaw, "spin": math.pi - yaw, "quat": _mul(_yaw(yaw), GRIPPED),
            "clear": (out + CLEAR, -run, -BUR_LEVEL), "start": (out, -run, -BUR_LEVEL),
            "end": (out, run, -BUR_LEVEL), "off": (out + CLEAR, run, -BUR_LEVEL), "length": 2 * run}


def teach_deburring(cell: Cell) -> None:
    """The deburring arm: at the press's far side (the casting in the
    nest, the ram open), before each edge at the bur, and over and on
    each of the pallet's seats."""
    scene, taught = cell.scene, cell.taught
    press = cell.press
    quat, seat, entry = press["quat"], press["seat"], press["entry"]
    solve, straight = solver(cell, DEBURR, (0.0,))
    grip = _mul(quat, GRIPPED)                           # the hand's frame with its pads in the seated casting
    far = _turn(quat, (-1.0, 0.0, 0.0))                  # out of the press on this arm's side
    first = cell.parts[0]
    parked = scene.obstacle_pose(first)
    scene.set_obstacle_pose(first, seat, quat)
    bearing = math.atan2(seat[1] - DEBURR_AT[1], seat[0] - DEBURR_AT[0]) - math.pi     # the arm faces -X
    bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
    # The wrist turned the way that leaves the hand clear of the forearm
    # as the arm draws back toward itself.
    seeds = [[bearing, 0.8, 0.2, 1.57, 1.4, 0.0], [bearing, 0.3, 0.3, 0.0, 1.2, 3.14]]

    engaged = first_of(solve, "in the casting", seat, grip, seeds)
    scene.set_obstacle_pose(first, *parked)
    entry = _offset(seat, _turn(quat, (0.0, 0.0, 1.0)), PULL)
    front = solve("in front of the nest", entry, grip, engaged)
    out_at = _offset(entry, far, BESIDE)
    out = solve("beside the press", out_at, grip, front)
    taught["deburr/home"] = out
    taught["deburr/reach"] = straight("into the press", out_at, entry, grip, out, front)
    scene.set_obstacle_pose(first, seat, quat)
    taught["deburr/engage"] = straight("into the casting", entry, seat, grip, front, engaged)
    scene.set_obstacle_pose(first, *parked)
    taught["deburr/draw"] = straight("out of the nest", seat, entry, grip, engaged, front)
    taught["deburr/leave"] = straight("out of the press", entry, out_at, grip, front, out)

    # -- at the bur: the casting opening up, an edge toward the bur -------------
    tip = BUR_AT
    down = [0.0, 0.3, -0.2, 0.0, -1.4, 0.0]
    q = down
    for k in range(len(EDGES)):
        edge = edge_pass(cell, k)
        q = solve(f"before {edge['name']}", _add(tip, edge["clear"]), edge["quat"], q)
        taught[f"deburr/clear_{k}"] = q
        q = solve(f"after {edge['name']}", _add(tip, edge["off"]), edge["quat"], q)
        taught[f"deburr/off_{k}"] = q
    # -- the pallet: as the last edge left the casting turned -------------------
    last = edge_pass(cell, len(EDGES) - 1)["quat"]
    for k, slot in enumerate(cell.slots):
        over = solve(f"over seat {k}", _add(slot, (0.0, 0.0, 0.22)), last, taught[f"deburr/off_{len(EDGES) - 1}"])
        taught[f"deburr/over_{k}"] = over
        taught[f"deburr/seat_{k}"] = solve(f"on seat {k}", slot, last, over)
    scene.set_joint_positions(out, robot=DEBURR)


def teach_charging(cell: Cell) -> None:
    """The charging arm: over and on each loose ingot, and over the
    tower's opening."""
    scene, taught = cell.scene, cell.taught
    solve, _ = solver(cell, LOADER, (equipment.JAW_GAP,))
    seeds = [[LOADER_REST, 0.6, -0.3, 0.0, -1.3, 0.0], [LOADER_REST, 0.9, 0.3, 0.0, -1.9, 0.0],
             [LOADER_REST, 0.3, 0.6, 0.0, -2.2, 0.0]]
    for k, lies in enumerate(cell.stack["lies"]):
        over = first_of(solve, f"over ingot {k}", _add(lies, (0.0, 0.0, 0.25)), OPENING_DOWN, seeds)
        seeds.insert(0, over)
        taught[f"loader/over_{k}"] = over
        taught[f"loader/pick_{k}"] = solve(f"on ingot {k}", lies, OPENING_DOWN, over)
    rest = taught[f"loader/over_{len(cell.stack['lies']) // 2}"]
    taught["loader/rest"] = rest
    # Over the opening the hand points down and toward the tower.
    tilt = DROP_PITCH - math.pi / 2
    pitched = _mul((0.0, math.sin(tilt / 2), 0.0, math.cos(tilt / 2)), OPENING_DOWN)
    toward = [[0.0, 0.2, 0.4, 0.0, -1.3, 0.0], [0.0, -0.2, 0.2, 0.0, -1.6, 0.0], [0.0, 0.0, 0.8, 0.0, -2.2, 0.0],
              [0.0, 0.0, 0.0, 0.0, -1.0, 0.0]]
    taught["loader/high"] = first_of(solve, "up beside the tower", _add(cell.furnace["drop"], (-0.45, 0.0, 0.25)),
                                     pitched, toward)
    taught["loader/drop"] = solve("over the opening", cell.furnace["drop"], pitched, taught["loader/high"])
    # Between the bundle and the tower the arm is raised first and turned
    # after: an ingot swung low would meet the tower's corner.
    up = [rest[0], *taught["loader/high"][1:]]
    scene.set_joint_positions(up, robot=LOADER)
    if hits := [f"{a[1]} x {b[1]}" for a, b in scene.check_collisions()]:
        raise RuntimeError(f"{LOADER} fouls raised over the bundle: {', '.join(hits)}")
    taught["loader/up"] = up
    scene.set_joint_positions(rest, robot=LOADER)


# ------------------------------------------------------------------ guards
def guarding(cell: Cell) -> None:
    """What is placed once the arms are taught: the two sensors over
    where the extraction arm holds the shot up, the fence with its door
    and the light curtain where the pallet leaves, the cell's cabinet and
    its signal tower."""
    scene = cell.scene
    root = cell.catalog_root
    # -- the part check: two sensors looking down at the last overflows ---------
    origin, quat = cell.taught["check/shot"]
    depth = -(case.OVERFLOW["size"][2] / 2 - case.parting_z()) * MM
    for tag, (x, y) in zip("ab", CHECK_POINTS):
        lens = _add(origin, _turn(quat, (x, y + CHECK_ABOVE, depth)))
        spot = _add(origin, _turn(quat, (x, y - 0.006, depth)))
        bt.parts.photoelectric(scene, f"check/{tag}", lens, spot, watch=cell.shots, catalog=pack(SENSOR, root),
                               sensing="diffuse", sensing_range_mm=1000)
    # Their bracket: a column beyond the shot's far end, a bar over it.
    high = origin[2] + (CHECK_POINTS[0][1] + CHECK_ABOVE) + 0.06
    foot = _add(origin, _turn(quat, (-0.46, 0.0, 0.0)))
    scene.add_box("check_stand/column", (0.08, 0.08, high + 0.03), (foot[0], foot[1], (high + 0.03) / 2),
                  color=equipment.DARK)
    middle = _add(origin, _turn(quat, (-0.15, 0.0, 0.0)))
    along = _turn(quat, (1.0, 0.0, 0.0))                 # the casting's long side, as it is held up
    scene.add_box("check_stand/bar", (0.70, 0.05, 0.05), (middle[0], middle[1], high + 0.005),
                  quaternion=_yaw(math.atan2(along[1], along[0])), color=equipment.DARK)
    scene.set_part("check_stand", kind="group", category="structure.pedestal", qty=1, model="sensor stand",
                   description="column and bar for the part-check sensors (design of this example)")

    # -- the fence: from the toggle end round the helper's side, the injection
    # end and the furnace to the operator's door; the machine's own door is
    # the guard along its operator's side -----------------------------------
    east, north, west, south = 5.60, 8.00, -4.95, -5.10
    px = PALLET_AT[0]
    gap = (px - 1.00, px + 1.00)                         # where the pallet leaves: a light curtain, not a panel
    fence = pack(FENCE, root)
    bt.parts.fence(scene, "fence_east", [(east, 1.45), (east, north), (gap[1], north)], catalog=fence, closed=False,
                   door=(0, 2))
    bt.parts.fence(scene, "fence_west", [(gap[0], north), (west, north), (west, south), (0.75, south), (0.75, -1.10)],
                   catalog=fence, closed=False)
    # It watches for an arm reaching out; what crosses it on wheels is the next cell's to mute.
    bt.parts.light_curtain(scene, "pallet_gate", (gap[0] + 0.12, north), (gap[1] - 0.12, north),
                           catalog=pack(CURTAIN, root), height=1.225, watch_robot=True, watch=[])
    scene.define_signal("guard/closed", initial=True)    # the door's switch
    # -- the cell's own cabinet, outside the fence on the operator's side ---------
    bt.parts.cabinet(scene, "cell_cabinet", None, (2.40, -2.20), catalog=pack(CABINET, root), width_mm=800,
                     height_mm=2000, depth_mm=600)
    for signal in ("andon/fault", "andon/wait"):
        scene.define_signal(signal)
    # Green at the bottom, red on top, as the tower is sold.
    bt.parts.tower_lamp(scene, "andon", (2.40, -2.20, 2.0), manufacturer=TOWER["manufacturer"], model=TOWER["model"],
                        tiers={"green": cell.hs.signal("running"), "yellow": "andon/wait", "red": "andon/fault"},
                        diameter=TOWER["diameter"], tier_height=TOWER["lens"],
                        pole=TOWER["height"] - 3 * TOWER["lens"] - 0.03,
                        description="direct mount on the cell cabinet, 24 V DC, no buzzer")


def seconds(scene: bt.Scene, robot: str, frm: list, to: list, speeds: list) -> float:
    """What a joint ramp between two taught poses is given: `SHARE` of the
    axis speeds, the tool no faster than `TOOL_SPEED`, and a moment to
    settle."""
    tool = scene.robot_of(robot).tcp_link
    points = [scene.link_pose_at(tool, [a + (b - a) * i / 12 for a, b in zip(frm, to)], robot=robot)[0]
              for i in range(13)]
    path = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    joint = max(abs(b - a) / (SHARE * v) for a, b, v in zip(frm, to, speeds))
    return round(max(joint, path / TOOL_SPEED) + SETTLE, 2)


# ---------------------------------------------------------------- programs
def program(cell: Cell) -> None:
    """The cell's side of the machine's handshake, and everything behind
    it: the furnace (what it weighs, and its control), the ladle, the
    extraction arm, the spray arm, the trim press, the deburring arm, the
    charging arm, the cell's own relays — and the operator's script that
    starts the cell, counts the shots out and stops it.

    Every answer is a level, both ways: `poured` goes up when the metal is
    in the sleeve and down once the request has dropped; the arms say
    `extract_out` / `spray_out` only standing where they were taught to
    wait, which is what the die's closing is guarded by."""
    scene, hs, taught = cell.scene, cell.hs, cell.taught
    S = bt.seq
    sig = hs.signal
    m, f = cell.masses, FURNACE

    def run(sq, name: str, robot: str, speeds: list, frm: list, points: list, first: tuple = ()) -> list:
        """`name` as a checked joint ramp to each of `points` in turn."""
        joints = scene.robot_of(robot).joint_names[:6]
        for i, q in enumerate(points):
            ramp = S.ramp(dict(zip(joints, q)), seconds(scene, robot, frm, q, speeds), robot=robot, check=True)
            sq.step(name if len(points) == 1 else f"{name} {i + 1}/{len(points)}",
                    actions=[*(first if i == 0 else ()), ramp])
            frm = q
        return frm

    for signal in ("desk/run", "desk/reset", "ladle/scooped", "furnace/melting", "furnace/holding",
                   "furnace/charge_req", "furnace/low_start", "furnace/low_done", "extract/seated",
                   "extract/remains", "trim/ready", "trim/holding", "trim/part_ready", "deburr/has_part",
                   "deburr/clear"):
        scene.define_signal(signal)

    # -- the furnace: what it weighs, as its own program keeps it ------------------
    # A ladle out, an ingot or a gating in, the tower melting into the bath
    # at the furnace's rated 300 kg/h, the bath warming under the holding
    # burner and cooling without it. Nothing is solved: each is a rung
    # that adds to a word.
    bath, charge, temp = "furnace.bath_kg", "furnace.charge_kg", "furnace.temp_c"
    scene.define_word(bath, f["bath_kg"])
    scene.define_word(charge, f["charge_kg"])
    scene.define_word(temp, f["temp_c"])
    melted = equipment.SER300["melting_kg_h"] / 3600.0 * SCAN
    plant = scene.sequence("furnace")
    plant.rung(S.all_of(S.signal("furnace/low_start"), S.signal("furnace/low_done", False)),
               comment="a shift that starts on a low bath and an empty tower") \
         .move(bath, f["low_start_kg"]).move(charge, 0.0).set("furnace/low_done")
    tally = {name: f"furnace.{name}" for name in ("ladles", "ingots", "gatings", "shots_back")}
    for word in tally.values():
        scene.define_word(word, 0, integer=True)

    def counted(rung, what: str, word: str, kg: float):
        """One more of `what`, and its weight on (or off) `word`."""
        return rung.move(tally[what], S.word(tally[what]) + 1).move(word, S.word(word) + kg)

    piece = S.word("furnace/charge_in.id")
    counted(plant.rung(S.rising("ladle/scooped"), comment="a ladle out"), "ladles", bath, -m["shot"])
    counted(plant.rung(S.rising("furnace/ingot_in"), comment="an ingot in"), "ingots", charge, m["ingot"])
    counted(plant.rung(S.all_of(S.rising("furnace/charge_in"), piece == GATING), comment="a gating back"),
            "gatings", charge, m["returns"])
    counted(plant.rung(S.all_of(S.rising("furnace/charge_in"), piece == WHOLE), comment="a shot back"),
            "shots_back", charge, m["shot"])
    plant.rung(S.signal("furnace/melting"), comment="the tower melts into the bath") \
         .move(charge, S.word(charge) - melted).move(bath, S.word(bath) + melted)
    plant.rung(S.signal("furnace/holding"), comment="the holding burner").move(temp, S.word(temp) + f["heat_c_s"] * SCAN)
    plant.rung(S.signal("furnace/holding", False)).move(temp, S.word(temp) - f["loss_c_s"] * SCAN)
    plant.plant()
    # ... and what its control reads of it: the level probe and the
    # thermocouple at the well, a level switch in the tower.
    scene.add_analog("furnace/level", bath, (0.0, 1200.0), unit="kg")
    scene.add_analog("furnace/charge", charge, (0.0, 100.0), unit="kg")
    scene.add_analog("furnace/temp", temp, (0.0, 1000.0), unit="degC")
    low, high = f["temp_band_c"]
    fc = scene.sequence("furnace_control")
    fc.rung(S.all_of(S.word("furnace/level") < f["bath_full_kg"], S.word("furnace/charge") > 0.0),
            comment="melt while there is charge and room").coil("furnace/melting")
    fc.rung(S.word("furnace/temp") < low, comment="holding burner on").set("furnace/holding")
    fc.rung(S.word("furnace/temp") > high, comment="holding burner off").reset("furnace/holding")
    fc.rung(S.word("furnace/charge") < f["charge_at_kg"], comment="ask for an ingot").coil("furnace/charge_req")
    fc.rung(S.all_of(S.word("furnace/level") >= f["bath_min_kg"], S.word("furnace/temp") >= f["temp_min_c"]),
            comment="metal the ladle reaches, hot enough to cast").coil(sig("melt_ok"))

    # -- the cell's relays: start is the desk's run with the guards shut ----------
    relays = scene.sequence("cell")
    relays.rung(S.all_of(S.signal("desk/run"), S.signal("guard/closed"), S.signal("pallet_gate", False)),
                comment="run, guards shut").coil(sig("start"))
    relays.rung(S.any_of(S.signal("extract/remains"), S.signal(sig("estop"))), comment="red").coil("andon/fault")
    relays.rung(S.falling(sig("die_open")), comment="the die has closed since the arm came out").set("extract/next")
    relays.rung(S.rising(sig("extract_ready")), comment="... and the arm is in the next opening").reset("extract/next")
    relays.rung(S.signal(sig("melt_ok"), False), comment="yellow: out of metal").coil("andon/wait")

    # -- the ladle: scoop when the machine says a shot is coming, there is
    # metal to take and the last casting came out whole — a ladle filled
    # for a die that will not close stands over the sleeve with metal
    # going cold in it — stand by over the sleeve, pour when the die is
    # locked -------------------------------------------------------------------
    axes, lift = cell.ladle["axes"], cell.ladle["lift"]

    def cup(where: str, duration: float, **how) -> dict:
        return S.ramp(dict(zip(("lift", "swing", "tilt"), ladle_pose(cell.ladle, where, **how))), duration,
                      robot=axes, check=True)

    la = scene.sequence("ladle")
    la.step("rest", transition=S.all_of(S.signal(sig("ladle_req")), S.signal(sig("start")), S.signal(sig("melt_ok")),
                                        S.signal(sig("part_ok"))))
    la.step("fill", actions=[S.set_signal("ladle/scooped")], transition=S.elapsed(FILL_S))
    la.step("raise", actions=[S.set_signal("ladle/scooped", False), cup("well", RAISE_S, lift=lift)])
    la.step("carry", actions=[cup("over", CARRY_S, lift=lift)])
    la.step("stand by", transition=S.signal(sig("pour_req")))
    la.step("lower", actions=[cup("over", LOWER_S)])
    la.step("pour", actions=[cup("over", TILT_S, pour=POUR_TILT)])
    la.step("drain", transition=S.elapsed(DRAIN_S))
    la.step("poured", actions=[S.set_signal(sig("poured"))], transition=S.signal(sig("pour_req"), False))
    la.step("level", actions=[S.set_signal(sig("poured"), False), cup("over", LEVEL_S, lift=lift)])
    la.step("return", actions=[cup("well", CARRY_S, lift=lift)])
    la.step("dip", actions=[cup("well", DIP_S)])
    la.gates(cycle=True)

    # -- the extraction arm ----------------------------------------------------
    grip = scene.robot_of(EXTRACT).joint_names[6]
    speeds = EXTRACT_SPEEDS
    ex = scene.sequence(EXTRACT)
    # The arm goes in at the next opening after the one it came out of: the
    # die has closed since (`extract/next`, latched by the cell's relays —
    # an arm kept at the press longer than a cycle finds the die open
    # again, and waiting for it).
    ex.step("out", actions=[S.set_signal(sig("extract_out"))], transition=S.signal("extract/next"))
    ex.step("wait", transition=S.signal(sig("die_open")))
    q = run(ex, "enter", EXTRACT, speeds, taught["extract/wait"], taught["extract/enter"],
            first=(S.set_signal(sig("extract_out"), False),))
    q = run(ex, "advance", EXTRACT, speeds, q, taught["extract/advance"])
    # In place, jaws open: the ejector pushes the biscuit in between them.
    ex.step("in place", actions=[S.set_signal(sig("extract_ready"))], transition=S.signal(sig("ejected")))
    ex.step("grip", actions=[S.ramp({grip: 0.0}, GRIP_S, robot=EXTRACT)])
    # The chuck holds before the die lets go: the casting is never free.
    # What it has taken is not known whole until the sensors have seen it.
    ex.step("take", actions=[S.set_signal("extract/chuck"), S.set_signal(sig("taken")),
                             S.set_signal(sig("part_ok"), False)], transition=S.signal(sig("released")))
    q = run(ex, "draw", EXTRACT, speeds, q, taught["extract/draw"],
            first=(S.set_signal(sig("extract_ready"), False),))
    q = run(ex, "leave", EXTRACT, speeds, q, taught["extract/leave"])
    ex.step("clear", actions=[S.set_signal(sig("extract_out")), S.set_signal(sig("taken"), False)],
            transition=S.immediately())
    q = run(ex, "under the sensors", EXTRACT, speeds, q, [taught["extract/check"]])
    ex.step("look", transition=S.elapsed(CHECK_S))
    whole = S.all_of(S.signal("check/a"), S.signal("check/b"))
    verdict = ex.select("verdict")

    def to_the_hopper(arm_, frm: list) -> list:
        """A shot that is not kept: let go in front of the nest, into the
        hopper, and counted back in at the tower as it lies on the belt."""
        at = run(arm_, "to the press", EXTRACT, speeds, frm, [taught["extract/press_out"]])
        arm_.step("at the press", transition=S.signal("trim/ready"))
        at = run(arm_, "into the press", EXTRACT, speeds, at, taught["extract/press_in"])
        arm_.step("drop", actions=[S.set_signal("extract/chuck", False), S.start("scraps"),
                                   S.ramp({grip: equipment.JAW_OPEN}, GRIP_S, robot=EXTRACT)])
        at = run(arm_, "out of the press", EXTRACT, speeds, at, taught["extract/press_exit"])
        return run(arm_, "return", EXTRACT, speeds, at, [taught["extract/wait"]])

    # Whole, and a casting: quenched, and stood in the trim press.
    good = verdict.when(S.all_of(whole, S.signal(sig("scrap"), False)))
    good.step("whole", actions=[S.set_signal(sig("part_ok"))], transition=S.immediately())
    at = run(good, "over the tank", EXTRACT, speeds, q, [taught["extract/tank_over"]])
    at = run(good, "dip", EXTRACT, speeds, at, [taught["extract/tank_dip"]])
    good.step("quench", transition=S.elapsed(QUENCH_S))
    at = run(good, "lift out", EXTRACT, speeds, at, [taught["extract/tank_over"]])
    good.step("drain", transition=S.elapsed(DRAIN_S_))
    at = run(good, "to the press", EXTRACT, speeds, at, [taught["extract/press_out"]])
    good.step("at the press", transition=S.signal("trim/ready"))
    at = run(good, "into the press", EXTRACT, speeds, at, taught["extract/press_in"])
    at = run(good, "onto the nest", EXTRACT, speeds, at, taught["extract/press_seat"])
    # The press takes hold before the chuck lets go.
    good.step("seated", actions=[S.set_signal("extract/seated")], transition=S.signal("trim/holding"))
    good.step("let go", actions=[S.set_signal("extract/chuck", False),
                                 S.ramp({grip: equipment.JAW_OPEN}, GRIP_S, robot=EXTRACT)])
    at = run(good, "back off", EXTRACT, speeds, at, taught["extract/press_back"])
    at = run(good, "out under the nest", EXTRACT, speeds, at, taught["extract/press_away"])
    good.step("left", actions=[S.set_signal("extract/seated", False)], transition=S.immediately())
    run(good, "return", EXTRACT, speeds, at, [taught["extract/wait"]])
    # Whole, and a cold die's: back to the furnace as it is.
    warm = verdict.when(S.all_of(whole, S.signal(sig("scrap"))))
    warm.step("warm-up shot", actions=[S.set_signal(sig("part_ok"))], transition=S.immediately())
    to_the_hopper(warm, q)
    # Short of an overflow: it is in the die. The shot goes to the hopper,
    # `part_ok` stays down — the die does not close — and the arm calls.
    short = verdict.when(S.otherwise())
    short.step("short", actions=[S.set_signal("extract/remains")], transition=S.immediately())
    to_the_hopper(short, q)
    short.step("call", transition=S.signal("desk/reset"))
    short.step("cleared", actions=[S.set_signal("extract/remains", False), S.set_signal(sig("part_ok"))],
               transition=S.signal("desk/reset", False))
    ex.gates(cycle=True)

    # -- the spray arm: down between the halves, a pass on each -----------------
    joints = scene.robot_of(SPRAY).joint_names[:6]

    def sweep(to: str) -> dict:
        return S.ramp(dict(zip(joints, taught[f"spray/{to}"])), SPRAY_S, robot=SPRAY, check=True)

    sp = scene.sequence(SPRAY)
    sp.step("away", actions=[S.set_signal(sig("spray_out"))], transition=S.signal(sig("spray_req")))
    q = run(sp, "descend", SPRAY, SPRAY_SPEEDS, taught["spray/home"], [taught["spray/fixed_top"]],
            first=(S.set_signal(sig("spray_out"), False),))
    # Release agent down and up each half, then air the same way back:
    # what is left wet on a die face is a blister in the next casting.
    sp.step("spray the fixed half", actions=[S.set_signal("spray/on"), sweep("fixed_low")])
    sp.step("spray it back up", actions=[sweep("fixed_top")])
    q = run(sp, "turn", SPRAY, SPRAY_SPEEDS, q, [taught["spray/moving_top"]], first=(S.set_signal("spray/on", False),))
    sp.step("spray the moving half", actions=[S.set_signal("spray/on"), sweep("moving_low")])
    sp.step("spray it back up, too", actions=[sweep("moving_top")])
    sp.step("blow the moving half", actions=[S.set_signal("spray/on", False), S.set_signal("spray/air"),
                                             sweep("moving_low")])
    sp.step("blow it back up", actions=[sweep("moving_top")])
    q = run(sp, "turn back", SPRAY, SPRAY_SPEEDS, q, [taught["spray/fixed_top"]])
    sp.step("blow the fixed half", actions=[sweep("fixed_low")])
    sp.step("blow it back up, too", actions=[sweep("fixed_top")])
    run(sp, "ascend", SPRAY, SPRAY_SPEEDS, q, [taught["spray/home"]], first=(S.set_signal("spray/air", False),))
    sp.step("done", actions=[S.set_signal(sig("spray_out")), S.set_signal(sig("sprayed"))],
            transition=S.signal(sig("spray_req"), False))
    sp.step("reset", actions=[S.set_signal(sig("sprayed"), False)], transition=S.immediately())
    sp.gates(cycle=True)

    # -- the trim press ------------------------------------------------------------
    press = cell.press

    def ram(to: float, duration: float) -> dict:
        return S.ramp({"ram": to}, duration, robot=press["axes"])

    tr = scene.sequence("trim")
    tr.step("ready", actions=[S.set_signal("trim/ready")], transition=S.signal("extract/seated"))
    tr.step("hold", actions=[S.set_signal("trim/ready", False), S.set_signal("trim/hold"),
                             S.set_signal("trim/holding")], transition=S.signal("extract/seated", False))
    tr.step("close", actions=[S.set_signal("trim/holding", False), ram(press["touch"], TRIM_S["close"])])
    # The punch goes through: the shot is its casting, held in the nest,
    # and its gating, under the hopper.
    tr.step("shear", actions=[S.set_signal("trim/hold", False), S.start("trimmer"), S.start("gating"),
                              S.set_signal("trim/keep"), ram(equipment.TRIM_STROKE, TRIM_S["shear"])])
    tr.step("open", actions=[ram(0.0, TRIM_S["open"])])
    tr.step("present", actions=[S.set_signal("trim/part_ready")], transition=S.signal("deburr/has_part"))
    tr.step("release", actions=[S.set_signal("trim/keep", False), S.set_signal("trim/part_ready", False)],
            transition=S.signal("deburr/clear"))
    tr.gates(cycle=True)

    # -- the deburring arm ----------------------------------------------------------
    pads = scene.robot_of(DEBURR).joint_names[6]
    speeds = DEBURR_SPEEDS
    edges = [edge_pass(cell, k) for k in range(len(EDGES))]
    for k, edge in enumerate(edges):
        path = bt.toolpath.builder(frame="deburr/bur")
        path.rapid_to(edge["clear"], axis=(0.0, 0.0, -1.0), spin=edge["spin"])
        path.feed(4 * FEED).line_to(edge["start"], axis=(0.0, 0.0, -1.0), spin=edge["spin"])
        path.feed(FEED).line_to(edge["end"], axis=(0.0, 0.0, -1.0), spin=edge["spin"])
        path.feed(4 * FEED).line_to(edge["off"], axis=(0.0, 0.0, -1.0), spin=edge["spin"])
        scene.add_toolpath(f"edge_{k}", path.build())
    db = scene.sequence(DEBURR)
    db.step("home", actions=[S.set_signal("deburr/clear")], transition=S.signal("trim/part_ready"))
    q = run(db, "into the press", DEBURR, speeds, taught["deburr/home"], taught["deburr/reach"],
            first=(S.set_signal("deburr/clear", False),))
    q = run(db, "into the casting", DEBURR, speeds, q, taught["deburr/engage"])
    db.step("grip", actions=[S.ramp({pads: equipment.PAD_OUT}, GRIP_S, robot=DEBURR)])
    # The hand holds before the nest lets go.
    db.step("take", actions=[S.set_signal("deburr/grip"), S.set_signal("deburr/has_part")],
            transition=S.signal("trim/part_ready", False))
    q = run(db, "out of the nest", DEBURR, speeds, q, taught["deburr/draw"])
    q = run(db, "out of the press", DEBURR, speeds, q, taught["deburr/leave"])
    db.step("clear", actions=[S.set_signal("deburr/clear"), S.set_signal("deburr/has_part", False)],
            transition=S.immediately())
    for k, edge in enumerate(edges):
        q = run(db, f"turn {edge['name']} to the bur", DEBURR, speeds, q, [taught[f"deburr/clear_{k}"]],
                first=(S.set_signal("deburr/spindle"),) if k == 0 else ())
        db.step(f"deburr {edge['name']}", actions=[S.toolpath(f"edge_{k}", robot=DEBURR)], transition=S.done())
        q = taught[f"deburr/off_{k}"]
    line = cell.line
    if line is not None:
        # In a line the pallet is changed: with all its seats taken the arm
        # waits, casting in hand, for the line to have stood another there.
        seats = len(cell.slots)
        db.step("a seat on the pallet", actions=[S.set_signal("deburr/spindle", False)],
                transition=S.any_of(S.word("pallet.count") < seats, S.word(line.pallets) > S.word("pallet.used")))
        fresh = db.select("the pallet")
        fresh.when(S.word("pallet.count") >= seats).step(
            "a fresh pallet: count from one",
            actions=[S.set_word("pallet.count", 0), S.set_word("pallet.used", S.word("pallet.used") + 1),
                     S.set_signal("wip/full", False)], transition=S.immediately())
        fresh.when(S.otherwise()).step("the pallet as it stands", transition=S.immediately())
    seat = db.select("seat")
    for k in range(len(cell.slots)):
        last = k == len(cell.slots) - 1
        to = seat.when(S.otherwise() if last else S.word("pallet.count") == k)
        to.step(f"over seat {k + 1}",
                actions=[S.set_signal("deburr/spindle", False),
                         ramp_to(scene, DEBURR, taught[f"deburr/over_{k}"],
                                 seconds(scene, DEBURR, q, taught[f"deburr/over_{k}"], speeds))])
        to.step(f"onto seat {k + 1}", actions=[ramp_to(scene, DEBURR, taught[f"deburr/seat_{k}"], 1.0)])
        to.step(f"set down {k + 1}", actions=[S.set_signal("deburr/grip", False),
                                              S.set_word("pallet.count", S.word("pallet.count") + 1),
                                              S.ramp({pads: 0.0}, GRIP_S, robot=DEBURR)])
        to.step(f"up from seat {k + 1}", actions=[ramp_to(scene, DEBURR, taught[f"deburr/over_{k}"], 1.0)])
        # Back the way it came: past the bur's side, then to the press.
        run(to, f"back from seat {k + 1}", DEBURR, speeds, taught[f"deburr/over_{k}"],
            [taught["deburr/clear_0"], taught["deburr/home"]])
        if line is not None and last:
            to.step("the pallet is full", actions=[S.set_signal("wip/full")], transition=S.immediately())
    db.gates(cycle=True)

    # -- the charging arm: an ingot when the tower asks and the camera sees one ----
    jaws = scene.robot_of(LOADER).joint_names[6]
    ld = scene.sequence(LOADER)
    ld.step("rest", transition=S.all_of(S.signal("furnace/charge_req"), S.signal("ingots/seen")))
    ingot = ld.select("ingot")
    rest = taught["loader/rest"]
    count = len(cell.stack["ingots"])
    for k in range(count):
        take = ingot.when(S.otherwise() if k == count - 1 else S.word("loader.count") == k)
        at = run(take, f"over ingot {k + 1}", LOADER, speeds, rest, [taught[f"loader/over_{k}"]])
        at = run(take, f"onto ingot {k + 1}", LOADER, speeds, at, [taught[f"loader/pick_{k}"]])
        take.step(f"grip ingot {k + 1}", actions=[S.ramp({jaws: 0.0}, GRIP_S, robot=LOADER)])
        take.step(f"hold ingot {k + 1}", actions=[S.set_signal("loader/grip"),
                                                  S.set_word("loader.count", S.word("loader.count") + 1)],
                  transition=S.elapsed(0.05))
        at = run(take, f"lift ingot {k + 1}", LOADER, speeds, at, [taught[f"loader/over_{k}"]])
        at = run(take, f"carry ingot {k + 1}", LOADER, speeds, at,
                 [taught["loader/up"], taught["loader/high"], taught["loader/drop"]])
        take.step(f"let ingot {k + 1} go", actions=[S.set_signal("loader/grip", False),
                                                    S.ramp({jaws: equipment.JAW_GAP}, GRIP_S, robot=LOADER)])
        run(take, f"back from ingot {k + 1}", LOADER, speeds, at, [taught["loader/high"], taught["loader/up"], rest])
    ld.gates(cycle=True)

    # -- the operator: start, count the shots out, stop ---------------------------
    op = scene.sequence("operator")
    op.step("start", actions=[S.set_signal("desk/run")], transition=S.immediately())
    for k in range(1, cell.run):
        op.step(f"shot {k} ejected", transition=S.signal(sig("ejected")))
        op.step(f"shot {k} out", transition=S.signal(sig("ejected"), False))
    op.step(f"shot {cell.run} ejected", transition=S.signal(sig("ejected")))
    # Stopped with the last shot still in the die's reach — before its
    # spray, which is when the ladle would be told to scoop the next: the
    # machine finishes the cycle it is in and stands ready, die open; the
    # last shot goes its way through the cell, and what it left behind
    # rides to the tower.
    op.step("stop", actions=[S.set_signal("desk/run", False)],
            transition=S.all_of(S.signal(sig("running"), False), S.signal(sig("spray_out")),
                                S.step_active(EXTRACT, "out"), S.step_active("trim", "ready"),
                                S.step_active(DEBURR, "home"), S.step_active(LOADER, "rest")))
    op.step("the last returns in", transition=S.elapsed(LAST_RETURNS_S))
    # Who runs what: each arm's program on its own cabinet, the ladle's on
    # its control, the press's on its own, the furnace's burners on its
    # panel, the cell's relays and the operator's desk in the cell's
    # cabinet — so the handshakes are wires between named boxes (the
    # machine's is `bt.casting.sequence`'s).
    for robot in (EXTRACT, SPRAY, DEBURR, LOADER):
        bt.parts.controller(scene, f"{robot}_ctrl", [robot], CABINETS[robot], catalog=cell.controller,
                            variant="a-cabinet", programs=[robot], yaw=math.pi)
    # The machine's maker's ladle runs off the machine's own control.
    scene.add_io_node(hs.node, kind="plc", programs=[hs.program, "ladle"], label="machine and ladle control")
    scene.set_part(hs.node, kind="io_node", category="plc", manufacturer="UBE Machinery",
                   model="UBE die casting machine control", description="the machine's own control (part of it)")
    scene.add_io_node("trim/control", kind="plc", programs=["trim"], label="trim press control")
    scene.set_part("trim/control", kind="io_node", category="plc", manufacturer="Suga Machine Industry",
                   model="TPH-3D control and operation box", description="the press's own control (part of it)")
    scene.add_io_node("furnace/control", kind="plc", programs=["furnace_control"], label="furnace panel")
    scene.set_part("furnace/control", kind="io_node", category="plc", manufacturer="Daiki Engineering",
                   model="SER-300 control panel", description="the furnace's own panel (part of it)")
    scene.add_io_node("cell/plc", kind="plc", programs=["cell", "operator"], label="cell PLC and desk")
    scene.set_part("cell/plc", kind="io_node", category="plc", **CELL_PLC,
                   description="MELSEC iQ-F CPU module, 16 inputs and 16 transistor outputs, in the cell cabinet")
    cell.programs = ["furnace", "furnace_control", "cell", hs.program, "ladle", EXTRACT, SPRAY, "trim", DEBURR,
                     LOADER, "operator"]


def tl_cap(shots: int) -> float:
    """The plant time a run of `shots` is given before it is said to stand."""
    return 60.0 * shots + 120.0


def ramp_to(scene: bt.Scene, robot: str, q: list, duration: float) -> dict:
    """A checked joint ramp of an arm's six axes to `q`, from wherever it stands."""
    return bt.seq.ramp(dict(zip(scene.robot_of(robot).joint_names[:6], q)), duration, robot=robot, check=True)


def bake(cell: Cell, max_duration: float = 900.0, scenario: str | None = None):
    return cell.scene.simulate_sequences(cell.programs, max_duration=max_duration, scenario=scenario)


# ---------------------------------------------------------------- scenarios
SCENARIOS = {
    "no_ingots": "the bundle of ingots was not delivered, the bath stands near the ladle's limit and the tower is empty",
    "overflow_left": "an overflow of the last shot is still in the die: the sensor that looks for it sees none",
    "cold_start": "a cold die: the first shots are warm-up shots",
}


def scenarios(cell: Cell) -> None:
    """What a cell like this is tested for, each as the difference from
    the cell as it stands: where things are, which switch is set, which
    sensor does not see."""
    scene, sig = cell.scene, cell.hs.signal
    away = {name: parked("ingot", i) for i, name in enumerate(cell.stack["ingots"])}
    scene.add_scenario("no_ingots", signals={"furnace/low_start": True}, obstacles=away)
    # The piece left behind, drawn where the fixed half keeps it.
    ox, oy, oz = case.OVERFLOW["size"]
    x, y = CHECK_POINTS[1]
    stuck = _add(cell.origin, _turn(cell.turned, (x, y, -(oz / 2 - case.parting_z()) * MM)))
    scene.add_box("remnant", (ox * MM, oy * MM, oz * MM), PARKED["remnant"], color=(0.80, 0.82, 0.84))
    scene.add_scenario("overflow_left", obstacles={"remnant": (stuck, cell.turned)},
                       faults=[bt.io.stuck("check/b", False)])
    scene.add_scenario("cold_start", signals={sig("warm_up"): True})


# ----------------------------------------------------------------- reports
def sizing(cell: Cell) -> bt.casting.Sizing:
    """What the conditions ask of the machine, set up as it stands."""
    return bt.casting.check(bt.casting.Machine.of(cell.dcm), cell.shot, cell.conditions)


def compare(steps: list) -> list[tuple[str, float | None, float | None, str]]:
    """One cycle of the machine (`bt.casting.cycle`) beside UBE's chart for
    the standard machine, as `(row, published s, this cell s, what sets
    this cell's)`. The machine's own times are that chart's, entered as
    conditions; the pour, the extraction and the spray are what this
    cell's ladle and arms take."""
    took: dict[str, float] = {}
    for name, start, end in steps:
        took[name] = took.get(name, 0.0) + end - start

    def total(*names: str) -> float:
        return sum(took.get(name, 0.0) for name in names)

    return [
        ("core in", PUBLISHED["core in"], None, "this die has no cores"),
        ("die close", PUBLISHED["die close"], total("close die"), "condition"),
        ("pour", PUBLISHED["pour"], total("pour"), "the ladle: lowered, tilted, drained"),
        ("shot", PUBLISHED["shot"], total("poured", "shot slow", "shot fast", "shot decelerating", "cast"),
         "conditions: the delay and the profile"),
        ("cooling", PUBLISHED["cooling"], total("cool"), "condition"),
        ("die open", PUBLISHED["die open"], total("open die"), "condition"),
        ("core out", PUBLISHED["core out"], None, "this die has no cores"),
        ("extraction", PUBLISHED["extraction"], total("die open", "eject", "ejected", "release"),
         "the arm: in, the ejection, the grip, out"),
        ("spray", PUBLISHED["spray"], total("spray", "sprayed", "ready"),
         "the arm: release agent, then air, down and up each half"),
        ("cycle", PUBLISHED["cycle"], steps[-1][2] - steps[0][1], "the published one overlaps three steps by 2.0 s"),
    ]


def cycle_table(rows: list) -> str:
    def cell(value) -> str:
        return "—" if value is None else f"{value:.1f}"

    lines = ["| step | UBE's chart, standard machine (s) | this cell (s) | set by |", "|---|---|---|---|"]
    lines += [f"| {name} | {cell(published)} | {cell(ours)} | {note} |" for name, published, ours, note in rows]
    return "\n".join(lines) + "\n"


def _rises(tl, lane: str) -> int:
    return len(tl.signal(lane).high_spans())


@dataclass
class Balance:
    """What the cell weighed in and out over a run (kg): what the furnace
    counted — each ingot, ladle and piece back, as its own program keeps
    the tally — and what the line made of it, times what the meshes
    weigh.

    The furnace's own account is `ingots_kg + returns_kg + scrap_kg -
    ladled_kg` against what its bath and its tower gained (`stored_kg`);
    the line's is what was ladled against the castings made, the gating
    cut off them and the shots sent back whole. `residual_kg` is what the
    furnace's account does not explain; `in_transit_kg` what is cut off
    and not yet back at the tower."""

    shots: int
    castings: int
    sheared: int
    ingots: int
    returns: int
    scraps: int
    ingots_kg: float
    returns_kg: float
    scrap_kg: float
    ladled_kg: float
    castings_kg: float
    cut_kg: float
    stored_kg: float
    in_transit_kg: float
    residual_kg: float
    cycle_s: float | None = None

    @property
    def closes(self) -> float:
        """The furnace's residual as a share of what it took in."""
        taken = self.ingots_kg + self.returns_kg + self.scrap_kg
        return abs(self.residual_kg) / taken if taken else 0.0

    @property
    def line_residual_kg(self) -> float:
        """Metal ladled that is neither a casting, nor gating, nor a shot
        sent back: a shot still in the cell when the run ended."""
        return self.ladled_kg - self.castings_kg - self.cut_kg - self.scrap_kg


def balance(cell: Cell, tl) -> Balance:
    """The run's material balance (see `Balance`)."""
    m = cell.masses

    def tally(name: str) -> int:
        return int(tl.word(f"furnace.{name}").final_value())

    def gained(word: str) -> float:
        track = tl.word(word)
        return track.final_value() - track.value_at(0.0)

    ladles, ingots, returns, scraps = tally("ladles"), tally("ingots"), tally("gatings"), tally("shots_back")
    sheared = _rises(tl, "trim/keep")                    # castings the press made
    dropped = sum(1 for name, _, _ in tl.step_spans if name == f"{EXTRACT}/drop")    # shots let go into the hopper
    stored = gained("furnace.bath_kg") + gained("furnace.charge_kg")
    taken = ingots * m["ingot"] + returns * m["returns"] + scraps * m["shot"]
    ladled = ladles * m["shot"]
    try:
        steps = bt.casting.cycle(tl, cell.hs)
    except ValueError:
        steps = None
    return Balance(
        shots=int(tl.word(f"{cell.dcm.name}.shots").final_value()),
        castings=int(tl.word("pallet.count").final_value()), sheared=sheared, ingots=ingots, returns=returns,
        scraps=scraps, ingots_kg=ingots * m["ingot"], returns_kg=returns * m["returns"], scrap_kg=dropped * m["shot"],
        ladled_kg=ladled, castings_kg=sheared * m["casting"], cut_kg=sheared * m["returns"], stored_kg=stored,
        in_transit_kg=(sheared - returns) * m["returns"] + (dropped - scraps) * m["shot"],
        residual_kg=taken - ladled - stored, cycle_s=None if steps is None else steps[-1][2] - steps[0][1])


def balance_sheet(cell: Cell, b: Balance, carved: list | None = None) -> str:
    """The balance as Markdown: the run as it weighed, and the same cell
    by the hour at the cycle it ran."""
    m = cell.masses

    def row(*cells) -> str:
        return "| " + " | ".join(str(c) for c in cells) + " |"

    weighs = (f"What the meshes weigh (ADC12, 2,700 kg/m³): a shot {m['shot']:.3f} kg = a casting "
              f"{m['casting']:.3f} kg + its gating {m['returns']:.3f} kg; an ingot {m['ingot']:.1f} kg.")
    out = ["# Material balance", "", weighs, "",
           "## The run", "", row("the furnace", "count", "kg"), row("---", "---", "---"),
           row("ingots charged", b.ingots, f"{b.ingots_kg:.2f}"),
           row("gatings back from the press", b.returns, f"{b.returns_kg:.2f}"),
           row("shots sent back whole", b.scraps, f"{b.scrap_kg:.2f}"),
           row("ladled to the machine", b.shots, f"-{b.ladled_kg:.2f}"),
           row("gained by the bath and the tower", "", f"{b.stored_kg:+.2f}"),
           row("**not accounted for**", "", f"**{b.residual_kg:+.3f}** ({b.closes * 100:.2f} % of what went in)"),
           "", row("the line", "count", "kg"), row("---", "---", "---"),
           row("ladled", b.shots, f"{b.ladled_kg:.2f}"),
           row("castings out of the press", b.sheared, f"{b.castings_kg:.2f}"),
           row("gating cut off them", b.sheared, f"{b.cut_kg:.2f}"),
           row("shots sent back whole", b.scraps, f"{b.scrap_kg:.2f}"),
           row("castings on the pallet", b.castings, f"{b.castings * m['as_cast']:.2f} (deburred)"),
           row("cut off and not yet back at the tower", "", f"{b.in_transit_kg:.2f}"),
           row("**not accounted for**", "", f"**{b.line_residual_kg:+.3f}**")]
    if carved:
        stub = (m["casting"] - m["as_cast"]) / case.DENSITY * 1e9
        left = (f"The press leaves {stub:.0f} mm³ of stubs on a casting ({(m['casting'] - m['as_cast']) * 1e3:.2f} g): "
                "the trimmed mesh less the casting as the die leaves it. What the bur took off each casting's mesh, "
                "as the arm ran it past:")
        out += ["", "## Deburring", "", left, "",
                row("casting", "removed (mm³)", "of the stubs", "seconds at the bur"), row("---", "---", "---", "---")]
        out += [row(name, f"{removed:.0f}", f"{removed / stub * 100:.0f} %", f"{took:.1f}")
                for name, removed, took in carved]
    if b.cycle_s:
        hour = 3600.0 / b.cycle_s
        rated = equipment.SER300["melting_kg_h"]
        out += ["", "## By the hour", "",
                f"At the cycle the cell ran, {b.cycle_s:.1f} s ({hour:.1f} shots an hour):", "",
                row("flow", "kg/h", ""), row("---", "---", "---"),
                row("metal ladled", f"{m['shot'] * hour:.0f}",
                    f"{m['shot'] * hour / rated * 100:.0f} % of the furnace's {rated:.0f} kg/h"),
                row("gating back to the tower", f"{m['returns'] * hour:.0f}", f"{m['returns'] / m['shot'] * 100:.0f} % of it"),
                row("ingots", f"{m['casting'] * hour:.0f}",
                    f"{m['casting'] * hour / m['ingot']:.0f} an hour, one every {3600 / (m['casting'] * hour / m['ingot']):.0f} s"),
                row("castings", f"{m['as_cast'] * hour:.0f}", f"{hour:.1f} an hour")]
    return "\n".join(out) + "\n"


def deburred(cell: Cell, tl, which: list[int] | None = None) -> list[tuple[str, float, float]]:
    """What the bur took off each casting, cut out of its own mesh as the
    arm carried it past the spindle: `(casting, mm³ removed, seconds at
    the bur)`. `which` picks castings by their number in the run (all of
    them by default)."""
    first, last = f"{DEBURR}/turn {EDGES[0][0]} to the bur", f"{DEBURR}/deburr {EDGES[-1][0]}"
    starts = sorted(a for name, a, _ in tl.step_spans if name == first)
    ends = sorted(b for name, _, b in tl.step_spans if name == last)
    station = cell.station
    out = []
    for k, (t0, t1) in enumerate(zip(starts, ends)):
        if which is not None and k not in which:
            continue
        carve = tl.carve_stock(cell.parts[k], robot=station["robot"], tcp_link="bur_tcp",
                               cutter_radius=station["radius"], cutter_length=station["cutting_length"],
                               window=(t0, t1), tile_size=0.08)
        out.append((cell.parts[k], carve.removed_volume * 1e9, t1 - t0))
    return out


# ------------------------------------------------------------------- heat
#: How hot the die lets a casting go, °C. Not published for this die: the
#: common aluminium alloys are taken off the die between about 300 and
#: 500 °C (US 8,636,855 B2), and a thin-walled casting after the sheet's
#: 10 s of cooling is at the low end of that.
EJECT_C = 350.0


def temperatures(cell: Cell, tl, *, own=str) -> list[dict]:
    """Every shot of the bake as heat: where it was when — on the die from
    its opening, in the air from the ejection, under the quench tank's
    water, in the air again — and from that its casting's temperature and
    its gating's, each a lump of its own (`bt.casting.cool` on the meshes
    the trim press makes of the shot: the thin casting comes out of the
    tank near 100 °C, the biscuit's lump is still over 200).

    Each entry names the objects that are that metal in the bake: the
    feeder's shot (`in`), and for a shot that was kept the casting and
    the gating the press made of it. On a line the cell's own names go
    by another (`own`)."""
    casting, gating = (bt.casting.measure(case.asset(what)) for what in ("trimmed", "returns"))
    ejected = tl.signal(own(cell.hs.signal("ejected"))).rising_edges()
    opened = tl.signal(own(cell.hs.signal("die_open"))).rising_edges()
    dips = sorted((a, b) for name, a, b in tl.step_spans if name == f"{own(EXTRACT)}/quench")
    shears = sorted(a for name, a, _ in tl.step_spans if name == f"{own('trim')}/shear")

    def at(name: str, t: float) -> tuple:
        return tl.object_pose(own(name), min(max(t, 0.0), tl.duration))[0]

    def fed(name: str, t: float) -> bool:
        """Whether a feeder put `name` out at `t`: it is somewhere else all at once, and above the floor."""
        return at(name, t + 0.2)[2] > -0.5 and math.dist(at(name, t - 0.2), at(name, t + 0.2)) > 1.0

    out, kept = [], 0
    for k, off in enumerate(ejected):
        until = ejected[k + 1] if k + 1 < len(ejected) else math.inf
        open_ = max((t for t in opened if t < off), default=None)
        dip = next(((a, b) for a, b in dips if off < a < until), None)
        sheared = next((t for t in shears if off < t < until), None)
        media = [*([(open_, "die")] if open_ is not None else []), (off, "air"),
                 *([(dip[0], "water"), (dip[1], "air")] if dip else [])]
        shot = {"shot": k, "opened": open_, "ejected": off, "dipped": dip, "sheared": sheared,
                "in": next((name for name in cell.shots if at(name, off)[2] > -0.5), None),
                "casting": None, "gating": None,
                "heat": bt.casting.cool(casting, EJECT_C, media),
                "gating_heat": bt.casting.cool(gating, EJECT_C, media)}
        if sheared is not None:
            shot["casting"] = cell.parts[kept]
            shot["gating"] = next((name for name in cell.returns if fed(name, sheared)), None)
            kept += 1
        out.append(shot)
    return out


def heat(cell: Cell, tl, *, scene: bt.Scene | None = None, own=str, shots: list | None = None):
    """The bake with its metal drawn hot: every shot, and the casting and
    the gating the press makes of it, in the colour of the band its
    temperature is in — the shot at its casting's — and as it is once it
    can be held (`bt.casting.show_temperature`). Display only. Returns
    the timeline to play."""
    scene = cell.scene if scene is None else scene
    shots = temperatures(cell, tl, own=own) if shots is None else shots
    curves: dict[str, list] = {}
    for shot in shots:
        # The shot from the die's opening; what the press makes of it from the shearing on.
        made = [(shot["in"], shot["heat"])]
        if shot["sheared"] is not None:
            made += [(shot["casting"], shot["heat"].after(shot["sheared"])),
                     (shot["gating"], shot["gating_heat"].after(shot["sheared"]))]
        for name, curve in made:
            if name is not None:
                curves.setdefault(own(name), []).append(curve)
    shown = tl
    for name, of in curves.items():
        shown = bt.casting.show_temperature(scene, shown, name, of)
    return shown


def fat_cases(cell: Cell, horizon: float) -> list:
    """The cell's acceptance test, row by row: the run as it should go,
    the three things it is tested for, and a row for every row of the
    machine's interlock table."""
    scene, hs, V = cell.scene, cell.hs, bt.vc
    sig = hs.signal
    m = cell.masses

    def on_the_pallet(n: int):
        def fn(tl, t0, t1):
            got = int(tl.word("pallet.count").final_value())
            return got == n, f"{got} on the pallet"
        return V.check(fn, f"{n} castings on the pallet")

    def closes(tl, t0, t1):
        b = balance(cell, tl)
        return b.closes < 0.01, f"{b.residual_kg:+.3f} kg not accounted for ({b.closes * 100:.2f} %)"

    def nothing_dry(tl, t0, t1):
        shots, ladles = int(tl.word(f"{cell.dcm.name}.shots").final_value()), _rises(tl, "ladle/scooped")
        return shots == ladles and shots < cell.run, f"{shots} shots, {ladles} ladles, of a run of {cell.run}"

    def sent_back(n: int):
        def fn(tl, t0, t1):
            back, sheared = int(tl.word("furnace.shots_back").final_value()), _rises(tl, "trim/keep")
            first = min((a for a, _ in tl.signal("trim/keep").high_spans()), default=None)
            warm = [b for name, a, b in tl.step_spans if name == f"{hs.program}/cool"]
            late = first is not None and len(warm) > n and first > warm[n - 1]
            return back == n and sheared == cell.run - n and late, (
                f"{back} shots back at the tower, {sheared} sheared, the press first closed at "
                f"{'—' if first is None else f'{first:.1f} s'}")
        return V.check(fn, f"{n} shots back whole, the press not closed on them")

    # A row for each row of the machine's interlock table, each given one
    # cycle and a half: long enough to stand at its gate and not go through.
    gates = V.interlock_tests(scene, hs.program, sequences=cell.programs)
    for gate in gates:
        gate.for_ = GATE_S
    return [
        V.TestCase("the run: a casting a cycle", expect=[V.cycle_within(horizon, program="operator"),
                                                         on_the_pallet(cell.run),
                                                         V.check(closes, "the furnace's balance closes within 1 %")]),
        V.TestCase("ingots not delivered", scenario="no_ingots", for_=min(horizon, 170.0),
                   expect=[V.falls(sig("melt_ok")), V.rises("andon/wait"), V.stalls("operator"),
                           V.check(nothing_dry, "no shot without a ladle of metal"),
                           V.step_reached(hs.program, "ready")],
                   notes=SCENARIOS["no_ingots"]),
        V.TestCase("an overflow left in the die", scenario="overflow_left", at=V.rising("extract/remains"),
                   for_=60.0,
                   expect=[V.never(V.step(hs.program, "close die")), V.held(sig("part_ok"), False),
                           V.rises("andon/fault", within=1.0), V.rises("furnace/charge_in"), V.stalls("operator")],
                   notes=SCENARIOS["overflow_left"]),
        V.TestCase("cold start", scenario="cold_start",
                   expect=[sent_back(cell.conditions.warmup), on_the_pallet(cell.run - cell.conditions.warmup),
                           V.cycle_within(horizon, program="operator")],
                   notes=SCENARIOS["cold_start"] + f" ({m['shot']:.2f} kg each, back to the furnace)"),
        *gates,
    ]


def deliver(cell: Cell, tl, out: Path, *, fat: bool = True) -> tuple[list[Path], object]:
    """The cell's documents, written into `out` from the one source: the
    casting conditions as a setting sheet with the cycle as it ran, that
    cycle beside the published chart, the material balance, the machine's
    interlock table, the handshake as it was baked, the bill, the I/O
    list, the drawing, the project, the PLCs' programs as Structured
    Text — and the acceptance test with the report that binds them.
    Returns the files and the FAT."""
    out.mkdir(parents=True, exist_ok=True)
    scene, hs = cell.scene, cell.hs
    steps = bt.casting.cycle(tl, hs)
    files: list[Path] = []

    def write(name: str, fn) -> Path:
        path = out / name
        fn(path)
        files.append(path)
        return path

    write("diecast_cell_conditions.md", lambda p: p.write_text(bt.casting.sheet(
        cell.dcm, cell.conditions, cell.shot, biscuit=case.BISCUIT_T * MM, steps=steps,
        title="UB850iS2 — CC-320 converter case")))
    write("diecast_cell_cycle.md", lambda p: p.write_text(
        "# Cycle — this cell beside the published chart\n\n" + cycle_table(compare(steps))))
    write("diecast_cell_balance.md", lambda p: p.write_text(balance_sheet(cell, balance(cell, tl), deburred(cell, tl))))
    write("diecast_cell_interlocks.md", lambda p: scene.export_interlocks(p, [hs.program]))
    write("diecast_cell_handshake.md", tl.export_handshake_spec)
    write("diecast_cell_bom.md", scene.export_bom)
    write("diecast_cell_bom.csv", scene.export_bom)
    write("diecast_cell_io.csv", scene.export_io_list)
    write("diecast_cell_layout.svg", lambda p: scene.export_layout(p, scale=60, title="Die casting cell"))
    write("diecast_cell.botrail", scene.save_project)
    # The controls that are PLCs, as Structured Text: the machine's (with the
    # ladle), the press's, the furnace's panel, the cell's relays.
    for host in (hs.node, "trim/control", "furnace/control", "cell/plc"):
        write(f"diecast_cell_{host.split('/')[0]}.st", lambda p, host=host: scene.export_st(p, host))
    sheet = None
    if fat:
        horizon = round(tl.duration + 20.0, 1)
        sheet = bt.vc.run_fat(scene, fat_cases(cell, horizon), cell.programs, horizon=horizon,
                              title="Die casting cell FAT")
        write("diecast_cell_fat.md", sheet.save)
        report = scene.cell_report({"baseline": tl}, deliverables=files, title="Die casting cell",
                                   sections=[sheet.section()])
        report.save(out / "diecast_cell_report.md")
        files.append(out / "diecast_cell_report.md")
    return files, sheet


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", nargs="?", default=str(HERE / "diecast_cell.usdc"))
    parser.add_argument("--catalog-root", default=None,
                        help=f"a local catalog build to read the machine's pack ({MACHINE}), its picture "
                             f"({MACHINE_SHAPE}) and the arms from, instead of the published catalog")
    parser.add_argument("--open", type=float, default=None, metavar="MM",
                        help="set the die opening (mm) instead of the sheet's — one the hand does not fit is refused")
    parser.add_argument("--scenario", choices=sorted(SCENARIOS), default=None,
                        help="run the cell as that scenario has it, instead of the run as it should go")
    parser.add_argument("--shots", type=int, default=RUN, help="shots the operator's script casts")
    parser.add_argument("--no-fat", action="store_true", help="leave the acceptance test out of the documents")
    parser.add_argument("--studio", action="store_true")
    args = parser.parse_args()

    conditions = CONDITIONS if args.open is None else replace(CONDITIONS, open_m=args.open * MM)
    try:
        cell = build(catalog_root=args.catalog_root, conditions=conditions, run=args.shots)
    except ValueError as refusal:
        if args.open is None:
            raise
        # Conditions the machine and the hand cannot run are said as the cell is built.
        print(f"refused: {refusal}")
        return
    scene, hs = cell.scene, cell.hs
    print("  " + sizing(cell).summary().replace("\n", "\n  "))

    if args.scenario:
        # A scenario is watched, not delivered: it runs until it stands.
        print(f"scenario {args.scenario}: {SCENARIOS[args.scenario]}")
        try:
            tl = bake(cell, max_duration=tl_cap(args.shots), scenario=args.scenario)
            print(f"  ran to its end in {tl.duration:.1f} s")
        except ValueError as stands:
            print(f"  {stands}")
            return
    else:
        tl = bake(cell)
    steps = bt.casting.cycle(tl, hs)
    print(f"{hs.template}: {args.shots} shots in {tl.duration:.1f} s; one cycle {steps[-1][2] - steps[0][1]:.1f} s")
    print(cycle_table(compare(steps)))
    b = balance(cell, tl)
    print(f"balance: {b.ingots} ingots {b.ingots_kg:.1f} kg + {b.returns} gatings {b.returns_kg:.2f} kg "
          f"+ {b.scraps} shots back {b.scrap_kg:.2f} kg - {b.shots} ladles {b.ladled_kg:.2f} kg "
          f"= {b.stored_kg:+.2f} kg in the furnace ({b.residual_kg:+.3f} kg, {b.closes * 100:.2f} %, not accounted for); "
          f"{b.castings} castings on the pallet")
    # Nothing meets anything over the run: every arm and mechanism against
    # the machine, the die and the rest of the cell, sampled from the bake.
    for what, to in (("the die", ["die"]), ("the tie bars", ["dcm/tie_bar"]), ("the machine", ["dcm"]),
                     ("the trim press", ["trim", "trim_die"]), ("the furnace", ["furnace"])):
        clearance = tl.min_clearance(to=to)
        pair = f" ({clearance.pair[0]} x {clearance.pair[1]})" if clearance.pair else ""
        print(f"min clearance to {what}: {float(clearance) * 1e3:.1f} mm at {clearance.t:.2f}s{pair}")
    if args.scenario:
        return
    out_dir = Path(args.out).with_name("diecast_cell_deliverables")
    files, sheet = deliver(cell, tl, out_dir, fat=not args.no_fat)
    print(f"wrote {len(files)} documents to {out_dir}/")
    if sheet is not None:
        print(f"FAT: {sheet.summary() if hasattr(sheet, 'summary') else ('ok' if sheet.ok else 'NOT OK')}")
    # The picture: the metal in the colour of its temperature.
    shots = temperatures(cell, tl)
    last = next(shot for shot in reversed(shots) if shot["dipped"] and shot["sheared"])
    hot, gate = last["heat"], last["gating_heat"]
    print(f"a casting as heat (one lump): {EJECT_C:.0f} °C off the die, {hot.at(last['dipped'][0]):.0f} °C into the tank, "
          f"{hot.at(last['dipped'][1]):.0f} °C out of it, under 60 °C {hot.when(60.0) - last['ejected']:.0f} s after the die; "
          f"its gating {gate.at(last['sheared']):.0f} °C as the press cuts it off")
    shown = heat(cell, tl, shots=shots)
    warnings = shown.export_usd(args.out, fps=20)
    print(f"wrote {args.out}" + (f" ({warnings})" if warnings else ""))
    if args.studio:
        scene.show_timeline(shown)
        bt.studio(scene)


if __name__ == "__main__":
    main()

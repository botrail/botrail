"""An inspection and packing cell: washed parts in on a belt, tested, marked and packed.

The last cell of the die casting examples. What the machining cell
(`case_machining_cell_demo.py`) sends out on its belt — the CC-320
converter case, machined and washed, standing turned over on its sealing
face — is leak tested, looked at, marked with a number of its own and set
in returnable containers on a pallet; what fails goes out on a belt of
its own, and never onto the pallet:

* a FANUC M-10iD/12 on a 0.45 m riser, with one SMC MHL2-32D
  wide-opening air gripper under its flange (some 4 kg of hand and 1.9 kg
  of part on a 12 kg arm). It takes the part by its long walls from
  above, everywhere, and carries it round the cell drawn in over its own
  base, clear of everything that stands round it;
* the belt in, with a bar across its end the part runs up against, a
  sensor that stops it there and one at its head that tells the cells
  before whether the head is free. A part comes every 39 s — two
  machining cells, one every 78 s each;
* two leak test fixtures (designs of this example), each with its own
  Cosmo Instruments LS-R902, a differential-pressure air leak tester
  (catalog pack `cosmo/ls-r/ls-r902` where the catalog has it, the same
  figures typed in here where it has not). The part comes down on a seal
  plate — its machined sealing face is the seal's seat — over a filler
  block that leaves less air to fill, located by the two dowel holes the
  first operation drilled. A seal head runs over it on a slide and comes
  down: four pushers on the mounting pads, two plugs in the ports. The
  tester then runs its stages — pressurization, equalization,
  stabilization, detection, air blow: 18 s — and says pass or fail;
* a Keyence IV3-500CA vision sensor on a post, looking up: the arm holds
  the part over it, sealing face down, 860 mm above the lens;
* a marking station: a Keyence MD-X2500A laser marker, a class 4 laser,
  lying on its side with its beam on the part's long wall through a
  window in a light-tight housing. The arm sets the part in the nest and
  leaves, a shutter closes the housing's top, the marker marks (and reads
  its code back with its own camera), the shutter opens;
* four R-KLT 6422 containers (VDA 4500) on an EPAL pallet, two parts to a
  bin on a pad, behind a Keyence light curtain on the side the pallet
  leaves by; a short belt out for what failed, with a sensor that has to
  see the part there before the arm lets the cell forget it; Axelent
  fence round the rest, with a door.

**The leak test is a calculation and a measurement.** 50 kPa and 2.0
mL/min are the housing's specification here. The air the test fills
comes off the drawing (the part's inside, less the filler block), the
tester's equivalent internal volume and the pressure difference a leak
makes are its maker's formulas, and so the limit is 10.9 Pa over 6 s of
detection — inside the 10 to 100 Pa its maker asks a limit to read. The
test has to be one the tester can be set to (its regulator's range, its
resolution, its timers), and the seal head has to hold the part down
against the test pressure — 3,927 N against 2,895 N: each is refused by
name where it does not hold. What a casting really leaks is its own
property, a tag it carries (`LEAKS`): the air in the fixture — a program
of the plant's own — falls behind the master at that rate, and the tester
reads it. No porosity is predicted, no thermal settling played, and a
part that does not hold pressure at all is not a case.

**A part's history is written by the cell.** The number of the shot that
cast it comes with the part from the cells before (the line's tracking:
here a reader at the belt's end stands for it). The arm's control carries
that number along with the part — hand, fixture, hand — together with
what the tester read, gives the part the next serial number as it is
marked, and writes a row as the part leaves: shot, fixture, reading,
result, number marked, container and seat. Only a part that has passed
the tester and the camera is marked, so the numbers marked run on without
a gap. The history is a document of the cell (`inspection_history.md`),
and it is checked against what is: each part in the bin its row names,
read at what it really leaks.

**The takt** is the arrivals': a part every 39 s, with the arm 18 s on a
round at the most and a fixture ready 21 s after it is loaded — the cell
alone would keep up with a part every 24 s. A round is the part on the
belt into the free fixture and the tested one out of the other, to the
camera, the marker and its seat; when no part comes for 45 s the
fixtures are emptied.

`--scenario pore` makes the third casting porous: 5.5 mL/min. The tester
reads 30 Pa and fails it, the arm sets it on the belt out and waits to
see it there, no number is spent on it, and seven parts are packed.

The documents come out of the same source: the leak test's sheet and the
part history, the interlock tables (the marker emits only with the
shutter at its closed end; a seal head moves only with the arm out and a
part on the seat), the handshake as it was baked, the bill, the I/O
list, the layout, the project file — and the acceptance test (the run; a
porous casting; the camera seeing nothing; a failed part not seen on the
belt out; a row for every row of the fixtures', the station's and the
marker's interlock tables) with the cell report that binds them.

Not modelled: the mark itself is not drawn; the camera's judgement is
that the part was in its view, unhidden, at its distance — no picture is
read; the seal head's end positions are its program's word, not
switches; the belt out is not watched for being full, and the pallet is
not changed — it takes the eight parts of this run.

Run with:  python examples/casting/inspection_cell_demo.py [out.usdc] [--studio]
                 [--catalog-root DIR] [--scenario pore] [--no-fat]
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
import _inspection_equipment as gear  # noqa: E402
import _machining_equipment as tooling  # noqa: E402

MM = 1e-3
Quat = tuple[float, float, float, float]
_mul, _turn = equipment._qmul, equipment._qturn

# --------------------------------------------------------------- products
ARM = "fanuc/m10id/m10id-12/r1"
CONTROLLER = "fanuc/r-30ib-plus/cabinet/r1"
BELT = "botrail/conveyor/belt-unit/r1"
BIN = "botrail/bin/klt-vda4500/r1"
FENCE = "axelent/fence/x-guard-classic/r2"
CURTAIN = "keyence/gl-r/series/r1"
SENSOR = "omron/e3z/standard/r1"
SWITCH = "omron/e2e/next-dc3/r1"
CABINET = "rittal/vx25/base/r1"
TESTER_PACK = "cosmo/ls-r/ls-r902"
#: Cosmo Instruments LS-R902, a differential-pressure air leak tester:
#: 282 x 382 x 203 mm and about 10 kg; with the L regulator 10 to 100 kPa;
#: a reading in 0.1 Pa, a limit up to 999.9 Pa, timers to 999.9 s in 0.1 s
#: — the catalog pack's figures, and the same ones here for where the
#: catalog cannot be reached.
TESTER = {"manufacturer": "Cosmo Instruments", "model": "LS-R902", "size": (0.282, 0.382, 0.203), "mass_kg": 10.0,
          "range": "L", "range_kpa": (10.0, 100.0), "resolution_pa": 0.1, "limit_max_pa": 999.9, "timer_max_s": 999.9,
          "timer_step_s": 0.1}
#: Keyence MD-X2500A, a 25 W hybrid laser marker (class 4): its head 432.5
#: long, 145 wide and 230 high, the beam out of its underside 274.2 mm
#: from its rear face, in focus 189 mm on; its controller a box of its own.
MARKER = {"manufacturer": "Keyence", "model": "MD-X2500A", "head": (0.4325, 0.145, 0.230), "origin": 0.2742,
          "distance": 0.189, "mass_kg": 13.8, "controller": (0.280, 0.405, 0.421), "controller_kg": 23.0}
#: Keyence IV3-500CA, a vision sensor with its own light: 100 x 127.4 x
#: 45.3 mm. Its field is 22 x 16 mm at 50 mm and 1,184 x 888 mm at 3 m; at
#: the 860 mm it looks from here that is some 340 x 255 mm, the sealing
#: face whole.
EYE = {"manufacturer": "Keyence", "model": "IV3-500CA", "size": (0.1274, 0.100, 0.0453), "mass_kg": 0.3,
       "distance": 0.86, "fov": 16.9}
CELL_PLC = {"manufacturer": "Mitsubishi Electric", "model": "FX5U-64MT/ES"}
ROBOT = "arm"
GRIP_JOINT = "hand_grip"
ARM_SPEEDS = [math.radians(v) for v in (260, 240, 260, 430, 450, 720)]      # M-10iD/12
SHARE, TOOL_SPEED, SETTLE = 0.7, 2.0, 0.15
STRAIGHT = 0.02                  # a straight move is cut until its joint ramps stay this near the line
FINE = 0.001                     # ... and this near, down onto a seat and up off it

# ------------------------------------------------------------------ cell
STAND_H = 0.45                   # the arm's riser
BASE_YAW = math.radians(45.0)    # its first axis' seam to the south-west, where nothing stands
PICK_AT = (-0.95, 0.0)           # where the belt stops a part for the arm
BELT_SIZE, BELT_SPEED = (2.85, 0.50), 0.20
REJECT_AT = (-0.90, 0.66)        # where a part that failed is set on the belt out
REJECT_SIZE, REJECT_PITCH = (1.50, 0.40), 0.42
FIXTURES = {"a": (math.radians(110.0), 1.02), "b": (math.radians(62.0), 1.02)}   # bearing and distance of each seat
EYE_AT, EYE_Z = (0.62, 0.36), 0.40                 # the camera's lens, looking up
MARK_AT = (0.95, 0.0)            # the marking station's nest
PALLET_AT = (0.10, -0.95)
BIN_PAD = 0.010                  # the pad in a bin's floor the sealing face rests on
PART_PITCH = 0.260               # two parts in a bin, side by side along it
BINS_AT = ((-0.3, 0.2), (0.3, 0.2), (-0.3, -0.2), (0.3, -0.2))     # the bins' middles on the pallet
TRUCK_WAY = 1.40                 # on a line: the way the pallet leaves by, wide enough for a truck (0.93 m) and a hand each side
LIFT = {"mark": 0.20, "slot": 0.26, "": 0.12}      # the part above a seat before it comes down
FENCE_AT = (-1.40, 1.95, 1.90, -1.55)             # the fence's west, north, east and south sides
TUCK = (0.55, 1.10)              # drawn in to go round: the held part's distance from the arm's axis, and its height
#: A sensor's zone is tripped by metal, and the part is a hollow box: the
#: switches look at its flange, at the middle of a short end.
FLANGE_AT, FLANGE_ZONE = case.LENGTH * MM / 2 - 0.006, (0.010, 0.040, 0.010)
SHOT0 = 4121                     # the shot number of the first casting to come: they come in the order they were cast
RUN = 8

# ------------------------------------------------------------- the leak test
TEST_KPA = 50.0                  # the test pressure
LIMIT_ML = 2.0                   # what a part may leak at it, mL/min
#: The tester's timers, its stages in their order: pressurization,
#: equalization (the source shut off, the part and the master still
#: joined), stabilization (the two parted, the sensor between them),
#: detection — and the air blow that ends every test. In the ratio its
#: maker gives for this circuit, 5 : 5 : 1, and a detection long enough to
#: read some 10 Pa at the limit.
TIMERS = {"CHG": 5.0, "BAL1": 5.0, "BAL2": 1.0, "DET": 6.0, "BLW": 1.0}
FILL_KPA_S = 40.0                # how fast the regulator fills the part (a design value)
TUBE_ML = 50.0                   # the air in the fixture's own passages
SCAN = 0.01
GRIP_S = 0.3
ARRIVE_S = 39.0                  # a part every 39 s: two machining cells, one every 78 s each
DRAIN_S = 45.0                   # no part came for this long: empty the fixtures
MARK_S, VERIFY_S, LOOK_S = 3.0, 0.5, 0.4           # marking (a design value), reading the code back, the camera's judgement
#: What each casting really leaks at the test pressure, mL/min, in the
#: order they come — a casting's own property, the tag it carries here.
LEAKS = (0.31, 0.18, 0.42, 0.25, 0.37, 0.22, 0.29, 0.34)
#: The porous one of the `pore` scenario: the third to come.
PORE = {"part": 2, "ml_min": 5.5}
SCENARIOS = {
    "pore": "the third casting is porous: it leaks 5.5 mL/min where 2.0 are allowed",
}
OK, LEAK, LOOK = 1, 2, 3         # how a part left: packed, failed the leak test, failed the camera


def work_volume_ml() -> float:
    """The air the test fills: the part's inside less the filler block
    that stands in it, and the fixture's passages."""
    inside = ((case.LENGTH - 2 * (case.FLANGE_W + case.WALL)) * (case.WIDTH - 2 * (case.FLANGE_W + case.WALL))
              * (case.body_depth() - case.FLOOR)) / 1e3
    filler = gear.FILLER[0] * gear.FILLER[1] * gear.FILLER[2] * 1e6
    return inside - filler + TUBE_ML


def equivalent_volume_ml(kpa: float = TEST_KPA) -> float:
    """The tester's equivalent internal volume, as its maker writes it:
    Ve = Vw + Vt + {Ks (1 + Vw / Vm) + Kw} (101.3 + P) — the work's volume,
    the tester's own 9 mL, and what the sensor's diaphragm (0.01 mL/kPa)
    gives under pressure, with a master of the work's volume and a work
    that does not swell."""
    return work_volume_ml() + 9.0 + 0.01 * 2.0 * (101.3 + kpa)


def pa_per_s(ml_min: float) -> float:
    """How fast a leak lets the part's pressure fall behind the master's:
    dP = Q / Ve x T / 60 x 1.013e5 (Pa, mL/min, mL, s)."""
    return ml_min / equivalent_volume_ml() / 60.0 * 1.013e5


def ml_min(pa: float) -> float:
    """The leak a pressure difference `pa` over the measuring time is."""
    return pa * equivalent_volume_ml() * 60.0 / (TIMERS["DET"] * 1.013e5)


def limit_pa() -> float:
    return pa_per_s(LIMIT_ML) * TIMERS["DET"]


def hold_down(kpa: float) -> float:
    """How many times over the seal head holds the part down against the
    test pressure — refused under 1.2: the part would lift off its seal."""
    factor = gear.press_force_n() / gear.lift_force_n(kpa)
    if factor < 1.2:
        raise ValueError(f"leak test at {kpa:.0f} kPa: the pressure lifts the part with {gear.lift_force_n(kpa):.0f} N and "
                         f"the seal head presses with {gear.press_force_n():.0f} N ({factor:.2f} times) — a larger "
                         "cylinder, or a lower test pressure")
    return factor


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


def tester_figures(sold) -> dict:
    """The leak tester's figures: the pack's where there is one."""
    if sold is None:
        return dict(TESTER)
    from botrail._spec import Spec

    spec = Spec.load(sold)
    mech, specs = spec.manifest["mechanical"], spec.manifest["specs"]
    (w, d), low_high = mech["footprint_mm"], specs["test_pressure_kpa"][TESTER["range"]]
    return {**TESTER, "manufacturer": spec.manufacturer, "model": spec.name, "size": (w * MM, d * MM, mech["height_mm"] * MM),
            "mass_kg": float(mech["mass_kg"]), "range_kpa": tuple(float(v) for v in low_high),
            "resolution_pa": float(specs["dps_resolution_pa"]), "limit_max_pa": float(specs["leak_limit_max_pa"]),
            "timer_max_s": float(specs["timer_max_s"]), "timer_step_s": float(specs["timer_resolution_s"])}


def settable(tester: dict) -> None:
    """The test as it is set must be one the tester can be set to: the
    pressure inside its regulator's range, the limit one it can read and
    hold, every timer one it has. Refused by name where it is not."""
    low, high = tester["range_kpa"]
    if not low <= TEST_KPA <= high:
        raise ValueError(f"leak test: {TEST_KPA:.0f} kPa is outside the {tester['model']}'s {tester['range']} range "
                         f"({low:.0f} to {high:.0f} kPa)")
    if not 10 * tester["resolution_pa"] <= limit_pa() <= tester["limit_max_pa"]:
        raise ValueError(f"leak test: the limit reads {limit_pa():.2f} Pa over {TIMERS['DET']:.1f} s — the "
                         f"{tester['model']} reads in {tester['resolution_pa']} Pa and holds a limit up to "
                         f"{tester['limit_max_pa']} Pa: a longer or shorter detection, or less air in the fixture")
    for stage, value in TIMERS.items():
        steps = value / tester["timer_step_s"]
        if value > tester["timer_max_s"] or abs(steps - round(steps)) > 1e-6:
            raise ValueError(f"leak test: {stage} = {value} s is not a time the {tester['model']} can be set to "
                             f"(up to {tester['timer_max_s']} s in {tester['timer_step_s']} s)")


def tester_pack(catalog_root: str | None = None):
    """The leak tester's pack: out of a local catalog build where there is
    one, the published catalog otherwise — and `None` where neither has
    it: the tester then stands on the same figures, typed in here."""
    local = local_pack(TESTER_PACK, catalog_root)
    if local is not None:
        return local
    try:
        bt.catalog_package(TESTER_PACK)
    except (ValueError, OSError, ImportError):
        return None
    return TESTER_PACK


@dataclass
class Line:
    """How the cell stands in a line (`build(line=)`; on its own it has
    none). The parts are the line's: `parts` are the ones that come, by
    the names the line gives them, `shots` the shot number of each, and
    `packed` the ones in the pallet's first seats as the run begins. They
    come on the line's conveyor onto the belt's head — the cell feeds
    itself nothing. The pallet is the line's to change: the cell says
    when its last seat is taken (`ship/full`), takes no part out of a
    fixture until the line has stood another pallet there (the line's
    word `pallets`, the first one counted), and fills that from its first
    seat."""

    parts: list                                  # the parts that come, in any order
    shots: dict                                  # part -> the number of the shot that cast it
    packed: tuple = ()                           # parts in the first seats as the run begins
    porous: str | None = None                    # the porous one of the `pore` scenario
    pallets: str = "line/ship.pallets"           # the line's word: the pallets it has stood here


@dataclass
class Cell:
    scene: bt.Scene
    catalog_root: str | None
    seats: dict = field(default_factory=dict)          # station -> (origin, quat) of a casting standing there
    fixtures: dict = field(default_factory=dict)       # "a" / "b": the leak fixtures' mechanisms and pieces
    parts: list = field(default_factory=list)
    shots: dict = field(default_factory=dict)          # casting -> its shot number
    taught: dict = field(default_factory=dict)
    base: tuple = (0.0, 0.0, STAND_H)
    programs: list = field(default_factory=list)
    slots: list = field(default_factory=list)          # the bin each seat on the pallet is in, in the order they are filled
    line: Line | None = None


def seated(origin, yaw: float):
    """A casting turned over on its sealing face at `origin`, its long side turned `yaw`."""
    return origin, tooling.turned(_yaw(yaw))


def build(*, catalog_root: str | None = None, run: int = RUN, line: Line | None = None) -> Cell:
    arm_ = (bt.Robot.from_package(str(local_pack(ARM, catalog_root))) if local_pack(ARM, catalog_root)
            else bt.Robot.from_catalog(ARM))
    robot = arm_.attach_tool(gear.hand(), mount="mount", tcp="held", prefix="hand_")
    scene = bt.Scene()
    cell = Cell(scene, catalog_root, line=line)
    if line is None:
        cell.parts = [f"part/{k}" for k in range(run)]
        cell.shots = {name: SHOT0 + k for k, name in enumerate(cell.parts)}
    else:
        cell.parts = [*line.packed, *line.parts]
        cell.shots = dict(line.shots)

    # -- the arm ----------------------------------------------------------------
    stand = bt.parts.pedestal(scene, "stand", STAND_H, (0.0, 0.0), model="arm riser",
                              description="riser for the arm (design of this example)")
    scene.add_robot(robot, name=ROBOT, base_position=cell.base, base_quaternion=_yaw(BASE_YAW))
    for name in stand.obstacles:
        scene.allow_link_obstacle_contact("base_link", name, robot=ROBOT)

    # -- the castings: under the floor until the belt brings them ----------------------
    parked = (-3.0, 0.0, -1.0)
    for k, name in enumerate(cell.parts):
        scene.add_mesh(name, case.asset("design"), (parked[0], parked[1], parked[2] - 0.3 * k),
                       quaternion=tooling.turned(_yaw(0.0)))
    for jaw in gear.JAWS:
        for name in cell.parts:
            scene.allow_link_obstacle_contact(f"hand_{jaw}", name, robot=ROBOT)

    # -- the belt in ---------------------------------------------------------------
    length, width = BELT_SIZE
    px, py = PICK_AT
    bt.parts.conveyor(scene, "in_belt", length, width, (px - (length / 2 - 0.35), py), catalog=pack(BELT, catalog_root),
                      direction=(1.0, 0.0), speed=BELT_SPEED)
    top = scene.obstacle_bounds("in_belt/belt")[1][2]
    cell.seats["pick"] = seated((px, py, top + 0.003), 0.0)
    head = (px - (length - 0.70), py, top + 0.003)
    if line is None:
        scene.add_source("arrivals", cell.parts, park=parked, position=head, pitch=(0.0, 0.0, -0.3),
                         quaternion=tooling.turned(_yaw(0.0)))
    # The part runs up against a bar across the belt's end, and stands square.
    edge = case.LENGTH * MM / 2
    scene.add_box("in_stop", (0.020, width - 0.06, 0.040), (px + edge + 0.010, py, top + 0.021), color=equipment.STEEL)
    scene.set_obstacle_stopper("in_stop", True)
    for name in cell.parts:
        scene.allow_object_obstacle_contact(name, "in_stop")
        scene.allow_object_obstacle_contact("in_stop", name)
    for name, x in (("in/at_pick", px + edge - 0.030), ("in/at_head", head[0])):
        bt.parts.photoelectric(scene, name, (x, py - width / 2 - 0.04, top + 0.030), (x, py + width / 2 + 0.04, top + 0.030),
                               watch=cell.parts, catalog=pack(SENSOR, catalog_root), sensing="diffuse", sensing_range_mm=1000)
    # What comes with the part: the number of the shot that cast it.
    scene.add_zone_sensor("in/tracking", (px + FLANGE_AT, py, top + 0.008), FLANGE_ZONE, watch=cell.parts, ids=cell.shots)

    # -- the belt out, for what failed ----------------------------------------------
    length, width = REJECT_SIZE
    rx, ry = REJECT_AT
    bt.parts.conveyor(scene, "out_belt", length, width, (rx - (length / 2 - 0.30), ry), catalog=pack(BELT, catalog_root),
                      direction=(-1.0, 0.0), speed=BELT_SPEED)
    top = scene.obstacle_bounds("out_belt/belt")[1][2]
    cell.seats["reject"] = seated((rx, ry, top + 0.003), 0.0)
    bt.parts.photoelectric(scene, "out/seen", (rx, ry - width / 2 - 0.04, top + 0.030), (rx, ry + width / 2 + 0.04, top + 0.030),
                           watch=cell.parts, catalog=pack(SENSOR, catalog_root), sensing="diffuse", sensing_range_mm=1000)

    # -- the two leak test fixtures, each with its tester ---------------------------------
    sold = tester_pack(catalog_root)
    tester = tester_figures(sold)
    settable(tester)
    for tag, (bearing, reach) in FIXTURES.items():
        floor = (reach * math.cos(bearing), reach * math.sin(bearing), 0.0)
        turn = bearing - math.pi / 2                    # the fixture's +Y away from the arm
        name, quat = f"leak_{tag}", _yaw(turn)
        pieces = gear.leak_seat(scene, name, floor, quat)
        scene.add_robot(gear.leak_fixture(), name=f"{name}/head", base_position=floor, base_quaternion=quat)
        for piece in pieces["pieces"]:
            for link in ("frame", "carriage"):
                scene.allow_link_obstacle_contact(link, piece, robot=f"{name}/head")
        for part in cell.parts:
            scene.allow_link_obstacle_contact("head", part, robot=f"{name}/head")
            for piece in pieces["touch"]:
                scene.allow_object_obstacle_contact(part, piece)
                scene.allow_object_obstacle_contact(piece, part)
        cell.seats[name] = seated((floor[0], floor[1], gear.SEAT_H), turn)
        scene.add_zone_sensor(f"{name}/seated", _add(floor, _turn(quat, (FLANGE_AT, 0.0, gear.SEAT_H + 0.005))),
                              FLANGE_ZONE, quaternion=quat, watch=cell.parts, ids=cell.shots)
        # The tester on a shelf under the table, its face to the back, where it is read from.
        w, d, h = tester["size"]
        shelf = 0.42
        gear._place(scene, f"{name}/shelf", (gear.TABLE[0] - 0.12, 0.50, 0.020), floor, quat, (0.0, 0.36, shelf - 0.010),
                    equipment.DARK)
        body = gear._place(scene, f"{name}/tester/body", (w, d, h), floor, quat, (0.0, 0.40, shelf + h / 2), gear.SHEET)
        for lamp, x, colour in (("pass", -0.05, (0.20, 0.85, 0.30)), ("fail", 0.05, (0.90, 0.15, 0.12))):
            lens = gear._place(scene, f"{name}/tester/{lamp}", (0.030, 0.006, 0.020), floor, quat,
                               (x, 0.40 + d / 2 + 0.003, shelf + h - 0.040), (0.25, 0.25, 0.25))
            scene.define_signal(f"{name}/{lamp}")
            scene.add_lamp(f"{name}/tester/{lamp}", f"{name}/{lamp}", lens, color=colour)
        cell.fixtures[tag] = {"name": name, "robot": f"{name}/head", "tester": body, "sold": sold, "figures": tester,
                              **pieces}

    # -- the camera, looking up at what the arm holds over it ----------------------------------
    ex, ey = EYE_AT
    w, d, h = EYE["size"]
    scene.add_box("eye_post/column", (0.06, 0.06, EYE_Z - h), (ex, ey, (EYE_Z - h) / 2), color=equipment.DARK)
    scene.add_box("eye_post/foot", (0.20, 0.20, 0.012), (ex, ey, 0.006), color=equipment.DARK)
    scene.add_box("eye_post/camera", (w, d, h), (ex, ey, EYE_Z - h / 2), color=(0.15, 0.16, 0.18))
    scene.add_camera("eye", position=(ex, ey, EYE_Z), look_at=(ex, ey, EYE_Z + 1.0), fov=EYE["fov"],
                     resolution=(1280, 960), near=0.05, far=3.0, body_visible=False)
    scene.add_vision_sensor("eye/sees", camera="eye", watch=cell.parts,
                            detect_range=(EYE["distance"] - 0.05, EYE["distance"] + 0.05))
    cell.seats["eye"] = seated((ex, ey, EYE_Z + EYE["distance"]), math.atan2(ey, ex) + math.pi / 2)

    # -- the marking station ----------------------------------------------------------
    mx, my = MARK_AT
    turn = -math.pi / 2                                 # the station's +Y — toward the marking head — east
    quat = _yaw(turn)
    floor = (mx, my, 0.0)
    face = tooling.wall_half(0.055) + MARKER["distance"]     # the head's face: in focus on the part's long wall
    mark = gear.marking_station(scene, "mark", floor, quat, face)
    origin, part_quat = seated((mx, my, gear.MARK_SEAT), turn)
    mark["nest"] = tooling.seat_on_face(scene, "mark/nest", origin, part_quat, clamps=False)
    cell.seats["mark"] = (origin, part_quat)
    long, wide, high = MARKER["head"]
    middle = long / 2 - MARKER["origin"]                # the head's middle from the beam, along it
    gear._place(scene, "marker/head", (long, high, wide), floor, quat, (middle, face + high / 2, gear.BEAM_Z), (0.86, 0.87, 0.88))
    gear._place(scene, "marker_stand/shelf", (long + 0.04, high + 0.04, 0.020), floor, quat,
                (middle, face + high / 2, gear.BEAM_Z - wide / 2 - 0.010), equipment.DARK)
    gear._place(scene, "marker_stand/post", (0.10, 0.10, gear.BEAM_Z - wide / 2 - 0.020), floor, quat,
                (middle, face + high / 2, (gear.BEAM_Z - wide / 2 - 0.020) / 2), equipment.DARK)
    cw, cd, ch = MARKER["controller"]
    gear._place(scene, "marker/controller/body", (cw, cd, ch), floor, quat, (-0.62, 0.62, ch / 2), (0.86, 0.87, 0.88))
    lamp = gear._place(scene, "mark/lamp", (0.030, 0.006, 0.030), floor, quat,
                       (0.0, -(gear.ROOM[1] / 2 + gear.SHEET_T + 0.003), gear.ROOM_TOP - 0.030), (0.25, 0.25, 0.25))
    scene.define_signal("laser/emitting")
    scene.add_lamp("mark/emission", "laser/emitting", lamp, color=(0.95, 0.60, 0.10))
    out = _turn(quat, (0.0, 1.0, 0.0))
    scene.add_linear_axis("mark/shutter", objects=[mark["shutter"]], axis=(-out[0], -out[1], 0.0),
                          speed=gear.SHUTTER_WAY / gear.SHUTTER_S, range=(0.0, gear.SHUTTER_WAY), position=0.0,
                          stops={"open": 0.0, "closed": gear.SHUTTER_WAY}, coils={"close": "closed", "open": "open"})
    for part in cell.parts:
        for piece in mark["nest"]:
            if piece.rsplit("/", 1)[1].split("_")[0] in ("rest", "pin"):
                scene.allow_object_obstacle_contact(part, piece)
                scene.allow_object_obstacle_contact(piece, part)
    cell.fixtures["mark"] = mark

    # -- the pallet and its bins --------------------------------------------------------
    stood = pallet_of_bins(scene, PALLET_AT, parts=cell.parts, catalog_root=catalog_root)
    for name, at in stood["seats"]:
        cell.seats[f"slot_{len(cell.slots)}"] = seated(at, math.pi / 2)
        cell.slots.append(name)
    if line is None and run > len(cell.slots):
        raise ValueError(f"a pallet takes {len(cell.slots)} parts; a run of {run} needs it changed, which this cell does "
                         "on a line only")
    if line is not None:
        # What is packed already stands in the first seats.
        for k, name in enumerate(line.packed):
            scene.set_obstacle_pose(name, *cell.seats[f"slot_{k}"])
    identify(cell)
    return cell


def pallet_of_bins(scene: bt.Scene, at, *, yaw: float = 0.0, prefix: str = "", parts=(),
                   catalog_root: str | None = None) -> dict:
    """An EPAL pallet standing with its middle at `at` on the floor, its
    long side turned `yaw` from +x, four KLT bins on it and a pad in each
    for `parts` to lie on. The cell's own stands at `PALLET_AT`; a line
    stands the next one where its truck fetches it (`prefix`: the names it
    goes by there). Returns its `pieces` — every obstacle that travels with
    it — its `pads`, and its `seats`: (bin, where a part's origin lies),
    two to a bin."""
    qx, qy = at
    c, s = math.cos(yaw), math.sin(yaw)

    def on(dx: float, dy: float) -> tuple[float, float]:
        return qx + c * dx - s * dy, qy + s * dx + c * dy

    built = bt.parts.pallet(scene, f"{prefix}out_pallet", (qx, qy), size=(1.2, 0.8, 0.144), yaw=yaw)
    pieces, pads, seats = list(built.obstacles), [], []
    deck = 0.144
    for k, (bx, by) in enumerate(BINS_AT):
        name = f"{prefix}bin_{k}"
        box = bt.parts.bin(scene, name, None, (*on(bx, by), deck), catalog=pack(BIN, catalog_root),
                           length_mm=600, width_mm=400, height_mm=213, yaw=yaw)
        floor_z = scene.obstacle_bounds(f"{name}/floor")[1][2]
        pad = scene.add_box(f"{name}_pad", (0.50, 0.33, BIN_PAD), (*on(bx, by), floor_z + BIN_PAD / 2),
                            quaternion=(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)), color=(0.82, 0.80, 0.74))
        for part in parts:
            scene.allow_object_obstacle_contact(part, pad)
            scene.allow_object_obstacle_contact(pad, part)
        pieces += [*box.obstacles, pad]
        pads.append(pad)
        seats += [(name, (*on(bx + side * PART_PITCH / 2, by), floor_z + BIN_PAD + 0.001)) for side in (-1.0, 1.0)]
    return {"pieces": pieces, "pads": pads, "seats": seats}


def identify(cell: Cell) -> None:
    """What each thing is on the bill: the bought-in articles by their
    makers' names, what an integrator makes for the cell said as such."""
    from botrail._spec import Spec

    scene, root = cell.scene, cell.catalog_root
    g = gear.GRIPPER
    made = "design of this example"
    scene.set_part(f"{ROBOT}/tool", kind="tool", category="gripper.parallel", manufacturer=g["manufacturer"],
                   model=g["model"], qty=1, mass_kg=g["mass_kg"], stroke_mm=g["stroke"] * 1e3,
                   description=f"wide-opening air gripper, 228 N a finger at 0.5 MPa; its plate and prongs are a {made}")
    for tag in ("a", "b"):
        f = cell.fixtures[tag]
        scene.set_part(f["name"], kind="group", category="machine.leak_test", qty=1, model="CC-320 leak test fixture",
                       description=f"seal plate, filler block, two pins; a seal head on a slide: four pushers, two port "
                                   f"plugs, a 100 mm cylinder ({made})")
        what = f"differential-pressure air leak tester, {f['figures']['range_kpa'][0]:.0f} to " \
               f"{f['figures']['range_kpa'][1]:.0f} kPa"
        if f["sold"] is not None:
            spec = Spec.load(f["sold"])
            scene.set_part(f["tester"], kind="obstacle", category=spec.category("product", "machine.leak_tester"),
                           catalog=spec.catalog_ref, manufacturer=spec.manufacturer, model=spec.name,
                           mass_kg=f["figures"]["mass_kg"], description=what)
        else:
            scene.set_part(f["tester"], kind="obstacle", category="machine.leak_tester", manufacturer=TESTER["manufacturer"],
                           model=TESTER["model"], mass_kg=TESTER["mass_kg"], description=what)
        # The seat's switch: an inductive proximity switch under the flange.
        switch = Spec.load(pack(SWITCH, root))
        chosen = {key: switch.default(key) for key in switch.params()}
        scene.set_part(f"{f['name']}/seated", kind="sensor", category=switch.category("sensor", "sensor.proximity"), qty=1,
                       catalog=switch.catalog_ref, manufacturer=switch.manufacturer,
                       model=switch.part_number("sensor", **chosen), description=f"{switch.name} — the part is on its seal")
    scene.set_part("in/tracking", kind="sensor", category="network.link", model="part tracking from the machining cells",
                   description="the shot number that comes with each part: the line's tracking, no article of this cell")
    scene.set_part("in_stop", kind="obstacle", category="structure.stop", model="belt end stop",
                   description=f"bar across the belt's end the part runs up against ({made})")
    scene.set_part("eye_post", kind="group", category="structure.pedestal", qty=1, model="camera post",
                   description=f"post for the camera, looking up ({made})")
    scene.set_part("eye", kind="camera", category="sensor.camera", manufacturer=EYE["manufacturer"],
                   model=EYE["model"], mass_kg=EYE["mass_kg"],
                   description="vision sensor with built-in light, looking up at the sealing face from 860 mm")
    scene.set_part("mark", kind="group", category="machine.marking_station", qty=1, model="CC-320 marking station",
                   description=f"stand, nest, light-tight housing with a window to the head and a sliding shutter ({made})")
    scene.set_part("mark/shutter", kind="device", category="actuator.cylinder", model="shutter slide",
                   description=f"the marking station's shutter on its slide, an end switch each way (part of it, {made})")
    scene.set_part("marker", kind="group", category="machine.laser_marker", qty=1, manufacturer=MARKER["manufacturer"],
                   model=MARKER["model"], mass_kg=MARKER["mass_kg"] + MARKER["controller_kg"],
                   description="25 W hybrid laser marker, class 4: head and controller; its built-in camera reads the code back")
    scene.set_part("marker_stand", kind="group", category="structure.pedestal", qty=1, model="marking head stand",
                   description=f"post and shelf the marking head lies on, on its side ({made})")
    for k in range(4):
        scene.set_part(f"bin_{k}_pad", kind="obstacle", category="carrier.insert", model="bin pad, 2 parts",
                       description=f"pad in the bin's floor the sealing faces rest on ({made})")
    scene.set_part("part", kind="group", category="workpiece", qty=len(cell.parts), model="CC-320 converter case",
                   mass_kg=round(bt.casting.measure(case.asset("design")).mass(case.DENSITY), 3),
                   description="converter case, machined and washed: to be tested, marked and packed")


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

    def solve(name: str, pose, seed: list, *, check: bool = True, grip: float = gear.OPEN) -> list:
        target, quat = pose
        scene.set_joint_positions([*seed[:6], grip], robot=ROBOT)
        ik = scene.set_tcp_target(target, quat, robot=ROBOT)
        if not ik.converged:
            raise RuntimeError(f"the arm cannot reach `{name}` at {tuple(round(v, 3) for v in target)}: "
                               f"{ik.pos_error * 1e3:.0f} mm short")
        q = _unwind(list(scene.joint_positions_of(ROBOT))[:6], seed, limits)
        scene.set_joint_positions([*q, grip], robot=ROBOT)
        if check and (hits := [f"{a[1]} x {b[1]}" for a, b in scene.check_collisions()]):
            raise RuntimeError(f"the arm fouls at `{name}`: {', '.join(hits[:6])}")
        return q

    def straight(name: str, a, b, qa: list, qb: list, within: float = STRAIGHT, depth: int = 0,
                 grip: float = gear.OPEN) -> list:
        mid_q = [(x + y) / 2 for x, y in zip(qa, qb)]
        at, _ = scene.link_pose_at(tool, [*mid_q, grip], robot=ROBOT)
        mid = tuple((x + y) / 2 for x, y in zip(a[0], b[0]))
        if math.dist(at, mid) <= within or depth >= 5:
            return [qb]
        middle = (mid, a[1])
        qm = solve(name, middle, mid_q, grip=grip)
        return (straight(name, a, middle, qa, qm, within, depth + 1, grip)
                + straight(name, middle, b, qm, qb, within, depth + 1, grip))

    return solve, straight


def bearing_seeds(at) -> list:
    """Joint seeds turned toward `at`: elbow up, the hand pointing down."""
    world = math.atan2(at[1], at[0])
    j1 = (world - BASE_YAW + math.pi) % (2 * math.pi) - math.pi
    return [[j1, j2, j3, 0.0, j5, 0.0] for j2 in (0.6, 0.3, 0.9, 0.0) for j3 in (-0.3, 0.0, -0.6, 0.3)
            for j5 in (-1.3, -1.57, -1.0)]


def over(pose, lift: float):
    (x, y, z), quat = pose
    return (x, y, z + lift), quat


def tucked(pose):
    """`pose` drawn in to the arm's axis and up: where a part is carried round the cell."""
    (x, y, _), quat = pose
    r = math.hypot(x, y)
    return (x / r * TUCK[0], y / r * TUCK[0], TUCK[1]), quat


def teach(cell: Cell) -> None:
    """Every pose the arm works from, solved from the seats' frames: on a
    seat with the part, straight up over it, and drawn in from there to
    where the part goes round the cell."""
    scene, taught = cell.scene, cell.taught
    solve, straight = solver(cell)

    def seat(name: str, lift: float, grip: float = gear.OPEN) -> None:
        origin, quat = cell.seats[name]
        failed = None
        # A casting is the same turned half round: take the turn the wrist likes.
        for half in (0.0, math.pi):
            pose = (origin, _mul(quat, _yaw(half)))
            for seed in bearing_seeds(origin):
                try:
                    q_on = solve(f"{name}: on it", pose, seed, grip=grip)
                    if abs(q_on[3]) > 0.5:
                        raise RuntimeError(f"`{name}`: the wrist is turned over (J4 {math.degrees(q_on[3]):.0f} deg)")
                    q_over = solve(f"{name}: over it", over(pose, lift), q_on, grip=grip)
                    q_tuck = solve(f"{name}: drawn in", tucked(pose), q_over, grip=grip)
                    down = straight(f"{name}: down", over(pose, lift), pose, q_over, q_on, FINE, grip=grip)
                    up = straight(f"{name}: up", pose, over(pose, lift), q_on, q_over, FINE, grip=grip)
                except RuntimeError as error:
                    if failed is None or "fouls" in str(error):
                        failed = error
                    continue
                taught[f"{name}/on"], taught[f"{name}/over"], taught[f"{name}/tuck"] = q_on, q_over, q_tuck
                taught[f"{name}/down"], taught[f"{name}/up"] = down, up
                return
        raise failed

    for name in cell.seats:
        kind = "slot" if name.startswith("slot_") else name if name in LIFT else ""
        # In a bin there is no room to open wide.
        seat(name, LIFT[kind], grip=gear.RELEASE if kind == "slot" else gear.OPEN)
    taught["home"] = taught["pick/over"]
    scene.set_joint_positions([*taught["home"], gear.OPEN], robot=ROBOT)


def guarding(cell: Cell) -> None:
    """What is placed once the arm is taught: the fence and its door, the
    light curtain on the side the pallet leaves by, the cabinets — and
    what runs on each control."""
    scene, root = cell.scene, cell.catalog_root
    west, north, east, south = FENCE_AT
    lane = PALLET_AT[1] + 0.50                      # the north side of the way the pallet leaves by, eastward
    if cell.line is not None:
        # On a line it leaves on a truck's forks: the way is the truck's, the pallet in its middle.
        lane, south = PALLET_AT[1] + TRUCK_WAY / 2, PALLET_AT[1] - TRUCK_WAY / 2
    gate = PALLET_AT[0] + 0.75
    fence = pack(FENCE, root)
    # West: either side of where the two belts come through. North and east
    # round the fixtures and the marker, with the door; then in along the
    # pallet's lane to the light curtain, and the south side back.
    bt.parts.fence(scene, "fence_sw", [(gate, south), (west, south), (west, PICK_AT[1] - 0.35)], catalog=fence, closed=False)
    bt.parts.fence(scene, "fence_ne", [(west, REJECT_AT[1] + 0.34), (west, north), (east, north), (east, lane), (gate, lane)],
                   catalog=fence, closed=False, door=(1, 1))
    # It watches for an arm reaching out; what crosses it on forks is the line's to mute.
    bt.parts.light_curtain(scene, "pallet_gate", (gate, lane - 0.06), (gate, south + 0.06), catalog=pack(CURTAIN, root),
                           height=1.225, watch_robot=True, watch=[])
    bt.parts.controller(scene, "arm_ctrl", [ROBOT], (-1.90, 1.60), catalog=pack(CONTROLLER, root), variant="a-cabinet",
                        programs=["arm"], yaw=math.pi)
    bt.parts.cabinet(scene, "cell_cabinet", None, (-2.80, 1.60), catalog=pack(CABINET, root), width_mm=800,
                     height_mm=2000, depth_mm=600)
    scene.add_io_node("cell/plc", kind="plc", programs=["leak_a", "leak_b", "mark", "infeed", "reject", "shift"],
                      label="cell PLC and desk")
    scene.set_part("cell/plc", kind="io_node", category="plc", **CELL_PLC,
                   description="MELSEC iQ-F CPU module, 32 inputs and 32 transistor outputs, in the cell cabinet")
    # What has a sequence of its own runs it on itself.
    for tag in ("a", "b"):
        f = cell.fixtures[tag]
        scene.add_io_node(f"{f['name']}/tester", kind="plc", programs=[f"tester_{tag}"], place=f["tester"],
                          label=f"leak tester {tag.upper()}")
        scene.set_part(f"{f['name']}/tester", kind="io_node", category="plc", manufacturer=TESTER["manufacturer"],
                       model=TESTER["model"], description="the tester's own stages and judgement (part of it)")
    scene.add_io_node("marker/controller", kind="plc", programs=["laser"], place="marker/controller/body",
                      label="laser marker controller")
    scene.set_part("marker/controller", kind="io_node", category="plc", manufacturer=MARKER["manufacturer"],
                   model=MARKER["model"], description="the marker's own controller (part of it)")
    scene.add_io_node("eye/sensor", kind="plc", programs=["eye"], place="eye_post/camera", label="vision sensor")
    scene.set_part("eye/sensor", kind="io_node", category="plc", manufacturer=EYE["manufacturer"], model=EYE["model"],
                   description="the vision sensor's own judgement (part of it)")


# ---------------------------------------------------------------- programs
def seconds(scene: bt.Scene, frm: list, to: list, settle: bool = True) -> float:
    tool = scene.robot_of(ROBOT).tcp_link
    points = [scene.link_pose_at(tool, [*(a + (b - a) * i / 12 for a, b in zip(frm, to)), 0.0], robot=ROBOT)[0]
              for i in range(13)]
    path = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    joint = max(abs(b - a) / (SHARE * v) for a, b, v in zip(frm, to, ARM_SPEEDS))
    return round(max(joint, path / TOOL_SPEED, 0.02) + (SETTLE if settle else 0.0), 2)


def program(cell: Cell) -> None:
    scene, taught = cell.scene, cell.taught
    S = bt.seq
    W = S.word
    joints = scene.robot_of(ROBOT).joint_names[:6]
    limit = limit_pa()
    hold_down(TEST_KPA)
    guarding(cell)
    scene.define_signal("guard/closed", initial=True)    # the door's switch

    for signal in ("desk/run", "arm/home", "in/ready", "hand/hold", "arm/in_a", "arm/in_b", "arm/in_mark",
                   "mark/loaded", "mark/done", "laser/trigger", "laser/done", "eye/trigger", "eye/ok", "eye/ng",
                   "out/placed", "log/strobe", "defect/pore"):
        scene.define_signal(signal)
    for tag in ("a", "b"):
        for role in ("free", "loaded", "done", "ok", "ng", "down", "start", "busy", "end", "charge", "isolated", "blow"):
            scene.define_signal(f"leak_{tag}/{role}")
    line = cell.line
    packed = len(line.packed) if line is not None else 0
    for word in ("trk.hand", "trk.a", "trk.b", "trk.from", "log.shot", "log.serial", "log.result",
                 "log.slot", "log.fixture", "count.rejected", "count.out"):
        scene.define_word(word, 0, integer=True)
    # What is packed as the run begins was numbered as it was marked.
    for word in ("serial.last", "count.packed"):
        scene.define_word(word, packed, integer=True)
    if line is not None:
        scene.define_word(line.pallets, 1, integer=True)
        scene.define_word("pallet.used", 1, integer=True)
        scene.define_signal("ship/full")
    for word in ("trk.pa", "log.pa"):
        scene.define_word(word, 0.0)
    scene.bind_grasp("hand/hold", robot=ROBOT, parts=list(cell.parts), link="hand_jaw_l", reach_m=0.03,
                     touch_links=["hand_jaw_l", "hand_jaw_r"])

    # -- the air in the parts: what the testers measure -----------------------------------
    air = scene.sequence("air")
    for tag in ("a", "b"):
        n = f"leak_{tag}"
        for word in (f"{n}/p", f"{n}/dp", f"{n}/rate"):
            scene.define_word(word, 0.0)
        seated_id = W(f"{n}/seated.id")
        for k, name in enumerate(cell.parts):
            air.rung(seated_id == cell.shots[name], comment=f"casting {cell.shots[name]} on fixture {tag}") \
               .move(f"{n}/rate", pa_per_s(LEAKS[k % len(LEAKS)]) * SCAN)
        if line is not None:
            porous = cell.shots[line.porous] if line.porous is not None else -1
        else:
            porous = cell.shots[cell.parts[PORE["part"]]] if len(cell.parts) > PORE["part"] else -1
        air.rung(S.all_of(S.signal("defect/pore"), seated_id == porous), comment="the porous one") \
           .move(f"{n}/rate", pa_per_s(PORE["ml_min"]) * SCAN)
        air.rung(S.all_of(S.signal(f"{n}/charge"), S.signal(f"{n}/down"), W(f"{n}/p") < TEST_KPA - FILL_KPA_S * SCAN / 2),
                 comment=f"fixture {tag} fills").move(f"{n}/p", W(f"{n}/p") + FILL_KPA_S * SCAN)
        air.rung(S.signal(f"{n}/isolated"), comment=f"fixture {tag}: the part falls behind the master") \
           .move(f"{n}/dp", W(f"{n}/dp") + W(f"{n}/rate"))
        air.rung(S.signal(f"{n}/blow"), comment=f"fixture {tag} blows off").move(f"{n}/p", 0.0).move(f"{n}/dp", 0.0)
    air.plant()

    # -- the testers: their own stages ------------------------------------------------------
    for tag in ("a", "b"):
        n = f"leak_{tag}"
        for word in (f"{n}.pa", f"{n}.zero"):
            scene.define_word(word, 0.0)
        t = scene.sequence(f"tester_{tag}")
        t.step("WAIT", transition=S.signal(f"{n}/start"))
        t.step("CHG", actions=[S.set_signal(f"{n}/busy"), S.set_signal(f"{n}/charge")], transition=S.elapsed(TIMERS["CHG"]))
        t.step("BAL1", actions=[S.set_signal(f"{n}/charge", False)], transition=S.elapsed(TIMERS["BAL1"]))
        t.step("BAL2", actions=[S.set_signal(f"{n}/isolated")], transition=S.elapsed(TIMERS["BAL2"]))
        t.step("DET", actions=[S.set_word(f"{n}.zero", W(f"{n}/dp"))], transition=S.elapsed(TIMERS["DET"]))
        t.step("read", actions=[S.set_word(f"{n}.pa", W(f"{n}/dp") - W(f"{n}.zero"))], transition=S.immediately())
        judge = t.select("judge")
        judge.when(W(f"{n}.pa") >= limit).step("UL FAIL", actions=[S.set_signal(f"{n}/fail")], transition=S.immediately())
        judge.when(S.otherwise()).step("PASS", actions=[S.set_signal(f"{n}/pass")], transition=S.immediately())
        t.step("BLW", actions=[S.set_signal(f"{n}/isolated", False), S.set_signal(f"{n}/blow")],
               transition=S.elapsed(TIMERS["BLW"]))
        t.step("END", actions=[S.set_signal(f"{n}/blow", False), S.set_signal(f"{n}/busy", False), S.set_signal(f"{n}/end")],
               transition=S.signal(f"{n}/start", False))
        t.step("clear", actions=[S.set_signal(f"{n}/end", False), S.set_signal(f"{n}/pass", False),
                                 S.set_signal(f"{n}/fail", False)], transition=S.immediately())
        t.gates(cycle=True)

    # -- the fixtures: seal, test, release --------------------------------------------------
    for tag in ("a", "b"):
        n, head = f"leak_{tag}", cell.fixtures[tag]["robot"]
        f = scene.sequence(n)
        f.step("empty", actions=[S.set_signal(f"{n}/free")],
               transition=S.all_of(S.signal(f"{n}/loaded"), S.signal(f"{n}/seated"), S.signal(f"arm/in_{tag}", False)))
        f.step("head over", actions=[S.set_signal(f"{n}/free", False), S.ramp({"slide": gear.SLIDE}, gear.SLIDE_S, robot=head)])
        f.step("head down", actions=[S.ramp({"press": gear.PRESS}, gear.PRESS_S, robot=head)])
        f.step("test", actions=[S.set_signal(f"{n}/down"), S.set_signal(f"{n}/start")], transition=S.signal(f"{n}/end"))
        result = f.select("result")
        result.when(S.signal(f"{n}/pass")).step("passed", actions=[S.set_signal(f"{n}/ok")], transition=S.immediately())
        result.when(S.otherwise()).step("failed", actions=[S.set_signal(f"{n}/ng")], transition=S.immediately())
        f.step("head up", actions=[S.set_signal(f"{n}/start", False), S.set_signal(f"{n}/down", False),
                                   S.ramp({"press": 0.0}, gear.PRESS_S, robot=head)])
        f.step("head back", actions=[S.ramp({"slide": 0.0}, gear.SLIDE_S, robot=head)])
        f.step("done", actions=[S.set_signal(f"{n}/done")], transition=S.signal(f"{n}/loaded", False))
        f.step("reset", actions=[S.set_signal(f"{n}/done", False), S.set_signal(f"{n}/ok", False),
                                 S.set_signal(f"{n}/ng", False)], transition=S.immediately())
        f.gates(cycle=True)

    # -- the marking station, the marker, the camera ------------------------------------------
    m = scene.sequence("mark")
    m.step("empty", transition=S.all_of(S.signal("mark/loaded"), S.signal("arm/in_mark", False)))
    m.step("close", actions=[S.move_to("mark/shutter", "closed")], transition=S.device_done("mark/shutter"))
    m.step("mark", actions=[S.set_signal("laser/trigger")], transition=S.signal("laser/done"))
    m.step("open", actions=[S.set_signal("laser/trigger", False), S.move_to("mark/shutter", "open")],
           transition=S.device_done("mark/shutter"))
    m.step("done", actions=[S.set_signal("mark/done")], transition=S.signal("mark/loaded", False))
    m.step("reset", actions=[S.set_signal("mark/done", False)], transition=S.immediately())
    m.gates(cycle=True)

    laser = scene.sequence("laser")
    laser.step("ready", transition=S.all_of(S.signal("laser/trigger"), S.signal("mark/shutter/closed")))
    laser.step("marking", actions=[S.set_signal("laser/emitting")], transition=S.elapsed(MARK_S))
    laser.step("read back", actions=[S.set_signal("laser/emitting", False)], transition=S.elapsed(VERIFY_S))
    laser.step("marked", actions=[S.set_signal("laser/done")], transition=S.signal("laser/trigger", False))
    laser.step("idle", actions=[S.set_signal("laser/done", False)], transition=S.immediately())
    laser.gates(cycle=True)

    eye = scene.sequence("eye")
    eye.step("wait", transition=S.signal("eye/trigger"))
    eye.step("judge", transition=S.elapsed(LOOK_S))
    seen = eye.select("seen")
    seen.when(S.signal("eye/sees")).step("OK", actions=[S.set_signal("eye/ok")], transition=S.immediately())
    seen.when(S.otherwise()).step("NG", actions=[S.set_signal("eye/ng")], transition=S.immediately())
    eye.step("hold", transition=S.signal("eye/trigger", False))
    eye.step("clear", actions=[S.set_signal("eye/ok", False), S.set_signal("eye/ng", False)], transition=S.immediately())
    eye.gates(cycle=True)

    # -- the belts ------------------------------------------------------------------------------
    infeed = scene.sequence("infeed")
    infeed.step("run", actions=[S.start("in_belt")], transition=S.signal("in/at_pick"))
    infeed.step("up to the stop", transition=S.elapsed(0.5))
    infeed.step("stopped", actions=[S.stop("in_belt"), S.set_signal("in/ready")], transition=S.signal("in/at_pick", False))
    infeed.step("taken", actions=[S.set_signal("in/ready", False)], transition=S.immediately())
    infeed.gates(cycle=True)

    reject = scene.sequence("reject")
    reject.step("wait", transition=S.signal("out/placed"))
    reject.step("index", actions=[S.advance("out_belt", REJECT_PITCH)], transition=S.device_done("out_belt"))
    reject.step("moved", transition=S.signal("out/placed", False))
    reject.gates(cycle=True)

    # What the machining cells do, as far as this cell sees it: a part on the
    # belt's head every 39 s, once the head is free.
    if line is None:
        upstream = scene.sequence("upstream")
        for k in range(len(cell.parts)):
            upstream.step(f"part {k + 1}", actions=[S.start("arrivals")],
                          transition=S.all_of(S.elapsed(ARRIVE_S), S.signal("in/at_head", False)))
        upstream.plant()

    shift = scene.sequence("shift")
    shift.step("run", actions=[S.set_signal("desk/run")],
               transition=W("count.out") == (len(cell.parts) if line is None else len(line.parts)))
    shift.step("stop", actions=[S.set_signal("desk/run", False)], transition=S.signal("arm/home"))

    # -- the arm -----------------------------------------------------------------------------------
    sq = scene.sequence("arm")
    idle = taught["pick/over"]

    def go(steps, name: str, q: list, points, *, first=(), extra: dict | None = None) -> list:
        points = points if isinstance(points[0], list) else [points]
        for i, p in enumerate(points):
            last = i == len(points) - 1
            target = dict(zip(joints, p))
            if extra and i == 0:
                target.update(extra)
            steps.step(name if len(points) == 1 else f"{name} {i + 1}/{len(points)}",
                       actions=[*(first if i == 0 else ()),
                                S.ramp(target, seconds(scene, q, p, settle=last), robot=ROBOT, check=True)])
            q = p
        return q

    def hop(steps, name: str, q: list, frm: str, to: str, *, first=(), extra: dict | None = None, onto: str = "over") -> list:
        """From over `frm` to over `to`, drawn in and round."""
        return go(steps, name, q, [taught[f"{frm}/tuck"], taught[f"{to}/tuck"], taught[f"{to}/{onto}"]], first=first,
                  extra=extra)

    def take(steps, name: str, words=()) -> None:
        """The jaws close, and only then is the part the hand's."""
        steps.step(name, actions=[S.ramp({GRIP_JOINT: gear.GRIP}, GRIP_S, robot=ROBOT)])
        steps.step(f"{name}: held", actions=[S.set_signal("hand/hold"), *words], transition=S.immediately())

    def let_go(steps, name: str, words=(), to: float = gear.OPEN) -> None:
        steps.step(name, actions=[S.set_signal("hand/hold", False), *words, S.ramp({GRIP_JOINT: to}, GRIP_S, robot=ROBOT)])

    def log(result: int, slot: int = 0, serial: bool = False) -> list:
        return [S.set_word("log.shot", W("trk.hand")), S.set_word("log.pa", W("trk.pa")),
                S.set_word("log.fixture", W("trk.from")), S.set_word("log.serial", W("serial.last") if serial else 0),
                S.set_word("log.result", result), S.set_word("log.slot", slot)]

    def pick(steps, tag: str) -> list:
        q = go(steps, f"{tag}: onto the part", idle, taught["pick/down"], first=(S.set_signal("arm/home", False),))
        take(steps, f"{tag}: grip the part", words=[S.set_word("trk.hand", W("in/tracking.id"))])
        return go(steps, f"{tag}: lift it off the belt", q, taught["pick/up"])

    def load(steps, tag: str, x: str, q: list, frm: str) -> list:
        n = f"leak_{x}"
        q = hop(steps, f"{tag}: to fixture {x}", q, frm, n, first=(S.set_signal(f"arm/in_{x}"),))
        q = go(steps, f"{tag}: onto the seal of {x}", q, taught[f"{n}/down"])
        let_go(steps, f"{tag}: let go on {x}", words=[S.set_word(f"trk.{x}", W("trk.hand"))])
        q = go(steps, f"{tag}: up off {x}", q, taught[f"{n}/up"])
        steps.step(f"{tag}: {x} is loaded", actions=[S.set_signal(f"arm/in_{x}", False), S.set_signal(f"{n}/loaded")],
                   transition=S.immediately())
        return q

    def unload(steps, tag: str, y: str, q: list, frm: str) -> list:
        n = f"leak_{y}"
        q = hop(steps, f"{tag}: to fixture {y}", q, frm, n,
                first=(S.set_signal(f"arm/in_{y}"), S.set_signal("arm/home", False)))
        q = go(steps, f"{tag}: onto the part on {y}", q, taught[f"{n}/down"])
        take(steps, f"{tag}: grip the part on {y}",
             words=[S.set_word("trk.hand", W(f"trk.{y}")), S.set_word("trk.pa", W(f"{n}.pa")),
                    S.set_word("trk.from", "ab".index(y) + 1)])
        return go(steps, f"{tag}: lift it off {y}", q, taught[f"{n}/up"])

    def out(steps, tag: str, q: list, frm: str, result: int, first=()) -> None:
        """A part that failed: onto the belt out, seen there, sent off, written down."""
        q = hop(steps, f"{tag}: to the belt out", q, frm, "reject", first=first)
        q = go(steps, f"{tag}: onto the belt out", q, taught["reject/down"])
        let_go(steps, f"{tag}: let it go", words=log(result))
        q = go(steps, f"{tag}: up off the belt out", q, taught["reject/up"])
        steps.step(f"{tag}: seen on the belt out", transition=S.signal("out/seen"))
        steps.step(f"{tag}: send it out", actions=[S.set_signal("log/strobe"), S.set_signal("out/placed")],
                   transition=S.signal("out/seen", False))
        steps.step(f"{tag}: written down",
                   actions=[S.set_signal("log/strobe", False), S.set_signal("out/placed", False),
                            S.set_word("count.rejected", W("count.rejected") + 1),
                            S.set_word("count.out", W("count.out") + 1)], transition=S.immediately())
        hop(steps, f"{tag}: back to the belt", q, "reject", "pick")

    def route(steps, tag: str, y: str, q: list) -> None:
        """What the leak test said decides where the part in the hand goes."""
        n = f"leak_{y}"
        freed = (S.set_signal(f"arm/in_{y}", False), S.set_signal(f"{n}/loaded", False))
        judged = steps.select(f"{tag}: what the tester said")
        out(judged.when(S.signal(f"{n}/ng")), f"{tag} leaking", q, n, LEAK, first=freed)
        good = judged.when(S.otherwise())
        q = hop(good, f"{tag}: over the camera", q, n, "eye", first=freed, onto="on")
        good.step(f"{tag}: look", actions=[S.set_signal("eye/trigger")],
                  transition=S.any_of(S.signal("eye/ok"), S.signal("eye/ng")))
        looked = good.select(f"{tag}: what the camera said")
        out(looked.when(S.signal("eye/ng")), f"{tag} unseen", q, "eye", LOOK, first=(S.set_signal("eye/trigger", False),))
        fine = looked.when(S.otherwise())
        q = hop(fine, f"{tag}: to the marker", q, "eye", "mark",
                first=(S.set_signal("eye/trigger", False), S.set_signal("arm/in_mark")))
        q = go(fine, f"{tag}: into the nest", q, taught["mark/down"])
        let_go(fine, f"{tag}: let go in the nest", words=[S.set_word("serial.last", W("serial.last") + 1)])
        q = go(fine, f"{tag}: up out of the housing", q, taught["mark/up"])
        fine.step(f"{tag}: mark it", actions=[S.set_signal("arm/in_mark", False), S.set_signal("mark/loaded")],
                  transition=S.signal("mark/done"))
        q = go(fine, f"{tag}: back into the nest", q, taught["mark/down"], first=(S.set_signal("arm/in_mark"),))
        take(fine, f"{tag}: grip the marked part")
        q = go(fine, f"{tag}: lift the marked part", q, taught["mark/up"])
        if line is not None:
            # All seats taken: this part is the first on the pallet the line has stood there since.
            pallet = fine.select(f"{tag}: the pallet")
            pallet.when(W("count.packed") >= len(cell.slots)).step(
                f"{tag}: a fresh pallet: count from one",
                actions=[S.set_word("count.packed", 0), S.set_word("pallet.used", W("pallet.used") + 1),
                         S.set_signal("ship/full", False)], transition=S.immediately())
            pallet.when(S.otherwise()).step(f"{tag}: the pallet as it stands", transition=S.immediately())
        seat = fine.select(f"{tag}: the next seat")
        for j in range(len(cell.slots)):
            to = seat.when(W("count.packed") == j)
            at = hop(to, f"{tag}: to seat {j + 1}", q, "mark", f"slot_{j}",
                     first=(S.set_signal("arm/in_mark", False), S.set_signal("mark/loaded", False)))
            at = go(to, f"{tag}: into the bin, seat {j + 1}", at, taught[f"slot_{j}/down"])
            let_go(to, f"{tag}: set down on seat {j + 1}", words=log(OK, j + 1, serial=True), to=gear.RELEASE)
            at = go(to, f"{tag}: up out of the bin, seat {j + 1}", at, taught[f"slot_{j}/up"])
            to.step(f"{tag}: seat {j + 1} written down", actions=[S.set_signal("log/strobe")], transition=S.immediately())
            hop(to, f"{tag}: back to the belt from seat {j + 1}", at, f"slot_{j}", "pick",
                first=(S.set_signal("log/strobe", False), S.set_word("count.packed", W("count.packed") + 1),
                       S.set_word("count.out", W("count.out") + 1)), extra={GRIP_JOINT: gear.OPEN})
            if line is not None and j + 1 == len(cell.slots):
                to.step(f"{tag}: the pallet is full", actions=[S.set_signal("ship/full")], transition=S.immediately())

    # A fixture is free when it says so and its seat's switch sees no part:
    # the arm sets nothing down on a seat that reports one.
    part = S.signal("in/ready")
    free = {x: S.all_of(S.signal(f"leak_{x}/free"), S.signal(f"leak_{x}/seated", False)) for x in "ab"}
    done = {x: S.signal(f"leak_{x}/done") for x in "ab"}
    if line is not None:
        # On a line a tested part comes out only when there is a seat for it:
        # one left on the pallet, or the pallet the line has stood there since.
        seat_free = S.any_of(W("count.packed") < len(cell.slots), W(line.pallets) > W("pallet.used"))
        done = {x: S.all_of(done[x], seat_free) for x in "ab"}
    any_done = S.any_of(done["a"], done["b"])
    sq.step("ready", actions=[S.set_signal("arm/home")],
            transition=S.all_of(S.signal("desk/run"), S.signal("guard/closed"), S.signal("pallet_gate", False),
                                S.any_of(S.all_of(part, S.any_of(free["a"], free["b"], any_done)),
                                         S.all_of(S.elapsed(DRAIN_S), any_done))))
    job = sq.select("what to do")
    for x, y in (("a", "b"), ("b", "a")):
        # The usual round: the part on the belt into the free fixture, the tested one out of the other.
        both = job.when(S.all_of(part, free[x], done[y]))
        q = load(both, f"in {x}, out {y}", x, pick(both, f"in {x}, out {y}"), "pick")
        route(both, f"in {x}, out {y}", y, unload(both, f"in {x}, out {y}", y, q, f"leak_{x}"))
    for x in ("a", "b"):
        only = job.when(S.all_of(part, free[x]))
        q = load(only, f"in {x}", x, pick(only, f"in {x}"), "pick")
        hop(only, f"in {x}: back to the belt", q, f"leak_{x}", "pick")
    for y in ("a", "b"):
        only = job.when(done[y])
        route(only, f"out {y}", y, unload(only, f"out {y}", y, idle, "pick"))
    sq.gates(cycle=True)

    cell.programs = ["arm", "leak_a", "leak_b", "tester_a", "tester_b", "air", "mark", "laser", "eye", "infeed", "reject",
                     *(("upstream",) if line is None else ()), "shift"]
    scenarios(cell)


def bake(cell: Cell, max_duration: float = 900.0, scenario: str | None = None):
    return cell.scene.simulate_sequences(cell.programs, max_duration=max_duration, scenario=scenario)


# ------------------------------------------------------------- what happened
def history(cell: Cell, tl) -> list[dict]:
    """Every part that left the cell, in the order it left, as the cell's
    own control wrote it down: the shot that cast it, what the tester
    measured, what was marked on it and where it went."""
    rows = []
    for t in tl.signal("log/strobe").rising_edges():
        at = t + 2 * SCAN
        result, pa = int(tl.word("log.result").value_at(at)), tl.word("log.pa").value_at(at)
        serial, slot = int(tl.word("log.serial").value_at(at)), int(tl.word("log.slot").value_at(at))
        rows.append({"t": t, "shot": int(tl.word("log.shot").value_at(at)), "pa": pa, "ml_min": ml_min(pa),
                     "fixture": "AB"[int(tl.word("log.fixture").value_at(at)) - 1],
                     "result": {OK: "OK", LEAK: "NG leak", LOOK: "NG appearance"}.get(result, "?"),
                     "serial": f"CC320-{serial:04d}" if serial else "", "bin": cell.slots[slot - 1] if slot else "",
                     "seat": slot})
    return rows


def whereabouts(cell: Cell, tl) -> dict:
    """Where each casting really is when the run ends: in which bin, on
    the belt out, or still in the cell."""
    scene = cell.scene
    lo, hi = scene.obstacle_bounds("out_belt/belt")
    bins = {name: scene.obstacle_bounds(f"{name}/floor") for name in dict.fromkeys(cell.slots)}
    out = {}
    for name in cell.parts:
        (x, y, z), _ = tl.object_pose(name, tl.duration)
        where = "in the cell" if z > 0 else "not come"
        if lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1] and z > 0:
            where = "belt out"
        for bin_, (blo, bhi) in bins.items():
            if blo[0] <= x <= bhi[0] and blo[1] <= y <= bhi[1] and 0 < z < 0.6:
                where = bin_
        out[name] = where
    return out


def takt(tl) -> float:
    """From one part leaving the cell to the next, while parts keep coming
    — the middle one of the gaps: the last part of a run waits to be
    emptied out."""
    edges = tl.signal("log/strobe").rising_edges()
    gaps = sorted(b - a for a, b in zip(edges, edges[1:]))
    return gaps[len(gaps) // 2] if gaps else float("nan")


def busy(tl) -> float:
    """The arm's own work on a part: from leaving its place at the belt to being back at it."""
    spans = tl.signal("arm/home").high_spans()
    away = [b - a for (_, a), (b, _) in zip(spans, spans[1:])]
    return max(away) if away else float("nan")


def test_seconds(tl, tag: str = "a") -> float:
    """A fixture's cycle: from the arm out of it to the part ready to be taken."""
    loaded, done = tl.signal(f"leak_{tag}/loaded").rising_edges(), tl.signal(f"leak_{tag}/done").rising_edges()
    return done[0] - loaded[0] if loaded and done else float("nan")


# ----------------------------------------------------------------- documents
def leak_sheet(cell: Cell, tl=None) -> str:
    """The leak test as it is set up: the tester's settings, where the
    numbers come from, and — with a bake — what it measured."""
    inside = work_volume_ml() - TUBE_ML + gear.FILLER[0] * gear.FILLER[1] * gear.FILLER[2] * 1e6
    filler = gear.FILLER[0] * gear.FILLER[1] * gear.FILLER[2] * 1e6
    total = sum(TIMERS.values())
    lines = [
        "# Leak test — CC-320 converter case", "",
        f"Tester: {TESTER['manufacturer']} {TESTER['model']}, differential pressure, {TESTER['range']} regulator "
        f"({cell.fixtures['a']['figures']['range_kpa'][0]:.0f} to {cell.fixtures['a']['figures']['range_kpa'][1]:.0f} kPa), "
        "one for each of the two fixtures. "
        "The part stands on its machined sealing face on a seal plate; a seal head comes over it and down — four "
        "pushers on the mounting pads, two plugs in the ports — and the part is filled from inside the plate.", "",
        "| setting | value | from |", "|---|---|---|",
        f"| test pressure | {TEST_KPA:.0f} kPa | the housing's specification (a design value of this example) |",
        f"| limit | {LIMIT_ML:.1f} mL/min | the housing's specification (a design value of this example) |",
        f"| limit, as the tester reads it | {limit_pa():.1f} Pa over {TIMERS['DET']:.1f} s | "
        "dP = Q / Ve x T / 60 x 1.013e5 |",
        *(f"| {stage} | {value:.1f} s | {what} |" for (stage, value), what in zip(TIMERS.items(), (
            "pressurization", "equalization: the source shut off, the part and the master joined",
            "stabilization: the two parted (CHG : BAL1 : BAL2 = 5 : 5 : 1)",
            "detection: the reading inside 10–100 Pa at the limit", "air blow"))),
        f"| the stages together | {total:.1f} s | |",
        f"| the part's inside | {inside:.0f} mL | the drawing: {case.LENGTH - 2 * (case.FLANGE_W + case.WALL):.1f} x "
        f"{case.WIDTH - 2 * (case.FLANGE_W + case.WALL):.1f} x {case.body_depth() - case.FLOOR:.1f} mm |",
        f"| filler block | -{filler:.0f} mL | {gear.FILLER[0] * 1e3:.0f} x {gear.FILLER[1] * 1e3:.0f} x "
        f"{gear.FILLER[2] * 1e3:.0f} mm, standing in the part |",
        f"| the fixture's passages | +{TUBE_ML:.0f} mL | a design value |",
        f"| equivalent internal volume Ve | {equivalent_volume_ml():.0f} mL | "
        "Ve = Vw + Vt + {Ks (1 + Vw / Vm) + Kw} (101.3 + P): Vt 9 mL, Ks 0.01 mL/kPa, a master of the work's volume |",
        f"| seal head | {gear.press_force_n():.0f} N | a {gear.PRESS_BORE * 1e3:.0f} mm cylinder at {gear.AIR_MPA} MPa |",
        f"| lift under test | {gear.lift_force_n(TEST_KPA):.0f} N | {TEST_KPA:.0f} kPa over the "
        f"{gear.SEALED[0] * 1e3:.0f} x {gear.SEALED[1] * 1e3:.0f} mm the seal encloses |",
        f"| held down | {hold_down(TEST_KPA):.2f} times over | at least 1.2 |",
    ]
    if tl is not None:
        rows = history(cell, tl)
        lines += ["", "## As it ran", "",
                  f"A fixture's cycle, from the arm out of it to the part ready to be taken: {test_seconds(tl):.1f} s "
                  f"(the head over and down {gear.SLIDE_S + gear.PRESS_S:.1f} s, the stages {total:.1f} s, up and back "
                  f"{gear.SLIDE_S + gear.PRESS_S:.1f} s).", "",
                  "| shot | fixture | reading (Pa) | leak (mL/min) | of the limit | result |", "|---|---|---|---|---|---|"]
        lines += [f"| {row['shot']} | {row['fixture']} | {row['pa']:.1f} | {row['ml_min']:.2f} | "
                  f"{row['pa'] / limit_pa() * 100:.0f} % | {'NG' if row['result'] == 'NG leak' else 'OK'} |" for row in rows]
    return "\n".join(lines) + "\n"


def history_sheet(cell: Cell, tl, fmt: str = "md") -> str:
    """Every part that left the cell: the shot that cast it, the number
    marked on it, what was measured, and where it is."""
    rows = history(cell, tl)
    table = [[str(i + 1), f"{row['t']:.1f}", str(row["shot"]), row["fixture"], f"{row['pa']:.1f}", f"{row['ml_min']:.2f}",
              "NG" if row["result"] == "NG leak" else "OK",
              "—" if row["result"] == "NG leak" else "NG" if row["result"] == "NG appearance" else "OK",
              row["serial"] or "—", row["bin"] or "belt out", str(row["seat"]) if row["seat"] else "—"]
             for i, row in enumerate(rows)]
    names = ["#", "left at (s)", "shot", "fixture", "reading (Pa)", "leak (mL/min)", "leak test", "appearance",
             "marked", "container", "seat"]
    if fmt == "csv":
        return "\n".join(",".join(cells) for cells in [names, *table]) + "\n"
    packed = [row for row in rows if row["result"] == "OK"]
    lines = ["# Part history — CC-320 converter case", "",
             "What the cell's control wrote down as each part left it. The shot number comes with the part from the "
             "cells before; the number marked on it is given here, to a part that has passed the leak test and the "
             "camera, as it is marked.", "",
             f"{len(rows)} parts left: {len(packed)} packed, {len(rows) - len(packed)} out on the belt for what failed.", "",
             "| " + " | ".join(names) + " |", "|" + "---|" * len(names)]
    lines += ["| " + " | ".join(cells) + " |" for cells in table]
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------- hand-over
GATE_S = 120.0                   # an interlock's row: three parts' worth at its gate
BLIND_S = 150.0


def scenarios(cell: Cell) -> None:
    """What the cell is tested for, each as the difference from the cell as it stands."""
    scene = cell.scene
    scene.add_scenario("pore", signals={"defect/pore": True})
    scene.add_scenario("blind", faults=[bt.io.stuck("eye/sees", False)])
    scene.add_scenario("unseen", signals={"defect/pore": True}, faults=[bt.io.stuck("out/seen", False)])


def fat_cases(cell: Cell, horizon: float) -> list:
    """The cell's acceptance test: the run as it should go; a porous
    casting; the camera seeing nothing; a failed part not seen on the
    belt out — and a row for every row of the fixtures', the marking
    station's and the marker's interlock tables."""
    scene, V = cell.scene, bt.vc
    porous = cell.parts[PORE["part"]]

    def all_packed(tl, t0, t1):
        rows, where = history(cell, tl), whereabouts(cell, tl)
        ok = (len(rows) == len(cell.parts) and all(row["result"] == "OK" for row in rows)
              and all(where[name] == row["bin"] for name, row in zip(cell.parts, rows)))
        return ok, f"{sum(row['result'] == 'OK' for row in rows)} of {len(cell.parts)} packed, each in the bin its row names"

    def in_takt(tl, t0, t1):
        return takt(tl) <= 43.0, f"a part every {takt(tl):.1f} s, the arm {busy(tl):.1f} s at the most on one"

    def kept_off(tl, t0, t1):
        rows, where = history(cell, tl), whereabouts(cell, tl)
        row = next((row for row in rows if row["shot"] == cell.shots[porous]), None)
        ok = (where[porous] == "belt out" and row is not None and row["result"] == "NG leak" and not row["serial"]
              and sum(place.startswith("bin_") for place in where.values()) == len(cell.parts) - 1)
        return ok, (f"shot {cell.shots[porous]}: {row['ml_min']:.2f} mL/min, {row['result']}, {where[porous]}; "
                    f"{sum(place.startswith('bin_') for place in where.values())} packed") if row else "not written down"

    def numbered(tl, t0, t1):
        marked = [row["serial"] for row in history(cell, tl) if row["serial"]]
        want = [f"CC320-{k + 1:04d}" for k in range(len(marked))]
        return marked == want, f"marked {marked[0]} to {marked[-1]}, none left out" if marked else "nothing marked"

    def none_packed(tl, t0, t1):
        where = whereabouts(cell, tl)
        packed = [name for name, place in where.items() if place.startswith("bin_")]
        out = [name for name, place in where.items() if place == "belt out"]
        return not packed and bool(out), f"{len(packed)} packed, {len(out)} out on the belt for what failed"

    def not_passed_on(tl, t0, t1):
        where = whereabouts(cell, tl)
        return where[porous] == "belt out" and int(tl.word("count.out").final_value()) == PORE["part"], \
            f"the porous part {where[porous]}, {int(tl.word('count.out').final_value())} parts written down before it"

    gates = [gate for program in ("leak_a", "leak_b", "mark", "laser")
             for gate in V.interlock_tests(scene, program, sequences=cell.programs)]
    for gate in gates:
        gate.for_ = GATE_S
    return [
        V.TestCase("the run: every part tested, marked and packed",
                   expect=[V.cycle_within(horizon, program="shift"), V.check(all_packed, "every part in a bin"),
                           V.check(numbered, "the numbers marked run on without a gap"),
                           V.check(in_takt, "a part every 43 s or sooner")]),
        V.TestCase("a porous casting", scenario="pore",
                   expect=[V.cycle_within(horizon, program="shift"),
                           V.check(kept_off, "the porous part out on the belt, not on the pallet"),
                           V.check(numbered, "the numbers marked run on without a gap")],
                   notes="the third casting leaks 5.5 mL/min: the tester fails it, the arm sets it on the belt out"),
        V.TestCase("the camera sees nothing", scenario="blind", for_=BLIND_S,
                   expect=[V.check(none_packed, "nothing packed unseen")],
                   notes="no part in its view when it is asked: it says NG, and the part goes out"),
        V.TestCase("a failed part is not seen on the belt out", scenario="unseen", for_=GATE_S + 60.0,
                   expect=[V.stalls("arm"), V.check(not_passed_on, "the cell stands with the part where it was set")],
                   notes="the arm waits for the sensor before the part is sent out and written down"),
        *gates,
    ]


def deliver(cell: Cell, tl, out: Path, *, fat: bool = True):
    """The cell's documents, written into `out` from the one source: the
    leak test's sheet and the part history as the run wrote it, the
    interlock tables, the handshake as it was baked, the bill, the I/O
    list, the drawing, the project — and the acceptance test with the
    report that binds them. Returns the files and the FAT."""
    out.mkdir(parents=True, exist_ok=True)
    scene = cell.scene
    files: list[Path] = []

    def write(name: str, fn) -> Path:
        path = out / name
        fn(path)
        files.append(path)
        return path

    write("inspection_leak_test.md", lambda p: p.write_text(leak_sheet(cell, tl)))
    write("inspection_history.md", lambda p: p.write_text(history_sheet(cell, tl)))
    write("inspection_history.csv", lambda p: p.write_text(history_sheet(cell, tl, "csv")))
    write("inspection_interlocks.md",
          lambda p: scene.export_interlocks(p, ["leak_a", "leak_b", "tester_a", "tester_b", "mark", "laser", "eye",
                                                "infeed", "reject"]))
    write("inspection_handshake.md", tl.export_handshake_spec)
    write("inspection_bom.md", scene.export_bom)
    write("inspection_bom.csv", scene.export_bom)
    write("inspection_io.csv", scene.export_io_list)
    write("inspection_layout.svg", lambda p: scene.export_layout(p, scale=80, title="Converter case inspection and packing cell"))
    write("inspection.botrail", scene.save_project)
    sheet = None
    if fat:
        horizon = round(tl.duration + 30.0, 1)
        sheet = bt.vc.run_fat(scene, fat_cases(cell, horizon), cell.programs, horizon=horizon,
                              title="Converter case inspection and packing cell FAT")
        write("inspection_fat.md", sheet.save)
        report = scene.cell_report({"baseline": tl}, deliverables=files, title="Converter case inspection and packing cell",
                                   sections=[sheet.section()])
        report.save(out / "inspection_report.md")
        files.append(out / "inspection_report.md")
    return files, sheet


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", nargs="?", default=str(HERE / "inspection_cell.usdc"))
    parser.add_argument("--catalog-root", default=None,
                        help="a local catalog build to read the arm, the leak testers and the cell's articles from, "
                             "instead of the published catalog")
    parser.add_argument("--scenario", choices=sorted(SCENARIOS), default=None,
                        help="bake the cell with: " + "; ".join(f"{k} — {v}" for k, v in SCENARIOS.items()))
    parser.add_argument("--no-fat", action="store_true", help="leave the acceptance test out of the documents")
    parser.add_argument("--studio", action="store_true")
    args = parser.parse_args()

    cell = build(catalog_root=args.catalog_root)
    teach(cell)
    program(cell)
    scene = cell.scene
    print(f"leak test: {TEST_KPA:.0f} kPa, {LIMIT_ML:.1f} mL/min = {limit_pa():.1f} Pa over {TIMERS['DET']:.0f} s "
          f"(Ve {equivalent_volume_ml():.0f} mL); the seal head holds {hold_down(TEST_KPA):.2f} times the lift")
    if args.scenario:
        print(f"scenario {args.scenario}: {SCENARIOS[args.scenario]}")
    tl = bake(cell, scenario=args.scenario)
    rows, where = history(cell, tl), whereabouts(cell, tl)
    packed = sum(place.startswith("bin_") for place in where.values())
    print(f"baked {tl.duration:.1f} s: {len(rows)} parts left the cell, {packed} packed, "
          f"{sum(place == 'belt out' for place in where.values())} out on the belt for what failed")
    print(f"  a part every {takt(tl):.1f} s; the arm {busy(tl):.1f} s at the most on one, "
          f"{tl.utilization(ROBOT) * 100:.0f} % of the run moving; a fixture's cycle {test_seconds(tl):.1f} s")
    for row in rows:
        print(f"  shot {row['shot']}  fixture {row['fixture']}  {row['pa']:5.1f} Pa  {row['ml_min']:4.2f} mL/min  "
              f"{row['result']:13s}  {row['serial'] or '—':10s}  {row['bin'] or 'belt out'}")
    clearance = tl.min_clearance(dt=0.05)
    pair = f" ({clearance.pair[0]} x {clearance.pair[1]})" if clearance.pair else ""
    print(f"min clearance over the run: {float(clearance) * 1e3:.1f} mm at {clearance.t:.2f}s{pair}")

    out_dir = Path(args.out).with_name("inspection_cell_deliverables")
    files, sheet = deliver(cell, tl, out_dir, fat=not args.no_fat)
    print(f"wrote {len(files)} documents to {out_dir}/")
    if sheet is not None:
        print(f"FAT: {'ok' if sheet.ok else 'FAILED'}")
    warnings = tl.export_usd(args.out, fps=30)
    print(f"wrote {args.out}" + (f" ({warnings})" if warnings else ""))
    if args.studio:
        scene.show_timeline(tl)
        bt.studio(scene)


if __name__ == "__main__":
    main()

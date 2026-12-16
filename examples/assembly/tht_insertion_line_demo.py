"""Four dual-arm robots in a row: the through-hole connector line.

Panels of nine single-board computers ride an edge conveyor past four
stations of `tht_insertion_demo.py`, a station an index. Between them the
robots set every tall connector a reflow oven cannot place: 45 a panel —
the small header for power over the network cable, the network jack, the
two USB stacks and the 40-pin header of each board. The scene follows a
published factory tour of such a line; who sets what, and when, is this
example's own.

    line        the conveyor: index every panel one station on, wait for
                the stations
    st1 .. st4  a station: done when both its arms are, and the arbiter
                between them
    st1_left, st1_right, ..   an arm: its connectors, tray to board

What goes in where is one table (`ORDER`, `HEADERS`), and three things read
it off.

The order. A gripper's fingers need room beside the connector they hold,
and what already stands in the board takes it: the small header cannot go
in once the network jack or the 40-pin header stands next to it, the
network jack — held by its sides — not once a USB stack does. `--order`
measures that with the gripper at every seat; a table that breaks it is
refused when the station is taught, by the finger and the connector that
meet.

The takt. Every panel moves one station on together, so a panel leaves the
line every index plus the slowest station's work. `--sweep` bakes the line
for a table at a time (`SWEEP`) — the nine 40-pin headers shared out
between stations 2 to 4 one way and another, or left to the operator at
the end of the line, as the plant leaves some — and tables the takt each
gives. The times are the simulator's: the catalog's axis speeds and its
own default for acceleration, which a URDF does not state. Read the table
for what moves the takt rather than for the figure.

The acceptance test. The fits, the takt, and what the line does when a tray
is empty, a panel does not come or an arm is reported over the line: rows
of the FAT sheet, written with the bill, the layout, the I/O list and the
interlock tables into `tht_insertion_line_deliverables/`.

The recording is one takt of the line in steady state: it begins with every
station's work on its panel just done, and ends there a panel later.

What stands round the robots — the conveyor's cover with a touch panel and
an emergency stop a station, the portal with its lights and monitors, the
operator at the end, the machine the panels go on to — is drawn after the
tour in `_tht_line_scenery.py`. The cover and the portal are in collision
and the line is taught with them there; the rest is a picture.

Run with:  python examples/assembly/tht_insertion_line_demo.py [out.usdc] [--studio]
                 [--headers 3,3,3] [--order] [--sweep] [--no-fat]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import _sbc_board as board
import _tht_line_scenery as scenery
import botrail as bt
import tht_insertion_demo as cell

S = bt.seq
V = bt.vc
LEFT, RIGHT, ARMS = cell.LEFT, cell.RIGHT, cell.ARMS
Job, Station = cell.Job, cell.Station

SPACING = 1.200               # station to station along the line: one index of the conveyor
SETTLE = 0.25                 # an arm back into its standing-by posture at the end of a takt (s)
#: The plant's published rate: a board every 3.14 s, from however many lines it has.
RATE = 3.14
ESTOP = "schneider-electric/harmony/xalk178f"
BUILT = "(built for the line)"

#: The connector each station sets into all nine boards, first station first.
ORDER = ("poe", "rj45", "usb3", "usb2")
#: The 40-pin headers go in anywhere after the first station: how many of the
#: nine each of stations 2, 3 and 4 takes. What the three leave is the
#: operator's, at the end of the line.
HEADERS = (3, 3, 3)

VIEW = ((3.6, -1.6, 2.3), (0.25, 1.55, cell.MOUNT + 0.05))


@dataclass
class Line:
    scene: bt.Scene
    robot: bt.Robot
    stations: list[Station]
    panels: list[str] = field(default_factory=list)                 # first the one waiting to come in
    boards: list[str] = field(default_factory=list)                 # the boards drawn on them, nine a panel
    fitted: list[str] = field(default_factory=list)                 # the connectors standing in them as the takt begins
    estops: list[str] = field(default_factory=list)                 # a station's emergency stop, as a lane
    programs: list[str] = field(default_factory=list)


# ----------------------------------------------------------------------- plan
def share(jobs: list[Job]) -> dict[str, list[Job]]:
    """A station's jobs between its two arms. The boards at an end of the
    panel are the arm's on that side; the columns between go to whichever
    arm has less to do. Each arm then works a kind at a time — one change of
    its fingers' width — and its own end of the panel first."""
    own = {LEFT: board.PANEL["columns"] - 1, RIGHT: 0}
    out: dict[str, list[Job]] = {LEFT: [], RIGHT: []}
    for arm in ARMS:
        out[arm] = [job for job in jobs if job.column == own[arm]]
    for job in jobs:
        if job.column not in own.values():
            out[min(ARMS, key=lambda arm: len(out[arm]))].append(job)
    kinds = list(dict.fromkeys(job.kind for job in jobs))
    for arm in ARMS:
        out[arm].sort(key=lambda job: (kinds.index(job.kind), abs(job.column - own[arm]), job.row))
    return out


def plan(order=ORDER, headers=HEADERS) -> list[list[Job]]:
    """What each station sets: its own kind into every board, and its share
    of the 40-pin headers — the boards counted off row by row, so a share
    lies across the panel: some at each arm's end, some between."""
    boards = sorted(board.boards(), key=lambda b: (b[1], b[0]))
    if len(headers) != len(order) - 1 or sum(headers) > len(boards) or min(headers) < 0:
        raise ValueError(f"headers: one count a station after the first, {len(boards)} at most between them — got {headers}")
    stations = [[Job(kind, column, row) for column, row in board.boards()] for kind in order]
    taken = 0
    for jobs, count in zip(stations[1:], headers):
        jobs += [Job("header", column, row) for column, row in boards[taken:taken + count]]
        taken += count
    return stations


# ---------------------------------------------------------------------- build
def equip(scene: bt.Scene, st: Station, cover: scenery.Cover, primary: str) -> str:
    """What a station has besides its robot: a sensor an arm that says its
    tray holds something, a touch panel and an emergency stop on the
    conveyor's cover, a signal tower on the portal that calls the operator —
    and what the things built for the line are, for the bill. Returns the
    emergency stop's lane."""
    for arm in ARMS:
        scene.set_part(st.name(f"bin/{arm}"), manufacturer=BUILT, model="reject bin", category="fixture.bin")
        if not st.parts[arm]:
            continue
        for kind, tray in st.trays[arm].items():
            scene.set_part(tray, manufacturer=BUILT, model=f"matrix tray, {board.CONNECTORS[kind].name}, "
                           f"{board.TRAYS[kind].count[0]} x {board.TRAYS[kind].count[1]}", category="fixture.tray")
        # Stocked: the place of the arm's first tray that is emptied last still holds a connector.
        scene.add_zone_sensor(st.name(f"{arm}/stocked"), position=st.last[arm], size=(0.006, 0.006, 0.006),
                              watch=[*st.parts[arm], *st.stock[arm]])
        scene.set_part(st.name(f"{arm}/stocked"), kind="sensor", model="tray stocked", category="sensor.photoelectric")
        scene.set_part(st.name(f"{arm}/in_line"), kind="sensor", model="arm low over the line (a zone of the robot's "
                       "controller, no hardware)", category="sensor.zone")
        scene.set_part(st.name(f"tray_stand/{arm}"), manufacturer=BUILT, model="tray stand", category="structure.stand")
    scene.set_part(st.name("bench"), manufacturer=BUILT, model="robot bench, 600 x 520 x 930", category="structure.stand")
    scene.define_signal(st.name("call"))
    scenery.desk(scene, cover, st.key, st.y, primary, SPACING, maker=BUILT)
    # The stop lies on the cover beside the touch panel, its face up the slope's way.
    stop = bt.parts.operator_panel(scene, st.name("stop"), cover.at(0.130, st.y + 0.300, 0.016), yaw=math.pi / 2,
                                   tilt=math.pi / 2 - scenery.SLOPE, size=(0.10, 0.10), buttons=("estop",), catalog=ESTOP,
                                   watch_robots=[])
    # The tower stands on the portal's rail at the aisle, where the whole line sees it.
    bt.parts.tower_lamp(scene, st.name("lamp"), (scenery.AISLE, st.y - 0.300, scenery.HEADROOM + 2 * scenery.PROFILE),
                        pole=0.060, tiers={"yellow": st.name("call"), "green": "line/work"},
                        model="signal tower, yellow and green")
    return stop.sensors[0]


def build(order=ORDER, headers=HEADERS) -> Line:
    """The line as a takt begins: a panel in front of every robot with that
    station's work — and every station's before it — standing in it, an
    empty panel waiting up the line, the arms standing by over their trays."""
    work = plan(order, headers)
    robot = cell.tooled_robot()
    rest = cell.posture(robot, {RIGHT: cell.REST, LEFT: cell.mirrored(cell.REST)}, {arm: 0.012 for arm in ARMS})
    stations = [Station(jobs=share(jobs), key=f"st{k + 1}", y=k * SPACING, robot=f"yumi{k + 1}", panel=f"panel/{k}")
                for k, jobs in enumerate(work)]
    scene = bt.Scene(robot, base_position=(0.0, 0.0, cell.MOUNT), name=stations[0].robot)
    for st in stations[1:]:
        scene.add_robot(robot, name=st.robot, base_position=(0.0, st.y, cell.MOUNT))
    line = Line(scene, robot, stations)
    for signal in ("line/work", "line/safe", "line/done"):
        scene.define_signal(signal)

    # -- the conveyor, and what stands round the line ---------------------------
    last = stations[-1].y
    start, end = -SPACING - 0.45, last + SPACING + 0.45
    between = [st.y - SPACING / 2 for st in stations] + [last + SPACING / 2]
    middle, _near, far = cell.conveyor(scene, start, end, legs=(start + 0.05, *between, end - 0.05))
    scene.set_part("conveyor", kind="device", manufacturer=BUILT, category="conveyor",
                   model=f"edge conveyor, {end - start:.1f} m, indexing {SPACING * 1e3:.0f} mm")
    cover = scenery.cover(scene, far + 0.028, start, end, maker=BUILT)
    scenery.portal(scene, between, [(st.y, kind) for st, kind in zip(stations, order)], maker=BUILT)
    scenery.operator(scene, last + SPACING)
    scenery.machine(scene, end + 0.20, middle)
    scenery.hall(scene, (-1.60, 2.40), (start - 0.60, end + 2.40))

    for st, kind in zip(stations, order):
        scene.set_joint_positions(rest, robot=st.robot)
        cell.build_station(scene, st)
        line.estops.append(equip(scene, st, cover, kind))
        scene.define_signal(st.name("done"))

    # -- the panels: one waiting up the line, one in front of every robot ------
    for j in range(len(stations) + 1):
        panel, *boards = cell.panel(scene, f"panel/{j}", (j - 1) * SPACING, boards=f"boards/{j}")
        line.panels.append(panel)
        line.boards += boards
        for jobs in work[:j]:
            for job in jobs:
                x, y, z = cell.on_panel(board.seat(job.kind, job.column, job.row), (j - 1) * SPACING)
                line.fitted.append(cell.connector(scene, f"fitted/{j}/{job.kind}_{job.column}{job.row}", job.kind,
                                                  (x, y, z + board.m(board.CONNECTORS[job.kind].height) / 2)))
    for st in stations:
        scene.set_part(cell.in_place(scene, st, line.panels), kind="sensor", model="panel in place, at the station's stop",
                       category="sensor.photoelectric")

    # -- what the acceptance test starts the line from --------------------------
    spent = stations[1]
    scene.add_scenario("tray_empty", obstacles={
        name: (-1.20, spent.y - 0.25 + 0.03 * k, 0.010) for k, name in enumerate((*spent.parts[LEFT], *spent.stock[LEFT]))})
    scene.add_scenario("no_panel", obstacles={
        name: (scene.obstacle_pose(name)[0][0], -3.0 * SPACING, 0.50) for name in (line.panels[0], *line.boards[:9])})
    return line


# ---------------------------------------------------------------------- teach
def teach(line: Line) -> None:
    """Every station taught against the panel it will work on: the one a
    station up the line now, with what stands in it."""
    scene = line.scene
    riders = {name: scene.obstacle_pose(name) for name in (*line.panels, *line.boards, *line.fitted)}
    for name, ((x, y, z), q) in riders.items():
        scene.set_obstacle_pose(name, (x, y + SPACING, z), q)
    for st in line.stations:
        cell.teach(scene, line.robot, st, loop=True)
    for name, pose in riders.items():
        scene.set_obstacle_pose(name, *pose)
    # Standing by: each arm over its own first tray, its fingers open for its first connector.
    names = line.robot.joint_names
    for st in line.stations:
        q = list(scene.joint_positions_of(st.robot))
        for arm in ARMS:
            if st.parts[arm]:
                for joint in line.robot.group(arm).joints:
                    q[names.index(joint)] = st.standby[arm][names.index(joint)]
                q[names.index(cell.finger(arm))] = st.opening(st.parts[arm][0], cell.FINGER_ROOM)
        scene.set_joint_positions(q, robot=st.robot)


# ------------------------------------------------------------------- programs
def programs(line: Line) -> list[str]:
    """The line's program, one a station and one an arm."""
    scene = line.scene
    names, names_of = ["line"], line.robot.joint_names
    for st in line.stations:
        waiting = []
        for arm in ARMS:
            sq = scene.sequence(st.program(arm))
            if st.parts[arm]:
                # Nothing to take, or a stop held in anywhere on the line: the arm stays where it is.
                stocked = S.signal(st.name(f"{arm}/stocked"))
                sq.step("ready", transition=S.all_of(stocked, S.signal("line/safe")))
                waiting.append(S.all_of(S.step_active(st.program(arm), "ready"), S.not_(stocked)))
                cell.set_connectors(sq, st, arm, ends=True, when=S.signal("line/work"))
                sq.step("home", actions=[S.motion(f"{st.program(arm)}_home")])
                # A line arrives at the pose, not the posture: the arm settles into the joints it was
                # taught standing by in, and the next takt begins as this one did.
                sq.step("settle", actions=[S.ramp({joint: st.standby[arm][names_of.index(joint)]
                                                   for joint in line.robot.group(arm).joints}, SETTLE, robot=st.robot, check=True)])
                first, last = (st.opening(st.parts[arm][k], cell.FINGER_ROOM) for k in (0, -1))
                if abs(first - last) > 1e-9:
                    sq.step("fingers_home", actions=[S.ramp({cell.finger(arm): first}, abs(first - last) / cell.FINGER_SPEED,
                                                            robot=st.robot)])
            sq.step("done", actions=[S.set_signal(st.name(f"{arm}/done"))])
            names.append(st.program(arm))
        sq = scene.sequence(st.key)
        sq.step("work", transition=S.all_of(*(S.signal(st.name(f"{arm}/done")) for arm in ARMS)))
        sq.step("done", actions=[S.set_signal(st.name("done"))])
        cell.arbiter(sq, st, ends=True)
        sq.rung(S.any_of(*waiting), comment="an arm waiting on an empty tray: the operator is called").coil(st.name("call"))
        names.append(st.key)

    # The conveyor moves only with no arm low over it; an arm carries only once every panel is in place.
    line_clear = [S.signal(st.name(f"{arm}/in_line"), False) for st in line.stations for arm in ARMS]
    sq = scene.sequence("line")
    sq.step("ready", transition=S.all_of(S.signal("line/safe"), *line_clear))
    sq.step("index", actions=[S.advance("conveyor", SPACING)],
            transition=S.all_of(S.device_done("conveyor"), *(S.signal(st.name("panel/in_place")) for st in line.stations)))
    sq.step("work", actions=[S.set_signal("line/work")],
            transition=S.all_of(*(S.signal(st.name("done")) for st in line.stations), *line_clear))
    sq.step("done", actions=[S.set_signal("line/work", False), S.set_signal("line/done")])
    sq.rung(S.all_of(*(S.signal(lane, False) for lane in line.estops)),
            comment="the emergency stops, in series").coil("line/safe")
    line.programs = names
    return names


# ----------------------------------------------------------------------- bake
def bake(order=ORDER, headers=HEADERS):
    line = build(order, headers)
    teach(line)
    timeline = line.scene.simulate_sequences(programs(line), max_duration=240.0)
    return line, timeline


def summary(line: Line, tl) -> dict:
    """The takt as the bake has it: the index, each station's work, who is
    slowest — and what the plant's rate would ask of this line."""
    index = tl.step_span("line/index")
    stations = []
    for st in line.stations:
        kinds: dict[str, int] = {}
        for arm in ARMS:
            for job in st.jobs[arm]:
                kinds[job.kind] = kinds.get(job.kind, 0) + 1
        stations.append({"station": st.key, "sets": kinds, **{arm: len(st.parts[arm]) for arm in ARMS},
                         "done_s": tl.step_span(f"{st.key}/done").start,
                         "moving": {arm: tl.utilization(st.robot, group=arm) for arm in ARMS}})
    slowest = max(stations, key=lambda row: row["done_s"])
    boards = len(board.boards())
    count = sum(row[arm] for row in stations for arm in ARMS)
    return {"takt_s": tl.duration, "index_s": index.end - index.start, "slowest": slowest["station"],
            "work_s": slowest["done_s"] - index.end, "set": count, "operator": boards * (len(line.stations) + 1) - count,
            "board_s": tl.duration / boards, "lines_for_rate": tl.duration / boards / RATE, "stations": stations}


# ---------------------------------------------------------------------- order
def blocks() -> dict[str, list[str]]:
    """Which connectors, once they stand in the board, leave the gripper no
    room to set each kind: `{kind: [the kinds that block it]}`. Measured
    with the gripper open at every seat of the panel, a kind at a time
    standing in every board — its own and the ones round it."""
    robot = cell.tooled_robot()
    scene = bt.Scene(robot, base_position=(0.0, 0.0, cell.MOUNT), name=cell.ROBOT)
    scene.add_box("bench", (0.60, 0.52, cell.MOUNT), (-0.125, 0.0, cell.MOUNT / 2))
    scene.allow_link_obstacle_contact("base_link", "bench", robot=cell.ROBOT)
    scene.add_box("panel", *cell.panel_box())
    rest = {RIGHT: cell.REST, LEFT: cell.mirrored(cell.REST)}
    out = {}
    for kind, connector in board.CONNECTORS.items():
        opening = board.m(connector.gripped) / 2 + cell.FINGER_ROOM
        seed = cell.posture(robot, {**rest, LEFT: cell.mirrored(cell.WORK)}, {arm: opening for arm in ARMS})
        out[kind] = []
        for other, standing in board.CONNECTORS.items():
            if other == kind:
                continue
            placed = []
            for column, row in board.boards():
                x, y, z = cell.on_panel(board.seat(other, column, row))
                sx, sy, sz = board.m(*standing.size)
                placed.append(f"standing/{column}{row}")
                scene.add_box(placed[-1], (sx, sy, sz), (x, y, z + sz / 2), quaternion=cell.QUARTER)
            for column, row in board.boards():
                x, y, z = cell.on_panel(board.seat(kind, column, row))
                scene.set_joint_positions(seed)
                found = scene.set_tcp_target((x, y, z + cell.GRIP_H), cell.q_mul(cell.zrot(cell.YAW[connector.grip][LEFT]), cell.DOWN),
                                             group=LEFT)
                if not found.converged:
                    raise RuntimeError(f"the seat of {kind} in board {(column, row)} is out of reach")
                if any(a[1] in placed or b[1] in placed for a, b in scene.check_collisions()):
                    out[kind].append(other)
                    break
            for name in placed:
                scene.remove_obstacle(name)
    return out


# ---------------------------------------------------------------------- sweep
def takt_of(order: str = "-".join(ORDER), headers: str = "-".join(str(n) for n in HEADERS)):
    """One point of the sweep: the line baked with this table."""
    return bake(tuple(order.split("-")), tuple(int(n) for n in headers.split("-")))[1]


def takt_metrics(tl) -> dict:
    done = {name.split("/")[0]: t0 for name, t0, _t1 in tl.step_spans if name.endswith("/done") and name.startswith("st")
            and "_" not in name.split("/")[0]}
    slowest = max(done, key=done.get)
    return {"set": sum(1 for name, _t0, _t1 in tl.step_spans if "/release_" in name), "takt_s": round(tl.duration, 2),
            "slowest": slowest, **{f"{key}_s": round(t, 2) for key, t in sorted(done.items())},
            "lines_for_rate": round(tl.duration / len(board.boards()) / RATE, 2)}


#: The tables the sweep bakes: the 40-pin headers shared out every which way — or left to the
#: operator — and two that put a station before the one its connector has to follow.
SWEEP = [
    {"order": "-".join(ORDER), "headers": headers}
    for headers in ("3-3-3", "9-0-0", "0-9-0", "0-0-9", "5-4-0", "0-4-5", "0-0-0")
] + [{"order": order, "headers": "3-3-3"} for order in ("rj45-poe-usb3-usb2", "poe-usb3-rj45-usb2")]


def sweep(workers: int = 0):
    return bt.sweep(takt_of, points=SWEEP, metrics=takt_metrics, max_duration=240.0,
                    workers=workers or min(4, os.cpu_count() or 1))


# ------------------------------------------------------------------------ FAT
def fat_cases(line: Line, horizon: float) -> list:
    """The acceptance test: the takt, and what the line does when a tray is
    empty, a panel does not come, a stop is held in — and one row a
    condition of the conveyor's own program, derived from the interlock table."""
    st2 = line.stations[1]
    low = [st.name(f"{arm}/in_line") for st in line.stations for arm in ARMS]

    def fitted(tl, t0, t1):
        rows = cell.fits(line.stations, tl)
        failed = [row["part"] for row in rows if any(v != "pass" for v in row["checks"].values())]
        return not failed, f"{len(rows) - len(failed)} of {len(rows)}" + (f"; out: {failed}" if failed else "")

    def a_station_on(tl, t0, t1):
        moved = [tl.object_pose(panel, t1)[0][1] - tl.object_pose(panel, t0)[0][1] for panel in line.panels]
        return all(abs(d - SPACING) < 1e-6 for d in moved), f"moved {min(moved) * 1e3:.1f} to {max(moved) * 1e3:.1f} mm"

    def nobody_low(tl, t0, t1):
        seen = [lane for lane in low if tl.signal(lane).high_spans()]
        return not seen, "no arm low over the line" if not seen else f"low over the line: {seen}"

    def others_set(tl, t0, t1):
        # The tray that is empty stops its own arm; what the other arm of the station sets still fits.
        rows = [cell.A.fit_report(tl, p, **board.FIT) for p in st2.placements[RIGHT]
                if any(name == f"{st2.program(RIGHT)}/{p.steps['release']}" for name, _a, _b in tl.step_spans)]
        return bool(rows) and all(v == "pass" for row in rows for v in row["checks"].values()), f"{len(rows)} set by the other arm, in their holes"

    gates = V.interlock_tests(line.scene, "line", sequences=line.programs)
    for gate in gates:
        gate.for_ = 12.0
    return [
        V.TestCase("the takt: every connector set, every panel a station on",
                   expect=[V.cycle_within(horizon, program="line"),
                           V.check(fitted, f"every connector within {board.FIT['tolerance_mm']} mm and {board.FIT['turn_deg']}° of its holes"),
                           V.check(a_station_on, f"every panel {SPACING * 1e3:.0f} mm on")]),
        V.TestCase("a tray is empty", scenario="tray_empty", for_=20.0,
                   expect=[V.rises(st2.name("call"), within=1.0), V.stalls(st2.program(LEFT), at="ready"),
                           V.never(V.step("line", "done")), V.check(others_set, "the other arm's connectors in their holes")],
                   notes=f"the left tray of {st2.key}: its arm waits where it stands and the tower calls the operator"),
        V.TestCase("no panel comes in", scenario="no_panel", for_=15.0,
                   expect=[V.stalls("line", at="index"), V.never("line/work"), V.check(nobody_low, "no arm low over the line")],
                   notes="the arms take their first connectors and wait with them at their gates"),
        V.TestCase("an emergency stop is held in", faults=[bt.io.stuck(line.estops[1], True)], for_=8.0,
                   expect=[V.no_motion(), V.never(V.step("line", "index")), V.held("line/safe", False)],
                   notes=f"the stop at {st2.key}: the stops are in series, no arm of the line leaves where it stands"),
        *gates,
    ]


# ------------------------------------------------------------------ hand-over
def deliver(line: Line, tl, out: Path, *, fat: bool = True):
    """The line's documents, written into `out` from the one source: the
    fits and the takt as they were baked, the interlock tables, the
    handshake, the bill, the I/O list, the drawing, the project — and the
    acceptance test with the report that binds them. Returns the files and
    the FAT."""
    out.mkdir(parents=True, exist_ok=True)
    scene, stem, title = line.scene, "tht_insertion_line", "Through-hole connector line"
    files: list[Path] = []

    def write(name: str, fn) -> Path:
        path = out / f"{stem}{name}"
        fn(path)
        files.append(path)
        return path

    rows, takt = cell.fits(line.stations, tl), summary(line, tl)
    write("_fits.json", lambda p: p.write_text(json.dumps(rows, indent=2)))
    write("_takt.md", lambda p: p.write_text(takt_sheet(takt)))
    write("_interlocks.md", lambda p: scene.export_interlocks(p, ["line", *(st.key for st in line.stations)]))
    write("_handshake.md", tl.export_handshake_spec)
    write("_bom.md", scene.export_bom)
    write("_bom.csv", scene.export_bom)
    write("_io.csv", scene.export_io_list)
    write("_topology.mmd", scene.export_topology)
    # The line's and the stations' programs as the PLC's Structured Text: their rungs go with them.
    cell_host = dict(scene.program_hosts(["line"]))["line"]
    write("_plc.st", lambda p: scene.export_st(p, cell_host, ["line", *(st.key for st in line.stations)]))
    write("_layout.svg", lambda p: scene.export_layout(p, scale=60, frames=False, title=title))
    write("_layout.dxf", lambda p: scene.export_layout(p, frames=False, title=title))
    write(".botrail", scene.save_project)
    sheet = None
    if fat:
        horizon = round(tl.duration + 10.0, 1)
        sheet = V.run_fat(scene, fat_cases(line, horizon), line.programs, horizon=horizon, title=f"{title} FAT")
        write("_fat.md", sheet.save)
    report = scene.cell_report({"baseline": tl}, deliverables=files, title=title,
                               sections=[sheet.section()] if sheet else [], clearance_dt=None)
    report.save(out / f"{stem}_report.md")
    files.append(out / f"{stem}_report.md")
    return files, sheet


def takt_sheet(takt: dict) -> str:
    headline = (f"A panel every **{takt['takt_s']:.2f} s**: the index, {takt['index_s']:.2f} s, and the work of the slowest "
                f"station, `{takt['slowest']}`, {takt['work_s']:.2f} s. That is a board every {takt['board_s']:.2f} s; the "
                f"plant's published rate, one every {RATE} s, is {takt['lines_for_rate']:.2f} of this line.")
    lines = ["# Takt", "", headline, "",
             f"The robots set {takt['set']} connectors a panel; {takt['operator']} are left to the operator.", "",
             "| station | sets | left arm | right arm | done (s) | arms moving |", "|---|---|---|---|---|---|"]
    for row in takt["stations"]:
        sets = ", ".join(f"{board.CONNECTORS[kind].name} x {n}" for kind, n in row["sets"].items())
        lines.append(f"| {row['station']} | {sets} | {row[LEFT]} | {row[RIGHT]} | {row['done_s']:.2f} | "
                     f"{row['moving'][LEFT]:.0%} / {row['moving'][RIGHT]:.0%} |")
    return "\n".join(lines) + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", nargs="?", default=str(HERE / "tht_insertion_line.usdc"))
    parser.add_argument("--studio", action="store_true")
    parser.add_argument("--headers", default=",".join(str(n) for n in HEADERS),
                        help="how many 40-pin headers stations 2, 3 and 4 set (what they leave is the operator's)")
    parser.add_argument("--order", action="store_true", help="measure which connector blocks which, and stop")
    parser.add_argument("--sweep", action="store_true", help="bake the line for every table of `SWEEP`, and stop")
    parser.add_argument("--no-fat", action="store_true", help="leave the acceptance test out of the documents")
    args = parser.parse_args()

    if args.order:
        for kind, blockers in blocks().items():
            names = ", ".join(board.CONNECTORS[k].name for k in blockers)
            print(f"{board.CONNECTORS[kind].name:20s} taken by its {'front and back' if board.CONNECTORS[kind].grip == 'x' else 'sides':14s} "
                  + (f"goes in before: {names}" if blockers else "goes in whenever"))
        return
    if args.sweep:
        result = sweep()
        print(result.to_markdown())
        return

    headers = tuple(int(n) for n in args.headers.split(","))
    line, tl = bake(headers=headers)
    takt = summary(line, tl)
    print(f"line: {len(line.stations)} stations {SPACING:.2f} m apart, {takt['set']} connectors a panel set by the robots "
          f"({' + '.join(str(row[LEFT] + row[RIGHT]) for row in takt['stations'])}), {takt['operator']} left to the operator")
    print(f"takt {takt['takt_s']:.2f}s a panel — the index {takt['index_s']:.2f}s, then the slowest station's work "
          f"({takt['slowest']}, {takt['work_s']:.2f}s)")
    print(f"  a board every {takt['board_s']:.2f}s; the plant's published rate, one every {RATE}s, is "
          f"{takt['lines_for_rate']:.2f} of this line")
    for row in takt["stations"]:
        sets = ", ".join(f"{board.CONNECTORS[kind].name} x{n}" for kind, n in row["sets"].items())
        print(f"  {row['station']}  left {row[LEFT]}, right {row[RIGHT]}: done {row['done_s']:6.2f}s, "
              f"moving {row['moving'][LEFT]:.0%} / {row['moving'][RIGHT]:.0%}  — {sets}")
    rows = cell.fits(line.stations, tl)
    worst = max(rows, key=lambda r: r["offset_mm"])
    failed = [r["part"] for r in rows if any(v != "pass" for v in r["checks"].values())]
    print(f"fit: {len(rows) - len(failed)} of {len(rows)} connectors within {board.FIT['tolerance_mm']} mm and "
          f"{board.FIT['turn_deg']}° of their holes (worst {worst['part']}: off {worst['offset_mm']:.3f} mm)"
          + (f" — failed: {failed}" if failed else ""))
    nearest, when, what = cell.nearest_miss(line.scene, line.stations, tl, dt=0.02)
    print(f"closest a robot comes to the work, the connector in hand apart: {nearest * 1e3:.1f} mm to `{what}` at {when:.2f}s")

    warnings = tl.export_usd(args.out, fps=30)
    print(f"wrote {args.out}" + (f" ({warnings})" if warnings else ""))
    out_dir = Path(args.out).with_name("tht_insertion_line_deliverables")
    files, sheet = deliver(line, tl, out_dir, fat=not args.no_fat)
    print(f"wrote {len(files)} documents to {out_dir}/")
    if sheet is not None:
        print(f"FAT: {'ok' if sheet.ok else 'FAILED'} — " + ", ".join(
            f"{sum(1 for c in sheet.cases if c.verdict == v)} {v}" for v in dict.fromkeys(c.verdict for c in sheet.cases)))
    if args.studio:
        bt.studio(line.scene, view=VIEW)


if __name__ == "__main__":
    main()

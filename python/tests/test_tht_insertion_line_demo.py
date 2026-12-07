"""`examples/assembly/tht_insertion_line_demo.py` — four dual-arm robots
set the through-hole connectors of a panel between them, a station an
index — asserted the way the line's owner would.

The robots, their grippers and the emergency stops are catalog models, so
the baked tests need the catalog — cached locally or fetched once — and
skip where it is unreachable. The table of who sets what is checked
without it. What they pin:

* the table: every station its own connector into all nine boards, the
  40-pin headers shared out, each arm the boards on its own side;
* the takt: one recording is one takt of the line in steady state — every
  panel a station on, 45 connectors set, each within the fit's tolerance —
  and it is the index plus the slowest station's work;
* the turns: at a station an arm has the panel to itself or shares it from
  its own end, never anything else — and the ends are worked together;
* the transfer: the conveyor runs once, with no arm low over it, and no arm
  carries before every panel is in place — rows of the interlock tables;
* what the bake does not check by itself: no robot touches anything but
  the connector in its own hand;
* the order: the gripper's fingers decide it, and a table that breaks it
  is refused by the finger and the connector that would meet;
* the sweep: fewer headers a station, a shorter takt — a number a table;
* the acceptance test and the documents, written from the one source;
* what stands round the robots: the trays full, the cover and the portal
  where the arms pass them by a hand's width, the rest drawn and not
  collided — and all of it on the bill;
* the tutorial: the lines of the example it shows are still the ones its
  prose is about.
"""

import json
import sys
from pathlib import Path

import botrail as bt
import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "assembly"))

import _sbc_board as board
import tht_insertion_line_demo as demo

LEFT, RIGHT, ARMS = demo.LEFT, demo.RIGHT, demo.ARMS


def _or_skip(fn, *args, **kwargs):
    pytest.importorskip("huggingface_hub")
    try:
        return fn(*args, **kwargs)
    except ValueError as err:
        if "cannot reach the catalog dataset" in str(err):
            pytest.skip(f"catalog unavailable: {err}")
        raise


@pytest.fixture(scope="module")
def baked():
    return _or_skip(demo.bake)


def _overlap(a: list, b: list) -> float:
    return sum(max(0.0, min(a1, b1) - max(a0, b0)) for a0, a1 in a for b0, b1 in b)


def _total(spans: list) -> float:
    return sum(b - a for a, b in spans)


# -------------------------------------------------------------------- the table
def test_the_table_shares_the_work_out() -> None:
    work = demo.plan()
    assert [len(jobs) for jobs in work] == [9, 12, 12, 12]
    assert [jobs[0].kind for jobs in work] == list(demo.ORDER) == ["poe", "rj45", "usb3", "usb2"]
    # A station's own kind goes into every board; the headers are counted off row by row.
    for jobs, kind in zip(work, demo.ORDER):
        assert sorted((j.column, j.row) for j in jobs if j.kind == kind) == sorted(board.boards())
    headers = [[(j.column, j.row) for j in jobs if j.kind == "header"] for jobs in work]
    assert headers == [[], [(0, 0), (1, 0), (2, 0)], [(0, 1), (1, 1), (2, 1)], [(0, 2), (1, 2), (2, 2)]]
    # What the three stations leave is the operator's; they cannot take more than there are.
    assert sum(len(jobs) for jobs in demo.plan(headers=(0, 0, 0))) == 36
    assert [len(jobs) for jobs in demo.plan(headers=(5, 4, 0))] == [9, 14, 13, 9]
    with pytest.raises(ValueError, match="headers"):
        demo.plan(headers=(9, 9, 9))
    with pytest.raises(ValueError, match="headers"):
        demo.plan(headers=(3, 3))

    # Between the arms: the boards at an end of the panel to the arm on that side, the
    # column between to whichever has less — and a kind at a time, the arm's own end first.
    for jobs in work:
        arms = demo.share(jobs)
        assert sorted(arms[LEFT] + arms[RIGHT], key=repr) == sorted(jobs, key=repr)
        assert all(j.column != 0 for j in arms[LEFT]) and all(j.column != 2 for j in arms[RIGHT])
        assert abs(len(arms[LEFT]) - len(arms[RIGHT])) <= 1
        for arm, own in ((LEFT, 2), (RIGHT, 0)):
            kinds = [j.kind for j in arms[arm]]
            assert kinds == sorted(kinds, key=kinds.index), "one change of the fingers' width a kind"
            first = [j.column for j in arms[arm] if j.kind == kinds[0]]
            assert first == sorted(first, key=lambda column: abs(column - own))


# --------------------------------------------------------------------- the takt
def test_one_recording_is_one_takt_of_the_line(baked) -> None:
    line, tl = baked
    assert tl.robots == [st.robot for st in line.stations] == ["yumi1", "yumi2", "yumi3", "yumi4"]
    assert len(line.programs) == 13 and tl.sequences == line.programs
    assert tl.signal("line/done").value_at(tl.duration)

    takt = demo.summary(line, tl)
    assert takt["set"] == 45 and takt["operator"] == 0
    assert [row[LEFT] + row[RIGHT] for row in takt["stations"]] == [9, 12, 12, 12]
    # The takt is the index and then the slowest station's work, and nothing else.
    assert takt["takt_s"] == pytest.approx(tl.duration) and tl.duration < 45.0
    assert takt["index_s"] == pytest.approx(demo.SPACING / demo.cell.BELT_SPEED, abs=0.05)
    assert takt["index_s"] + takt["work_s"] == pytest.approx(takt["takt_s"], abs=0.05)
    assert takt["slowest"] == max(takt["stations"], key=lambda row: row["done_s"])["station"]
    assert takt["lines_for_rate"] == pytest.approx(tl.duration / 9 / 3.14)
    # The first station has the least to do and is done first.
    assert takt["stations"][0]["done_s"] == min(row["done_s"] for row in takt["stations"])

    # Every panel a station on, with its boards and what stands in it; the last one leaves complete.
    assert len(line.panels) == 5 and len(line.boards) == 45
    for name in (*line.panels, *line.boards, *line.fitted):
        (_x, y0, _z), _ = tl.object_pose(name, 0.0)
        (_x, y1, _z), _ = tl.object_pose(name, tl.duration)
        assert y1 - y0 == pytest.approx(demo.SPACING, abs=1e-6), name
    assert sum(1 for name in line.fitted if name.startswith("fitted/4/")) == 45
    # ... and the recording ends where it began: every arm back over its tray.
    for st in line.stations:
        assert tl.sample(tl.duration, robot=st.robot) == pytest.approx(tl.sample(0.0, robot=st.robot), abs=1e-6)


def test_every_connector_fits_and_nothing_else_is_touched(baked) -> None:
    line, tl = baked
    rows = demo.cell.fits(line.stations, tl)
    assert len(rows) == 45 and len({row["part"] for row in rows}) == 45
    for row in rows:
        assert row["checks"] == {"position": "pass", "tilt": "pass", "seated": "pass", "turn": "pass"}, row
        assert row["offset_mm"] < 0.05 and abs(row["turn_deg"]) < 0.05
    # Two stations set a `header_1`: each is read at its own arm's release.
    assert {row["part"] for row in rows} >= {"st2/header_1", "st3/header_1", "st4/header_1"}
    nearest, when, what = demo.cell.nearest_miss(line.scene, line.stations, tl, dt=0.02)
    # The nearest a robot comes is its fingertips over the plate a connector stands on.
    assert 0.0015 < nearest < 0.0025, (nearest, when, what)
    assert what.startswith("panel/") or "/tray/" in what


def test_what_stands_round_the_robots(baked) -> None:
    line, tl = baked
    scene = line.scene
    # Every tray is full as the takt begins: what an arm sets, and the rest standing by it.
    for st in line.stations:
        for arm in ARMS:
            by_kind: dict[str, int] = {}
            for name in (*st.parts[arm], *st.stock[arm]):
                kind = name.rsplit("/", 1)[-1].replace(f"{arm}_", "").split("_")[0]
                by_kind[kind] = by_kind.get(kind, 0) + 1
            assert set(by_kind) == set(st.trays[arm]) and set(by_kind.values()) == {9}, (st.key, arm, by_kind)
    # The cover and the portal stand where an arm could meet them; over the takt the robots
    # pass them by a hand's width. The rest — touch panels, lights, monitors, the hall — is drawn.
    before = {st.robot: list(scene.joint_positions_of(st.robot)) for st in line.stations}
    nearest = 9.0
    for k in range(int(tl.duration / 0.1) + 1):
        for st in line.stations:
            scene.set_joint_positions(tl.sample(k * 0.1, robot=st.robot), robot=st.robot)
        nearest = min(nearest, scene.min_obstacle_distance(to=["portal", "cover"]))
    for robot, q in before.items():
        scene.set_joint_positions(q, robot=robot)
    assert 0.030 < nearest < 0.200, nearest
    for drawn in ("st2/hmi", "hall", "solder/window", "portal/monitor_2", "boards/3"):
        assert scene.min_obstacle_distance(to=[drawn]) is None, drawn
    assert scene.min_obstacle_distance(to=["solder/body"]) > 0.5 and scene.min_obstacle_distance(to=["operator"]) > 0.3
    # None of it rides the conveyor: the takt moves the panels with their boards and what stands
    # in them, and the connectors the arms set — nothing else.

    def moved(name: str) -> bool:
        try:
            tl.object_pose(name, 0.0)
        except ValueError:
            return False
        return True

    carried = {*line.panels, *line.boards, *line.fitted, *(name for st in line.stations for arm in ARMS for name in st.parts[arm])}
    assert {name for name in scene.obstacle_names if moved(name)} == carried
    # ... and what is built for the line is on the bill beside what is bought.
    bill = {(row["model"] or ""): row["qty"] for row in scene.bom().rows}
    assert bill["reject bin"] == 8 and bill["touch panel, 7-inch class"] == 4
    assert bill["signal tower, yellow and green"] == 4
    assert sum(qty for model, qty in bill.items() if model.startswith(("conveyor cover", "portal, 50 mm"))) == 2


def test_an_arm_has_the_panel_or_its_own_end_of_it(baked) -> None:
    line, tl = baked
    together = 0.0
    for st in line.stations:
        spans = {(arm, what): tl.signal(st.name(f"{arm}/{what}")).high_spans()
                 for arm in ARMS for what in ("grant", "grant_end")}
        # One arm with the panel to itself: the other has neither it nor its own end.
        assert _overlap(spans[LEFT, "grant"], spans[RIGHT, "grant"]) == 0.0
        assert _overlap(spans[LEFT, "grant"], spans[RIGHT, "grant_end"]) == 0.0
        assert _overlap(spans[RIGHT, "grant"], spans[LEFT, "grant_end"]) == 0.0
        together += _overlap(spans[LEFT, "grant_end"], spans[RIGHT, "grant_end"])
        # A turn a connector.
        for arm in ARMS:
            assert len(spans[arm, "grant"]) + len(spans[arm, "grant_end"]) == len(st.parts[arm])
        # An arm is low over the line only inside a turn of its own.
        for arm in ARMS:
            low = tl.signal(st.name(f"{arm}/in_line")).high_spans()
            turns = spans[arm, "grant"] + spans[arm, "grant_end"]
            assert len(low) == len(st.parts[arm]) and _overlap(low, turns) == pytest.approx(_total(low), abs=0.05)
    # The two ends of a panel are worked at once.
    assert together > 10.0


def test_the_conveyor_and_the_arms_are_interlocked(baked) -> None:
    line, tl = baked
    runs = tl.signal("conveyor").high_spans()
    work = tl.signal("line/work").high_spans()
    # It starts a scan in — the stops are read first — and the work begins as it ends.
    assert len(runs) == 1 and len(work) == 1 and runs[0][0] <= 0.02 and work[0][0] == pytest.approx(runs[0][1], abs=0.02)
    for st in line.stations:
        in_place = tl.signal(st.name("panel/in_place")).high_spans()
        assert in_place[-1][0] <= work[0][0] and in_place[-1][1] >= work[0][1]
        for arm in ARMS:
            assert _overlap(runs, tl.signal(st.name(f"{arm}/in_line")).high_spans()) == 0.0
            # The arm takes its first connector while the panels move, and carries none before they stand.
            first = st.placements[arm][0]
            assert tl.step_span(f"{st.program(arm)}/{first.steps['grip']}").start < runs[0][1]
            for placement in st.placements[arm]:
                assert tl.step_span(f"{st.program(arm)}/{placement.steps['carry']}").start >= work[0][0]
    # Not on the sensors' word alone — they watch the panels' stops. Replayed: while the conveyor
    # runs no robot is within the sensors' height of anything it carries, wherever along the line.
    nearest, _when, _what = demo.cell.nearest_miss(line.scene, line.stations, tl, dt=0.02, span=runs[0],
                                                   to=[*line.panels, *line.fitted])
    assert nearest > demo.cell.LINE_LOW[1]
    # ... as rows of the interlock tables.
    table = line.scene.interlocks(["line"]).rows
    index = next(row for row in table if row["output"] == f"conveyor: advance {demo.SPACING:g}")
    assert "line/safe" in index["condition"] and "NOT st1/left/in_line" in index["condition"]
    assert "NOT st4/right/in_line" in index["condition"]
    st2 = line.stations[1]
    rows = line.scene.interlocks([st2.program(LEFT)]).rows
    carry = next(row for row in rows if row["step"] == st2.placements[LEFT][0].steps["carry"])
    assert "st2/left/grant_end AND st2/panel/in_place AND line/work" in carry["condition"]
    assert carry["output"].endswith("(yumi2/left)")


# -------------------------------------------------------------------- the order
def test_the_fingers_decide_the_order() -> None:
    blocks = _or_skip(demo.blocks)
    # The small header before the network jack and the long header; the network jack,
    # taken by its sides, before the USB stacks beside it.
    assert blocks == {"rj45": ["usb3", "usb2"], "usb3": [], "usb2": [], "header": [], "poe": ["rj45", "header"]}
    for kind, before in blocks.items():
        for other in before:
            assert demo.ORDER.index(kind) < (demo.ORDER.index(other) if other in demo.ORDER else len(demo.ORDER))
    # A table that breaks it is refused where the station is taught, by what would meet.
    with pytest.raises(RuntimeError) as refused:
        demo.bake(("rj45", "poe", "usb3", "usb2"))
    assert "arm of `yumi2` cannot be taught" in str(refused.value)
    assert "gripper_right_finger x fitted/1/rj45_" in str(refused.value)


# -------------------------------------------------------------------- the sweep
def test_the_sweep_reads_the_takt_off_the_table(baked) -> None:
    _line, tl = baked
    points = [{"order": "-".join(demo.ORDER), "headers": "0-0-0"}, {"order": "poe-usb3-rj45-usb2", "headers": "3-3-3"}]
    result = _or_skip(bt.sweep, demo.takt_of, points=points, metrics=demo.takt_metrics, max_duration=240.0)
    none, refused = result.rows
    assert none["ok"] and not refused["ok"]
    # The headers left to the operator: 36 set, every station with nine to do, a shorter takt.
    here = demo.takt_metrics(tl)
    assert (none["set"], here["set"]) == (36, 45)
    assert none["takt_s"] < here["takt_s"] - 5.0 and none["lines_for_rate"] < here["lines_for_rate"]
    assert max(none[f"st{k}_s"] for k in (1, 2, 3, 4)) - min(none[f"st{k}_s"] for k in (1, 2, 3, 4)) < 2.0
    assert here["slowest"] in ("st2", "st3", "st4") and here["st1_s"] == pytest.approx(none["st1_s"], abs=0.05)
    # A table out of order is a row that says why, not an exception.
    assert "cannot be taught" in refused["error"] and "fitted/2/usb3_" in refused["error"]
    assert {point["headers"] for point in demo.SWEEP} >= {"3-3-3", "0-0-0", "9-0-0"}


# -------------------------------------------------- the FAT and the documents
def test_the_acceptance_test_and_the_documents(baked, tmp_path) -> None:
    line, tl = baked
    files, sheet = demo.deliver(line, tl, tmp_path)
    assert sheet.ok, [(case.name, case.verdict, case.detail) for case in sheet.cases if not case.ok]
    verdicts = {case.name: case.verdict for case in sheet.cases}
    for name in ("the takt: every connector set, every panel a station on", "a tray is empty", "no panel comes in",
                 "an emergency stop is held in"):
        assert verdicts[name] == "pass", name
    derived = [case for case in sheet.cases if case.source == "interlock"]
    assert len(derived) == 4 and all(case.verdict == "pass" for case in derived)

    names = {path.name for path in files}
    assert {"tht_insertion_line_fits.json", "tht_insertion_line_takt.md", "tht_insertion_line_fat.md",
            "tht_insertion_line_bom.csv", "tht_insertion_line_io.csv", "tht_insertion_line_interlocks.md",
            "tht_insertion_line_plc.st", "tht_insertion_line_layout.svg", "tht_insertion_line.botrail",
            "tht_insertion_line_report.md"} <= names
    assert all(path.stat().st_size > 0 for path in files)
    assert len(json.loads((tmp_path / "tht_insertion_line_fits.json").read_text())) == 45
    takt = (tmp_path / "tht_insertion_line_takt.md").read_text()
    assert f"A panel every **{tl.duration:.2f} s**" in takt and "| st3 | USB 3.0 stack x 9, 40-pin header x 3 | 6 | 6 |" in takt
    # The bill: four robots, eight grippers, four emergency stops — and what is built for the line.
    bill = {(row["model"] or ""): row["qty"] for row in line.scene.bom().rows}
    assert bill["IRB 14000-0.5/0.5 YuMi (reference model)"] == 4
    assert sum(qty for model, qty in bill.items() if model.startswith("Smart Gripper")) == 8
    assert bill["XALK178F"] == 4 and bill["robot bench, 600 x 520 x 930"] == 4 and bill["tray stand"] == 8
    assert sum(qty for model, qty in bill.items() if model.startswith("matrix tray")) == 14
    # The PLC's text carries the rungs: the stops in series, the arbiter.
    text = (tmp_path / "tht_insertion_line_plc.st").read_text()
    assert "the emergency stops, in series" in text and "the left arm at its own end" in text


def test_the_tutorial_shows_the_code_it_talks_about() -> None:
    # The tutorial includes the examples by line number; an edit above a range silently moves
    # what it shows. Each range must still begin and end where the prose expects.
    root = Path(__file__).resolve().parents[2]
    line, scenery = "examples/assembly/tht_insertion_line_demo.py", "examples/assembly/_tht_line_scenery.py"
    expected = [
        (line, "stations = [Station(jobs=share(jobs)", "scene.add_robot(robot, name=st.robot"),
        (line, "#: The connector each station sets", "HEADERS = (3, 3, 3)"),
        (line, "riders = {name: scene.obstacle_pose(name)", "scene.set_obstacle_pose(name, *pose)"),
        (line, "# The conveyor moves only with no arm low over it", 'comment="the emergency stops, in series").coil("line/safe")'),
        (line, "# Nothing to take, or a stop held in", "for joint in line.robot.group(arm).joints}, SETTLE"),
        (line, "SWEEP = [", "workers=workers or min(4, os.cpu_count() or 1))"),
        (line, "cover = scenery.cover(", "scenery.hall("),
        (scenery, "def drawn(", "return name"),
        (line, "return [", "]"),
    ]
    doc = (root / "docs" / "tutorials" / "connector-line.md").read_text()
    shown = [text.split('"')[1].split(":") for text in doc.splitlines() if text.startswith('--8<-- "examples/')]
    assert len(shown) == len(expected)
    for (path, start, end), (source, first, last) in zip(shown, expected):
        assert path == source
        lines = (root / path).read_text().splitlines()
        a, b = lines[int(start) - 1].strip(), lines[int(end) - 1].strip()
        assert a.startswith(first), f"{path}:{start}:{end} begins with {a!r}"
        assert b.startswith(last), f"{path}:{start}:{end} ends with {b!r}"

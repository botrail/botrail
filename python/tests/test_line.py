"""`bt.line` — cells built on their own, stood on one floor.

A small cell made of everything a placed cell is moved by: a mechanism,
boxes, a part on a belt, a sensor that watches it, a frame, a signal, a
word, a program with a branch and a rung, a scenario, an I/O node and a
part on the bill. Stood alone under a name it runs as it did; stood
twice, turned, both run alike and each in its own place; and what is
the line's — a shared name — is one thing.
"""

import math

import botrail as bt
import pytest

PUSHER = """<?xml version="1.0"?>
<robot name="pusher">
  <link name="base"><collision><origin xyz="0 0 0.05"/><geometry><box size="0.1 0.1 0.1"/></geometry></collision></link>
  <link name="rod"><collision><origin xyz="0.1 0 0.15"/><geometry><box size="0.2 0.04 0.04"/></geometry></collision></link>
  <joint name="stroke" type="prismatic"><parent link="base"/><child link="rod"/>
    <origin xyz="0 0 0"/><axis xyz="1 0 0"/><limit lower="0" upper="0.2" effort="100" velocity="0.5"/></joint>
</robot>
"""
PROGRAMS = ["run", "count"]


def cell(part: str = "part/0") -> bt.Scene:
    """A belt brings a part to a sensor; the belt stops, a pusher strokes
    out and back, and a rung counts the stroke."""
    S = bt.seq
    scene = bt.Scene()
    scene.add_robot(bt.Robot.from_urdf_string(PUSHER), name="pusher", base_position=(1.4, -0.4, 0.0))
    scene.add_box("table/top", (2.0, 0.4, 0.04), (0.5, 0.0, 0.48))
    scene.add_box(part, (0.1, 0.1, 0.1), (0.0, 0.0, 0.551))
    scene.add_conveyor("belt", zone_position=(0.5, 0.0, 0.55), zone_size=(2.0, 0.4, 0.2), velocity=(0.25, 0.0, 0.0),
                       running=False)
    scene.add_zone_sensor("at_end", (1.2, 0.0, 0.55), (0.06, 0.3, 0.2), watch=[part])
    scene.add_frame("stop", (1.2, 0.0, 0.5))
    scene.define_signal("go", initial=True)
    scene.define_signal("pushed")
    scene.define_word("count", 0, integer=True)
    run = scene.sequence("run")
    run.step("feed", actions=[S.start("belt")], transition=S.all_of(S.signal("go"), S.signal("at_end")))
    run.step("hold", actions=[S.stop("belt")], transition=S.elapsed(0.2))
    way = run.select("which way")
    way.when(S.word("count") == 0).step("out", actions=[S.set_signal("pushed"), S.ramp({"stroke": 0.2}, 0.5, robot="pusher")])
    way.when(S.otherwise()).step("stay", transition=S.elapsed(0.1))
    run.step("back", actions=[S.set_signal("pushed", False), S.ramp({"stroke": 0.0}, 0.5, robot="pusher")])
    count = scene.sequence("count")
    count.rung(S.rising("pushed")).move("count", S.word("count") + 1)
    count.gates(cycle=True)
    scene.add_scenario("held", signals={"go": False})
    scene.add_io_node("plc", kind="plc", programs=PROGRAMS)
    scene.set_part("table", kind="group", category="structure.table", model="bench", manufacturer="ACME", qty=1)
    scene.set_part("part", kind="group", category="workpiece", model=f"blank for {part}", qty=1)
    return scene


def spans(tl, prefix: str = "") -> list:
    return sorted((name[len(prefix):], round(a, 6), round(b, 6)) for name, a, b in tl.step_spans if name.startswith(prefix))


def test_a_cell_stood_under_a_name_runs_as_it_did():
    alone = cell()
    before = alone.simulate_sequences(PROGRAMS)
    line = bt.line.assemble([bt.line.Placed("a", alone)])
    after = line.simulate_sequences(["a/run", "a/count"])
    assert spans(after, "a/") == spans(before) and after.duration == pytest.approx(before.duration)
    # Everything it has is found again under its name: the lanes derived from them too.
    assert "a/pusher" in line.robots and "a/table/top" in line.obstacle_names and "a/part/0" in line.obstacle_names
    assert after.signal("a/at_end").rising_edges() == pytest.approx(before.signal("at_end").rising_edges())
    assert after.word("a/count").final_value() == before.word("count").final_value() == 1
    assert line.frame("a/stop")[0] == pytest.approx((1.2, 0.0, 0.5))
    # The cell itself is as it was.
    assert "pusher" in alone.robots and alone.simulate_sequences(PROGRAMS).duration == pytest.approx(before.duration)


def test_two_of_a_cell_each_run_in_their_own_place():
    one = cell()
    alone = one.simulate_sequences(PROGRAMS)
    quarter = math.pi / 2
    line = bt.line.assemble([bt.line.Placed("a", one), bt.line.Placed("b", one, (5.0, 2.0), yaw=quarter)])
    tl = line.simulate_sequences(["a/run", "a/count", "b/run", "b/count"])
    assert spans(tl, "a/") == spans(tl, "b/") == spans(alone)
    # The part ends where the belt took it: along x in the cell as built, along y in the one turned a quarter.
    (x, y, z), _ = alone.object_pose("part/0", alone.duration)
    assert tl.object_pose("a/part/0", tl.duration)[0] == pytest.approx((x, y, z), abs=1e-6)
    assert tl.object_pose("b/part/0", tl.duration)[0] == pytest.approx((5.0 - y, 2.0 + x, z), abs=1e-6)
    # Its frame, its mechanism and its sensor stand turned with it.
    assert line.frame("b/stop")[0] == pytest.approx((5.0, 3.2, 0.5))
    base, turned = line.link_pose("base", robot="b/pusher")
    assert base == pytest.approx((5.4, 3.4, 0.0), abs=1e-9)
    assert turned == pytest.approx((0.0, 0.0, math.sin(quarter / 2), math.cos(quarter / 2)), abs=1e-9)
    # Each has its own word, signal and scenario.
    assert tl.word("a/count").final_value() == tl.word("b/count").final_value() == 1
    assert {"a/held", "b/held"} <= set(line.scenario_names)
    # The bill counts both.
    row = next(row for row in line.bom().rows if row["model"] == "bench")
    assert row["qty"] == 2 and sorted(row["names"]) == ["a/table", "b/table"]


def test_what_is_the_lines_is_one_thing():
    """A part the first cell feeds and the second one watches for too:
    under a shared name it is one object, the first cell's."""
    first, second = cell("part/7"), cell("part/7")
    line = bt.line.assemble([bt.line.Placed("a", first), bt.line.Placed("b", second, (0.0, 3.0))], shared=("part/",))
    assert [name for name in line.obstacle_names if "part/" in name] == ["part/7"]
    assert line.obstacle_pose("part/7")[0] == pytest.approx((0.0, 0.0, 0.551))
    # Cell `a` has it; cell `b` never sees one.
    tl = line.simulate_sequences(["a/run", "a/count", "b/count"])
    assert tl.signal("a/at_end").rising_edges() and not tl.signal("b/at_end").rising_edges()
    # What it is on the bill is said once: the first cell's word for it.
    second.set_part("part", kind="group", category="workpiece", model="blank, as the second cell knows it", qty=1)
    line = bt.line.assemble([bt.line.Placed("a", first), bt.line.Placed("b", second, (0.0, 3.0))], shared=("part/",))
    blanks = [row for row in line.bom().rows if row["category"] == "workpiece"]
    assert [(row["model"], row["qty"], row["names"]) for row in blanks] == [("blank for part/7", 1, ["part"])]
    # Without the word for it, the two cells' parts are two.
    apart = bt.line.assemble([bt.line.Placed("a", first), bt.line.Placed("b", second, (0.0, 3.0))])
    assert sorted(name for name in apart.obstacle_names if "part/" in name) == ["a/part/7", "b/part/7"]
    assert sorted(row["names"][0] for row in apart.bom().rows if row["category"] == "workpiece") == ["a/part", "b/part"]


def test_what_a_line_cannot_stand_is_refused_by_name():
    scene = cell()
    with pytest.raises(bt.line.LineError, match="a cell's name is its own"):
        bt.line.assemble([bt.line.Placed("a", scene), bt.line.Placed("a", scene, (3.0, 0.0))])
    # A sensor that rides something is not moved by moving the world.
    scene.add_beam_sensor("on_rod", (0.0, 0.0, 0.0), (0.1, 0.0, 0.0), watch=["part/0"], mount="pusher")
    with pytest.raises(bt.line.LineError, match="cell `a`: sensor `on_rod`"):
        bt.line.assemble([bt.line.Placed("a", scene)])


def test_a_machine_that_waits_is_sent_with_the_ends_of_its_waits():
    """What a line weighs on the way to the studio is its machines' poses,
    and most machines wait most of the time: every robot but the first —
    the clock — goes with the samples where it moves and one at each end
    of a wait, and reads the same in between."""
    import json

    one = cell()
    line = bt.line.assemble([bt.line.Placed("a", one), bt.line.Placed("b", one, (0.0, 3.0))])
    tl = line.simulate_sequences(["a/run", "a/count", "b/run", "b/count"])
    wire = json.loads(tl._wire_json())
    first, second = wire["robots"]
    assert (first["name"], second["name"]) == ("a/pusher", "b/pusher")
    clock, times = first["trajectory"]["times"], second["trajectory"]["times"]
    # The first robot is the clock: thirty samples a second, the whole run.
    assert len(clock) == pytest.approx(tl.duration * 30, abs=2)
    # The second moves for a second of it (out and back): some thirty-odd samples, and the ends.
    assert 30 <= len(times) <= 40 and times[0] == 0.0 and times[-1] == pytest.approx(tl.duration)
    assert len(second["trajectory"]["joint_positions"]) == len(second["trajectory"]["link_poses"]) == len(times)

    def at(track: dict, t: float) -> float:
        ts, rows = track["trajectory"]["times"], track["trajectory"]["joint_positions"]
        k = max(i for i, v in enumerate(ts) if v <= t + 1e-12)
        if k + 1 == len(ts):
            return rows[k][0]
        u = (t - ts[k]) / (ts[k + 1] - ts[k])
        return rows[k][0] + (rows[k + 1][0] - rows[k][0]) * u

    # Read between its samples, it is where the first one — which runs the same program — is.
    for k, t in enumerate(clock):
        assert at(second, t) == pytest.approx(first["trajectory"]["joint_positions"][k][0], abs=1e-9), t

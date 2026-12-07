"""`examples/assembly/tht_insertion_demo.py` — a dual-arm robot sets
through-hole connectors into a panel of boards on an indexing conveyor —
asserted the way the station's owner would.

The robot and its grippers are catalog reference models, so the baked
tests need the catalog — cached locally or fetched once — and skip where
it is unreachable. The drawing (`_sbc_board.py`) is checked without it.
What they pin:

* the drawing: the board's published figures, a panel whose gaps take the
  connectors' overhang, by which faces each connector is taken, trays that
  leave the gripper's fingers room that way;
* the fit: every connector within the tolerance of its holes and the right
  way round, and all of them carried on by the panel when it leaves;
* the turns: two arms, one panel — never two grants at once, nine each,
  and the arms still busy together for most of the cycle;
* the transfer: the conveyor runs only with both arms out of its space, the
  arms carry only over a panel in place — as rows of the interlock table;
* what the bake does not check by itself: over the whole cycle the robot
  touches nothing but the connector in its own hand;
* and without the arbiter the arms meet over the panel, by name and time.
"""

import math
import sys
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "assembly"))

import _sbc_board as board


def _bake_or_skip(**kwargs):
    pytest.importorskip("huggingface_hub")
    import tht_insertion_demo as demo

    try:
        return (demo, *demo.bake(**kwargs))
    except ValueError as err:
        if "cannot reach the catalog dataset" in str(err):
            pytest.skip(f"catalog unavailable: {err}")
        raise


@pytest.fixture(scope="module")
def station():
    return _bake_or_skip()


def _overlap(a: list, b: list) -> float:
    return sum(max(0.0, min(a1, b1) - max(a0, b0)) for a0, a1 in a for b0, b1 in b)


# ------------------------------------------------------------------ the drawing
def test_the_drawing_states_the_board_the_panel_and_the_trays() -> None:
    rj45, usb3, usb2 = (board.CONNECTORS[k] for k in ("rj45", "usb3", "usb2"))
    assert board.BOARD == (85.0, 56.0)
    assert rj45.size == pytest.approx((21.35, 15.51, 13.5)) and usb2.size == pytest.approx((17.7, 13.14, 16.0))
    # The tall connectors stand out past the board's edge, and side by side with a few
    # millimetres between them: no room there for a finger 8 mm thick.
    assert {c.overhang for c in (rj45, usb3, usb2)} == {3.0}
    assert rj45.y[0] - usb3.y[1] == pytest.approx(4.425) and usb3.y[0] - usb2.y[1] == pytest.approx(4.86)
    # The panel: three by three, the gap wider than the overhang.
    assert board.panel_size() == (285.0, 198.0) and len(board.boards()) == 9
    assert board.PANEL["gap"] > max(c.overhang for c in board.CONNECTORS.values())
    assert board.seat("usb2", 0, 0) == pytest.approx((10 + 79.15, 10 + 9.0, 0.0))
    assert board.seat("rj45", 2, 1) == pytest.approx((10 + 2 * 90 + 77.325, 10 + 61 + 45.75, 0.0))
    # The small header: 2.65 mm behind the network jack, 1.1 mm off the end of the 40-pin header.
    poe, header = board.CONNECTORS["poe"], board.CONNECTORS["header"]
    assert rj45.x[0] - poe.x[1] == pytest.approx(2.65) and poe.x[0] - header.x[1] == pytest.approx(1.1)
    # The grips: the USB stacks by front and back, the network jack by its sides, the long
    # header across its 5 mm — nothing gripped is wider than the gripper opens.
    assert {key: c.grip for key, c in board.CONNECTORS.items()} == {
        "rj45": "y", "usb3": "x", "usb2": "x", "header": "y", "poe": "x"}
    assert rj45.gripped == pytest.approx(15.51) and usb2.gripped == pytest.approx(17.7) and header.gripped == 5.0
    assert max(c.gripped for c in board.CONNECTORS.values()) < 50.0 - 2 * 3.0
    # The trays: one panel's worth of each connector, with room between two for a finger and
    # its opening the way the gripper closes, and for its width the other way.
    assert set(board.TRAYS) == set(board.CONNECTORS)
    for key, tray in board.TRAYS.items():
        connector = board.CONNECTORS[key]
        gaps = [tray.pitch[k] - connector.size[k] for k in range(2)]
        along, across = (gaps[0], gaps[1]) if connector.grip == "x" else (gaps[1], gaps[0])
        assert len(tray.places()) == len(board.boards())
        assert along >= 8.0 + 2 * 3.0 and across >= 8.0, key
        middle = [sum(tray.place(i, j)[k] for i, j in tray.places()) for k in range(2)]
        assert middle == pytest.approx([0.0, 0.0])
    assert board.m(85.0) == 0.085 and board.m(1.0, 2.0) == (0.001, 0.002)


# ---------------------------------------------------------------------- the bake
def test_one_robot_two_arms_three_programs(station) -> None:
    demo, cell, tl = station
    assert cell.robot.groups == ["left", "right"] and cell.robot.dof == 16
    assert tl.sequences == ["station", "left", "right"] and tl.robots == [demo.ROBOT]
    assert [len(cell.parts[arm]) for arm in demo.ARMS] == [9, 9]
    assert tl.signal("station/done").value_at(tl.duration)
    assert tl.duration < 90.0


def test_every_connector_goes_into_its_holes_and_leaves_with_the_panel(station) -> None:
    demo, cell, tl = station
    rows = demo.fits([cell.station], tl)
    assert len(rows) == 18 and {row["part"].rsplit("_", 1)[0] for row in rows} == {"usb3", "usb2"}
    for row in rows:
        assert row["checks"] == {"position": "pass", "tilt": "pass", "seated": "pass", "turn": "pass"}, row
        assert row["offset_mm"] < 0.05 and abs(row["height_mm"]) < 0.05 and abs(row["turn_deg"]) < 0.05
    # The panel indexes on by one pitch with every connector standing in it.
    start, end = tl.object_pose("panel", 0.0)[0], tl.object_pose("panel", tl.duration)[0]
    assert end[1] - start[1] == pytest.approx(2 * demo.PITCH, abs=1e-6)
    for arm in demo.ARMS:
        for name in cell.parts[arm]:
            x, y, z = cell.seats[name]
            assert tl.object_pose(name, tl.duration)[0] == pytest.approx((x, y + demo.PITCH, z), abs=1e-4)


def test_the_arms_take_turns_over_the_panel(station) -> None:
    demo, _cell, tl = station
    grants = {arm: tl.signal(f"{arm}/grant").high_spans() for arm in demo.ARMS}
    assert [len(grants[arm]) for arm in demo.ARMS] == [9, 9]
    assert _overlap(grants["left"], grants["right"]) == 0.0
    # An arm is low over the line only inside its own turn.
    for arm in demo.ARMS:
        low = tl.signal(f"{arm}/in_line").high_spans()
        assert len(low) == 9 and _overlap(low, grants[arm]) == pytest.approx(sum(b - a for a, b in low), abs=0.05)
    # The turns do not make it one arm at a time: they pick while the other sets.
    moves = {arm: [(a, b) for _name, a, b in tl.moves(demo.ROBOT, group=arm)] for arm in demo.ARMS}
    assert _overlap(moves["left"], moves["right"]) > 0.4 * tl.duration


def test_the_conveyor_and_the_arms_are_interlocked(station) -> None:
    demo, cell, tl = station
    runs = tl.signal("conveyor").high_spans()
    assert len(runs) == 2
    for arm in demo.ARMS:
        assert _overlap(runs, tl.signal(f"{arm}/in_line").high_spans()) == 0.0
    # Every carry falls inside the time the panel stands in place.
    in_place = tl.signal("panel/in_place").high_spans()
    work = tl.step_span("station/work")
    assert len(in_place) == 1 and in_place[0][0] <= work.start and work.end <= in_place[0][1]
    for arm in demo.ARMS:
        for placement in cell.placements[arm]:
            carry = tl.step_span(f"{arm}/{placement.steps['carry']}")
            assert work.start <= carry.start and carry.end <= work.end
    # ... and the conditions are rows of the interlock table, not conventions.
    table = cell.scene.interlocks(["station"]).rows
    indexes = [r for r in table if r["output"] == f"conveyor: advance {demo.PITCH:g}"]
    assert len(indexes) == 2 and all("NOT left/in_line AND NOT right/in_line" in r["condition"] for r in indexes)
    left = cell.scene.interlocks(["left"]).rows
    first = cell.placements["left"][0]
    carry = next(r for r in left if r["step"] == first.steps["carry"])
    assert "left/grant AND panel/in_place" in carry["condition"]
    grip = next(r for r in left if r["step"] == first.steps["grip"])
    assert grip["output"].endswith(f"({demo.ROBOT}/left)")


def test_the_robot_touches_nothing_but_the_connector_in_its_hand(station) -> None:
    demo, cell, tl = station
    before = list(cell.scene.joint_positions)
    nearest, when, what = demo.closest_approach(cell, tl)
    # The nearest it comes is its fingertips over the plate a connector stands on.
    assert 0.0015 < nearest < 0.0025, (nearest, when, what)
    assert what in ("panel", "tray/left_usb3", "tray/right_usb2")
    assert cell.scene.joint_positions == before


def test_without_the_arbiter_the_arms_meet_over_the_panel() -> None:
    pytest.importorskip("huggingface_hub")
    import tht_insertion_demo as demo

    with pytest.raises(ValueError) as caught:
        try:
            demo.bake(arbitrated=False)
        except ValueError as err:
            if "cannot reach the catalog dataset" in str(err):
                pytest.skip(f"catalog unavailable: {err}")
            raise
    message = str(caught.value)
    assert "arms `left` and `right` of `yumi` collide at t = " in message
    assert math.isfinite(float(message.split("t = ")[1].split("s")[0]))

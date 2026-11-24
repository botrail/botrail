"""`examples/casting/case_machining_cell_demo.py` — the converter case
machined: two Haas VF-2 facing each other, a FANUC M-20iD/25 between them
with two grippers on one flange, a turn-over unit, a Sugino parts washer
and a belt out (DF3 of the die-cast factory plan).

What the cell is for. The part: each operation alone makes its own
drawing inside the takt, and the casting the arm really carries through
both machines comes out as the design within ±0.05 mm. The takt: a part
every 86 s or sooner, with every station fed by the one arm. The room:
the arm goes in under two raised window leaves and through a front door,
and nothing meets anything. A setup stood wrong: a work zero entered 2 mm
high is metal left on, by volume. And the documents, the acceptance test,
and what the picture of it costs to send and to write.

The machines, the arm and the cell's catalog articles are read from the
published catalog, or from a local catalog build named by
`BOTRAIL_CATALOG_BUILD`; the washer's pack where the catalog has it, the
same figures typed into the example where it has not.
"""

import math
import sys
from pathlib import Path

import botrail as bt
import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "casting"))

import _converter_case as case
import _machining_equipment as tooling
import case_machining_cell_demo as demo

TAKT = 86.0                   # the casting cell behind makes a casting every 86 s
CM3 = 1e-6


def stood(**options):
    """The cell built, taught and programmed. Only reading the catalog
    may skip — what the cell does with what it read is the test."""
    pytest.importorskip("huggingface_hub")
    try:
        for ref in (demo.MACHINE, demo.ARM, demo.CONTROLLER, demo.BELT, demo.STAND, demo.FENCE, demo.CURTAIN):
            if demo.local_pack(ref) is None:
                bt.catalog_package(ref)
    except Exception as err:  # noqa: BLE001 - any fetch/parse failure skips
        pytest.skip(f"catalog unavailable: {err}")
    cell = demo.build(**options)
    demo.teach(cell)
    demo.program(cell)
    return cell


@pytest.fixture(scope="module")
def cell():
    return stood()


@pytest.fixture(scope="module")
def runs(cell):
    return demo.dry_runs(cell)


@pytest.fixture(scope="module")
def baked(cell):
    return cell, demo.bake(cell)


@pytest.fixture(scope="module")
def made(baked):
    """The bake with its castings machined in it. This puts the display
    in the scene, so the tests that read the cell as it was built stand
    before the ones that ask for this."""
    cell, tl = baked
    return demo.cut(cell, tl)


def high(tl, lane: str) -> list[tuple[float, float]]:
    return tl.signal(lane).high_spans()


def up(quat) -> tuple[float, float, float]:
    """Where a casting's own +Z — out of its opening — points."""
    x, y, z, w = quat
    return (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))


def test_each_operation_alone_makes_its_drawing_inside_the_takt(runs):
    first, second = runs["op10"], runs["op20"]
    # The first operation, on the casting as cast: the sealing face, the
    # bolt and dowel holes, the board bosses — and the far side as cast.
    assert first.duration == pytest.approx(67.8, abs=0.5) and first.duration < TAKT
    cut = first.machining
    assert cut.ok and not cut.issues and cut.tolerance == pytest.approx(demo.TOLERANCE)
    assert (cut.gouge_volume, cut.excess_volume) == (0.0, 0.0)
    assert {tool: volume / CM3 for tool, volume in cut.by_tool().items()} == pytest.approx(
        {1: 12.00, 2: 3.84, 3: 0.45, 4: 0.51}, abs=0.02)
    assert cut.initial_volume == pytest.approx(bt.casting.measure(case.asset("as_cast")).volume, rel=1e-6)
    # The two dowel holes are what a 6 mm drill takes to their depth.
    assert cut.by_tool()[3] == pytest.approx(2 * math.pi * 0.003 ** 2 * case.DOWEL["depth"] * 1e-3, rel=0.02)
    # The second, on the first one's part as drawn: the pads and the ports.
    assert second.duration == pytest.approx(33.5, abs=0.5) and second.duration < TAKT
    cut = second.machining
    assert cut.ok and not cut.issues and (cut.gouge_volume, cut.excess_volume) == (0.0, 0.0)
    assert {tool: volume / CM3 for tool, volume in cut.by_tool().items()} == pytest.approx(
        {1: 0.77, 2: 1.45, 3: 2.68}, abs=0.02)
    assert cut.initial_volume == pytest.approx(bt.casting.measure(case.asset("op10")).volume, rel=1e-6)
    # What is left is the part: 1.905 kg, 59 g of it gone as chips.
    assert cut.remaining_volume * case.DENSITY == pytest.approx(1.905, abs=0.002)
    chips = (first.machining.removed_volume + cut.removed_volume) * case.DENSITY
    assert chips * 1e3 == pytest.approx(58.6, abs=0.3)
    # Each program ends by running the cell: clamps, window, the arm's two calls.
    for run in (first, second):
        assert [code for _, code in run.functions()] == [71, 180, demo.CALL, 70, demo.LEAVE, 181]


def test_the_cell_makes_a_part_a_takt(baked):
    cell, tl = baked
    a, b, washer = cell.hs["a"], cell.hs["b"], cell.hs["wash"]
    # The first machine sets the pace: from one call of the arm to the next.
    takt = demo.takt(tl)
    assert takt == pytest.approx(78.2, abs=1.0) and takt < TAKT
    calls = tl.signal(a.signal(f"m{demo.CALL}")).rising_edges()
    assert len(calls) == demo.RUN
    assert [later - earlier for earlier, later in zip(calls, calls[1:])] == pytest.approx([takt] * (demo.RUN - 1), abs=0.05)
    # Each machine holds a casting for its program and is fed again within
    # the takt: an exchange is a few seconds of the arm's.
    on_a, on_b = demo.clamps(cell, tl, "a"), demo.clamps(cell, tl, "b")
    assert len(on_a) == len(on_b) == demo.RUN + 1
    for (_, let_go), (held, _) in zip(on_a, on_a[1:]):
        assert 4.0 < held - let_go < 8.0
    # The second machine and the washer wait for the first, not it for them.
    assert all(later - earlier == pytest.approx(takt, abs=0.05)
               for lane in (b.signal(f"m{demo.CALL}"), washer.signal("ready"))
               for earlier, later in zip(tl.signal(lane).rising_edges()[1:], tl.signal(lane).rising_edges()[2:]))
    washes = high(tl, washer.signal("running"))
    assert len(washes) == demo.RUN + 1
    assert all(end - start == pytest.approx(demo.WASH_S + 1.0, abs=0.05) for start, end in washes[1:-1])
    # The rotor turns each part over once, between the two machines.
    turned = high(tl, "flip/turned")
    assert len(turned) == demo.RUN
    for k, (start, _) in enumerate(turned):
        assert on_a[k][1] < start < on_b[k + 1][0]
    # Four finished parts stand on the belt, each a pitch behind the last.
    out = demo.on_the_belt(cell, tl)
    assert out == ["part/0", "part/1", "part/2", "part/3"]
    along = [tl.object_pose(name, tl.duration)[0][1] for name in out]
    assert [later - earlier for earlier, later in zip(along, along[1:])] == pytest.approx([demo.BELT_PITCH] * 3, abs=0.005)
    # … and the two the run did not reach are still on the pallet.
    for name in ("part/7", "part/8"):
        with pytest.raises(ValueError, match="is not tracked"):
            tl.object_pose(name, tl.duration)
    # The arm is the one that waits: a third of the cycle moving.
    assert 0.25 < tl.utilization(demo.ROBOT) < 0.45
    assert tl.utilization(cell.machines["a"].axes) > 0.80


def test_a_casting_goes_through_every_station_and_is_never_free(baked):
    cell, tl = baked
    hero = demo.HERO
    on_a, on_b = demo.clamps(cell, tl, "a"), demo.clamps(cell, tl, "b")
    held_a, held_b = on_a[demo.ON_A.index(hero)], on_b[demo.ON_B.index(hero)]
    seat = {tag: cell.seats[tag][0] for tag in ("a", "b", "slot_0", "belt")}
    # Off the pallet, opening up; on the first machine the same way up; on
    # the second turned over; out on the belt as it left the washer.
    start, quat = tl.object_pose(hero, 0.0)
    assert start == pytest.approx(seat["slot_0"], abs=1e-6) and up(quat) == pytest.approx((0.0, 0.0, 1.0), abs=1e-6)
    # Clamped, it rides the table: where the arm set it down at first …
    at, quat = tl.object_pose(hero, held_a[0] + 0.5)
    assert at == pytest.approx(seat["a"], abs=5e-4) and up(quat) == pytest.approx((0.0, 0.0, 1.0), abs=1e-4)
    at, quat = tl.object_pose(hero, held_b[0] + 0.5)
    assert at == pytest.approx(seat["b"], abs=5e-4) and up(quat) == pytest.approx((0.0, 0.0, -1.0), abs=1e-4)
    # … and under the spindle while the program runs.
    assert math.dist(tl.object_pose(hero, sum(held_a) / 2)[0], seat["a"]) > 0.05
    washes = high(tl, cell.hs["wash"].signal("running"))
    washed = next(span for span in washes if span[0] > held_b[1])
    at, quat = tl.object_pose(hero, sum(washed) / 2)
    assert at == pytest.approx(cell.seats["wash"][0], abs=5e-4) and up(quat) == pytest.approx((0.0, 0.0, -1.0), abs=1e-4)
    end, quat = tl.object_pose(hero, tl.duration)
    assert end[2] == pytest.approx(seat["belt"][2], abs=1e-4) and up(quat) == pytest.approx((0.0, 0.0, -1.0), abs=1e-4)
    # In between it is carried: nothing a casting does is a jump.
    for name in cell.parts[:7]:
        steps = [tl.object_pose(name, k * 0.02)[0] for k in range(int(tl.duration / 0.02) + 1)]
        assert max(math.dist(p, q) for p, q in zip(steps, steps[1:])) < 0.10, name
    # A gripper closes before it has the part, and has it only while closed:
    # taken while the jaws still moved, the part would ride a jaw in.
    joints = cell.scene.robot_of(demo.ROBOT).joint_names
    for tag in ("a", "b"):
        jaw = joints.index(f"hand_{tag}_grip")
        spans = high(tl, f"hand/{tag}")
        assert len(spans) >= demo.RUN * 2
        for start, end in spans:
            closed = tl.sample(start, demo.ROBOT)[jaw]
            assert closed < tooling.OPEN - 0.02
            assert tl.sample((start + end) / 2, demo.ROBOT)[jaw] == pytest.approx(closed, abs=1e-9)
            assert tl.sample(max(start - 0.02, 0.0), demo.ROBOT)[jaw] == pytest.approx(closed, abs=2e-3)


def test_nothing_meets_anything(baked):
    cell, tl = baked
    names = cell.scene.obstacle_names

    def to(*prefixes: str) -> float:
        return float(tl.min_clearance(to=[name for name in names if name.startswith(prefixes)], dt=0.05))

    # The forearm goes in under each raised window leaf with a finger's room.
    assert to("vf_a/side_door/leaf", "vf_b/side_door/leaf") > 0.025
    # The machines' walls, and the washer's with its two leaves open either
    # side of the hand; the fence; the rotor's frame.
    assert to("vf_a/shell", "vf_b/shell", "washer/front_door", "washer/shell") > 0.08
    assert to("fence_") > 0.15 and to("flip/") > 0.30
    # The smallest room in the cycle is a casting a moment off what it stood on.
    clearance = tl.min_clearance(dt=0.05)
    assert 0.001 < float(clearance) < 0.004
    # The arm never reaches through the light curtain of the pallet's bay.
    assert high(tl, "pallet_gate") == []


def test_a_work_zero_entered_high_is_metal_left_on(runs):
    """An edge finder read 2 mm above the sealing face: nothing crashes,
    the program runs to the end — and the first part is wrong, which only
    the comparison with its drawing says."""
    wrong = stood(shape=False, setup="g54_high")
    scene, a = wrong.scene, wrong.machines["a"]
    run = bt.nc.check(scene, a, "op10", stock=demo.ON_A[0], fixtures=wrong.fixtures["a"], shape=case.asset("as_cast"),
                      design=case.asset("op10"), tolerance=demo.TOLERANCE)
    cut, good = run.machining, runs["op10"].machining
    assert not cut.ok and not cut.issues
    assert run.duration == pytest.approx(runs["op10"].duration, abs=0.1)       # the same program, 2 mm less of rapids
    # The face mill passes over the flange in the air — the 0.8 mm it was
    # to take is still there — and every hole is 2 mm short.
    by_tool = cut.by_tool()
    assert 1 not in by_tool and all(by_tool[tool] < good.by_tool()[tool] for tool in (2, 3, 4))
    assert cut.removed_volume / CM3 == pytest.approx(4.33, abs=0.03)
    assert cut.gouge_volume == 0.0
    # What is left on is what was not taken, less the ±0.05 mm the
    # comparison allows over the faces.
    missing = good.removed_volume - cut.removed_volume
    assert 0.90 * missing < cut.excess_volume < missing and cut.excess_volume / CM3 == pytest.approx(11.7, abs=0.3)
    lo, hi = cut.excess_bounds
    assert hi[2] * 1e3 == pytest.approx(0.8, abs=0.05)         # up to the cast face, 0.8 mm proud of the drawing's
    assert "left over" in cut.summary() and "the part is the design" not in cut.summary()
    # The setup sheet of the same run says where the zero stands.
    sheet = bt.nc.setup_sheet(scene, a, "op10", stock=demo.ON_A[0], fixtures=wrong.fixtures["a"], run=run)
    assert "mm³ left over" in sheet
    # … 1.2 mm over the cast face, where the right one is 0.8 mm under it.
    assert "| G54 | X-181.000 Y-211.500 Z-472.500 | X+0.000 Y+0.000 Z+51.850 |" in sheet
    with pytest.raises(ValueError, match="setup is one of"):
        demo.build(setup="g55_low")


def test_the_washer_stands_on_its_pack_as_on_the_examples_own_figures(cell, monkeypatch):
    """The washer's pack is the same machine as the figures typed into
    the example for where the catalog has none."""
    # The catalog has it (published 2026-11-23): the cell stands on the pack.
    assert demo.washer_pack() is not None
    monkeypatch.setattr(demo, "washer_pack", lambda catalog_root=None: None)
    typed = demo.build(shape=False)
    for name in cell.scene.obstacle_names:
        if name.startswith("washer/"):
            for corner, same in zip(typed.scene.obstacle_bounds(name), cell.scene.obstacle_bounds(name)):
                assert corner == pytest.approx(same, abs=1e-9), name
    # … and the same lines on the bill: the machine and its two leaves
    # (its control is named when the cell is programmed).
    rows = lambda scene: {row["names"][0]: (row["category"], row["manufacturer"], row["model"], row["qty"])  # noqa: E731
                          for row in scene.bom().rows
                          if row["names"][0].startswith("washer") and row["names"][0] != "washer/cnc"}
    assert rows(typed.scene) == rows(cell.scene) and len(rows(typed.scene)) == 2


def test_what_the_bill_does_not_name_is_made_for_the_cell(baked):
    cell, _ = baked
    rows = cell.scene.bom().rows
    by = {row["names"][0]: row for row in rows}
    assert (by["vf_a"]["manufacturer"], by["vf_a"]["model"], by["vf_a"]["qty"]) == ("Haas Automation", "VF-2", 2)
    assert (by[demo.ROBOT]["manufacturer"], by[demo.ROBOT]["model"]) == ("FANUC", "M-20iD/25")
    assert (by["arm/tool"]["manufacturer"], by["arm/tool"]["model"], by["arm/tool"]["qty"]) == ("SMC", "MHL2-32D", 2)
    washer = by["washer"]
    assert (washer["category"], washer["manufacturer"], washer["model"]) == (
        "machine.washer", "Sugino Machine", "JCC 104 WIDE")
    doors = by["washer/front_door/left"]
    assert (doors["category"], doors["manufacturer"], doors["qty"]) == ("machine_tool.door", "Sugino Machine", 2)
    # Each machine's control is the machine's own, and named as such.
    assert (by["vf_a/cnc"]["model"], by["vf_a/cnc"]["qty"]) == ("Next Generation Control", 2)
    assert (by["washer/cnc"]["manufacturer"], by["washer/cnc"]["model"]) == ("FANUC", "0i-MF Plus")
    assert by["arm_ctrl"]["model"].startswith("R-30iB Plus")
    # The mechanisms of the machines are not arms on the bill.
    assert not any(name.startswith(("vf_a/axes", "vf_b/axes", "flip/rotor")) for name in by)
    # What has no maker is what an integrator makes or the plant supplies.
    unnamed = {row["category"] for row in rows if not row["manufacturer"]}
    assert unnamed == {"structure.pedestal", "pallet", "machine.turnover", "fixture.machining", "carrier.tray",
                       "workpiece"}
    assert by["part"]["qty"] == len(cell.parts) == 9
    assert by["part"]["attributes"]["mass_kg"] == pytest.approx(1.964, abs=0.002)


def test_the_documents_come_out_of_the_cell(baked, runs, tmp_path):
    cell, tl = baked
    files, sheet = demo.deliver(cell, tl, tmp_path, runs, fat=False)
    assert sheet is None
    assert {path.name for path in files} == {
        "case_machining_op10.nc", "case_machining_op10_setup.md", "case_machining_op20.nc",
        "case_machining_op20_setup.md", "case_machining_interlocks.md", "case_machining_handshake.md",
        "case_machining_bom.md", "case_machining_bom.csv", "case_machining_io.csv", "case_machining_layout.svg",
        "case_machining.botrail"}
    assert all(path.stat().st_size > 0 for path in files)
    # The setup sheets: the machine, the tools as they stand in the
    # spindle, the zero on the casting, and the dry run against the drawing.
    first = (tmp_path / "case_machining_op10_setup.md").read_text()
    assert first.startswith("# VF-2 (first machine) — CC-320 converter case, OP10\n")
    assert "- Machine: Haas Automation VF-2 (`vf_a/axes`)" in first
    for tool in ("| T1 | 20 mm flat end mill |", "| T2 | 5 mm drill |", "| T3 | 6 mm drill |", "| T4 | 3.3 mm drill |"):
        assert tool in first
    # The casting as it stands — a mesh, measured by its bounds — and the
    # work zero on the sealing face as drawn: 0.8 mm under the cast one.
    assert "- `part/2`: 320.0 x 200.0 x 101.3 mm" in first
    assert "Z+85.650 mm (top face 136.3 mm above the table)" in first
    assert "| G54 | X-181.000 Y-211.500 Z-474.500 | X+0.000 Y+0.000 Z+49.850 |" in first
    assert "- First part against the design: within ±0.05 mm." in first
    assert "M21 arm: part out, the next one in" in first and "M22 arm: let go and leave" in first
    second = (tmp_path / "case_machining_op20_setup.md").read_text()
    assert "(`vf_b/axes`)" in second and "| T3 | 10.5 mm drill |" in second
    assert "- First part against the design: within ±0.05 mm." in second
    # The part programs are the ones the machines ran.
    program = (tmp_path / "case_machining_op10.nc").read_text()
    assert program.startswith("%\nO01010 (CC-320 OP10") and "N910 M21 (ARM" in program and "N930 M99" in program
    # The interlock tables of the two machines and the washer.
    interlocks = (tmp_path / "case_machining_interlocks.md").read_text()
    for said in ("N905 M180 door open", "vf_a/cell_safe", "vf_b/cell_safe",
                 "washer/front_door/left/open AND washer/front_door/right/open"):
        assert said in interlocks
    # The handshake as it was baked: every wire between the arm and a machine.
    handshake = (tmp_path / "case_machining_handshake.md").read_text()
    for wire in ("vf_a/m21", "vf_a/m22", "vf_a/m_fin", "vf_b/m21", "washer/ready", "washer/exchange_done"):
        assert wire in handshake
    # The drawing names the machines; the project opens as the same cell.
    drawing = (tmp_path / "case_machining_layout.svg").read_text()
    assert "Converter case machining cell" in drawing and "vf_a" in drawing and "washer" in drawing
    back = bt.Scene.load_project(tmp_path / "case_machining.botrail")
    assert set(back.sequence_names) >= set(cell.programs)
    assert back.nc_program("op10") == cell.scene.nc_program("op10")


def test_the_cell_is_accepted(baked):
    cell, tl = baked
    horizon = round(tl.duration + 20.0, 1)
    rows = demo.fat_cases(cell, horizon)
    cases = [row for row in rows if row.source == "authored"]
    assert [row.name for row in cases] == ["the run: a part a takt", "the first machine's cell-safe wire broken"]
    # A row for every row of the two machines' interlock tables stands behind them.
    assert len(rows) - len(cases) > 20
    fat = bt.vc.run_fat(cell.scene, cases, cell.programs, horizon=horizon, title="Converter case machining cell FAT")
    sheet = fat.to_markdown()
    assert fat.ok, sheet
    # Not safe, the first machine alarms at its window and the arm waits there.
    assert demo.NOT_SAFE in sheet


def test_the_first_casting_off_the_pallet_comes_out_as_the_design(baked, made, runs):
    cell, tl = baked
    shown, first, second = made
    on_a, on_b = demo.clamps(cell, tl, "a"), demo.clamps(cell, tl, "b")
    held_a, held_b = on_a[demo.ON_A.index(demo.HERO)], on_b[demo.ON_B.index(demo.HERO)]
    # Cut where the arm put it, in the stretch each machine held it for.
    assert held_a[0] < first.cut_span[0] < first.cut_span[1] < held_a[1]
    assert held_b[0] < second.cut_span[0] < second.cut_span[1] < held_b[1]
    # What each machine took is what its dry run took, to what the arm's
    # placing leaves of a face cut: a few hundredths of a cubic centimetre.
    assert first.removed_volume / CM3 == pytest.approx(runs["op10"].machining.removed_volume / CM3, abs=0.05)
    assert second.removed_volume / CM3 == pytest.approx(runs["op20"].machining.removed_volume / CM3, abs=0.02)
    assert second.initial_volume == pytest.approx(first.remaining_volume, rel=1e-9)
    # … and the part is the design.
    assert second.ok and second.tolerance == pytest.approx(demo.TOLERANCE)
    assert (second.gouge_volume, second.excess_volume) == (0.0, 0.0)
    assert "the part is the design within ±0.05 mm" in second.summary()
    assert second.remaining_volume * case.DENSITY == pytest.approx(1.905, abs=0.002)
    # Nothing the cell verifies has changed for the picture.
    assert shown.duration == tl.duration
    assert float(shown.min_clearance(dt=0.05)) == pytest.approx(float(tl.min_clearance(dt=0.05)))


def test_the_castings_are_seen_as_each_operation_leaves_them(baked, made):
    cell, tl = baked
    shown, first, second = made
    scene = cell.scene
    hero = demo.HERO
    stages = [name for name in scene.obstacle_names if name.startswith(f"{hero}_cut/")]
    # The hero: as cast, then cut stage by stage on the first machine, the
    # first operation's part across the rotor, and stage by stage on the second.
    assert stages[0] == f"{hero}_cut/raw" and len(stages) > 25
    assert not scene.obstacle_visible(hero) and scene.obstacle_enabled(hero)
    assert not any(scene.obstacle_enabled(name) for name in stages)
    for t in (0.0, first.cut_span[0] + 5.0, (first.cut_span[1] + second.cut_span[0]) / 2,
              second.cut_span[0] + 5.0, shown.duration):
        drawn = [name for name in stages if shown.object_visible(name, t)]
        assert len(drawn) == 1, (t, drawn)
        assert shown.object_pose(drawn[0], t)[0] == pytest.approx(shown.object_pose(hero, t)[0], abs=1e-9)
    assert shown.object_visible(stages[0], first.cut_span[0] - 1.0)
    assert shown.object_visible(stages[-1], shown.duration)
    # The others change shape where a machine lets go of them: the casting
    # after the hero is as cast on the pallet, the first operation's part
    # from the first machine on, the finished part from the second.
    after = "part/4"
    on_a, on_b = demo.clamps(cell, tl, "a"), demo.clamps(cell, tl, "b")
    let_go_a, let_go_b = on_a[demo.ON_A.index(after)][1], on_b[demo.ON_B.index(after)][1]
    pictures = [name for name in scene.obstacle_names if name.startswith(f"{after}_cut/")]
    assert pictures == [f"{after}_cut/raw", f"{after}_cut/m000", f"{after}_cut/m001"]
    for t, picture in ((let_go_a - 1.0, pictures[0]), (let_go_a + 1.0, pictures[1]), (let_go_b - 1.0, pictures[1]),
                       (let_go_b + 1.0, pictures[2]), (shown.duration, pictures[2])):
        assert [name for name in pictures if shown.object_visible(name, t)] == [picture], t
    # The two that began on the machines began machined.
    assert [name for name in scene.obstacle_names if name.startswith("part/0_cut/")] == ["part/0_cut/m000"]
    assert shown.object_visible("part/0_cut/m000", 0.0)


def test_the_picture_is_sent_and_written_within_what_a_cell_may_cost(made, tmp_path):
    """A part cut stage by stage is many pictures, each on screen for a
    moment of five and a half minutes: the cell's whole picture stays
    under 100 MB on the wire to the studio, and as the USD the demo
    writes (30 frames a second, with the meshes beside it)."""
    shown, _, _ = made
    wire = shown._wire_json()
    assert len(wire) < 100e6, f"{len(wire) / 1e6:.1f} MB on the wire"

    def written(fps: int) -> int:
        out = tmp_path / f"cell{fps}.usdc"
        shown.export_usd(out, fps=fps)
        beside = tmp_path / f"cell{fps}_assets"
        return out.stat().st_size + sum(f.stat().st_size for f in beside.rglob("*") if f.is_file())

    demo_rate, twice = written(30), written(60)
    assert demo_rate < 80e6, f"{demo_rate / 1e6:.1f} MB of USD at 30 fps"
    # Twice the frames is not twice the file: what stands still is written once.
    assert demo_rate < twice < 1.8 * demo_rate

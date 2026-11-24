"""`examples/casting/inspection_cell_demo.py` — the converter case leak
tested, looked at, marked and packed: a FANUC M-10iD/12 between a belt
in, two leak test fixtures with a Cosmo LS-R902 each, a camera, a laser
marking station, four bins on a pallet and a belt out for what failed
(DF4 of the die-cast factory plan).

What the cell is for. The test: one its tester can be set to, held down
against its own pressure, reading what each casting really leaks. The
takt: a part every 39 s as they come, with room to spare. The history: a
row a part, written by the cell's own control, and true — the part is
where its row says, and measured what it leaks. A porous casting: out on
the belt for what failed, never onto the pallet, and no number spent on
it. And the room, the bill, the documents and the acceptance test.

The arm and the cell's catalog articles are read from the published
catalog, or from a local catalog build named by `BOTRAIL_CATALOG_BUILD`;
the leak tester's pack where the catalog has it, the same figures typed
into the example where it has not.
"""

import sys
from pathlib import Path

import botrail as bt
import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "casting"))

import _inspection_equipment as gear
import inspection_cell_demo as demo

TAKT = 43.0                   # the casting cell makes a casting every 43 s at the most


def stood(**options):
    """The cell built, taught and programmed. Only reading the catalog
    may skip — what the cell does with what it read is the test."""
    pytest.importorskip("huggingface_hub")
    try:
        for ref in (demo.ARM, demo.CONTROLLER, demo.BELT, demo.BIN, demo.FENCE, demo.CURTAIN, demo.SENSOR, demo.SWITCH,
                    demo.CABINET):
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
def baked(cell):
    return cell, demo.bake(cell)


@pytest.fixture(scope="module")
def porous(cell):
    return cell, demo.bake(cell, scenario="pore")


def high(tl, lane: str) -> list:
    return tl.signal(lane).high_spans()


def test_the_leak_test_is_one_the_tester_can_be_set_to(cell, monkeypatch):
    # The air the test fills, off the drawing: the part's inside less the
    # filler block, and the fixture's passages — and the tester's own share.
    inside = 289.4 * 169.4 * 84.5 / 1e3
    filler = 270 * 150 * 58 / 1e3
    assert demo.work_volume_ml() == pytest.approx(inside - filler + 50.0, abs=0.5)
    assert demo.equivalent_volume_ml() == pytest.approx(1856.0, abs=1.0)
    # 2.0 mL/min over 6 s reads 10.9 Pa: inside the 10–100 Pa its maker asks a limit to read.
    assert demo.limit_pa() == pytest.approx(2.0 / demo.equivalent_volume_ml() / 60 * 1.013e5 * 6.0)
    assert 10.0 < demo.limit_pa() < 100.0 and demo.limit_pa() == pytest.approx(10.9, abs=0.05)
    assert demo.ml_min(demo.limit_pa()) == pytest.approx(demo.LIMIT_ML)
    timers = demo.TIMERS
    assert (timers["CHG"], timers["BAL1"], timers["BAL2"]) == (5.0, 5.0, 1.0) and sum(timers.values()) == 18.0
    # Its figures: the L regulator's range holds the test pressure.
    figures = cell.fixtures["a"]["figures"]
    assert figures["range_kpa"] == (10.0, 100.0) and figures["size"] == pytest.approx((0.282, 0.382, 0.203))
    demo.settable(figures)
    # The seal head holds the part down 1.36 times over; at 80 kPa it would not, and the cell says so.
    assert demo.hold_down(demo.TEST_KPA) == pytest.approx(3927.0 / 2895.2, abs=0.005)
    with pytest.raises(ValueError, match="lifts the part with 4632 N and the seal head presses with 3927 N"):
        demo.hold_down(80.0)
    # A pressure outside the regulator's range, a time it cannot be set to: refused by name.
    monkeypatch.setattr(demo, "TEST_KPA", 120.0)
    with pytest.raises(ValueError, match=r"120 kPa is outside the LS-R902's L range \(10 to 100 kPa\)"):
        demo.settable(figures)
    monkeypatch.setattr(demo, "TEST_KPA", 50.0)
    monkeypatch.setitem(demo.TIMERS, "BAL2", 1.05)
    with pytest.raises(ValueError, match="BAL2 = 1.05 s is not a time the LS-R902 can be set to"):
        demo.settable(figures)


def test_a_part_leaves_every_39_s_tested_marked_and_packed(baked):
    cell, tl = baked
    rows = demo.history(cell, tl)
    assert tl.duration == pytest.approx(361.8, abs=1.0)
    assert len(rows) == len(cell.parts) == demo.RUN == 8
    # As they come, 39 s apart — inside the casting cell's 43 s — with the arm
    # under 20 s on any one round, and a fixture ready 21 s after it is loaded.
    assert demo.takt(tl) == pytest.approx(39.3, abs=0.5) and demo.takt(tl) < TAKT
    assert demo.busy(tl) == pytest.approx(17.8, abs=0.5)
    assert demo.test_seconds(tl) == pytest.approx(21.0, abs=0.05)
    assert 0.20 < tl.utilization(demo.ROBOT) < 0.35
    # Every one passed, in the order they came, the two fixtures turn about.
    assert [row["shot"] for row in rows] == [demo.SHOT0 + k for k in range(8)]
    assert [row["result"] for row in rows] == ["OK"] * 8
    assert "".join(row["fixture"] for row in rows) == "ABABABAB"
    assert [row["serial"] for row in rows] == [f"CC320-{k + 1:04d}" for k in range(8)]
    assert [row["seat"] for row in rows] == list(range(1, 9))
    # The tester ran its stages for each: 18 s busy, eight times over the two.
    busy = high(tl, "leak_a/busy") + high(tl, "leak_b/busy")
    assert len(busy) == 8 and all(b - a == pytest.approx(18.0, abs=0.03) for a, b in busy)
    assert tl.word("leak_a/p").max() == pytest.approx(demo.TEST_KPA, abs=0.3)


def test_the_history_is_true(baked):
    """What the control wrote down against what is: each part in the bin
    its row names, and read at what it really leaks."""
    cell, tl = baked
    rows, where = demo.history(cell, tl), demo.whereabouts(cell, tl)
    by_shot = {row["shot"]: row for row in rows}
    for k, name in enumerate(cell.parts):
        row = by_shot[cell.shots[name]]
        assert where[name] == row["bin"], name
        assert row["ml_min"] == pytest.approx(demo.LEAKS[k], abs=0.01), name
        assert row["pa"] == pytest.approx(demo.pa_per_s(demo.LEAKS[k]) * demo.TIMERS["DET"], abs=0.03), name
    # Two to a bin, the bins filled one after another.
    assert [where[name] for name in cell.parts] == ["bin_0", "bin_0", "bin_1", "bin_1", "bin_2", "bin_2", "bin_3", "bin_3"]
    assert int(tl.word("count.packed").final_value()) == 8 and int(tl.word("count.rejected").final_value()) == 0


def test_a_part_is_marked_behind_a_closed_shutter_and_held_only_by_closed_jaws(baked):
    cell, tl = baked
    # The marker: 3 s a part, the shutter at its closed end and the arm out for all of it.
    marks = high(tl, "laser/emitting")
    assert len(marks) == 8 and all(b - a == pytest.approx(demo.MARK_S, abs=0.03) for a, b in marks)
    closed, inside = tl.signal("mark/shutter/closed"), tl.signal("arm/in_mark")
    for start, end in marks:
        for t in (start, (start + end) / 2, end - 0.01):
            assert closed.value_at(t) and not inside.value_at(t)
    # The camera saw each part it was asked about.
    assert len(tl.signal("eye/ok").rising_edges()) == 8 and not tl.signal("eye/ng").rising_edges()
    # The jaws close before the hand has the part, and it has it only while they are closed.
    joints = cell.scene.robot_of(demo.ROBOT).joint_names
    jaw = joints.index(demo.GRIP_JOINT)
    spans = high(tl, "hand/hold")
    assert len(spans) == 3 * 8                        # off the belt, off a fixture, out of the marker's nest
    for start, end in spans:
        assert tl.sample(start, demo.ROBOT)[jaw] == pytest.approx(gear.GRIP, abs=1e-9)
        assert tl.sample((start + end) / 2, demo.ROBOT)[jaw] == pytest.approx(gear.GRIP, abs=1e-9)
        assert tl.sample(max(start - 0.02, 0.0), demo.ROBOT)[jaw] == pytest.approx(gear.GRIP, abs=2e-3)
    # Nothing a part does is a jump, once it is on the belt.
    for name in cell.parts[:3]:
        came = next(k * 0.02 for k in range(int(tl.duration / 0.02)) if tl.object_pose(name, k * 0.02)[0][2] > 0) + 0.02
        steps = [tl.object_pose(name, came + k * 0.02)[0] for k in range(int((tl.duration - came) / 0.02))]
        assert max(sum((a - b) ** 2 for a, b in zip(p, q)) ** 0.5 for p, q in zip(steps, steps[1:])) < 0.10, name


def test_nothing_meets_anything(baked):
    cell, tl = baked
    clearance = tl.min_clearance(dt=0.05)
    assert 0.005 < float(clearance) < 0.03
    # The arm never reaches out through the light curtain the pallet leaves by.
    assert not tl.signal("pallet_gate").rising_edges()


def test_a_porous_casting_goes_out_and_not_onto_the_pallet(porous):
    cell, tl = porous
    rows, where = demo.history(cell, tl), demo.whereabouts(cell, tl)
    bad = cell.parts[demo.PORE["part"]]
    row = next(row for row in rows if row["shot"] == cell.shots[bad])
    # Read at what it leaks, 2.75 times the limit: failed, not marked, out on the belt for what failed.
    assert row["ml_min"] == pytest.approx(5.5, abs=0.01) and row["pa"] > 2.7 * demo.limit_pa()
    assert (row["result"], row["serial"], row["bin"]) == ("NG leak", "", "")
    assert where[bad] == "belt out"
    # The other seven packed, and the numbers marked run on without a gap.
    assert sorted(where[name] for name in cell.parts if name != bad) == sorted(["bin_0"] * 2 + ["bin_1"] * 2 + ["bin_2"] * 2
                                                                               + ["bin_3"])
    assert [r["serial"] for r in rows if r["serial"]] == [f"CC320-{k + 1:04d}" for k in range(7)]
    assert int(tl.word("count.packed").final_value()) == 7 and int(tl.word("count.rejected").final_value()) == 1
    # It was seen on the belt out before it was written down and sent off.
    seen, strobes = high(tl, "out/seen"), tl.signal("log/strobe").rising_edges()
    assert len(seen) == 1 and seen[0][0] < strobes[2] < seen[0][1]
    # The tester said so: its fail lamp for the porous one alone, the camera never asked about it.
    assert len(high(tl, "leak_a/fail")) == 1 and not high(tl, "leak_b/fail")
    assert len(tl.signal("eye/ok").rising_edges()) == 7
    # And the takt held.
    assert demo.takt(tl) < TAKT


def test_the_tester_stands_on_its_pack_as_on_the_examples_own_figures(cell, monkeypatch):
    # The catalog has it (published 2026-11-23): the cell stands on the pack.
    assert demo.tester_pack() is not None and cell.fixtures["a"]["sold"] is not None
    monkeypatch.setattr(demo, "tester_pack", lambda catalog_root=None: None)
    typed = stood()
    assert typed.fixtures["a"]["sold"] is None
    for tag in ("a", "b"):
        body = cell.fixtures[tag]["tester"]
        ours, theirs = cell.scene.obstacle_bounds(body), typed.scene.obstacle_bounds(body)
        for a, b in zip(ours, theirs):
            assert a == pytest.approx(b, abs=1e-9)
    theirs = {row["names"][0]: row for row in typed.scene.bom().rows}["leak_a/tester/body"]
    ours = {row["names"][0]: row for row in cell.scene.bom().rows}["leak_a/tester/body"]
    assert (ours["manufacturer"], ours["model"], ours["qty"]) == (theirs["manufacturer"], theirs["model"], theirs["qty"])
    assert ours["catalog"] and not theirs["catalog"]
    assert demo.history(typed, demo.bake(typed)) == demo.history(cell, demo.bake(cell))


def test_what_the_bill_does_not_name_is_made_for_the_cell(baked):
    cell, _ = baked
    rows = cell.scene.bom().rows
    by = {row["names"][0]: row for row in rows}
    assert (by[demo.ROBOT]["manufacturer"], by[demo.ROBOT]["model"]) == ("FANUC", "M-10iD/12")
    assert (by["arm/tool"]["manufacturer"], by["arm/tool"]["model"], by["arm/tool"]["qty"]) == ("SMC", "MHL2-32D", 1)
    tester = by["leak_a/tester/body"]
    assert (tester["category"], tester["manufacturer"], tester["model"], tester["qty"]) == (
        "machine.leak_tester", "Cosmo Instruments", "LS-R902", 2)
    assert (by["marker"]["manufacturer"], by["marker"]["model"]) == ("Keyence", "MD-X2500A")
    assert (by["eye"]["manufacturer"], by["eye"]["model"]) == ("Keyence", "IV3-500CA")
    assert by["bin_0"]["model"] == "R-KLT 6422" and by["bin_0"]["qty"] == 4
    assert by["leak_a/seated"]["manufacturer"] == "OMRON" or by["leak_a/seated"]["manufacturer"].lower() == "omron"
    assert by["arm_ctrl"]["model"].startswith("R-30iB Plus")
    # What runs its own sequence is named as part of what it runs.
    assert (by["leak_a/tester"]["model"], by["leak_a/tester"]["qty"]) == ("LS-R902", 2)
    # The fixtures' seal heads are not arms on the bill.
    assert not any(name.startswith(("leak_a/head", "leak_b/head")) for name in by)
    # What has no maker is what an integrator makes or the plant supplies.
    unnamed = {row["category"] for row in rows if not row["manufacturer"]}
    assert unnamed == {"structure.pedestal", "pallet", "machine.leak_test", "machine.marking_station", "actuator.cylinder",
                       "structure.stop", "carrier.insert", "network.link", "workpiece"}
    assert by["part"]["qty"] == len(cell.parts) == 8
    assert by["part"]["attributes"]["mass_kg"] == pytest.approx(1.905, abs=0.002)


def test_the_documents_come_out_of_the_cell(baked, tmp_path):
    cell, tl = baked
    files, sheet = demo.deliver(cell, tl, tmp_path, fat=False)
    assert sheet is None
    assert sorted(f.name for f in files) == sorted([
        "inspection_leak_test.md", "inspection_history.md", "inspection_history.csv", "inspection_interlocks.md",
        "inspection_handshake.md", "inspection_bom.md", "inspection_bom.csv", "inspection_io.csv",
        "inspection_layout.svg", "inspection.botrail"])
    assert all(f.stat().st_size > 0 for f in files)
    history = (tmp_path / "inspection_history.md").read_text()
    assert "8 parts left: 8 packed, 0 out on the belt for what failed." in history
    assert "| 1 | 65.4 | 4121 | A | 1.7 | 0.31 | OK | OK | CC320-0001 | bin_0 | 1 |" in history
    table = (tmp_path / "inspection_history.csv").read_text().splitlines()
    assert len(table) == 9 and table[0].startswith("#,left at (s),shot,fixture,reading (Pa),leak (mL/min)")
    leak = (tmp_path / "inspection_leak_test.md").read_text()
    for line in ("| test pressure | 50 kPa |", "| limit, as the tester reads it | 10.9 Pa over 6.0 s |",
                 "| equivalent internal volume Ve | 1856 mL |", "| held down | 1.36 times over | at least 1.2 |",
                 "| 4123 | A | 2.3 | 0.42 | 21 % | OK |"):
        assert line in leak, line
    assert "A fixture's cycle, from the arm out of it to the part ready to be taken: 21.0 s" in leak
    # The interlock sheet: the marker emits only with the shutter at its closed end.
    interlocks = (tmp_path / "inspection_interlocks.md").read_text()
    assert "`(laser/trigger AND mark/shutter/closed)`" in interlocks
    assert "`(leak_a/loaded AND leak_a/seated AND NOT arm/in_a)`" in interlocks
    # The porous run's history says what happened to the porous one.
    porous = demo.history_sheet(cell, demo.bake(cell, scenario="pore"))
    assert "| 3 | 134.2 | 4123 | A | 30.0 | 5.50 | NG | — | — | belt out | — |" in porous


def test_the_cell_is_accepted(baked):
    cell, tl = baked
    horizon = round(tl.duration + 30.0, 1)
    rows = demo.fat_cases(cell, horizon)
    cases = [row for row in rows if row.source == "authored"]
    assert [row.name for row in cases] == ["the run: every part tested, marked and packed", "a porous casting",
                                           "the camera sees nothing", "a failed part is not seen on the belt out"]
    # A row for every row of the fixtures', the marking station's and the marker's interlock tables stands behind them.
    assert len(rows) - len(cases) > 30
    fat = bt.vc.run_fat(cell.scene, cases, cell.programs, horizon=horizon, title="Converter case inspection cell FAT")
    sheet = fat.to_markdown()
    assert fat.ok, sheet
    assert "shot 4123: 5.50 mL/min, NG leak, belt out; 7 packed" in sheet
    assert "0 packed, 2 out on the belt for what failed" in sheet


def test_no_second_part_is_set_on_a_fixture_that_holds_one(baked):
    """The handshake's wire lost — the fixture never hears that it is
    loaded: it stands with the part on it, and the arm, which believes a
    seat's switch before a fixture's word, takes the next parts to the
    other one. (The derived row that found it: before, the arm set a
    second part down on the first.)"""
    cell, tl = baked
    rows = [row for row in bt.vc.interlock_tests(cell.scene, "leak_a", sequences=cell.programs)
            if row.name.startswith(("IL-02", "IL-03"))]
    assert len(rows) == 2
    for row in rows:
        row.for_ = demo.GATE_S
    fat = bt.vc.run_fat(cell.scene, rows, cell.programs, horizon=round(tl.duration + 30.0, 1), title="a lost handshake")
    assert fat.ok, fat.to_markdown()


def test_the_picture_is_sent_and_written_within_what_a_cell_may_cost(baked, tmp_path):
    cell, tl = baked
    wire = tl._wire_json()
    assert len(wire) < 100e6, f"{len(wire) / 1e6:.1f} MB on the wire"
    out = tmp_path / "cell.usdc"
    tl.export_usd(out, fps=30)
    written = out.stat().st_size + sum(f.stat().st_size for f in (tmp_path / "cell_assets").rglob("*") if f.is_file())
    assert written < 80e6, f"{written / 1e6:.1f} MB of USD at 30 fps"

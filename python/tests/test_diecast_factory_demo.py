"""The die casting line: the three cells of `examples/casting` on one
floor (`bt.line`), two AMRs changing their pallets, a truck at both ends.

One bake of the whole floor is a couple of minutes: it is made once for
the module, and once more with an AMR held up.
"""

import sys
from pathlib import Path

import pytest

pytest.importorskip("huggingface_hub")
import botrail as bt  # noqa: E402

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "casting"))
import diecast_factory_demo as demo  # noqa: E402

HERO = demo.part(demo.HERO)


@pytest.fixture(scope="module")
def made():
    factory = demo.build()
    return factory, demo.bake(factory)


@pytest.fixture(scope="module")
def late(made):
    factory, _ = made
    return demo.bake(factory, scenario="amr_late")


def spans(tl, signal: str) -> list[tuple[float, float]]:
    return tl.signal(signal).high_spans()


def at(tl, name: str, t: float) -> tuple:
    return tl.object_pose(name, t)[0]


def test_the_hero_goes_from_the_die_to_the_dock(made):
    factory, tl = made
    ships = demo.shipped(tl)
    cast_at = tl.signal("cast/dcm/ejected").rising_edges()[0]
    row = next(r for r in ships["rows"] if r["shot"] == demo.HERO)
    # Cast first, packed last on the second pallet, and that pallet on the dock.
    assert cast_at == pytest.approx(26.0, abs=0.5)
    assert (row["result"], row["seat"]) == (1, demo.SEATS) and row["t"] > cast_at
    assert ships["hero_on_dock"] == pytest.approx(686.7, abs=2.0)
    spot = factory.agf["spots"]["dock_2"]
    x, y, _ = at(tl, HERO, tl.duration)
    assert abs(x - spot[0]) < 0.6 and abs(y - spot[1]) < 0.4
    # Every cell on the way, in order, and nowhere twice.
    legs = [area for area, a, b in demo.journey(factory, tl) if b - a > 1.0]
    assert legs == ["casting cell", demo.BETWEEN, "machining 1", "the belts between", "packing cell", "shipping dock"]
    # What the packing cell wrote down: thirteen parts, all good, the first cell's and the second's turn about.
    assert [r["shot"] for r in ships["rows"]][:5] == [4104, 4105, 4106, 4107, 4108]
    assert len(ships["rows"]) == 2 * demo.SEATS - len(demo.PACKED) and all(r["result"] == 1 for r in ships["rows"])
    assert {r["shot"] for r in ships["rows"]} == {int(name.split("/")[1]) for name in factory.arriving[:13]}
    assert ships["pallets"] == 2


def test_every_cell_keeps_the_takt(made):
    factory, tl = made
    takt = demo.takts(factory, tl)
    assert takt["casting"] == pytest.approx(40.2, abs=0.3)
    assert takt["machining 1"] == pytest.approx(takt["machining 2"], abs=0.1) and takt["machining 1"] == pytest.approx(78.1, abs=0.5)
    assert takt["machining"] == pytest.approx(takt["machining 1"] / 2, abs=0.1)
    assert all(takt[cell] <= demo.TAKT for cell in ("casting", "machining", "packing"))
    # The line's belts never had to hold: the packing cell takes what comes.
    assert not tl.signal("line/belts/held").rising_edges()
    assert len(tl.signal("cast/dcm/ejected").rising_edges()) == len(demo.CASTS)


def test_the_cells_run_in_the_line_as_they_do_alone(made):
    """A cell stood in the line is the cell: its machines' cycles are the
    ones its own demo bakes."""
    factory, tl = made
    for cell in ("cut_a", "cut_b"):
        clamp = f"{cell}/" + factory.cells[cell].hs["a"].signal("clamp")
        held = [b - a for a, b in spans(tl, clamp)[1:-1]]
        assert held and all(h == pytest.approx(72.4, abs=0.3) for h in held)
    # Both leak fixtures test, and every test is the tester's own stages.
    for tag in "ab":
        tests = [b - a for name, a, b in tl.step_spans if name == f"insp/tester_{tag}/DET"]
        assert tests and all(t == pytest.approx(6.0, abs=0.05) for t in tests)


def test_pallets_change_hands_when_a_cell_calls(made):
    factory, tl = made
    full, empty_a, empty_b = spans(tl, "cast/wip/full"), spans(tl, "cut_a/in/empty"), spans(tl, "cut_b/in/empty")
    # The casting cell fills three pallets and is brought a fourth; neither machining cell runs dry.
    assert len(full) == 3 and all(b - a < 60.0 for a, b in full)
    assert len(empty_a) == len(empty_b) == 1 and all(b - a < 90.0 for a, b in (*empty_a, *empty_b))
    assert [int(tl.word(w).final_value()) for w in ("line/wip.pallets", "line/cut_a.pallets", "line/cut_b.pallets")] == [4, 2, 2]
    # Where each pallet's tray ends: the hero's at the first machining cell, the spare the second AMR began with at
    # the second, the first cell's emptied one on the rack, the second's at the casting cell — each back on its rack's
    # rails, level, to the height it was taken from.
    scene = factory.scene
    stands = {name: scene.frame(f"{name}/pallet")[0] for name in ("cast/wip_stand", "cut_a/in_stand", "cut_b/in_stand", "line/buffer")}
    rest = at(tl, "cast/wip_tray", 0.0)[2]
    for tray, stand in (("cast/wip_tray", "cut_a/in_stand"), ("line/spare_tray", "cut_b/in_stand"),
                        ("cut_a/in_tray", "line/buffer"), ("cut_b/in_tray", "cast/wip_stand")):
        x, y, z = at(tl, tray, tl.duration)
        assert (x, y) == pytest.approx(stands[stand][:2], abs=1e-6), (tray, stand)
        assert z == pytest.approx(rest, abs=1e-6)
    # The two machines are never in one lane: while the first stands at its end with a full pallet, the second goes
    # down it and comes back up, and only then does the first come out.
    steps = {name: (a, b) for name, a, b in tl.step_spans if name.startswith("line/amr")}
    assert steps["line/amr1/wait for the stand to be free"][0] < steps["line/amr2/to gate"][0]
    assert steps["line/amr2/to w_top_back"][1] <= steps["line/amr1/to cut_a"][0] + 1e-6


def test_the_truck_brings_ingots_and_changes_the_shipping_pallet(made):
    factory, tl = made
    agf, scene = factory.agf, factory.scene
    spots = agf["spots"]
    # The bundle it came in with stands at the casting cell's side.
    x, y, _ = at(tl, "line/ingots/bundle", 30.0)
    assert (x, y) == pytest.approx(spots["recv"], abs=1e-6)
    # The next pallet stands, bin for bin, where the first one stood: the arm's taught seats are the same seats.
    for k in range(4):
        first = scene.obstacle_pose(f"insp/bin_{k}/floor")
        (x, y, z), q = tl.object_pose(f"line/ship2/bin_{k}/floor", 430.0)
        assert (x, y, z) == pytest.approx(first[0], abs=1e-6)
        assert abs(sum(a * b for a, b in zip(q, first[1]))) == pytest.approx(1.0, abs=1e-9)
    # The cell stood without a pallet for a little over a minute, and nothing piled up.
    full = spans(tl, "insp/ship/full")
    changed = next(a for name, a, b in tl.step_spans if name == "line/agf/at wait_2")
    assert len(full) == 2 and 60.0 < changed - full[0][0] < 80.0
    assert int(tl.word("line/ship.pallets").value_at(changed + 0.1)) == 2
    # On the dock: the first pallet with what was packed before the run and the first five to come, the second with
    # the next eight — the hero among them.
    for names, spot in ((agf["first"], spots["dock_1"]), (agf["second"], spots["dock_2"])):
        parts = [n for n in names if n.startswith("part/")]
        assert len(parts) == demo.SEATS
        for name in parts:
            x, y, z = at(tl, name, tl.duration)
            assert abs(x - spot[0]) < 0.6 and abs(y - spot[1]) < 0.4 and 0.15 < z < 0.25, name
    assert HERO in agf["second"]


def test_the_line_writes_itself_up(made):
    factory, tl = made
    work = demo.wip(factory, tl)
    assert {area: c["start"] for area, c in work.items()} == {
        "packing cell": 3, "casting cell": 5, "machining 1": 6, "machining 2": 9, "the belts between": 0,
        "shipping dock": 0, demo.BETWEEN: 0}
    assert work["shipping dock"]["end"] == 2 * demo.SEATS
    # Nothing is lost: every part there is, is somewhere.
    cast = len(demo.parts_of(factory)) - sum(1 for n in demo.CASTS if at(tl, demo.part(n), tl.duration)[2] < -0.5)
    assert sum(c["end"] for c in work.values()) == cast == len(demo.parts_of(factory))
    rows = demo.machines(factory, tl)
    assert len(rows) == len(demo.EQUIPMENT) and all(0.0 <= r["working"] <= 1.0 for r in rows)
    by = {(r["area"], r["label"]): r for r in rows}
    # The first operation is what a machining cell's time is made of; the arms wait most of theirs.
    assert by[("machining 1", "VF-2, first operation")]["working"] > 0.85
    assert by[("machining 1", "tending arm")]["moving"] < 0.5
    sheet = demo.line_sheet(factory, tl)
    for heading in ("## The hero, shot 4124", "## Seconds a part", "## Each machine over the run", "## Work in progress",
                    "## Where the line waits"):
        assert heading in sheet
    assert "| shipping dock |" in sheet and "`line/agf` | wait for a full pallet" in sheet


def test_an_amr_held_up_makes_the_casting_cell_wait_and_the_line_still_ships(made, late):
    factory, tl = made
    # The casting cell's full pallet stands as long again as the AMR is late ...
    planned, held = spans(tl, "cast/wip/full")[0], spans(late, "cast/wip/full")[0]
    assert (held[1] - held[0]) - (planned[1] - planned[0]) == pytest.approx(demo.LATE_S, abs=2.0)
    waits, as_planned = demo.held_up(late), demo.held_up(tl)
    seat = ("cast/deburr", "a seat on the pallet")
    assert waits[seat]["longest"] >= demo.LATE_S > as_planned[seat]["longest"]
    # ... and it backs up to the machine: the arm kept at the press comes late to the die, a shot goes late —
    # and the machine goes on (it does not stand for good with its die open).
    shots, shots_late = (t.signal("cast/dcm/ejected").rising_edges() for t in (tl, late))
    assert len(shots_late) == len(shots) == len(demo.CASTS)
    assert shots_late[:4] == pytest.approx(shots[:4], abs=0.05) and shots_late[4] - shots[4] > 20.0
    assert waits[("cast/dcm", "die open")]["longest"] > as_planned[("cast/dcm", "die open")]["longest"] + 20.0
    # Downstream has stock: the hero's pallet comes late to the first machining cell, and the line still ships.
    assert spans(late, "cut_a/in/empty")[0][1] > spans(tl, "cut_a/in/empty")[0][1] + 20.0
    ships, ships_late = demo.shipped(tl), demo.shipped(late)
    assert len(ships_late["rows"]) == len(ships["rows"]) and ships_late["pallets"] == 2
    assert 0.0 <= ships_late["hero_on_dock"] - ships["hero_on_dock"] < 30.0
    # The sheet says who waits longer, and for what.
    sheet = demo.line_sheet(factory, tl, late)
    assert "## With an AMR held up" in sheet
    table = sheet[sheet.index("## With an AMR held up"):]
    assert "| `cast/deburr` | a seat on the pallet |" in table and "| `cast/dcm` | die open |" in table


def test_the_hero_is_machined_where_the_line_put_it(made, tmp_path):
    factory, tl = made
    shown, first, second = demo.picture(factory, tl)
    # The same two operations as the machining cell's own hero, on a casting that came from the die by pallet.
    assert first.removed_volume * 1e6 == pytest.approx(16.8, abs=0.2)
    assert second.removed_volume * 1e6 == pytest.approx(4.9, abs=0.2)
    assert second.ok and second.tolerance == pytest.approx(5e-5) and not first.issues and not second.issues
    # ... and it is still warm there: one lump of heat from the die on, drawn in its band's colour until it can be held.
    hot = demo.hero_heat(factory, tl)
    assert hot["quenched"] == pytest.approx(100.0, abs=4.0) and hot["clamped"] == pytest.approx(63.0, abs=4.0)
    assert hot["growth_mm"] == pytest.approx(0.29, abs=0.04) and hot["packed"] == pytest.approx(41.0, abs=4.0)
    scene = factory.scene

    def drawn(t: float) -> str:
        names = [n for n in scene.obstacle_names if n.startswith(f"{HERO}_cut/") and shown.object_visible(n, t)]
        assert len(names) == 1, (t, names)
        return names[0]

    on_pallet, riding = hot["ejected"] + 60.0, hot["ejected"] + 150.0
    for t in (on_pallet, riding):
        assert scene.obstacle_color(drawn(t)) == pytest.approx(bt.casting.heat_band(hot["heat"].at(t)), abs=1e-4)
    # As the first operation cuts it the picture is the cut's; packed, the finished part's.
    assert scene.obstacle_color(drawn(first.cut_span[0] + 5.0)) is None
    assert drawn(first.cut_span[0] + 5.0).startswith(f"{HERO}_cut/s")
    sheet = demo.line_sheet(factory, tl, None, (first, second))
    assert "°C as the first operation clamps it" in sheet and "which the cut does not model" in sheet
    # What the floor costs to show: twelve minutes go to the studio at fifteen samples a second.
    wire = shown._wire_json()
    assert len(wire) < 150e6, f"{len(wire) / 1e6:.1f} MB on the wire"
    out = tmp_path / "factory.usdc"
    shown.export_usd(out, fps=15)
    written = out.stat().st_size + sum(f.stat().st_size for f in (tmp_path / "factory_assets").rglob("*") if f.is_file())
    assert written < 250e6, f"{written / 1e6:.1f} MB of USD at 15 fps"


def test_the_acceptance_test_and_the_documents_are_the_lines(made, tmp_path):
    factory, tl = made
    cases = demo.fat_cases(factory, tl.duration + 120.0)
    assert [(case.name, case.scenario) for case in cases] == [
        ("the run: the hero from the die to the dock", None), (demo.LATE_CASE, "amr_late")]
    files, sheet = demo.deliver(factory, tl, tmp_path, fat=False)
    assert sheet is None
    assert sorted(f.name for f in files) == ["factory.botrail", "factory_bom.csv", "factory_bom.md", "factory_io.csv",
                                             "factory_layout.svg", "factory_line.md"]
    # One bill for the floor: nothing on it without a name, the two machining cells' machines counted together.
    rows = factory.scene.bom().rows
    assert all(row.get("model") for row in rows)
    mills = [row for row in rows if row.get("model") == "VF-2"]
    assert mills and sum(row["qty"] for row in mills) == 4
    # The project is the floor: loaded again it bakes the same run.
    again = bt.Scene.load_project(tmp_path / "factory.botrail")
    assert sorted(again.robots) == sorted(factory.scene.robots)
    assert len(again.obstacle_names) == len(factory.scene.obstacle_names)

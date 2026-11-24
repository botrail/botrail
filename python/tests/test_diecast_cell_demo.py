"""`examples/casting/diecast_cell_demo.py` — a die casting cell, from the
ingot to the trimmed and deburred casting: UBE's 850 t machine with its
ladle and a melting furnace, a FANUC M-710iD/50M that takes the shot out,
checks it, quenches it and stands it in a trim press, M-20iD/25s that
spray the die, deburr the casting and charge the furnace (DF1 and DF2 of
the die-cast factory plan).

What the cell is for. The cycle: the machine's program is derived from
the conditions sheet, and nothing behind the die slows it. The metal: a
shot appears in the cavity, is never free on its way to the press, and
leaves it as a casting on the pallet and a gating back in the furnace's
tower — and what the furnace weighs in and out adds up. The room: no arm
meets what it works in. The tests a cell like this is accepted on: no
ingots, an overflow left in the die, a cold start. And the documents.

The machine's pack, the arms, the spindle and the cell's catalog articles
are read from the published catalog, or from a local catalog build named
by `BOTRAIL_CATALOG_BUILD`.
"""

import sys
from dataclasses import replace
from pathlib import Path

import botrail as bt
import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "casting"))

import _converter_case as case
import diecast_cell_demo as demo

RUN = 4                       # shots: enough for two ingots, and one more than a cold start scraps


@pytest.fixture(scope="module")
def baked():
    # The arms come from the catalog: without it there is no cell to bake.
    # Only their loading may skip — what the cell does with them is the test.
    pytest.importorskip("huggingface_hub")
    try:
        for pack in (demo.EXTRACT_ARM, demo.SPRAY_ARM, demo.SPINDLE):
            demo.arm(pack)
    except Exception as err:  # noqa: BLE001 - any fetch/parse failure skips
        pytest.skip(f"catalog unavailable: {err}")
    cell = demo.build(run=RUN)
    return cell, demo.bake(cell)


def spans(tl, program: str) -> dict[str, list[tuple[float, float]]]:
    out: dict[str, list[tuple[float, float]]] = {}
    for name, start, end in sorted(tl.step_spans, key=lambda span: span[1]):
        if name.startswith(f"{program}/"):
            out.setdefault(name[len(program) + 1:], []).append((start, end))
    return out


def high(tl, lane: str) -> list[tuple[float, float]]:
    return tl.signal(lane).high_spans()


def test_the_die_is_sized_as_the_published_one(baked):
    cell, _ = baked
    sizing = demo.sizing(cell)
    assert sizing.ok and not sizing.findings
    # UBE's figures for its converter-case test die on the 850 t machine: 91 MPa
    # balances the clamp, the sleeve 25.4 % full, a gate ratio of 13.9.
    assert sizing.max_pressure_mpa == pytest.approx(91.0, abs=0.5)
    assert sizing.sleeve_fill == pytest.approx(0.254, abs=0.002)
    assert sizing.gate_ratio == pytest.approx(13.9, abs=0.02)
    assert cell.shot.mass_kg == pytest.approx(3.34, abs=0.02) and cell.shot.product_kg == pytest.approx(1.96, abs=0.01)
    assert cell.dcm.sleeve == pytest.approx(0.685) and cell.shot.mass_kg < cell.dcm.pour_kg
    # A shot is its casting and its gating: the press makes the two of the one.
    m = cell.masses
    assert m["shot"] == pytest.approx(m["casting"] + m["returns"], abs=1e-6)
    assert (m["casting"] - m["as_cast"]) * 1e3 == pytest.approx(1.24, abs=0.02)      # the stubs, grams


def test_the_cycle_stands_beside_the_published_chart(baked):
    cell, tl = baked
    assert tl.sequences == ["furnace", "furnace_control", "cell", "dcm", "ladle", "extract", "spray", "trim", "deburr",
                            "loader", "operator"]
    steps = bt.casting.cycle(tl, cell.hs)
    rows = {name: (published, ours) for name, published, ours, _ in demo.compare(steps)}
    # The machine's own times are the chart's, entered as conditions.
    for name in ("die close", "shot", "cooling", "die open"):
        assert rows[name][1] == pytest.approx(rows[name][0], abs=0.05), name
    assert rows["pour"][1] == pytest.approx(4.0, abs=0.05)
    # What the two arms at the die take: a little over the chart's extraction, a little under its spray.
    assert rows["extraction"][1] == pytest.approx(3.5, abs=0.1) and rows["spray"][1] == pytest.approx(14.3, abs=0.1)
    cycle = rows["cycle"][1]
    assert cycle == pytest.approx(40.2, abs=0.1) and cycle < demo.PUBLISHED["cycle"]
    # Nothing behind the die holds it up: it stands ready for no time at all — the last
    # casting was seen whole, the furnace has metal, the press and the arms are done.
    took = {name: end - start for name, start, end in steps}
    assert took["ready"] < 0.02
    # ... and every station is done within a cycle: the press is free again before the next shot comes.
    extract, trim, deburr = spans(tl, "extract"), spans(tl, "trim"), spans(tl, "deburr")
    assert all(end - start < 0.02 for start, end in extract["at the press"])
    round_trip = deburr["home"][2][0] - deburr["home"][1][1]
    assert round_trip < cycle and trim["ready"][1][0] < extract["at the press"][1][0]


def test_a_run_ends_with_its_castings_on_the_pallet(baked):
    cell, tl = baked
    hs, scene = cell.hs, cell.scene
    assert tl.word("dcm.shots").final_value() == RUN and tl.word("dcm.warm").final_value() == 0
    assert tl.word("pallet.count").final_value() == RUN
    for k, name in enumerate(cell.parts):
        at, quat = tl.object_pose(name, tl.duration)
        assert at == pytest.approx(cell.slots[k], abs=2e-3), name
        up = demo._turn(tuple(quat), (0.0, 0.0, 1.0))
        assert up == pytest.approx((0.0, 0.0, 1.0), abs=1e-3)              # opening up, on its fins
        assert tl.object_visible(name, tl.duration)
    # Stopped, the machine stands ready with its die open, the arms where they wait, the ladle in the well.
    names = scene.robot_of(cell.dcm.axes).joint_names
    final = dict(zip(names, tl.sample(tl.duration, robot=cell.dcm.axes)))
    assert final["clamp"] == pytest.approx(demo.OPEN) and final["eject"] == pytest.approx(0.0, abs=1e-9)
    for robot, pose in ((demo.EXTRACT, "extract/wait"), (demo.SPRAY, "spray/home"), (demo.DEBURR, "deburr/home"),
                        (demo.LOADER, "loader/rest")):
        assert tl.sample(tl.duration, robot=robot)[:6] == pytest.approx(cell.taught[pose][:6], abs=1e-6), robot
    assert tl.sample(tl.duration, robot=cell.ladle["axes"]) == pytest.approx(demo.ladle_pose(cell.ladle, "well"),
                                                                                abs=1e-6)
    assert tl.sample(tl.duration, robot=cell.press["axes"]) == pytest.approx([0.0], abs=1e-9)
    # No ladle was filled for a shot that was not cast.
    assert len(high(tl, "ladle/scooped")) == RUN and len(high(tl, hs.signal("ladle_req"))) == RUN + 1


def test_the_shot_is_never_free_from_the_die_to_the_press(baked):
    cell, tl = baked
    scene = cell.scene
    dcm, extract, trim = spans(tl, "dcm"), spans(tl, demo.EXTRACT), spans(tl, "trim")
    tank, press = cell.tank, cell.press
    for k in range(RUN):
        cast = dcm["cast"][k][0]
        (name,) = [n for n in cell.shots
                   if tl.object_visible(n, cast + 1.0) and not tl.object_visible(n, cast - 1.0)]
        assert tl.object_pose(name, cast + 1.0)[0] == pytest.approx(cell.origin, abs=1e-6)
        # The chuck's coil is up before the die's hold drops ...
        chuck, hold = high(tl, "extract/chuck")[k], high(tl, "dcm/cast")[k]
        assert hold[0] < chuck[0] <= hold[1] < chuck[1]
        # ... both sensors see their overflow while the arm holds it up to them ...
        look = extract["look"][k]
        for sensor in ("check/a", "check/b"):
            assert any(a <= look[0] and b >= look[1] for a, b in high(tl, sensor)), sensor
        # ... it goes under the water casting first, the biscuit and the hand above it ...
        dip = extract["quench"][k]
        assert dip[1] - dip[0] == pytest.approx(demo.QUENCH_S, abs=0.02)
        origin, quat = tl.object_pose(name, (dip[0] + dip[1]) / 2)
        biscuit = demo.held(origin, tuple(quat))
        assert origin[2] < tank["water"] < biscuit[2] - 0.10
        # ... and stands in the nest, where the press takes hold before the chuck lets go.
        seated = extract["seated"][k]
        at, quat = tl.object_pose(name, seated[1])
        assert at == pytest.approx(press["seat"], abs=1e-3)
        assert abs(sum(a * b for a, b in zip(quat, press["quat"]))) == pytest.approx(1.0, abs=1e-4)
        held = high(tl, "trim/hold")[k]
        assert held[0] < chuck[1] < held[1]
        # From the cavity to the punch it is in the cell, in somebody's hold: it goes back to
        # its feeder as the punch goes through, and not a tick before.
        shear = trim["shear"][k][0]
        t = cast + 0.5
        while t < shear:
            assert tl.object_visible(name, t), (name, t)
            t += 0.25
        assert held[1] == pytest.approx(shear, abs=0.02)
        assert not tl.object_visible(name, shear + 0.1)
    # The hand at the die, as the ejector arrives: round the biscuit.
    ejected = tl.object_pose(cell.shots[0], dcm["ejected"][0][0])[0]
    tip = scene.link_pose_at("chuck_tip", tl.sample(dcm["ejected"][0][0], robot=demo.EXTRACT), robot=demo.EXTRACT)[0]
    assert tip == pytest.approx(demo.held(ejected, cell.turned), abs=2e-3)


def test_the_press_makes_a_casting_and_a_gating_of_it(baked):
    cell, tl = baked
    trim, deburr = spans(tl, "trim"), spans(tl, demo.DEBURR)
    press = cell.press

    def ram(t: float) -> float:
        return tl.sample(t, robot=press["axes"])[0]

    for k, name in enumerate(cell.parts):
        shear = trim["shear"][k]
        # The punch stands at the gating as the shot is made the two, and goes through.
        assert ram(shear[0]) == pytest.approx(press["touch"], abs=1e-6)
        assert ram(shear[1]) == pytest.approx(demo.equipment.TRIM_STROKE, abs=1e-6)
        assert not tl.object_visible(name, shear[0] - 0.05)
        at, _ = tl.object_pose(name, shear[1])
        assert tl.object_visible(name, shear[1]) and at == pytest.approx(press["seat"], abs=1e-6)
        # The nest keeps the casting until the hand has it, then lets go.
        keep, grip = high(tl, "trim/keep")[k], high(tl, "deburr/grip")[k]
        assert keep[0] < grip[0] < keep[1] < grip[1]
        assert tl.object_pose(name, deburr["out of the nest"][k][1])[0][0] == pytest.approx(
            press["seat"][0] - demo.PULL, abs=2e-3)
    # The gating lies on the conveyor under the hopper, rides out of the press and up to the tower.
    landing = press["landing"]
    for k in range(RUN):
        shear = trim["shear"][k][0]
        # One of the feeder's gatings (the one just back from the tower, as often as not).
        name = min(cell.returns, key=lambda n: abs(tl.object_pose(n, shear + 0.05)[0][0] - landing[0]))
        at = tl.object_pose(name, shear + 0.05)[0]
        assert tl.object_visible(name, shear + 0.05)
        assert at[0] == pytest.approx(landing[0], abs=0.02) and at[2] > landing[2]
        later = tl.object_pose(name, shear + 5.05)[0]
        assert later[0] == pytest.approx(at[0] - 5.0 * demo.RETURN_BELT["speed"], abs=0.02)
        # ... where it is counted in, within the time the run waits for the last one.
        assert any(shear + 30.0 < a < shear + demo.LAST_RETURNS_S for a, _ in high(tl, "furnace/charge_in")), name
    assert tl.word("furnace.gatings").final_value() == RUN and tl.word("furnace.shots_back").final_value() == 0


def test_what_the_furnace_weighs_adds_up(baked):
    cell, tl = baked
    m = cell.masses
    b = demo.balance(cell, tl)
    assert (b.shots, b.sheared, b.castings, b.returns, b.scraps) == (RUN, RUN, RUN, RUN, 0)
    assert b.ingots >= 2                                                     # an ingot every hundred seconds
    assert b.ladled_kg == pytest.approx(RUN * m["shot"]) and b.ingots_kg == b.ingots * 5.0
    # In, less out, is what the bath and the tower gained: to the gram.
    assert abs(b.residual_kg) < 1e-3 and b.closes < 0.01
    assert b.line_residual_kg == pytest.approx(0.0, abs=1e-6) and b.in_transit_kg == pytest.approx(0.0, abs=1e-6)
    # The words are the furnace's own: the bath down a ladle a shot, up as the tower melts.
    bath, charge = tl.word("furnace.bath_kg"), tl.word("furnace.charge_kg")
    first = high(tl, "ladle/scooped")[0][0]
    melting = demo.equipment.SER300["melting_kg_h"] / 3600.0
    assert bath.value_at(first + 0.5) == pytest.approx(demo.FURNACE["bath_kg"] - m["shot"] + melting * (first + 0.5),
                                                       abs=0.02)
    assert charge.final_value() > 0.0 and bath.final_value() > demo.FURNACE["bath_min_kg"]
    # The control asks for an ingot as the charge runs down, and the arm brings one while the
    # camera sees any; there is metal to pour all through.
    assert len(high(tl, "furnace/charge_req")) == b.ingots and high(tl, "ingots/seen")[0][0] == 0.0
    assert high(tl, cell.hs.signal("melt_ok")) == [pytest.approx((0.0, tl.duration), abs=0.02)]
    # By the hour, at the cycle it ran, the cell asks the furnace for what it melts.
    sheet = demo.balance_sheet(cell, b)
    assert "| metal ladled | 300 | 100 % of the furnace's 300 kg/h |" in sheet
    assert "(0.00 % of what went in) |" in sheet


def test_the_bur_takes_the_stubs_and_nothing_else(baked):
    cell, tl = baked
    m = cell.masses
    stubs = (m["casting"] - m["as_cast"]) / case.DENSITY * 1e9                # mm³
    assert stubs == pytest.approx(461.0, abs=3.0)
    ((name, removed, took),) = demo.deburred(cell, tl, which=[1])
    assert name == "part/1"
    # Cut out of the casting's own mesh, in the arm's hand, as the edges passed the bur's end:
    # all but the skin the bur is set off the flange's face by.
    assert 0.93 * stubs < removed < stubs
    assert took < 32.0
    # The spindle turns while a casting is at it, and no longer.
    spindle = high(tl, "deburr/spindle")
    assert len(spindle) == RUN and all(b - a < 32.0 for a, b in spindle)


def test_nothing_meets_anything(baked):
    _, tl = baked
    # An arm between the die halves and the tie bars, a ladle behind the fixed platen and in the
    # furnace's well, hands in the press and at the tower: sampled from the bake.
    assert float(tl.min_clearance(to=["die"])) > 0.10
    assert float(tl.min_clearance(to=["dcm/tie_bar"])) > 0.05
    assert float(tl.min_clearance(to=["dcm"])) > 0.02
    assert float(tl.min_clearance(to=["furnace"])) > 0.02
    assert float(tl.min_clearance(to=["fence_east", "fence_west"])) > 0.30
    # In the press the punch stands 3 mm off the gating before it goes through.
    assert 0.0015 < float(tl.min_clearance(to=["trim", "trim_die"])) < 0.004
    # Over everything, the nearest the arms and what they carry come to what stands is a casting
    # going down to 1 mm off the tray, where the hand lets it go (an arm bolted to its riser is
    # not near it: that contact is declared).
    assert 0.0009 < float(tl.min_clearance(dt=0.05)) < 0.004


def test_the_plan_is_the_cell_s(baked, tmp_path):
    cell, _ = baked
    # Nothing waits beside the cell — the feeders' pools are under the floor — and the machine
    # is in the plan whether it is drawn as its envelopes or as its model.
    plan = cell.scene.footprint()
    assert (plan["width"], plan["depth"], plan["height"]) == pytest.approx((10.65, 13.18, 4.135), abs=0.01)
    cell.scene.export_layout(tmp_path / "plan.svg", scale=60)
    drawn = (tmp_path / "plan.svg").read_text()
    for label in ("dcm (UB850iS2)", "trim (TPH-3D-10450L)", "furnace (SER-300)", "extract_ctrl", "loader_ctrl"):
        assert f">{label}<" in drawn, label
    # A controller's cabinet is one thing on the plan: not its `body` and its `trim`.
    assert ">trim<" not in drawn and ">body<" not in drawn


def test_the_machine_is_seen_as_its_reference_model(baked):
    cell, _ = baked
    scene = cell.scene
    # What is seen of the machine is the catalog's model of it — a picture on every link — and
    # the door's leaf; the envelopes it is verified against are collided, not seen.
    seen = {name for name in cell.dcm.obstacles if scene.obstacle_visible(name)}
    for link in ("body", "moving_platen", "ejector", "plunger"):
        assert f"dcm/shape/{link}" in seen, link
    assert {name for name in seen if not name.startswith("dcm/shape/")} == {"dcm/door/leaf"}
    for envelope in ("dcm/bed", "dcm/fixed_platen", "dcm/toggle", "dcm/tie_bar/ul", "dcm/sleeve"):
        assert not scene.obstacle_visible(envelope), envelope


def test_what_the_bill_does_not_name_is_made_for_the_cell(baked):
    cell, _ = baked
    rows = cell.scene.bom().rows
    by_name = {tuple(row["names"]): row for row in rows}
    assert by_name[("dcm",)]["model"] == "UB850iS2" and by_name[("dcm",)]["category"] == "machine.die_casting"
    assert by_name[("extract",)]["model"] == "M-710iD/50M"
    assert by_name[("spray", "deburr", "loader")]["model"] == "M-20iD/25"
    assert by_name[("extract_ctrl", "spray_ctrl", "deburr_ctrl", "loader_ctrl")]["model"] == "R-30iB Plus A-cabinet"
    assert (by_name[("furnace",)]["manufacturer"], by_name[("furnace",)]["model"]) == ("Daiki Engineering", "SER-300")
    assert by_name[("trim",)]["model"] == "TPH-3D-10450L" and by_name[("ladle",)]["model"] == "USL-05"
    assert by_name[("deburr_station/spindle",)]["manufacturer"] == "ATI Industrial Automation"
    assert by_name[("check/a", "check/b")]["model"] == "E3Z-D62 2M"
    assert by_name[("furnace/charge_in", "furnace/ingot_in")]["model"] == "E3Z-T61 2M"
    assert (by_name[("andon/base",)]["manufacturer"], by_name[("andon/base",)]["model"]) == ("PATLITE", "LR6-302WJNW-RYG")
    assert (by_name[("cell/plc",)]["manufacturer"], by_name[("cell/plc",)]["model"]) == ("Mitsubishi Electric",
                                                                                         "FX5U-32MT/ES")
    # The machine's pack sells its safety door, and names the line.
    door = by_name[("dcm/door",)]
    assert (door["manufacturer"], door["category"]) == ("UBE Machinery", "machine.die_casting.door")
    # Every machine's mechanism is the machine's: no robot line, no cabinet, for a platen or a ram.
    assert not any(name.endswith("/axes") for row in rows for name in row["names"])
    # What has no maker is what an integrator makes for the cell and what the cell works on.
    made = {"gripper.chuck", "gripper.internal", "gripper.parallel", "applicator.spray", "tooling.die",
            "tooling.trim_die", "tank.quench", "structure.pedestal", "carrier.tray", "chute", "conveyor.belt"}
    worked = {"workpiece", "material.returns", "material.ingot", "pallet"}
    unnamed = [row for row in rows if not row["manufacturer"]]
    assert [tuple(row["names"]) for row in unnamed if row["category"] not in made | worked] == []
    assert all(row["model"] for row in unnamed)
    assert all("design of this example" in (row["description"] or "") for row in unnamed if row["category"] in made)


def test_the_cell_is_accepted(baked):
    """The three things the cell is tested for, as rows of its FAT."""
    cell, tl = baked
    horizon = round(tl.duration + 20.0, 1)
    cases = [row for row in demo.fat_cases(cell, horizon) if row.source == "authored"]
    assert [row.name for row in cases] == ["the run: a casting a cycle", "ingots not delivered",
                                          "an overflow left in the die", "cold start"]
    fat = bt.vc.run_fat(cell.scene, cases, cell.programs, horizon=horizon, title="Die casting cell FAT")
    sheet = fat.to_markdown()
    assert fat.ok, sheet
    for line in ("the furnace's balance closes within 1 %", "no shot without a ladle of metal",
                 "never step dcm/close die", "dcm/part_ok low",
                 "3 shots back whole, the press not closed on them — 3 shots back at the tower, 1 sheared"):
        assert line in sheet, line


def test_an_opening_the_hand_does_not_fit_is_refused(capsys, monkeypatch, tmp_path):
    with pytest.raises(ValueError, match="the die opens 600 mm \\(open_m\\); the casting and the hand need 700 mm"):
        demo.build(conditions=replace(demo.CONDITIONS, open_m=0.60))
    with pytest.raises(ValueError, match="open_m = 800 mm is past the die stroke \\(760 mm\\)"):
        demo.build(conditions=replace(demo.CONDITIONS, open_m=0.80))
    # The command line says so and writes nothing.
    monkeypatch.setattr(sys, "argv", ["diecast_cell_demo.py", str(tmp_path / "cell.usdc"), "--open", "600"])
    demo.main()
    assert "refused: bt.casting.sequence: the die opens 600 mm (open_m)" in capsys.readouterr().out
    assert list(tmp_path.iterdir()) == []


def test_the_documents_come_out_of_the_cell(baked, tmp_path):
    cell, tl = baked
    files, sheet = demo.deliver(cell, tl, tmp_path, fat=False)
    assert sheet is None
    assert sorted(path.name for path in files) == [
        "diecast_cell.botrail", "diecast_cell_balance.md", "diecast_cell_bom.csv", "diecast_cell_bom.md",
        "diecast_cell_cell.st", "diecast_cell_conditions.md", "diecast_cell_cycle.md", "diecast_cell_dcm.st",
        "diecast_cell_furnace.st", "diecast_cell_handshake.md", "diecast_cell_interlocks.md", "diecast_cell_io.csv",
        "diecast_cell_layout.svg", "diecast_cell_trim.st"]
    # The furnace's panel as a PLC would run it: the melting burner on the level and the charge.
    panel = (tmp_path / "diecast_cell_furnace.st").read_text()
    assert "furnace_melting := ((furnace_level_eu < 1050.0) AND (furnace_charge_eu > 0.0));" in panel
    assert "dcm_melt_ok := ((furnace_level_eu >= 60.0) AND (furnace_temp_eu >= 650.0));" in panel
    conditions = (tmp_path / "diecast_cell_conditions.md").read_text()
    for line in ("# UB850iS2 — CC-320 converter case", "| die (fixed + moving) | 290 + 250 mm |",
                 "| sleeve, tip at rest to parting plane | 685 mm |", "| fast speed, from | 3.00 m/s, 505 mm |",
                 "| die opening | 760 mm |", "| warm-up shots | 3 |", "## Cycle", "| cool | 9.10 | 10.00 |"):
        assert line in conditions, line
    assert "| cycle | 43.1 |" in (tmp_path / "diecast_cell_cycle.md").read_text()
    balance = (tmp_path / "diecast_cell_balance.md").read_text()
    for line in ("## The run", "## Deburring", "## By the hour", "| part/3 | 444 | 96 % |"):
        assert line in balance, line
    interlocks = (tmp_path / "diecast_cell_interlocks.md").read_text()
    assert ("(dcm/start AND dcm/extract_out AND dcm/spray_out AND dcm/part_ok AND dcm/melt_ok AND dcm/door/closed "
            "AND NOT dcm/estop)") in interlocks
    handshake = (tmp_path / "diecast_cell_handshake.md").read_text()
    for line in ("`dcm/taken`", "`dcm/spray_req`", "`dcm/part_ok`", "`dcm/melt_ok`", "`trim/ready`",
                 "`trim/part_ready`", "`furnace/charge_req`"):
        assert line in handshake, line


@pytest.fixture(scope="module")
def heated():
    """A cell of its own: drawing the metal hot stands display shapes in
    the scene, which the documents of the other tests' cell are not for."""
    pytest.importorskip("huggingface_hub")
    try:
        for pack in (demo.EXTRACT_ARM, demo.SPRAY_ARM, demo.SPINDLE):
            demo.arm(pack)
    except Exception as err:  # noqa: BLE001 - any fetch/parse failure skips
        pytest.skip(f"catalog unavailable: {err}")
    cell = demo.build(run=2)
    tl = demo.bake(cell)
    shots = demo.temperatures(cell, tl)
    return cell, tl, shots, demo.heat(cell, tl, shots=shots)


def test_what_comes_off_the_die_is_hot(heated):
    """Each shot is a lump of heat from the die on: where the bake has it
    when gives its casting's temperature and its gating's, and the metal
    is drawn in the colour of the band it is in."""
    cell, tl, shots, shown = heated
    scene = cell.scene
    assert [shot["casting"] for shot in shots] == cell.parts[:2]
    assert all(shot["in"] in cell.shots and shot["gating"] in cell.returns for shot in shots)
    lump = bt.casting.measure(case.asset("trimmed"))
    cooling = bt.casting.Cooling()
    assert cooling.time_constant(lump, "air") == pytest.approx(400.0, abs=15.0)
    assert cooling.time_constant(lump, "water") == pytest.approx(1.9, abs=0.1)
    for shot in shots:
        heat, gating = shot["heat"], shot["gating_heat"]
        # The die opens, the arm takes it off, dips it for the tank's three seconds, and the press shears it.
        assert shot["opened"] < shot["ejected"] < shot["dipped"][0] < shot["dipped"][1] < shot["sheared"]
        assert shot["dipped"][1] - shot["dipped"][0] == pytest.approx(demo.QUENCH_S, abs=0.02)
        # 350 °C off the die, a few degrees lost in the hand, about 100 out of the water; the biscuit's lump stays hot.
        assert heat.at(shot["ejected"]) == demo.EJECT_C
        assert 340.0 < heat.at(shot["dipped"][0]) < demo.EJECT_C
        assert heat.at(shot["dipped"][1]) == pytest.approx(100.0, abs=4.0)
        assert gating.at(shot["sheared"]) > 200.0 > heat.at(shot["sheared"])
        # Cool enough to hold some five minutes after the die.
        assert heat.when(60.0) - shot["ejected"] == pytest.approx(315.0, abs=15.0)

    def drawn(name: str, t: float) -> str:
        shown_now = [n for n in scene.obstacle_names if n.startswith(f"{name}_cut/") and shown.object_visible(n, t)]
        assert len(shown_now) == 1, (name, t, shown_now)
        return shown_now[0]

    def color(name: str, t: float):
        return scene.obstacle_color(drawn(name, t))

    first = shots[0]
    # The shot, from the die's opening: the hottest band; out of the tank, the band it then is in.
    assert color(first["in"], first["ejected"] + 1.0) == pytest.approx(bt.casting.HEAT_SCALE[0][1], abs=1e-4)
    lifted = first["dipped"][1] + 0.5
    assert color(first["in"], lifted) == pytest.approx(bt.casting.heat_band(first["heat"].at(lifted)), abs=1e-4)
    # What the press makes of it: the casting goes on at its own temperature, the gating at its lump's.
    after = first["sheared"] + 1.0
    assert color(first["casting"], after) == pytest.approx(bt.casting.heat_band(first["heat"].at(after)), abs=1e-4)
    assert color(first["gating"], after) == pytest.approx(bt.casting.heat_band(first["gating_heat"].at(after)), abs=1e-4)
    assert color(first["gating"], after) != color(first["casting"], after)
    # Before the press makes it there is no casting, and nothing is drawn of one; the picture is where the casting is.
    assert not [n for n in scene.obstacle_names
                if n.startswith(f"{first['casting']}_cut/") and shown.object_visible(n, 1.0)]
    stage = drawn(first["casting"], after)
    assert shown.object_pose(stage, after)[0] == pytest.approx(tl.object_pose(first["casting"], after)[0], abs=1e-9)
    # The cell itself is as it was: the same run, the castings still what is gripped.
    assert shown.duration == tl.duration and scene.obstacle_enabled(first["casting"])

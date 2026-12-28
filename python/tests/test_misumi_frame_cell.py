"""`examples/assembly/misumi_frame_cell_demo.py` — a screwdriving cell in a
guard of MISUMI aluminium frame, asserted the way the equipment's designer
would. The frames, the arm and the cell's products come from the catalog,
so these tests skip where it is unreachable. What they pin:

* the frames are the order, in the part numbers MISUMI's own design tool
  lists a frame by: the base and the guard cut from the HFS6 pack on its
  0.5 mm grid and
  weighed by its kg/m, the brackets as sets (tapped where a sheet is
  screwed on, two-row where 60 mm faces meet), the feet, and every sheet
  the article cut and drilled to order;
* the base's ring is inside the maker's deflection guide under what
  stands on it;
* the guard keeps its 50 mm from everything the arm does, face by face,
  and no more than it needs — `fit` finds the same guard again from a
  roomy one;
* the shutter: the arm moves only while its closed switch is made, and
  the FAT rows refuse the cycle where they must;
* the shutter's drive is a cylinder you can order — its model number,
  the switches, speed controllers and valve it takes as lines under it,
  the valve's coils and the switches as the I/O, its load ratio and the
  air a cycle uses;
* the equipment stands where it is drawn: the controllers inside the
  base, the guard on the plate;
* the plates the builder makes are on the bill as made parts, with the
  holes the arm's and the nest's screws put in them — and nothing on the
  bill is left "to engineering".
"""

import math
import sys
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "assembly"))

import misumi_frame_cell_demo as demo


def _bake_or_skip(**kwargs):
    try:
        return demo.bake(**kwargs)
    except Exception as err:
        if "catalog" in str(err).lower() or "fetch" in str(err).lower() or "resolve" in str(err).lower():
            pytest.skip(f"catalog unavailable: {err}")
        raise


@pytest.fixture(scope="module")
def cell():
    return _bake_or_skip()


def test_the_frames_are_the_cut_list(cell) -> None:
    scene, *_ = cell
    rows = scene.bom().rows
    by_model = {row["model"]: row for row in rows}
    # The guard, W 945 x D 1000 x H 760 in 30 x 30: the window's mid-rail is
    # a third member as long as the lower width rails.
    guard = {m: r["qty"] for m, r in by_model.items() if m.startswith("HFSB6-3030-")}
    assert guard == {"HFSB6-3030-945": 2, "HFSB6-3030-940": 4, "HFSB6-3030-885": 3, "HFSB6-3030-730": 4}
    # The base under it: 6060 legs a 3060 rail and its adjusters shorter
    # than its 740 mm.
    base = {m: r["qty"] for m, r in by_model.items() if m.startswith(("HFSB6-6060-", "HFSB6-3060-"))}
    assert base == {"HFSB6-3060-945": 2, "HFSB6-3060-940": 2, "HFSB6-3060-880": 2, "HFSB6-3060-825": 2,
                    "HFSB6-6060-620": 4}
    assert (by_model["HAJPS6060"]["qty"], by_model["HAJPS6060"]["names"]) == (4, ["base/hardware/feet/6060"])
    feet = [n for n in scene.obstacle_names if n.startswith("base/hardware/feet/")]
    assert len(feet) == 4 and all(
        scene.obstacle_bounds(n)[0][2] == pytest.approx(0.0) and scene.obstacle_bounds(n)[1][2] == pytest.approx(demo.FOOT_H)
        for n in feet)
    # The brackets are sets — their bolts and nuts come with them. The
    # base's 24: sixteen where a rail meets a leg over 30 mm, eight two-row
    # ones where two rails meet over 60. The guard's: every joint in the
    # corner of a sheet is tapped for its screw, which leaves six plain.
    assert "CBM6-12" not in by_model and "HNTT6-6" not in by_model and "HBLFS6" not in by_model
    assert (by_model["HBLFSD6-SET"]["qty"], by_model["HBLFSD6-SET"]["names"]) == (8, ["base/hardware/brackets/set_wide"])
    plain = by_model["HBLFSN6-SET"]
    assert plain["qty"] == 16 + 6
    assert sorted(plain["names"]) == ["base/hardware/brackets/set", "guard/hardware/brackets/set"]
    assert by_model["HBLFSN6-C-SET"]["qty"] == 20 and by_model["HCBM5-8"]["qty"] == 20
    assert demo.frame_summary(scene)["brackets"] == 24 + 26
    # Every profile on the pack's grid, weighed by its kg/m (to the gram).
    per_m = {"3030": 0.9, "3060": 1.6, "6060": 2.63}
    for row in rows:
        if row["category"] == "structure.frame.profile":
            length = float(row["model"].split("-")[2])
            assert length * 2 == int(length * 2)
            kg = per_m[row["model"].split("-")[1]] * length / 1000
            assert row["attributes"]["mass_kg"] == pytest.approx(kg, abs=0.001)
    # The sheets after the frames: PET, 5 mm, each a millimetre short of its
    # bay all round and ordered with its four holes — the long side first,
    # the holes 11 mm in from the edges.
    sheets = {r["model"]: r["qty"] for r in rows if r["category"] == "structure.frame.panel"}
    assert sheets == {"PYA4H-883-348-5-F861-G326-N5": 1, "PYA4H-883-698-5-F861-G676-N5": 1,
                      "PYA4H-938-698-5-F916-G676-N5": 2, "PYA4H-938-883-5-F916-G861-N5": 1}
    assert by_model["PYA4H-938-698-5-F916-G676-N5"]["names"] == ["guard/panels/PET-938x698"]
    assert by_model["PET door 915x350 t5"]["category"] == "structure.door"
    assert scene.bom().unidentified() == []


def test_the_bases_ring_is_inside_the_makers_deflection_guide(cell) -> None:
    """What stands on the plate, as if the two long rails carried it all,
    spread along them: each bends half of what MISUMI gives as the
    practical maximum — a thousandth of its length."""
    scene, *_ = cell
    A = demo.A
    rows = {row["member"]: row for row in A.frame_loads(scene)}
    assert set(rows) == {"rail_top_x0", "rail_top_x1"}
    for row in rows.values():
        assert (row["unit"], row["model"], row["length_mm"]) == ("base", "HFSB6-3060-945", 945.0)
        assert (row["load_kg"], row["load"], row["ends"]) == (demo.ON_THE_RING / 2, "spread", "supported")
        # A 30 x 60 rail on edge: I = 20.53e4 mm4, E = 69972 N/mm2.
        allowable_n = 384 * 69972 * 205300 / (5 * 1000 * 945**2)
        assert row["allowable_kg"] == pytest.approx(allowable_n / 9.80665)
        assert row["limit_mm"] == pytest.approx(0.945)
        assert row["deflection_mm"] == pytest.approx(0.945 * row["load_kg"] / row["allowable_kg"])
        assert row["deflection_mm"] < 0.5 * row["limit_mm"] + 1e-3
    # The guard carries nothing that was declared; nothing is over.
    assert [(f.severity, f.code, f.target) for f in A.check_frames(scene)] == [("info", "frame_load_unknown", "guard")]
    # What stands on the ring is at least what the bill can weigh.
    weighed = sum(
        (r["attributes"].get("mass_kg") or 0.0) * r["qty"] for r in scene.bom().rows
        if any(n.startswith(("guard/", "base/top", "base/adapter")) for n in r["names"])
    )
    assert 60.0 < weighed < demo.ON_THE_RING
    assert len(demo.ring_rating(scene)) == 2 and "bends it 0.47 mm of the 0.94 mm" in demo.ring_rating(scene)[0]


def test_the_guard_keeps_its_clearance_on_every_face(cell) -> None:
    scene, tl, *_ = cell
    measured = demo.clearances(scene, tl)
    assert set(measured) == set(demo.FACES)
    for face, clearance in measured.items():
        # Kept, never touched — and no more than the 5 mm grid and an
        # oblique approach give away: the guard is fitted. The top is as
        # low as the shutter lets it be: twice the window and its rails.
        slack = 0.020 if face == "top" else 0.012
        assert demo.CLEARANCE - 1e-9 <= float(clearance) < demo.CLEARANCE + slack, (face, clearance)
        assert clearance.pair is None
    assert demo.GUARD["top"] == pytest.approx(2 * demo.WINDOW + 0.06)
    # What the arm is meant to come close to — the screw in its hole — is
    # not the guard's business.
    assert float(tl.min_clearance(0.02)) < 0.005


def test_fit_finds_the_guard_again_from_a_roomy_one(cell) -> None:
    roomy = {face: value + 0.15 for face, value in demo.GUARD.items()}
    scene, tl, *_ = _bake_or_skip(guard=roomy)
    assert demo.fit(roomy, demo.clearances(scene, tl)) == pytest.approx(demo.GUARD)


def test_the_arm_moves_only_behind_the_closed_shutter(cell) -> None:
    scene, tl, joint, driver, *_ = cell
    closed = tl.signal("shutter/closed").high_spans()
    assert len(closed) == 1
    t_closed, t_open = closed[0]
    assert t_closed == pytest.approx(demo.WINDOW / demo.SHUTTER_SPEED, abs=0.05)
    moves = tl.moves(demo.ROBOT)
    assert moves and all(t_closed <= start and end <= t_open for _label, start, end in moves)
    assert tl.signal("shutter/open").value_at(0.0) and tl.signal("shutter/open").value_at(tl.duration)


def test_the_shutter_is_lifted_by_a_cylinder_you_can_order(cell) -> None:
    scene, tl, *_ = cell
    pneumatics = demo.bt.pneumatics
    rows = {name: row for row in scene.bom().rows for name in row["names"]}
    # One article with its model number — a 20 mm CM2 on a foot, its stroke
    # the window — and what it takes counted under it, none of it a body.
    drive = rows["shutter"]
    assert (drive["model"], drive["category"], drive["manufacturer"]) == ("CDM2L20-350Z1", "actuator.cylinder", "SMC")
    assert (drive["attributes"]["bore_mm"], drive["attributes"]["stroke_mm"]) == (20, demo.WINDOW * 1e3)
    assert drive["attributes"]["mass_kg"] == pytest.approx(0.57)
    assert {name: (rows[name]["model"], rows[name]["qty"]) for name in rows if name.startswith("shutter/")} == {
        "shutter/switches": ("D-M9BWL", 2), "shutter/switch_brackets": ("BM5-020", 2),
        "shutter/speed_controllers": ("AS2201FS-01-06S", 2), "shutter/valve": ("SY3220-5LZ-C6", 1)}
    assert sorted(n for n in scene.obstacle_names if n.startswith("shutter/")) == [
        "shutter/barrel", "shutter/pad", "shutter/rod"]
    assert not [r["model"] for r in scene.bom().rows if "not selected" in (r["description"] or "")]
    # It stands on the front of the base's leg, under the plate, and the
    # leaf stands on the plate at its rod's end.
    w, d, cx, cy = demo.outline(demo.GUARD)
    lo, hi = scene.obstacle_bounds("shutter/barrel")
    assert hi[1] < cy - d / 2 and 0.0 < lo[2] and hi[2] < demo.BASE_H
    assert (lo[1] + hi[1]) / 2 == pytest.approx(cy - d / 2 - demo.FOOT)
    leaf, _ = scene.obstacle_bounds("guard/door")
    _, lug = scene.obstacle_bounds("shutter/pad")
    assert lug[2] == pytest.approx(leaf[2], abs=1e-6)
    # The points of the I/O list: the valve's two coils, the two switches,
    # all on the arm's controller — no position word, nothing left unhosted.
    points = {p.name: (p.direction, p.kind, p.status) for p in scene.io_points() if p.name.startswith("shutter")}
    assert points == {
        "shutter/extend": ("output", "DO", "bound"), "shutter/retract": ("output", "DO", "bound"),
        "shutter/closed": ("input", "DI", "bound"), "shutter/open": ("input", "DI", "bound")}
    # Rated at the plant's air: the leaf's weight against the bore's thrust,
    # far under what a moved load is selected to — and the stroke, longer
    # than the series' standard ones, is the maker's to confirm.
    (c,) = pneumatics.cylinders(scene)
    leaf_kg = demo.LEAF_DENSITY * 0.915 * 0.005 * 0.35
    assert c.load_kg == pytest.approx(leaf_kg, abs=0.005)
    assert c.load_ratio(demo.SUPPLY_MPA)[0] == pytest.approx(leaf_kg * 9.80665 / 157.08, abs=2e-3) and c.limit() == 0.5
    assert [(f.severity, f.code) for f in pneumatics.check(scene, supply_mpa=demo.SUPPLY_MPA)] == [
        ("warning", "stroke_over_standard")]
    # The cycle closes the shutter once and opens it once.
    air = pneumatics.air_consumption(scene, tl, supply_mpa=demo.SUPPLY_MPA)
    (row,) = air["rows"]
    assert (row["out"], row["back"]) == (1, 1)
    assert air["total_l"] == pytest.approx(0.754 + 0.648, abs=2e-3)
    assert "CDM2L20-350Z1 x1, D-M9BWL x2, BM5-020 x2, AS2201FS-01-06S x2, SY3220-5LZ-C6 x1" in demo.shutter_drive(scene, tl)[0]


def test_the_fat_rows_refuse_what_they_must(cell) -> None:
    scene, tl, joint, driver, *_ = cell
    runs = scene.simulate_scenarios(["assemble", driver.program], max_duration=tl.duration + 30.0)
    refused = {name for name in scene.scenario_names if runs.errors.get(name)}
    assert refused == {"nok_twice", "estop_pressed", "feeder_empty", "start_wire_open", "shutter_jammed"}
    # A jammed shutter and a pressed E-stop stop the arm before it moves.
    for name in ("shutter_jammed", "estop_pressed"):
        assert "assemble/guarded" in runs.errors[name]
    # What is broken is the cylinder's own closed switch.
    assert "forced: shutter/closed=false" in runs.errors["shutter_jammed"]


def test_the_equipment_stands_where_it_is_drawn(cell) -> None:
    scene, *_ = cell
    w, d, cx, cy = demo.outline(demo.GUARD)
    legs = 0.06
    inside = [n for n in scene.obstacle_names if n.startswith(("controller/", "driver/controller/"))]
    assert inside
    for name in inside:
        lo, hi = scene.obstacle_bounds(name)
        assert cx - w / 2 + legs <= lo[0] and hi[0] <= cx + w / 2 - legs, name
        assert cy - d / 2 + legs <= lo[1] and hi[1] <= cy + d / 2 - legs, name
        assert hi[2] <= demo.BASE_H, name
    (_x, _y, top), _ = scene.frame("base/top")
    bottoms = [scene.obstacle_bounds(n)[0][2] for n in scene.obstacle_names if n.startswith("guard/profiles/")]
    assert min(bottoms) == pytest.approx(top)


def test_the_made_plates_come_out_with_their_material_and_holes(cell, tmp_path) -> None:
    scene, *_ = cell
    A = demo.A
    rows = {name: row for row in scene.bom().rows for name in row["names"]}
    top, adapter = rows["base/top"], rows["base/adapter"]
    assert top["category"] == adapter["category"] == "fabricated.plate"
    assert (top["attributes"]["material"], top["attributes"]["thickness_mm"]) == ("A5052", 20)
    assert (top["attributes"]["length_mm"], top["attributes"]["width_mm"]) == (1000, 945)
    assert top["attributes"]["mass_kg"] == pytest.approx(1.0 * 0.945 * 0.020 * 2680, abs=1e-3)
    assert (adapter["attributes"]["material"], adapter["attributes"]["thickness_mm"]) == ("A5052", 5)
    # Nothing is a placeholder for a design still to be done.
    assert not [r["model"] for r in scene.bom().rows if "requires engineering" in (r["description"] or "")]
    assert scene.bom().unidentified() == []

    # The arm: four M8 on its manual's Ø132 circle, where the arm stands on
    # the plate — the guard's left and front, by construction — through
    # the adapter (ISO 273's Ø9) into threads right through the plate.
    arm, nest = A.joints(scene)
    assert (arm.name, arm.b, arm.through, arm.a) == ("base/arm_mount", demo.ROBOT, ["base/adapter"], "base/top")
    assert arm.fastener.model_name == "ISO 4762 M8x35-8.8" and arm.torque_nm == (20.0, 20.0)
    assert arm.engagement_mm("m0") == pytest.approx(35 - 16 - 5) and arm.min_engagement_mm == 12.0
    holes = A.hole_table(scene, "base/top")
    of_arm = [h for h in holes if h["joint"] == "base/arm_mount"]
    assert [(h["kind"], h["size"], h["depth_mm"], h["face"]) for h in of_arm] == [("threaded", "M8x1.25", None, "+z")] * 4
    x0, y0 = demo.GUARD["left"] * 1e3, demo.GUARD["front"] * 1e3
    for h in of_arm:
        assert math.hypot(h["x_mm"] - x0, h["y_mm"] - y0) == pytest.approx(66.0, abs=1e-3)
        assert abs(h["x_mm"] - x0) == pytest.approx(abs(h["y_mm"] - y0), abs=1e-3)
    through = A.hole_table(scene, "base/adapter")
    assert [(h["kind"], h["size"]) for h in through] == [("clearance", "Ø9")] * 4
    assert sorted((round(h["x_mm"], 3), round(h["y_mm"], 3)) for h in through) == [
        (48.331, 48.331), (48.331, 141.669), (141.669, 48.331), (141.669, 141.669)]

    # The nest: four M5 under the heads the fixture draws.
    assert (nest.name, nest.b, nest.a) == ("base/nest_mount", "fixture", "base/top")
    of_nest = {h["hole"]: h for h in holes if h["joint"] == "base/nest_mount"}
    assert {(h["kind"], h["size"]) for h in of_nest.values()} == {("threaded", "M5x0.8")}
    (px, py, _pz), _ = scene.obstacle_pose("base/top")
    w, d, _t = scene.obstacle_box("base/top")
    for key, h in of_nest.items():
        (bx, by, _bz), _ = scene.obstacle_pose(f"fixture/bolt{key}")
        assert (h["x_mm"], h["y_mm"]) == pytest.approx(((bx - px + w / 2) * 1e3, (by - py + d / 2) * 1e3), abs=1e-3)
    assert nest.engagement_mm("1_0") == pytest.approx(30 - 18)

    # The screws are bought with the base and have no body in the scene.
    assert (rows["base/arm_mount/screws"]["model"], rows["base/arm_mount/screws"]["qty"]) == ("ISO 4762 M8x35-8.8", 4)
    assert (rows["base/nest_mount/screws"]["model"], rows["base/nest_mount/screws"]["qty"]) == ("ISO 4762 M5x30-8.8", 4)
    assert not [n for n in scene.obstacle_names if n.startswith(("base/arm_mount", "base/nest_mount"))]
    by_unit = {(r["unit"], r["model"]): r["qty"] for r in scene.bom(group_by="unit").rows}
    assert by_unit[("base", "ISO 4762 M8x35-8.8")] == 4 and by_unit[("base", "top (A5052 t20 1000x945)")] == 1
    assert A.check_joints(scene) == []

    # The sheet a shop is sent.
    sheet = tmp_path / "fabrication.md"
    A.export_fabrication_sheet(sheet, scene, title="misumi frame cell")
    text = sheet.read_text()
    assert "2 made part(s), 12 hole(s) from 2 bolted joint(s)." in text
    assert "\n## base/top — top (A5052 t20 1000x945)\n" in text and "\n## base/adapter — adapter (A5052 t5 190x190)\n" in text
    assert "| base/arm_mount | arm | base/adapter | base/top | 4 × ISO 4762 M8x35-8.8 | 20 | 14.0 (needs 12) |" in text


def test_a_thicker_adapter_is_refused_until_the_arm_is_raised(cell) -> None:
    scene, *_ = cell
    A = demo.A
    again = _load(scene)
    assert [j.name for j in A.joints(again)] == ["base/arm_mount", "base/nest_mount"]
    assert A.hole_table(again, "base/top") == A.hole_table(scene, "base/top")
    # The adapter made 10 mm instead of 5, its underside still on the plate.
    (x, y, z), _ = again.obstacle_pose("base/adapter")
    bt_parts = demo.bt.parts
    bt_parts.rebuild(again, "base/adapter", size=(0.19, 0.19, 0.010), position=(x, y, z + 0.0025))
    found = {f.code: f.message for f in A.check_joints(again)}
    assert set(found) == {"stack_gap", "engagement_short"}
    assert "arm sinks 5.00 mm into base/adapter" in found["stack_gap"]
    assert "engages 9.0 mm of thread, under the 12.0 mm the joint needs" in found["engagement_short"]


def _load(scene):
    import tempfile

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "cell.botrail"
        scene.save_project(path)
        return demo.bt.Scene.load_project(path)

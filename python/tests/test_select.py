"""`scene.requirements()` / `scene.check()` — what the cell asks of every BOM
line, compared with what the chosen part says. botrail derives and compares;
it never chooses: a part that falls short is an error, a part that does not
say is a warning, a line nobody has identified carries its requirements
into the `unidentified_part` note.
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import pytest

import botrail as bt

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
sys.path.insert(0, str(EXAMPLES / "drone"))

HF_CACHE = Path(os.environ.get("HF_HOME") or Path.home() / ".cache" / "huggingface") / "hub"
HAS_CATALOG = any(HF_CACHE.glob("datasets--botrail--botrail-catalog*"))

PICK = [0.95, 0.85, -1.1, 0.25, 0.0, 0.0]


def cell(*, reach_mm: float = 1000.0, part_mass: float | None = 0.8) -> bt.Scene:
    """A hand-identified pick cell: every number the derivations read is
    authored here, so the expected requirements follow by hand."""
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    scene.set_part("simple_arm", manufacturer="ACME", model="SA-6", payload_kg=3.0, reach_mm=reach_mm, mass_kg=28)
    stand = bt.parts.pedestal(scene, "stand", height=0.4, position=(0, 0))
    scene.set_robot_base_pose(*scene.frame(stand.frames[0]))
    scene.add_box("part", size=(0.06, 0.06, 0.06), position=(0.25, 0.35, 0.43))
    if part_mass is not None:
        scene.set_part("part", category="workpiece", mass_kg=part_mass)
    scene.add_conveyor("belt", zone_position=(-0.1, 0.35, 0.45), zone_size=(0.9, 0.2, 0.14), velocity=(0.12, 0, 0))
    scene.set_part("belt", manufacturer="MISUMI", model="GVL-900-200", length_mm=900, width_mm=200, max_speed_mps=0.2, load_kg=10)
    scene.add_beam_sensor("eye", frm=(0.25, 0.25, 0.43), to=(0.25, 0.45, 0.43))
    scene.add_zone_sensor("area", position=(0, 0, 0.9), size=(1.0, 0.6, 0.4))
    scene.set_part("area", model="OS32C", range_mm=1000)
    scene.add_io_node("UR", kind="robot_controller", robots=["simple_arm"], channels=bt.io.ur_standard())
    scene.set_part("UR", manufacturer="Universal Robots", model="CB3")
    scene.add_segment("to_pick", goal=PICK)
    scene.add_segment("home", goal=[0.0] * 6)
    seq = scene.sequence("pick")
    seq.step("feed", actions=[bt.seq.start("belt"), bt.seq.motion("to_pick")], transition=bt.seq.done())
    seq.step("await", transition=bt.seq.rising("eye"))
    seq.step("grip", actions=[bt.seq.attach("part")], transition=bt.seq.immediately())
    seq.step("home", actions=[bt.seq.motion("home")], transition=bt.seq.done())
    scene.auto_assign_io()  # the I/O lint is clean: what remains is the requirement comparison
    return scene


def by_key(row) -> dict[str, bt.select.Requirement]:
    return {r.key: r for r in row.requirements}


def test_requirements_follow_from_the_cell() -> None:
    scene = cell()
    req = scene.requirements()
    assert [r.target for r in req] == [r["names"][0] for r in scene.bom().rows]

    robot = by_key(req["simple_arm"])
    # Payload: no tool, the heaviest grasped part.
    assert robot["payload_kg"].value == pytest.approx(0.8) and "grasps part" in robot["payload_kg"].basis
    assert robot["payload_kg"].status == "ok" and robot["payload_kg"].provided == 3.0
    # Reach: the farthest taught goal measured at the TCP (a plain URDF has no
    # flange), from the base, plus the 10 % margin.
    base = scene.robot_base_pose[0]
    tcp = scene.robot.tcp_link
    farthest = max(
        math.dist(scene.link_pose_at(tcp, q)[0], base) for q in (PICK, [0.0] * 6)
    )
    assert robot["reach_mm"].value == pytest.approx(farthest * 1000 * 1.1, rel=1e-6)
    assert "(TCP)" in robot["reach_mm"].basis and robot["reach_mm"].status == "ok"

    belt = by_key(req["belt"])
    assert belt["length_mm"].value == 900 and belt["width_mm"].value == 200
    assert belt["speed_mps"].value == pytest.approx(0.12) and belt["speed_mps"].provided == 0.2
    # The part starts inside the transport zone: it is the belt's load.
    assert belt["load_kg"].value == pytest.approx(0.8) and belt["load_kg"].status == "ok"
    assert req["belt"].status == "ok"

    # A beam's span, an area sensor's half-diagonal.
    assert by_key(req["eye"])["sensing_range_mm"].value == pytest.approx(200)
    assert req["eye"].status == "unidentified" and req["eye"] in req.unidentified()
    area = by_key(req["area"])["range_mm"]
    assert area.value == pytest.approx(0.5 * math.hypot(1.0, 0.6) * 1000, abs=0.05) and area.status == "ok"

    # I/O nodes count the points assigned to them; the I/O report owns their
    # capacity findings, so they raise none here.
    node = by_key(req["UR"])
    assert node["di"].value == 2 and node["do"].value == 1  # eye + area / belt run
    # ... and its "provided" is what it declares: 8 DI / 8 DO here.
    assert node["di"].provided == 8 and node["di"].status == "ok" and req["UR"].status == "ok"
    assert not [f for f in req.findings() if f.target == "UR"]

    # The pedestal carries the robot standing on it.
    stand = by_key(req["stand"])["load_kg"]
    assert stand.value == pytest.approx(28) and "simple_arm standing" in stand.basis
    assert req["stand"].status == "unidentified"

    # Lines the cell asks nothing of.
    assert req["part"].requirements == [] and req["part"].status == "unidentified"
    assert req["simple_arm"].minimum == {"payload_kg": 0.8, "reach_mm": robot["reach_mm"].value}
    assert "stand" in req and "nope" not in req
    with pytest.raises(KeyError):
        req["nope"]


def test_short_unknown_and_incomplete_are_named() -> None:
    scene = cell(reach_mm=300.0, part_mass=None)
    scene.set_part("belt", manufacturer="MISUMI", model="GVL-900-200", length_mm=900)  # no width / speed / load
    req = scene.requirements()
    codes = [(f.code, f.target) for f in req.findings()]
    assert ("spec_short", "simple_arm") in codes
    assert ("spec_unknown", "belt") in codes
    # No mass on the grasped part: the payload is not guessed, the note says why.
    assert ("requirement_incomplete", "simple_arm") in codes
    assert "payload_kg" not in by_key(req["simple_arm"])
    assert any("no mass for part" in n for n in req["simple_arm"].notes)
    short = [f for f in req.findings() if f.code == "spec_short"]
    assert "reach_mm 300 < required" in short[0].message
    assert req.short() == [req["simple_arm"]] and not req.ok
    unknown = {r.key for r in req["belt"].requirements if r.status == "unknown"}
    assert unknown == {"width_mm", "speed_mps"}  # no part on the belt -> no load requirement
    assert req["belt"].status == "unknown"


def test_check_aggregates_every_static_check() -> None:
    scene = cell(reach_mm=300.0)
    report = scene.check()
    codes = [f.code for f in report.findings]
    assert not report.ok and "spec_short" in codes
    note = next(f for f in report.findings if f.code == "unidentified_part" and f.target == "eye")
    assert "needs sensing_range_mm >= 200" in note.message
    d = json.loads(report.to_json())
    assert d["ok"] is False and d["requirements"]["lines"] == len(scene.bom())
    assert d["requirements"]["short"] == 1
    assert report.to_markdown().startswith("FAIL")
    assert len(report.errors()) == 1 and report.errors()[0].target == "simple_arm"
    # Fix the robot: the check passes (unknowns and notes are not failures).
    scene.set_part("simple_arm", reach_mm=2000)
    assert scene.check().ok


def test_formats_and_sequence_filter(tmp_path: Path) -> None:
    scene = cell()
    req = scene.requirements()
    md = req.to_markdown()
    assert "| simple_arm | robot | payload_kg >= 0.8 |" in md and "Notes:" not in md
    rows = json.loads(req.to_json())["rows"]
    assert rows[0]["requirements"][0] == {
        "key": "payload_kg", "op": ">=", "value": 0.8, "basis": "grasps part 0.8 kg",
        "provided": 3.0, "provided_key": "payload_kg", "status": "ok",
    }
    csv_text = req.to_csv()
    assert csv_text.splitlines()[0].startswith("line,category,qty,identified,requirement")
    req.save(tmp_path / "req.md")
    req.save(tmp_path / "req.json")
    assert (tmp_path / "req.md").read_text() == md
    # A second program that never grasps: counting only it drops the payload.
    other = scene.sequence("idle")
    other.step("wait", transition=bt.seq.elapsed(1.0))
    assert "payload_kg" in by_key(scene.requirements(sequences=["pick"])["simple_arm"])
    assert "payload_kg" not in by_key(scene.requirements(sequences=["idle"])["simple_arm"])
    assert scene.requirements().sequences == ["pick", "idle"]
    with pytest.raises(ValueError):
        scene.requirements(sequences=["nope"])
    # The margin is a parameter, not a constant.
    r0 = by_key(scene.requirements(margin=0.0)["simple_arm"])["reach_mm"].value
    r2 = by_key(scene.requirements(margin=0.2)["simple_arm"])["reach_mm"].value
    assert r2 == pytest.approx(r0 * 1.2, rel=1e-6)
    with pytest.raises(ValueError):
        scene.requirements(margin=-1)


def test_cli_check_carries_requirements(capsys) -> None:
    from botrail._cli import main

    scene = cell()
    path = Path(os.environ.get("TMPDIR", "/tmp")) / "botrail_select_cli.botrail"
    scene.save_project(path)
    assert main(["check", str(path)]) == 0
    out = json.loads(capsys.readouterr().out)
    assert out["requirements"] == {"lines": len(scene.bom()), "short": 0, "unknown": 0, "unidentified": 3}
    assert [f["target"] for f in out["findings"] if f["code"] == "unidentified_part"] == ["eye", "stand", "part"]


def test_vehicle_lines_ask_drive_rates_and_deck_load() -> None:
    """A cart's deck load is counted at the parked frame — heading included
    — the body never counts itself, and a part without mass is a note,
    never a guess."""
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    scene.add_box("cart", size=(0.6, 0.4, 0.3), position=(2.0, 0.0, 0.15))
    # The path leaves the start northward, so the parked heading is +90°:
    # the deck, authored at +x in the vehicle frame, sits at +y in the
    # world. Everything below stands there — an unrotated frame would find
    # none of it.
    scene.add_box("cart/deck", size=(0.28, 0.28, 0.02), position=(2.0, 0.4, 0.31))
    scene.add_box("tote", size=(0.2, 0.2, 0.15), position=(2.0, 0.4, 0.4))
    scene.set_part("tote", category="workpiece", mass_kg=2.5)
    scene.add_box("loose", size=(0.05, 0.05, 0.05), position=(2.0, 0.45, 0.36))
    scene.add_vehicle(
        "cart", body=["cart", "cart/deck"],
        path=[(2.0, 0.0), (2.0, 2.0)], stations={"a": 0, "b": 1},
        speed=0.7, start="a",
        tray_position=(0.4, 0.0, 0.35), tray_size=(0.3, 0.3, 0.24),
    )
    req = scene.requirements()
    row = req["cart"]
    assert row.category == "vehicle"  # ground: the aisle stays the author's call
    r = by_key(row)
    assert r["max_speed_mps"].value == pytest.approx(0.7)
    # The tote and `loose` ride (the deck plate is the body, not cargo);
    # only the tote's 2.5 kg counts — `loose` has no mass and is a note.
    assert r["payload_kg"].value == pytest.approx(2.5)
    assert "2 part(s) on the deck at start" in r["payload_kg"].basis
    assert row.notes == ["deck load counts no mass for loose — give them mass_kg on set_part"]
    assert "max_climb_mps" not in r


def test_an_aerial_machine_is_shopped_in_the_uav_aisle() -> None:
    """An aerial vehicle asks its climb and descent rates too, and a line
    nobody identified narrows from the derived `vehicle` category into the
    only aisle that flies."""
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    scene.add_box("bee", size=(0.3, 0.3, 0.1), position=(3.0, 0.0, 0.05))
    scene.add_vehicle(
        "bee", body=["bee"],
        path=[(3.0, 0.0, 0.0), (3.0, 0.0, 1.2), (4.5, 0.0, 1.2)],
        stations={"pad": 0, "hover": 2}, speed=1.1, start="pad",
        drive="aerial", climb_speed=0.5, descent_speed=0.8,
    )
    req = scene.requirements()
    row = req["bee"]
    assert row.category == "vehicle.uav" and not row.identified
    r = by_key(row)
    assert r["max_speed_mps"].value == pytest.approx(1.1)
    assert r["max_climb_mps"].value == pytest.approx(0.5) and r["max_climb_mps"].basis == "climb rate"
    assert r["max_descent_mps"].value == pytest.approx(0.8) and r["max_descent_mps"].basis == "descent rate"
    assert row.minimum == {"max_speed_mps": 1.1, "max_climb_mps": 0.5, "max_descent_mps": 0.8}
    # Identified with a climb rating it cannot honour: short, by name.
    scene.set_part("bee", kind="device", manufacturer="ACME", model="AF-1",
                   max_speed_mps=2.0, max_climb_mps=0.4, max_descent_mps=1.0)
    r = by_key(scene.requirements()["bee"])
    assert r["max_climb_mps"].status == "short"
    assert r["max_speed_mps"].status == "ok" and r["max_descent_mps"].status == "ok"


def test_the_merged_machine_carries_its_vehicle_requirements() -> None:
    """A vehicle whose machine *is* the robot (a UAV: a rigid mount on a
    bodiless vehicle) lands its requirements on the robot's own BOM line —
    where its catalog specs answer them. An AMR stays two lines and the
    arm absorbs nothing."""
    scene = bt.Scene()
    scene.add_robot(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"), name="uav")
    scene.add_vehicle(
        "uav", body=[],
        path=[(0.0, 0.0, 0.0), (0.0, 0.0, 1.0)], stations={"pad": 0, "up": 1},
        speed=0.9, start="pad",
        drive="aerial", climb_speed=0.6, descent_speed=0.7,
    )
    scene.mount_robot("uav", robot="uav")
    req = scene.requirements()
    row = req["uav"]
    assert row.kind == "robot" and row.category == "vehicle.uav"
    r = by_key(row)
    assert r["max_speed_mps"].value == pytest.approx(0.9)
    assert r["max_climb_mps"].value == pytest.approx(0.6)
    assert len(req.rows) == len(scene.bom().rows)  # one machine, one line

    amr = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    amr.add_box("chassis", size=(0.7, 0.5, 0.3), position=(0.0, 0.0, 0.15))
    amr.add_vehicle("mule", body=["chassis"], path=[(0.0, 0.0), (2.0, 0.0)],
                    stations={"a": 0, "b": 1}, speed=0.5, start="a")
    amr.mount_robot("mule", robot="simple_arm", offset_position=(0.0, 0.0, 0.3))
    req = amr.requirements()
    assert "max_speed_mps" not in by_key(req["simple_arm"])
    assert by_key(req["mule"])["max_speed_mps"].value == pytest.approx(0.5)


def test_flight_time_is_a_cycle_fact_and_pad_waits_are_free() -> None:
    """`flight_time_min` needs the baked cycle: airborne seconds are read
    exactly off the vehicle's closed-form track — climbs, hovers and the
    descent count, waiting *on* the pad does not — and the declared hover
    endurance answers, short by name when the survey outgrows it."""
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    scene.add_box("bee", size=(0.3, 0.3, 0.1), position=(3.0, 0.0, 0.05))
    scene.add_vehicle(
        "bee", body=["bee"],
        path=[(3.0, 0.0, 0.0), (3.0, 0.0, 1.0)], stations={"pad": 0, "up": 1},
        speed=1.0, start="pad",
        drive="aerial", climb_speed=0.5, descent_speed=1.0,
    )
    seq = scene.sequence("survey")
    seq.step("t1", actions=[bt.seq.goto("bee", "up")], transition=bt.seq.device_done("bee"))
    seq.step("hover", transition=bt.seq.elapsed(1.5))
    seq.step("l1", actions=[bt.seq.goto("bee", "pad")], transition=bt.seq.device_done("bee"))
    seq.step("recharge", transition=bt.seq.elapsed(2.0))  # parked: free
    seq.step("t2", actions=[bt.seq.goto("bee", "up")], transition=bt.seq.device_done("bee"))
    seq.step("l2", actions=[bt.seq.goto("bee", "pad")], transition=bt.seq.device_done("bee"))
    tl = scene.simulate_sequences(["survey"], max_duration=60.0)
    # Climb 2 s (1 m at 0.5), hover 1.5 s, descend 1 s — twice the trip,
    # once the hover, and never the 2 s on the pad.
    assert tl.vehicle_airborne("bee") == pytest.approx(2.0 + 1.5 + 1.0 + 2.0 + 1.0, abs=0.05)
    with pytest.raises(ValueError):
        tl.vehicle_airborne("nope")

    # Without the timeline the comparison is a note, never a guess.
    row = scene.requirements()["bee"]
    assert "flight_time_min" not in by_key(row)
    assert any("bake the cycle" in n for n in row.notes)
    # With it: airborne x 1.1 / 60, answered by the declared endurance.
    airborne = tl.vehicle_airborne("bee")
    scene.set_part("bee", kind="device", manufacturer="ACME", model="AF-1",
                   max_speed_mps=2.0, max_climb_mps=1.0, max_descent_mps=1.5,
                   flight_time_min=18.0)
    r = by_key(scene.requirements(timeline=tl)["bee"])
    assert r["flight_time_min"].value == pytest.approx(airborne * 1.1 / 60.0, abs=0.01)
    assert "airborne" in r["flight_time_min"].basis and r["flight_time_min"].status == "ok"
    # A machine rated under the survey: the check goes red, by name.
    scene.set_part("bee", kind="device", manufacturer="ACME", model="AF-1",
                   max_speed_mps=2.0, max_climb_mps=1.0, max_descent_mps=1.5,
                   flight_time_min=0.1)
    report = scene.check(timeline=tl)
    assert not report.ok
    assert any(f.code == "spec_short" and "flight_time_min" in f.message for f in report.errors())


X500_DIST = Path.home() / "projects" / "botrail-catalog-builder" / "dist"


@pytest.mark.skipif(not (X500_DIST / "px4" / "x500" / "x500" / "r1").exists(),
                    reason="x500 package not built locally")
def test_aerial_requirements_meet_the_x500_manifest() -> None:
    """The drone demo against the real airframe package: the authored
    indoor rates are asked, the manifest's PX4 limits answer them, and
    `search_for` finds the machine in the `vehicle.uav` aisle."""
    pytest.importorskip("huggingface_hub", reason="the drone demo's arm needs the optional catalog extra")
    import drone_survey_demo as demo

    scene, tl = demo.bake(pack=X500_DIST / "px4" / "x500" / "x500" / "r1")
    req = scene.requirements(timeline=tl)
    row = req["drone"]
    assert row.kind == "robot" and row.category == "vehicle.uav" and row.identified
    r = by_key(row)
    assert r["max_speed_mps"].status == "ok" and r["max_speed_mps"].provided == 12.0
    assert r["max_climb_mps"].status == "ok" and r["max_climb_mps"].provided == 3.0
    assert r["max_descent_mps"].status == "ok" and r["max_descent_mps"].provided == 1.5
    # The whole survey flies inside the declared 18 min hover endurance.
    assert r["flight_time_min"].provided == 18.0 and r["flight_time_min"].status == "ok"
    assert r["flight_time_min"].value == pytest.approx(tl.vehicle_airborne("drone") * 1.1 / 60.0, abs=0.01)
    assert not [f for f in req.findings() if f.target == "drone"]
    cands = bt.catalog.search_for(row, index=X500_DIST / "index.json")
    assert any(p.id.startswith("px4/x500/x500/") for p in cands)


@pytest.mark.skipif(not HAS_CATALOG, reason="botrail catalog not in the HF cache")
def test_catalog_robot_and_tool_rows() -> None:
    """Catalog specs and their gaps survive selection: tool requirements
    follow the grasp, and reach uses the declared robot flange."""
    # Pin the package IDs and dataset snapshot so newer aliases cannot change
    # this regression's declared and deliberately unspecified properties.
    revision = "301f5d98101403c791dde7f514a27f77e083ab30"
    robot = bt.Robot.from_catalog("universal_robots/ur/ur5e/r2", revision=revision)
    tool = bt.Robot.from_catalog("robotiq/2f/2f-85/r2", revision=revision)
    scene = bt.Scene(robot.attach_tool(tool), name="ur5e")
    scene.add_box("carton", size=(0.25, 0.18, 0.15), position=(0.6, 0.0, 0.5))
    scene.set_part("carton", category="workpiece", mass_kg=2.3)
    scene.add_segment("to_pick", goal=[0.0, -1.2, 1.4, -1.8, -1.57, 0.0, 0.0])
    seq = scene.sequence("pick")
    seq.step("go", actions=[bt.seq.motion("to_pick")], transition=bt.seq.done())
    seq.step("grip", actions=[bt.seq.attach("carton")], transition=bt.seq.immediately())
    req = scene.requirements()
    arm, grip = by_key(req["ur5e"]), by_key(req["ur5e/tool"])
    # The reference gripper declares no mass. The numeric comparison uses
    # the known workpiece subtotal; the incomplete tool load remains visible.
    assert arm["payload_kg"].value == pytest.approx(2.3) and arm["payload_kg"].status == "ok"
    assert "tool mass unknown" in arm["payload_kg"].basis
    assert any("tool has no mass_kg" in note for note in req["ur5e"].notes)
    assert any(
        f.code == "requirement_incomplete" and f.target == "ur5e"
        and "tool has no mass_kg" in f.message
        for f in req.findings()
    )
    assert "(flange)" in arm["reach_mm"].basis and arm["reach_mm"].provided == 850
    assert grip["payload_kg"].value == pytest.approx(2.3)
    assert grip["payload_kg"].provided is None and grip["payload_kg"].status == "unknown"
    # 85 mm of stroke cannot open past the carton's smallest side.
    assert grip["stroke_mm"].value == 150 and grip["stroke_mm"].status == "short"
    # Holding force: m·g × SF 2 / (μ 0.5 × 2 surfaces) = 2.3 × 19.62 N.
    assert grip["grip_force_n"].value == pytest.approx(45.1)
    assert grip["grip_force_n"].provided is None and grip["grip_force_n"].status == "unknown"
    assert req["ur5e/tool"].minimum == {
        "payload_kg": 2.3,
        "stroke_mm": 150.0,
        "grip_force_n": 45.1,
    }
    # Stroke is declared and too short; payload and holding-force capacities
    # are deliberately unspecified for the public reference model.
    assert [f.code for f in req.findings() if f.target == "ur5e/tool"] == [
        "spec_unknown",
        "spec_short",
        "spec_unknown",
    ]


def test_payload_counts_a_robots_own_tools_once() -> None:
    """The same tool on two robots is one line of the bill: each robot's
    payload still counts only the tool it carries."""
    arm = bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf")
    gun = bt.Robot.from_urdf(EXAMPLES / "assets" / "spray_gun.urdf")
    scene = bt.Scene(arm.attach_tool(gun, flange=arm.tcp_link), name="a")
    scene.add_robot(arm.attach_tool(gun, flange=arm.tcp_link), name="b", base_position=(2.0, 0.0, 0.0))
    for robot in ("a", "b"):
        scene.set_part(robot, manufacturer="ACME", model="SA-6", payload_kg=3.0)
        scene.set_part(f"{robot}/tool", manufacturer="ACME", model="GUN-1", category="tool.spray_gun", mass_kg=1.2)
    assert [(row["names"], row["qty"]) for row in scene.bom().rows[:2]] == [(["a", "b"], 2), (["a/tool", "b/tool"], 2)]
    payload = by_key(scene.requirements()["a"])["payload_kg"]
    assert payload.value == pytest.approx(1.2) and payload.basis == "tool 1.2 kg" and payload.status == "ok"


def _two_armed(*, right_group: str | None = "right") -> bt.Scene:
    """The two-armed fixture with a 0.4 kg tool on each arm and a part for
    each to take: 0.5 kg on the left, 0.2 kg on the right."""
    dual = bt.Robot.from_urdf(EXAMPLES / "assets" / "dual_arm_test.urdf")
    gun = bt.Robot.from_urdf(EXAMPLES / "assets" / "spray_gun.urdf")
    robot = dual.attach_tool(gun, group="left", flange="left_hand", prefix="l_")
    robot = robot.attach_tool(gun, group=right_group, flange="right_hand", prefix="r_")
    scene = bt.Scene(robot, name="pair")
    scene.set_part("pair", manufacturer="ACME", model="TWIN-1", payload_kg=1.0)
    for tool in ("pair/tool", "pair/tool2"):
        scene.set_part(tool, manufacturer="ACME", model="GUN-1", category="tool.spray_gun", mass_kg=0.4)
    scene.add_box("a", size=(0.05, 0.05, 0.05), position=(0.3, 0.3, 0.5))
    scene.set_part("a", category="workpiece", mass_kg=0.5)
    scene.add_box("b", size=(0.05, 0.05, 0.05), position=(0.3, -0.3, 0.5))
    scene.set_part("b", category="workpiece", mass_kg=0.2)
    return scene


def test_a_dual_arm_product_asks_payload_of_its_most_loaded_arm() -> None:
    """One line, a payload per arm: each arm carries its own tool and what
    it grasps, and the line asks for the heavier of the two — not for both
    tools and the heaviest part together."""
    scene = _two_armed()
    assert by_key(scene.requirements()["pair"])["payload_kg"].basis == "arm `left`: tool 0.4 kg"
    scene.sequence("left").step("grip", actions=[bt.seq.attach("a", group="left")], transition=bt.seq.immediately())
    scene.sequence("right").step("grip", actions=[bt.seq.attach("b", group="right")], transition=bt.seq.immediately())
    payload = by_key(scene.requirements()["pair"])["payload_kg"]
    assert payload.value == pytest.approx(0.9) and payload.status == "ok"
    assert payload.basis == "arm `left`: tool 0.4 kg, grasps a 0.5 kg"
    # The other arm alone: its own 0.4 kg tool and its 0.2 kg part.
    assert by_key(scene.requirements(sequences=["right"])["pair"])["payload_kg"].value == pytest.approx(0.6)
    # The tools are one line of two; it asks for the heaviest grasp of either arm.
    assert by_key(scene.requirements()["pair/tool"])["payload_kg"].value == pytest.approx(0.5)


def test_what_names_no_arm_counts_on_every_arm() -> None:
    """A grasp whose `attach` names no arm, and a tool attached without
    one, could be either arm's: neither is left out of an arm's load."""
    scene = _two_armed()
    scene.sequence("left").step("grip", actions=[bt.seq.attach("b", group="left")], transition=bt.seq.immediately())
    scene.sequence("loose").step("grip", actions=[bt.seq.attach("a", link="r_tip")], transition=bt.seq.immediately())
    payload = by_key(scene.requirements()["pair"])["payload_kg"]
    assert payload.value == pytest.approx(0.9) and "grasps a 0.5 kg" in payload.basis
    # The right arm's tool attached by its flange alone: 0.4 kg more on the left arm too.
    scene = _two_armed(right_group=None)
    scene.sequence("left").step("grip", actions=[bt.seq.attach("a", group="left")], transition=bt.seq.immediately())
    payload = by_key(scene.requirements()["pair"])["payload_kg"]
    assert payload.value == pytest.approx(1.3) and payload.status == "short"
    assert payload.basis == "arm `left`: tool 0.8 kg, grasps a 0.5 kg"


def test_a_machine_tool_asks_the_arm_for_reach_before_anything_is_taught() -> None:
    """The opening decides the arm: a machine's table, through its side
    door, is a reach requirement on the robot beside it — no taught pose
    needed — and a machine across the hall is not this robot's."""
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"), base_position=(1.4, -0.35, 0.0))
    bt.parts.machine_tool(scene, "vmc", model="VMC-1", manufacturer="ACME")
    bt.parts.machine_tool(scene, "far", position=(9.0, 0.0), model="VMC-2", manufacturer="ACME")
    line = scene.requirements()["simple_arm"]
    reach = [r for r in line.requirements if r.key == "reach_mm"]
    assert len(reach) == 1 and "the table of `vmc`" in reach[0].basis
    (tx, ty, tz), _ = scene.frame("vmc/table")
    distance = ((tx - 1.4) ** 2 + (ty + 0.35) ** 2 + tz ** 2) ** 0.5
    assert reach[0].value == pytest.approx(distance * 1000.0 * 1.1, abs=0.2)


def test_a_lathe_asks_for_reach_to_its_spindle() -> None:
    # The turning counterpart: the spindle nose, through the front door.
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"), base_position=(-0.55, -1.7, 0.0))
    bt.parts.lathe(scene, "lathe", model="ST-10", manufacturer="Haas")
    line = scene.requirements()["simple_arm"]
    reach = [r for r in line.requirements if r.key == "reach_mm"]
    assert len(reach) == 1 and "the spindle of `lathe`" in reach[0].basis and "front opening" in reach[0].basis
    (sx, sy, sz), _ = scene.frame("lathe/spindle")
    distance = ((sx + 0.55) ** 2 + (sy + 1.7) ** 2 + sz ** 2) ** 0.5
    assert reach[0].value == pytest.approx(distance * 1000.0 * 1.1, abs=0.2)


def test_power_supply_requirement_counts_the_loads_at_its_voltage() -> None:
    """Each supply is asked for the current of the parts at its own voltage.
    A part that does not say its voltage counts against every supply (with a
    note), and two supplies at one voltage each see the same loads."""
    scene = bt.Scene()
    bt.parts.power_supply(scene, "ps24", (0, 0, 0), size=(.1, .1, .2), model="S8-240", output_v=24, output_a=10)
    bt.parts.power_supply(scene, "ps48", (0.3, 0, 0), size=(.1, .1, .2), model="S8-480", output_v=48, output_a=4)
    for name, x, attrs in (
        ("eye", 1.0, dict(voltage_v=24, current_a=0.1)),
        ("valve", 1.3, dict(voltage_v=24, current_a=0.2)),
        ("drive", 1.6, dict(voltage_v=48, current_a=4.5)),
        ("beacon", 1.9, dict(current_a=0.5)),  # no voltage_v — counted everywhere
    ):
        scene.add_box(name, size=(.05, .05, .05), position=(x, 0, .5))
        scene.set_part(name, model=name, **attrs)
    req = scene.requirements()
    ps24, ps48 = by_key(req["ps24"]), by_key(req["ps48"])
    assert ps24["output_a"].value == pytest.approx(0.8) and ps24["output_a"].status == "ok"
    assert "at 24 V" in ps24["output_a"].basis and ps24["output_a"].provided == 10
    assert ps48["output_a"].value == pytest.approx(5.0) and ps48["output_a"].status == "short"
    assert any("beacon" in note and "voltage_v" in note for note in req["ps24"].notes)
    assert scene.check().ok is False  # the 48 V supply is short
    # A second 24 V supply sees the same loads, and says so.
    bt.parts.power_supply(scene, "ps24b", (0.6, 0, 0), size=(.1, .1, .2), model="S8-241", output_v=24, output_a=10)
    req = scene.requirements()
    assert by_key(req["ps24b"])["output_a"].value == pytest.approx(0.8)
    assert any("ps24b" in note for note in req["ps24"].notes)
    # Two identical units merge into one BOM row; the note counts the units.
    bt.parts.power_supply(scene, "ps24c", (0.9, 0, 0), size=(.1, .1, .2), model="S8-240", output_v=24, output_a=10)
    req = scene.requirements()
    assert by_key(req["ps24"])["output_a"].value == pytest.approx(0.8)
    assert any("2 units" in note for note in req["ps24"].notes)


# --------------------------------------------------------- controller boxes


def test_a_placed_controller_asks_for_its_robot_cable() -> None:
    """A controller box on the floor plan needs a cable from the arm's base:
    the run along the axes plus slack, against the `cable_m` on its line.
    The capacity requirements of the same node stay the I/O report's
    business — only the cable raises a spec finding."""
    scene = cell()  # `UR` declared and identified, not placed
    assert [f.code for f in scene.check() if f.target == "UR"] == ["controller_unplaced"]
    assert "cable_m" not in by_key(scene.requirements()["UR"])
    scene.remove_io_node("UR")
    box = bt.parts.controller(scene, "UR", robots=["simple_arm"], size=(0.475, 0.423, 0.268),
                              position=(1.0, 0.0), channels=bt.io.ur_standard(), cable_m=6,
                              manufacturer="Universal Robots", model="CB3")
    scene.auto_assign_io()
    row = scene.requirements()["UR"]
    cable = by_key(row)["cable_m"]
    # Base at (0, 0, 0.4) on the pedestal, box origin at (1, 0, 0.134): 1.266 m along the axes + 1 m.
    assert cable.value == pytest.approx(2.27) and cable.status == "ok" and cable.provided == 6.0
    assert "simple_arm base to UR/body 1.27 m along the axes + 1 m slack" == cable.basis
    assert by_key(row)["di"].lint is False and cable.lint is True
    report = scene.check()
    assert [f.code for f in report if f.target == "UR"] == []
    # The same box across the cell: the 6 m cable falls short, and says so.
    box.remove(scene)
    bt.parts.controller(scene, "UR", robots=["simple_arm"], size=(0.475, 0.423, 0.268),
                        position=(5.0, 0.0), channels=bt.io.ur_standard(), cable_m=6,
                        manufacturer="Universal Robots", model="CB3")
    scene.auto_assign_io()
    short = next(f for f in scene.check() if f.code == "spec_short" and f.target == "UR")
    assert "cable_m 6 < required 6.27" in short.message and "5.27 m along the axes" in short.message
    assert scene.check(cable_slack_m=0.5).errors() == []
    assert scene.requirements(cable_slack_m=0)["UR"].status == "ok"
    with pytest.raises(ValueError, match="cable_slack_m"):
        scene.requirements(cable_slack_m=-1)
    # The longer cable the maker sells clears it.
    scene.set_part("UR", kind="io_node", manufacturer="Universal Robots", model="CB3", cable_m=12, mount="floor")
    assert scene.check().errors() == []
    # An arm with no controller declared at all: the derived line is unplaced.
    bare = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    unplaced = next(f for f in bare.check() if f.code == "controller_unplaced")
    assert unplaced.target == "simple_arm/controller" and "bt.parts.controller" in unplaced.message


def test_service_space_in_front_of_a_cabinet_door() -> None:
    """The space in front of a control cabinet's door — the door's width, the
    box's height, `service_clearance_m` deep — must be free of solid
    obstacles; decoration, the floor and the cabinet's own parts do not
    count, the maker's stated clearance overrides the default, and the
    space turns with the door."""
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    bt.parts.cabinet(scene, "cab", size=(0.6, 0.4, 1.6), position=(-1.0, 1.0), model="FZ40-616")
    assert [f.code for f in scene.check() if f.target == "cab"] == []
    # A bin 0.3 m in front of the door (the door faces -Y): blocked.
    scene.add_box("bin", size=(0.3, 0.3, 0.4), position=(-1.0, 0.3, 0.2))
    blocked = next(f for f in scene.check() if f.code == "service_space")
    assert blocked.severity == "warning" and blocked.target == "cab"
    assert blocked.message == "cab: 0.9 m in front of cab/front is blocked by bin"
    # A shallower space clears it — as an argument, or as the maker's figure on the part.
    assert [f.code for f in scene.check(service_clearance_m=0.3) if f.target == "cab"] == []
    scene.set_part("cab", model="FZ40-616", service_clearance_mm=300)
    assert [f.code for f in scene.check() if f.target == "cab"] == []
    scene.set_part("cab", model="FZ40-616")
    # Decoration and floor markings do not block; a slab beside the door does not either.
    scene.set_obstacle_enabled("bin", False)
    assert [f.code for f in scene.check() if f.target == "cab"] == []
    scene.set_obstacle_enabled("bin", True)
    scene.set_obstacle_pose("bin", (-1.0, 0.3, 0.005))
    scene.add_box("marking", size=(2.0, 2.0, 0.01), position=(-1.0, 0.5, 0.005))
    scene.set_obstacle_pose("bin", (-1.6, 0.3, 0.2))  # x from -1.75 to -1.45, west of the 0.6 m door
    assert [f.code for f in scene.check() if f.target == "cab"] == []
    # A door turned a quarter faces +X: the space lies east of it.
    bt.parts.cabinet(scene, "cab2", size=(0.6, 0.4, 1.6), position=(0.0, 2.0), yaw=math.pi / 2, model="FZ40-616")
    scene.add_box("cart", size=(0.4, 0.4, 0.8), position=(0.6, 2.0, 0.4))
    assert [f.target for f in scene.check() if f.code == "service_space"] == ["cab2"]
    scene.set_obstacle_pose("cart", (0.6, 2.6, 0.4))
    assert [f.target for f in scene.check() if f.code == "service_space"] == []
    # A controller box has a door too.
    bt.parts.controller(scene, "UR", robots=["simple_arm"], size=(0.46, 0.449, 0.254), position=(2.0, 0.0),
                        manufacturer="Universal Robots", model="e-Series")
    scene.add_box("tote", size=(0.3, 0.3, 0.3), position=(2.0, -0.5, 0.15))
    assert [f.target for f in scene.check() if f.code == "service_space"] == ["UR"]
    with pytest.raises(ValueError, match="service_clearance_m"):
        scene.check(service_clearance_m=-0.1)


def test_cli_check_fails_on_a_short_cable(tmp_path: Path) -> None:
    from botrail._cli import main

    scene = cell()
    scene.remove_io_node("UR")
    bt.parts.controller(scene, "UR", robots=["simple_arm"], size=(0.475, 0.423, 0.268),
                        position=(5.0, 0.0), channels=bt.io.ur_standard(), cable_m=6,
                        manufacturer="Universal Robots", model="CB3")
    scene.auto_assign_io()
    path = tmp_path / "far.botrail"
    scene.save_project(path)
    assert main(["check", str(path)]) == 1


AGF_URDF = """
<robot name="agf_sketch">
  <link name="base_footprint"/>
  <joint name="base_joint" type="fixed">
    <parent link="base_footprint"/><child link="base_link"/><origin xyz="0 0 0.1"/>
  </joint>
  <link name="base_link">
    <visual><origin xyz="-0.6 0 0.5"/><geometry><box size="1.0 0.8 1.0"/></geometry></visual>
    <collision><origin xyz="-0.6 0 0.5"/><geometry><box size="1.0 0.8 1.0"/></geometry></collision>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="left_wheel"/><origin xyz="0 0.35 0"/><axis xyz="0 1 0"/>
  </joint>
  <link name="left_wheel"/>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="right_wheel"/><origin xyz="0 -0.35 0"/><axis xyz="0 1 0"/>
  </joint>
  <link name="right_wheel"/>
  <joint name="lift" type="prismatic">
    <parent link="base_link"/><child link="carriage"/><origin xyz="0 0 -0.1"/><axis xyz="0 0 1"/>
    <limit lower="0" upper="2.0" effort="1000" velocity="0.3"/>
  </joint>
  <link name="carriage">
    <visual><origin xyz="0.6 0.25 0.065"/><geometry><box size="1.2 0.1 0.05"/></geometry></visual>
    <collision><origin xyz="0.6 0.25 0.065"/><geometry><box size="1.2 0.1 0.05"/></geometry></collision>
    <visual><origin xyz="0.6 -0.25 0.065"/><geometry><box size="1.2 0.1 0.05"/></geometry></visual>
    <collision><origin xyz="0.6 -0.25 0.065"/><geometry><box size="1.2 0.1 0.05"/></geometry></collision>
  </link>
  <joint name="fork_seat" type="fixed">
    <parent link="carriage"/><child link="forks"/><origin xyz="0 0 0.09"/>
  </joint>
  <link name="forks"/>
</robot>
"""

# A sketched stacker: no category, no specs — what a builder's package
# looks like before anyone has ordered it. The `mast` group and the wheels
# are what make it a forklift to the derivations.
AGF_MANIFEST = """schema_version: '0.1'
id: acme/agf/sketch/r1
distribution: public
name: Sketch stacker
manufacturer:
  name: ACME
assets:
  urdf: urdf/model.urdf
frames:
  base_frame: base_footprint
  tcp_default: forks
  groups:
    - {name: mast, tip: carriage, joints: [lift]}
locomotion:
  kind: wheeled
  drive: differential
  wheels:
    - {joint: left_wheel_joint, radius_m: 0.1}
    - {joint: right_wheel_joint, radius_m: 0.1}
"""


def test_a_forklift_asks_its_mast_its_gears_and_what_it_lifts_at_once(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """A robot that rolls its own vehicle and lifts with a `mast` (no arm)
    is a forklift: shopped in `vehicle.forklift`, asked no reach and no
    hand heights but the fork seat's highest and lowest positions over the
    cycle's ramps, both gears' speeds, and the mass of what it lifts at
    once — a pallet's boards and the load on them go up as one hold, the
    pallet's mass counted once, not once per board."""
    pkg = tmp_path / "sketch"
    (pkg / "urdf").mkdir(parents=True)
    (pkg / "urdf" / "model.urdf").write_text(AGF_URDF)
    (pkg / "manifest.yaml").write_text(AGF_MANIFEST)
    scene = bt.Scene(bt.Robot.from_package(pkg), name="agf")
    scene.add_vehicle(
        "base", body=[], path=[(0.0, 0.0), (4.0, 0.0), (4.0, 3.0)],
        stations={"home": 0, "pick": 1, "rack": 2}, start="home",
        speed=0.5, reverse_speed=1.5, allow_reverse=True,
        arrive={"pick": "forward", "rack": "forward"},
    )
    scene.mount_robot("base", robot="agf", wheels=bt.Wheels.from_catalog(pkg))
    pallet = bt.parts.pallet(scene, "pallet", (4.7, 0.0), size=(1.2, 0.8, 0.144), mass_kg=20.0)
    load = scene.add_box("pallet/load", size=(1.1, 0.7, 0.6), position=(4.7, 0.0, 0.144 + 0.3))
    scene.set_part(load, category="workpiece", mass_kg=100.0)
    sq = scene.sequence("shift")
    sq.step("to_pick", actions=[bt.seq.goto("base", "pick")], transition=bt.seq.device_done("base"))
    sq.step("seat", actions=[bt.seq.ramp({"lift": 0.01}, 0.1, robot="agf")], transition=bt.seq.done())
    sq.step(
        "hold",
        actions=[bt.seq.attach(p, link="forks", robot="agf") for p in [*pallet.obstacles, load]],
        transition=bt.seq.immediately(),
    )
    sq.step("raise", actions=[bt.seq.ramp({"lift": 1.2}, 4.0, robot="agf")], transition=bt.seq.done())
    sq.step("to_rack", actions=[bt.seq.goto("base", "rack")], transition=bt.seq.device_done("base"))
    sq.step("land", actions=[bt.seq.ramp({"lift": 1.15}, 0.2, robot="agf")], transition=bt.seq.done())

    row = scene.requirements()["agf"]
    assert row.category == "vehicle.forklift" and row.notes == []
    r = by_key(row)
    assert set(r) == {"payload_kg", "lift_height_mm", "fork_height_lowered_mm", "max_speed_mps", "max_speed_fork_first_mps"}
    assert r["payload_kg"].value == pytest.approx(120.0)
    assert r["payload_kg"].basis == "grasps pallet + pallet/load 120 kg"
    # The fork seat is 0.09 m over the carriage: the `raise` ramp puts it
    # at 1.29 m, the `seat` ramp at 0.10 m, and each ramp leaves the mast
    # where it put it for the next.
    assert r["lift_height_mm"].value == pytest.approx(1290.0) and "`raise`" in r["lift_height_mm"].basis
    assert r["fork_height_lowered_mm"].op == "<=" and r["fork_height_lowered_mm"].value == pytest.approx(100.0)
    assert "`seat`" in r["fork_height_lowered_mm"].basis
    assert r["max_speed_mps"].value == pytest.approx(1.5) and r["max_speed_mps"].basis == "travel speed in reverse"
    assert r["max_speed_fork_first_mps"].value == pytest.approx(0.5)
    # Shopping carries the maximum along as a `__max` filter, the minimums as they are.
    asked: dict = {}
    monkeypatch.setattr(bt.catalog, "search", lambda category, index=None, **filters: asked.update(category=category, **filters) or [])
    bt.catalog.search_for(row)
    assert asked["category"] == "vehicle.forklift" and asked["lift_height_mm"] == 1290.0
    assert asked["fork_height_lowered_mm__max"] == 100.0 and "fork_height_lowered_mm" not in asked
    # A stacker that lifts 1.2 m falls short by name; forks that lower to
    # 90 mm get under the pallet.
    scene.set_part("agf", manufacturer="ACME", model="ST-12", lift_height_mm=1200, fork_height_lowered_mm=90,
                   payload_kg=1000, max_speed_mps=1.6, max_speed_fork_first_mps=0.6)
    r = by_key(scene.requirements()["agf"])
    assert r["lift_height_mm"].status == "short" and r["fork_height_lowered_mm"].status == "ok"
    assert {k: v.status for k, v in r.items() if k != "lift_height_mm"} == dict.fromkeys(
        ["payload_kg", "fork_height_lowered_mm", "max_speed_mps", "max_speed_fork_first_mps"], "ok"
    )

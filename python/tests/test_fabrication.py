"""Made parts and the joints a cell is built with — `bt.parts.fabricate` /
`plate`, `bt.assembly.bolt_on`, `joints`, `hole_table` and the fabrication
sheet (.internal/design-part-level.md, P1) — asserted without the catalog.

What these pin: a plate is identified by what it is made of and how big it
is, read off its box; one hole pattern — the mounted part's — puts the
tapped holes in the plate the screws end in and the clearance holes in
every plate they pass, in the plate's own coordinates; the screws are one
line of the bill with no body in the scene; a joint that does not add up
is refused with the numbers; the joint lives on the bill, so a cell opened
from its project file still has its hole table, and it follows the plates
when they move."""

import math
from pathlib import Path

import botrail as bt
import pytest

A = bt.assembly
EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
IDENTITY = (0.0, 0.0, 0.0, 1.0)
PCD = 132.0


def ring(kind: str = "clearance", **more) -> A.BoltPattern:
    """Four holes on a 132 mm circle at 45°: a cobot's base."""
    r = PCD / 2
    return A.BoltPattern([
        A.Hole(f"m{i}", (r * math.cos(math.radians(45 + 90 * i)), r * math.sin(math.radians(45 + 90 * i))),
               kind, **more) for i in range(4)])


def stand(adapter: float = 0.010) -> tuple[bt.Scene, str]:
    """An arm on an adapter on a top plate: the top 400 x 300 x 20 with
    its face at z = 0.51, the adapter 200 x 200 on it, 50 mm along x."""
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    bt.parts.plate(scene, "stand/top", (0.4, 0.3, 0.02), (1.0, 0.5, 0.50), material="A5052")
    bt.parts.plate(scene, "stand/adapter", (0.2, 0.2, adapter), (1.05, 0.5, 0.51 + adapter / 2),
                   material="A5052", collide=False)
    scene.set_robot_base_pose((1.05, 0.5, 0.51 + adapter), IDENTITY)
    return scene, scene.robots[0]


def mount(scene, arm, **kw) -> A.Joint:
    args = {"onto": "stand/top", "through": ["stand/adapter"], "pattern": ring(diameter_mm=8.4),
            "fastener": A.iso4762(8, 35), "grip_mm": 12.0, "torque_nm": 20.0, "min_engagement_mm": 10.0}
    args.update(kw)
    return A.bolt_on(scene, "stand/arm_mount", arm, **args)


def rows_of(scene) -> dict:
    return {name: row for row in scene.bom().rows for name in row["names"]}


def test_a_plate_is_identified_by_what_it_is_made_of() -> None:
    scene, _arm = stand()
    rows = rows_of(scene)
    top = rows["stand/top"]
    assert top["category"] == "fabricated.plate" and top["model"] == "top (A5052 t20 400x300)"
    assert top["attributes"]["material"] == "A5052"
    assert (top["attributes"]["thickness_mm"], top["attributes"]["length_mm"], top["attributes"]["width_mm"]) == (
        20, 400, 300)
    # JIS H 4000's 2.68 for A5052: 0.4 x 0.3 x 0.02 m of it.
    assert top["attributes"]["mass_kg"] == pytest.approx(0.4 * 0.3 * 0.02 * 2680, abs=1e-3)
    assert scene.obstacle_enabled("stand/top") and not scene.obstacle_enabled("stand/adapter")
    assert not [n for row in scene.bom().unidentified() for n in row["names"] if n.startswith("stand/")]

    # An existing box, stood on edge: the thickness is still its smallest side.
    scene.add_box("rib", size=(0.006, 0.2, 0.1), position=(2.0, 0.0, 0.05))
    assert bt.parts.fabricate(scene, "rib", material="SS400", finish="black oxide", model="RIB-01") == "obstacle"
    rib = rows_of(scene)["rib"]
    assert rib["model"] == "RIB-01" and rib["attributes"]["finish"] == "black oxide"
    assert (rib["attributes"]["thickness_mm"], rib["attributes"]["length_mm"], rib["attributes"]["width_mm"]) == (
        6, 200, 100)
    # A material botrail has no density for is not weighed — unless told.
    scene.add_box("pad", size=(0.1, 0.1, 0.01), position=(2.0, 1.0, 0.005))
    bt.parts.fabricate(scene, "pad", material="POM")
    assert "mass_kg" not in rows_of(scene)["pad"]["attributes"]
    bt.parts.fabricate(scene, "pad", material="POM", density=1410)
    assert rows_of(scene)["pad"]["attributes"]["mass_kg"] == pytest.approx(0.141)
    # A weldment is a group: named and made of something, not measured.
    scene.add_box("bracket/foot", size=(0.1, 0.1, 0.006), position=(3.0, 0.0, 0.003))
    scene.add_box("bracket/post", size=(0.006, 0.1, 0.2), position=(3.0, 0.0, 0.106))
    assert bt.parts.fabricate(scene, "bracket", material="SS400") == "group"
    bracket = rows_of(scene)["bracket"]
    assert bracket["category"] == "fabricated" and bracket["model"] == "bracket (SS400)"
    assert "thickness_mm" not in bracket["attributes"]
    with pytest.raises(ValueError, match="not an obstacle or a group"):
        bt.parts.fabricate(scene, "nothing", material="A5052")
    with pytest.raises(ValueError, match="positive"):
        bt.parts.plate(scene, "flat", (0.1, 0.1, 0.0), (0, 0, 0), material="A5052")


def test_a_plate_is_made_again_at_another_size() -> None:
    scene, _arm = stand()
    bt.parts.rebuild(scene, "stand/adapter", size=(0.2, 0.2, 0.012))
    adapter = rows_of(scene)["stand/adapter"]
    assert adapter["model"] == "adapter (A5052 t12 200x200)" and adapter["attributes"]["thickness_mm"] == 12
    assert not scene.obstacle_enabled("stand/adapter")


def test_bolt_on_derives_the_plates_holes_from_the_parts_pattern() -> None:
    scene, arm = stand()
    before = (list(scene.obstacle_names), dict(scene.frames))
    joint = mount(scene, arm)
    # The screws end in the top plate's threads; the arm is under their heads.
    assert (joint.a, joint.b, joint.through) == ("stand/top", arm, ["stand/adapter"])
    assert joint.engagement_mm("m0") == pytest.approx(35 - 12 - 10)
    assert joint.grip_mm("m0") == pytest.approx(22.0) and joint.thickness_m == pytest.approx(0.022)
    assert sorted(joint.order) == ["m0", "m1", "m2", "m3"]
    # The mating plane is the top plate's face; the heads seat 12 + 10 mm above it.
    assert joint.seat[0] == pytest.approx((1.05, 0.5, 0.51))
    assert joint.hole_pose("m0")[0][2] == pytest.approx(0.532)
    # Nothing was put in the scene: no screw bodies, no frames.
    assert (list(scene.obstacle_names), dict(scene.frames)) == before

    # The top plate: four M8 threads right through, laid out from its own
    # corner — the arm stands 50 mm off the plate's middle along x.
    top = A.hole_table(scene, "stand/top")
    assert [(r["hole"], r["kind"], r["size"], r["depth_mm"], r["face"], r["view"]) for r in top] == [
        (f"m{i}", "threaded", "M8x1.25", None, "+z", "+z") for i in range(4)]
    off = PCD / 2 * math.sqrt(0.5)
    assert [r["x_mm"] for r in top] == pytest.approx([250 + off, 250 - off, 250 - off, 250 + off], abs=1e-3)
    assert [r["y_mm"] for r in top] == pytest.approx([150 + off, 150 + off, 150 - off, 150 - off], abs=1e-3)
    assert {r["joint"] for r in top} == {"stand/arm_mount"} and {r["screw"] for r in top} == {"ISO 4762 M8x35-8.8"}
    # The adapter between: the same four, drilled to ISO 273's medium Ø9.
    adapter = A.hole_table(scene, "stand/adapter")
    assert [(r["kind"], r["size"], r["diameter_mm"]) for r in adapter] == [("clearance", "Ø9", 9.0)] * 4
    assert (adapter[0]["x_mm"], adapter[0]["y_mm"]) == pytest.approx((100 + off, 100 + off), abs=1e-3)

    # The screws: one line, four of them, bought for the stand.
    screws = rows_of(scene)["stand/arm_mount/screws"]
    assert (screws["category"], screws["model"], screws["qty"]) == ("fastener", "ISO 4762 M8x35-8.8", 4)
    assert screws["attributes"]["thread_mm"] == 8 and screws["attributes"]["property_class"] == "8.8"
    item = next(p for p in scene.parts() if p["target"] == "stand/arm_mount/screws")
    assert (item["kind"], item["parent"], item["generator"]["name"]) == ("item", "stand", "bolt_on")
    assert A.check_joints(scene) == []


def test_the_pattern_turns_with_the_part_it_belongs_to() -> None:
    scene, arm = stand()
    lone = A.BoltPattern([A.Hole("a", (60.0, 0.0), "clearance", diameter_mm=8.4),
                          A.Hole("b", (-60.0, 0.0), "clearance", diameter_mm=8.4)],
                         [A.Locator("pin", (0.0, 40.0), "hole", 8.0, 8.5)])
    # The arm faces +y: its x axis is the plate's y.
    scene.set_robot_base_pose((1.05, 0.5, 0.52), (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
    mount(scene, arm, pattern=lone)
    top = {r["hole"]: r for r in A.hole_table(scene, "stand/top")}
    assert (top["a"]["x_mm"], top["a"]["y_mm"]) == pytest.approx((250.0, 210.0), abs=1e-3)
    assert (top["b"]["x_mm"], top["b"]["y_mm"]) == pytest.approx((250.0, 90.0), abs=1e-3)
    # The arm's locating hole asks the plate that meets it — the adapter —
    # for a Ø8 hole 8.5 mm deep from its upper face; the top plate has none.
    assert "pin" not in top
    pin = next(r for r in A.hole_table(scene, "stand/adapter") if r["hole"] == "pin")
    assert (pin["kind"], pin["size"], pin["depth_mm"], pin["face"], pin["screw"]) == ("locating", "Ø8", 8.5, "+z", None)
    assert (pin["x_mm"], pin["y_mm"]) == pytest.approx((60.0, 100.0), abs=1e-3)


def test_a_joint_that_does_not_add_up_is_refused_with_the_numbers() -> None:
    scene, arm = stand()
    with pytest.raises(ValueError, match=r"engages 3\.0 mm of thread, under the 10\.0 mm"):
        mount(scene, arm, fastener=A.iso4762(8, 25))
    with pytest.raises(ValueError, match=r"takes 20\.0 mm of tip, the screw puts 28\.0 mm in"):
        mount(scene, arm, fastener=A.iso4762(8, 50))
    with pytest.raises(ValueError, match=r"hole m0 of simple_arm is Ø8\.4, an M10 screw does not pass"):
        mount(scene, arm, fastener=A.iso4762(10, 40))
    with pytest.raises(ValueError, match=r"a 25 mm thread in stand/top, which is 20 mm thick"):
        mount(scene, arm, depth_mm=25.0)
    with pytest.raises(ValueError, match="how much of simple_arm the screws pass through"):
        mount(scene, arm, grip_mm=None)
    with pytest.raises(ValueError, match="both threaded and clearance"):
        mount(scene, arm, pattern=A.BoltPattern([A.Hole("a", (10, 0), "clearance"), A.Hole("b", (-10, 0))]))
    with pytest.raises(ValueError, match="names a part twice"):
        mount(scene, arm, through=["stand/top"])
    scene.add_cylinder("post", 0.05, 0.2, (3.0, 0.0, 0.1))
    with pytest.raises(ValueError, match="'post' is not a box"):
        mount(scene, arm, onto="post")
    # The arm stood 5 mm too high: the stack does not close.
    scene.set_robot_base_pose((1.05, 0.5, 0.525), IDENTITY)
    with pytest.raises(ValueError, match=r"simple_arm stands 5\.00 mm above stand/adapter"):
        mount(scene, arm)
    # A pattern wider than the adapter it passes through.
    scene.set_robot_base_pose((1.05, 0.5, 0.52), IDENTITY)
    wide = A.BoltPattern([A.Hole("a", (120.0, 0.0), "clearance", diameter_mm=8.4),
                          A.Hole("b", (-60.0, 0.0), "clearance", diameter_mm=8.4)])
    with pytest.raises(ValueError, match=r"hole a lands at \(220\.0, 100\.0\) mm on stand/adapter, a 200 x 200 mm face"):
        mount(scene, arm, pattern=wide)
    # Nothing refused was left on the bill.
    assert "stand/arm_mount/screws" not in rows_of(scene) and A.joints(scene) == []
    # Not strict: the joint stands and the review finds it.
    joint = mount(scene, arm, fastener=A.iso4762(8, 25), strict=False)
    assert joint.engagement_mm("m0") == pytest.approx(3.0)
    assert [f.code for f in A.check_joints(scene)] == ["engagement_short"] * 4


def test_threads_in_the_part_put_clearance_holes_in_the_plates() -> None:
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    # A guide block with four M5 threads in its top, a carriage plate on it.
    scene.add_box("guide/block", size=(0.06, 0.04, 0.03), position=(1.0, 0.0, 0.015))
    bt.parts.plate(scene, "carriage", (0.12, 0.08, 0.008), (1.0, 0.01, 0.034), material="A5052")
    threads = A.BoltPattern([A.Hole(f"t{i}", xy, "threaded", diameter_mm=5.0, depth_mm=10.0)
                             for i, xy in enumerate(((20, 12), (-20, 12), (-20, -12), (20, -12)))])
    # The block's top face, seen from above: +Z of `at` runs from the
    # plate into the block, so its y is the world's −y.
    top_face = ((1.0, 0.0, 0.03), (1.0, 0.0, 0.0, 0.0))
    joint = A.bolt_on(scene, "guide/carriage_mount", "guide/block", onto="carriage", at=top_face, pattern=threads,
                      fastener=A.iso4762(5, 16), torque_nm=5.0, min_engagement_mm=7.5)
    # The block holds the threads; the heads seat on the plate's far face.
    assert (joint.a, joint.b, joint.through) == ("guide/block", "carriage", [])
    assert joint.grip_mm("t0") == pytest.approx(8.0) and joint.engagement_mm("t0") == pytest.approx(8.0)
    assert joint.hole_pose("t0")[0] == pytest.approx((1.02, -0.012, 0.038))
    plate = {r["hole"]: r for r in A.hole_table(scene, "carriage")}
    assert {(r["kind"], r["size"], r["face"]) for r in plate.values()} == {("clearance", "Ø5.5", "+z")}
    # t0 at (20, 12) in the face's frame is (+20, −12) mm in the world;
    # the plate's corner is at (0.94, −0.03).
    assert (plate["t0"]["x_mm"], plate["t0"]["y_mm"]) == pytest.approx((80.0, 18.0), abs=1e-3)
    assert (plate["t1"]["x_mm"], plate["t1"]["y_mm"]) == pytest.approx((40.0, 18.0), abs=1e-3)
    block = A.hole_table(scene, "guide/block")
    assert {(r["kind"], r["size"], r["depth_mm"], r["face"]) for r in block} == {("threaded", "M5x0.8", 10.0, "+z")}
    assert rows_of(scene)["guide/carriage_mount/screws"]["qty"] == 4
    # The wrong screw for the thread, and a statement that is the other arrangement's.
    with pytest.raises(ValueError, match="hole t0 of guide/block is M5, the screw is M6"):
        A.bolt_on(scene, "guide/other", "guide/block", onto="carriage", at=top_face, pattern=threads,
                  fastener=A.iso4762(6, 16), torque_nm=5.0)
    with pytest.raises(ValueError, match="guide/block holds the threads"):
        A.bolt_on(scene, "guide/other", "guide/block", onto="carriage", at=top_face, pattern=threads,
                  fastener=A.iso4762(5, 16), torque_nm=5.0, grip_mm=8.0)


def test_a_box_bolted_down_is_read_off_its_own_face() -> None:
    scene = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    bt.parts.plate(scene, "table", (0.5, 0.5, 0.02), (1.0, 0.0, 0.49), material="SS400")
    bt.parts.plate(scene, "riser", (0.1, 0.06, 0.015), (0.9, 0.1, 0.5075), material="A5052", model="RISER-01")
    corners = A.BoltPattern([A.Hole(k, xy, "clearance") for k, xy in (("a", (40, 20)), ("b", (-40, -20)))])
    # No `at`, no grip: the riser's own underside and its own thickness.
    joint = A.bolt_on(scene, "riser/mount", "riser", onto="table", pattern=corners, fastener=A.iso4762(6, 30),
                      torque_nm=8.0, depth_mm=18.0)
    assert joint.grip_mm("a") == pytest.approx(15.0) and joint.tip_depth_mm("a") == pytest.approx(15.0)
    riser = {r["hole"]: r for r in A.hole_table(scene, "riser")}
    assert (riser["a"]["kind"], riser["a"]["size"], riser["a"]["x_mm"], riser["a"]["y_mm"]) == (
        "clearance", "Ø6.6", pytest.approx(90.0), pytest.approx(50.0))
    table = {r["hole"]: r for r in A.hole_table(scene, "table")}
    assert (table["a"]["kind"], table["a"]["size"], table["a"]["depth_mm"]) == ("threaded", "M6x1", 18.0)
    assert (table["a"]["x_mm"], table["a"]["y_mm"]) == pytest.approx((190.0, 370.0), abs=1e-3)
    # An odd thread has no tabled clearance: the joint has to state it.
    odd = A.Fastener(7.0, 1.0, 30.0, 11.0, 7.0, 6.0)
    with pytest.raises(ValueError, match="no ISO 273 clearance hole is tabled for M7"):
        A.bolt_on(scene, "riser/odd", "riser", onto="table", pattern=corners, fastener=odd, torque_nm=8.0)
    A.bolt_on(scene, "riser/odd", "riser", onto="table", fastener=odd, torque_nm=8.0, clearance_mm=7.6,
              pattern=A.BoltPattern([A.Hole("c", (-40, 20), "clearance"), A.Hole("d", (40, -20), "clearance")]))
    assert {r["size"] for r in A.hole_table(scene, "riser") if r["joint"] == "riser/odd"} == {"Ø7.6"}
    # A second joint drilled into the first one's holes is found.
    assert A.check_joints(scene) == []
    A.bolt_on(scene, "riser/clash", "riser", onto="table", fastener=A.iso4762(6, 30), torque_nm=8.0,
              pattern=A.BoltPattern([A.Hole("e", (43, 20), "clearance"), A.Hole("f", (0, 0), "clearance")]))
    clash = [f for f in A.check_joints(scene) if f.code == "holes_overlap"]
    assert {f.target for f in clash} == {"riser", "table"}
    assert "hole a of riser/mount and hole e of riser/clash are 3.0 mm apart" in clash[0].message


def test_joints_live_on_the_bill_and_follow_the_plates(tmp_path: Path) -> None:
    scene, arm = stand()
    mount(scene, arm)
    table = A.hole_table(scene, "stand/top")
    path = tmp_path / "stand.botrail"
    scene.save_project(path)
    again = bt.Scene.load_project(path)
    [joint] = A.joints(again)
    assert (joint.name, joint.a, joint.b, joint.through, joint.screws) == (
        "stand/arm_mount", "stand/top", arm, ["stand/adapter"], "stand/arm_mount/screws")
    assert joint.fastener == A.iso4762(8, 35) and joint.torque_nm == (20.0, 20.0)
    assert A.hole_table(again, "stand/top") == table
    # The generated script declares it again.
    namespace: dict = {}
    exec(again.generate_python().replace("bt.studio(scene)", ""), namespace)  # noqa: S102 — our own generated code
    assert A.hole_table(namespace["scene"], "stand/top") == table

    # The arm and its adapter moved 30 mm along y: the holes follow.
    again.set_robot_base_pose((1.05, 0.53, 0.52), IDENTITY)
    again.set_obstacle_pose("stand/adapter", (1.05, 0.53, 0.515))
    moved = A.hole_table(again, "stand/top")
    assert [r["y_mm"] - before["y_mm"] for r, before in zip(moved, table)] == pytest.approx([30.0] * 4, abs=1e-3)
    assert [r["x_mm"] for r in moved] == pytest.approx([r["x_mm"] for r in table], abs=1e-3)
    assert A.check_joints(again) == []
    # A thicker adapter under an arm that was not raised: the stack no
    # longer closes and the screw runs short — both found, with the numbers.
    bt.parts.rebuild(again, "stand/adapter", size=(0.2, 0.2, 0.02), position=(1.05, 0.53, 0.52))
    codes = {f.code: f.message for f in A.check_joints(again)}
    assert set(codes) == {"stack_gap", "engagement_short"}
    assert "simple_arm sinks 10.00 mm into stand/adapter" in codes["stack_gap"]
    again.set_robot_base_pose((1.05, 0.53, 0.53), IDENTITY)
    assert {f.code for f in A.check_joints(again)} == {"engagement_short"}
    # The adapter gone: the joint cannot be read, and says which part left.
    bt.parts.remove(again, "stand/adapter")
    assert A.joints(again) == []
    [finding] = A.check_joints(again)
    assert finding.code == "joint_unreadable" and "'stand/adapter' is not an obstacle" in finding.message
    # The stand gone: its screws go with it.
    bt.parts.remove(again, "stand")
    assert A.check_joints(again) == [] and "stand/arm_mount/screws" not in rows_of(again)


def test_a_cell_in_a_line_keeps_its_joints_and_its_records() -> None:
    cell, arm = stand()
    mount(cell, arm)
    quarter = math.pi / 2
    line = bt.line.assemble([bt.line.Placed("a", cell), bt.line.Placed("b", cell, (5.0, 2.0), yaw=quarter)])
    # The joints name the cell's parts under the cell's name.
    assert [(j.name, j.a, j.b, j.through) for j in A.joints(line)] == [
        (f"{c}/stand/arm_mount", f"{c}/stand/top", f"{c}/{arm}", [f"{c}/stand/adapter"]) for c in "ab"]
    assert A.check_joints(line) == []
    # A plate's holes are in the plate's own coordinates: the same in both cells.
    for c in "ab":
        assert A.hole_table(line, f"{c}/stand/top") == [
            {**row, "joint": f"{c}/stand/arm_mount"} for row in A.hole_table(cell, "stand/top")]
    # One line of the bill for both cells' plates and screws.
    rows = rows_of(line)
    assert rows["a/stand/top"] is rows["b/stand/top"] and rows["a/stand/top"]["qty"] == 2
    assert rows["a/stand/arm_mount/screws"]["qty"] == 8
    # A record says where its generator built — in the line, where the cell stands.
    before = line.obstacle_pose("b/stand/adapter")
    bt.parts.rebuild(line, "b/stand/adapter", material="A6061")
    after = line.obstacle_pose("b/stand/adapter")
    assert after[0] == pytest.approx(before[0]) and after[1] == pytest.approx(before[1])
    assert after[0] == pytest.approx((5.0 - 0.5, 2.0 + 1.05, 0.515))
    assert rows_of(line)["b/stand/adapter"]["attributes"]["material"] == "A6061"
    assert A.check_joints(line) == []
    # A joint that says where its face is says so in the line's world.
    at = ((1.05, 0.5, 0.52), IDENTITY)
    mount(cell, arm, at=at)
    line = bt.line.assemble([bt.line.Placed("b", cell, (5.0, 2.0), yaw=quarter)])
    [joint] = A.joints(line)
    assert joint.seat[0] == pytest.approx((4.5, 3.05, 0.51)) and A.check_joints(line) == []
    assert A.hole_table(line, "b/stand/top") == [
        {**row, "joint": "b/stand/arm_mount"} for row in A.hole_table(cell, "stand/top")]


def test_screws_without_a_body_merge_with_the_ones_that_stand() -> None:
    scene, arm = stand()
    m5 = A.iso4762(5, 20)
    m5.place(scene, "spare", (2.0, 0.0, 0.0))
    m5.item(scene, "stand/spares", 9, parent="stand")
    row = rows_of(scene)["spare"]
    assert row["qty"] == 10 and sorted(row["names"]) == ["spare", "stand/spares"]
    assert row["model"] == "ISO 4762 M5x20-8.8"
    with pytest.raises(ValueError, match="at least 1"):
        bt.parts.screws(scene, "none", 0, thread=0.005, length=0.02, head_diameter=0.0085, head_height=0.005)
    # A name the bill already uses for something else is not taken over.
    scene.set_part("stand/arm_mount/screws", kind="item", parent="stand", category="fastener", model="by hand")
    with pytest.raises(ValueError, match="already something else on the bill"):
        mount(scene, arm)


def test_the_fabrication_sheet_is_the_plates_their_holes_and_the_joints(tmp_path: Path) -> None:
    scene, arm = stand()
    scene.add_box("bracket/foot", size=(0.1, 0.1, 0.006), position=(3.0, 0.0, 0.003))
    bt.parts.fabricate(scene, "bracket", material="SS400", description="welded")
    mount(scene, arm)
    section = A.fabrication_section(scene)
    assert section["title"] == "Fabricated parts"
    data = section["json"]
    assert [p["name"] for p in data["parts"]] == ["stand/top", "stand/adapter", "bracket"]
    assert [len(p["holes"]) if p["holes"] is not None else None for p in data["parts"]] == [4, 4, None]
    assert [p["size_mm"] for p in data["parts"]] == [[400, 300, 20], [200, 200, 10], None]
    [joint] = data["joints"]
    assert joint == {"name": "stand/arm_mount", "heads": arm, "through": ["stand/adapter"], "threads": "stand/top",
                     "screw": "ISO 4762 M8x35-8.8", "qty": 4, "torque_nm": [20.0, 20.0], "engagement_mm": 13.0,
                     "min_engagement_mm": 10.0, "order": joint["order"]}
    assert data["findings"] == []

    md = tmp_path / "made.md"
    A.export_fabrication_sheet(md, scene, title="stand")
    text = md.read_text()
    assert text.startswith("# Fabricated parts — stand\n\n3 made part(s), 8 hole(s) from 1 bolted joint(s).")
    assert "\n## stand/top — top (A5052 t20 400x300)\n" in text
    assert "\nA5052, t20 mm, 400 × 300 mm, 6.432 kg, qty 1\n" in text
    assert ("X (over 400) and Y (over 300) in mm from the corner at the part's (−, −), seen from its +z face."
            in text)
    assert "| 1 | 296.67 | 196.67 | M8x1.25 | threaded | through | +z | stand/arm_mount | m0 | ISO 4762 M8x35-8.8 |" in text
    assert "| 1 | 146.67 | 146.67 | Ø9 | clearance | through | +z | stand/arm_mount | m0 | ISO 4762 M8x35-8.8 |" in text
    assert "SS400, qty 1 — welded" in text and "Not a plate: its holes are not tabulated." in text
    assert "| stand/arm_mount | simple_arm | stand/adapter | stand/top | 4 × ISO 4762 M8x35-8.8 | 20 | 13.0 (needs 10) |" in text
    assert "## Findings" not in text

    csv = tmp_path / "made.csv"
    A.export_fabrication_sheet(csv, scene)
    lines = csv.read_text().splitlines()
    assert lines[0] == "part,model,material,thickness_mm,joint,hole,x_mm,y_mm,view,face,kind,size,depth_mm,screw"
    assert len(lines) == 9
    assert lines[1] == ("stand/top,top (A5052 t20 400x300),A5052,20,stand/arm_mount,m0,296.669,196.669,+z,+z,"
                        "threaded,M8x1.25,,ISO 4762 M8x35-8.8")
    with pytest.raises(ValueError, match="md or csv"):
        A.export_fabrication_sheet(tmp_path / "made.json", scene)
    # A finding is on the sheet a shop would otherwise drill from.
    scene.set_robot_base_pose((1.05, 0.5, 0.53), IDENTITY)
    A.export_fabrication_sheet(md, scene)
    assert "- **error** `stack_gap` — stand/arm_mount: simple_arm stands 10.00 mm above stand/adapter" in md.read_text()
    # A cell with nothing made says so rather than writing an empty table.
    bare = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    assert A.fabrication_section(bare)["markdown"].startswith("0 made part(s), 0 hole(s) from 0 bolted joint(s).")
    with pytest.raises(ValueError, match="not a box obstacle"):
        A.hole_table(scene, "bracket")


def test_a_packs_face_is_read_as_a_pattern(tmp_path: Path) -> None:
    yaml = pytest.importorskip("yaml")
    manifest = {
        "id": "acme/base", "name": "base",
        "mounting": {"interfaces": [
            {"frame": "base", "role": "mount", "geometry": {"normal_z": -1, "holes": [
                {"id": "m0", "position_mm": [46.669, 46.669], "kind": "clearance",
                 "diameter_mm": {"min": 8.4, "max": 8.6}, "grip_mm": {"min": 15.8, "max": 16.2}},
                {"id": "m1", "position_mm": [-46.669, -46.669], "kind": "clearance",
                 "diameter_mm": {"min": 8.4, "max": 8.6}, "grip_mm": {"min": 15.8, "max": 16.2}}],
                "locators": [{"id": "p", "kind": "hole", "position_mm": [60, -10],
                              "diameter_mm": {"min": 8.008, "max": 8.03}, "depth_mm": {"min": 8.5, "max": 9.0}}]}},
            {"frame": "flange", "role": "flange", "geometry": {"normal_z": 1, "holes": []}},
        ]},
    }
    (tmp_path / "manifest.yaml").write_text(yaml.safe_dump(manifest))
    pattern = A.pattern_of(tmp_path, "mount")
    assert [(h.id, h.xy_mm, h.kind, h.diameter_mm, h.grip_mm) for h in pattern.holes] == [
        ("m0", (46.669, 46.669), "clearance", 8.6, 16.2), ("m1", (-46.669, -46.669), "clearance", 8.6, 16.2)]
    assert [(l.id, l.kind, l.diameter_mm, l.depth_mm) for l in pattern.locators] == [("p", "hole", 8.008, 8.5)]
    assert A.pattern_of(tmp_path, "mount", frame="base").holes == pattern.holes
    with pytest.raises(ValueError, match="declares no holes"):
        A.pattern_of(tmp_path, "flange")
    with pytest.raises(ValueError, match="no `mount` face on frame 'tool'"):
        A.pattern_of(tmp_path, "mount", frame="tool")

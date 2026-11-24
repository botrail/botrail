"""`bt.parts.die_casting_machine` and `bt.casting.sequence` — a cold-chamber
die casting machine as a twin.

The machine is UBE Machinery's UB850iS2 as its public catalogue gives it:
the die-mounting drawing (tie bars 931 mm clear, platens 1,485 x 1,440.5
and 1,452 x 1,400, a die 400–950 mm thick and at least 620 x 620, a
760 mm die stroke, a 125 mm ejector) and the injection end (a 750 mm
plunger stroke, the tip 355 mm past the platen at most, the shot 250 mm
under the machine's centre). What the cell verifies against is built from
those; what moves — the moving platen, the ejector, the plunger — is a
mechanism of three joints, and the program that moves them is written
from the casting conditions, not typed: UBE's published sheet for a
converter case on this class of machine.

The cell round it is stubbed here: three programs that answer the ladle's,
the extractor's and the sprayer's side of the handshake with timers.
"""

import math
from dataclasses import replace

import botrail as bt
import pytest

DIE = (0.290, 0.250)
DIE_SIZE = (0.640, 0.640)
# UBE's sheet (technical report 2025, table 7) and the times of its cycle chart.
CONDITIONS = bt.casting.Conditions(
    pressure_mpa=40.0, fast_mps=3.0, slow_mps=0.3, fast_at_m=0.505, decel_mps=1.0, decel_at_m=0.615,
    melt_c=660.0, delay_s=0.5, rise_s=0.013, cooling_s=10.0,
    open_m=0.70, close_s=2.8, open_s=3.3, eject_m=0.10,
)
BISCUIT = 0.033
PUBLISHED = bt.casting.Shot(mass_kg=3.340, product_kg=1.960, projected_m2=0.0936, gate_mm2=565.0)


def machine(scene=None, name="dcm", **how):
    scene = scene if scene is not None else bt.Scene()
    how = {"die": DIE, "die_size": DIE_SIZE, "tip": 0.100, **how}
    return scene, bt.parts.die_casting_machine(scene, name, **how)


def joints(scene, dcm, **values):
    return [values.get(name, 0.0) for name in scene.robot_of(dcm.axes).joint_names]


# ------------------------------------------------------------- the machine
def test_the_machine_stands_as_its_die_mounting_drawing():
    scene, dcm = machine()
    # Four tie bars, 180 mm thick on a 1,111 mm pitch about the machine's centre, 1,650 mm up.
    bars = [scene.obstacle_bounds(bar) for bar in dcm.tie_bars]
    assert len(bars) == 4
    assert sorted({round((lo[1] + hi[1]) / 2, 4) for lo, hi in bars}) == [-0.5555, 0.5555]
    assert sorted({round((lo[2] + hi[2]) / 2, 4) for lo, hi in bars}) == [1.0945, 2.2055]
    assert all(hi[1] - lo[1] == pytest.approx(0.180) and hi[2] - lo[2] == pytest.approx(0.180) for lo, hi in bars)
    # The fixed platen: its die face on the machine's origin, 1,485 wide, 1,440.5 high about the centre.
    lo, hi = scene.obstacle_bounds("dcm/fixed_platen")
    assert hi[0] == pytest.approx(0.0, abs=1e-9)
    assert hi[1] - lo[1] == pytest.approx(1.485) and hi[2] == pytest.approx(1.650 + 1.4405 / 2)
    # What it was set up with, and what that makes the sleeve: the plunger's
    # rest (750 - 355 mm behind the platen's face) to the parting plane.
    assert (dcm.clamp_kn, dcm.die_stroke, dcm.ejector_stroke, dcm.plunger_stroke) == (8500.0, 0.760, 0.125, 0.750)
    assert (dcm.die, dcm.tip, dcm.pour_kg) == (DIE, 0.100, 8.0)
    assert dcm.sleeve == pytest.approx(0.750 - 0.355 + 0.290) and dcm.shot_end == dcm.sleeve
    assert (dcm.centre_height, dcm.shot_height) == (1.650, pytest.approx(1.400))
    # The frames a die and a ladle are placed by.
    at, turned = scene.frame(dcm.parting)
    assert at == pytest.approx((0.290, 0.0, 1.650))
    assert turned == pytest.approx((0.5, 0.5, 0.5, 0.5))        # a die's +Z along the opening, its +Y up
    assert scene.frame(dcm.pour)[0] == pytest.approx((-0.335, 0.0, 1.475))
    assert scene.frame(dcm.centre)[0] == pytest.approx((0.0, 0.0, 1.650))
    # The operator's side has a safety door, shut as the machine stands; the helper's is open.
    assert dcm.door == "dcm/door" and dcm.door_lanes == ("dcm/door/closed", "dcm/door/open")
    assert scene.obstacle_bounds("dcm/door/leaf")[1][1] < -0.726


def test_the_platen_the_ejector_and_the_plunger_are_joints():
    scene, dcm = machine()
    model = scene.robot_of(dcm.axes)
    limits = dict(zip(model.joint_names, model.joint_limits))
    assert sorted(limits) == ["clamp", "eject", "shot"]
    assert limits["clamp"] == pytest.approx((0.0, 0.760))
    assert limits["eject"] == pytest.approx((0.0, 0.125))
    assert limits["shot"] == pytest.approx((0.0, 0.750))

    def at(link, **values):
        return scene.link_pose_at(link, joints(scene, dcm, **values), robot=dcm.axes)[0]

    # Die shut: the platen's face on the back of the die. It opens along +X.
    assert at(dcm.platen_link) == pytest.approx((0.540, 0.0, 1.650))
    assert at(dcm.platen_link, clamp=0.70) == pytest.approx((1.240, 0.0, 1.650))
    # The ejector rides the platen and pushes back toward the fixed half.
    assert at(dcm.ejector_link, clamp=0.70, eject=0.10) == pytest.approx((1.140, 0.0, 1.650))
    # The plunger: at rest behind the pour hole, in the parting plane at `shot_end`.
    assert at(dcm.plunger_link) == pytest.approx((-0.395, 0.0, 1.400))
    assert at(dcm.plunger_link, shot=dcm.shot_end) == pytest.approx((0.290, 0.0, 1.400))
    # The platen slides on its tie bars: contact by construction, not a collision.
    for clamp in (0.0, 0.38, 0.76):
        scene.set_joint_positions(joints(scene, dcm, clamp=clamp), robot=dcm.axes)
        assert scene.check_collisions() == []


def test_it_stands_where_it_is_put_turned_as_it_is_turned():
    scene, dcm = machine(position=(2.0, 3.0, 0.1), yaw=math.pi / 2)
    assert scene.frame(dcm.parting)[0] == pytest.approx((2.0, 3.290, 1.750))
    assert scene.frame(dcm.pour)[0] == pytest.approx((2.0, 2.665, 1.575))
    opened = scene.link_pose_at(dcm.platen_link, joints(scene, dcm, clamp=0.5), robot=dcm.axes)[0]
    assert opened == pytest.approx((2.0, 3.0 + 0.540 + 0.5, 1.750))


def test_a_die_the_machine_does_not_take_is_refused():
    def refused(match, **how):
        with pytest.raises(ValueError, match=match):
            machine(**how)

    refused("960 mm thick .*\\(400 to 950 mm\\)", die=(0.350, 0.610))
    refused("380 mm thick", die=(0.200, 0.180))
    refused("does not pass between the tie bars \\(931 mm apart\\)", die_size=(0.950, 0.640))
    refused("smaller than the platens take \\(620 x 620", die_size=(0.640, 0.600))
    refused("70 mm plunger tip is not one the machine takes \\(80, 90, 100", tip=0.070)
    # The tip comes 355 mm past the platen's face at most: a thicker fixed half hides the parting plane from it.
    refused("puts the parting plane beyond it", die=(0.360, 0.250))
    refused("door is one of", door="hand")


def test_one_line_on_the_bill():
    scene, _ = machine(model="UB850iS2", manufacturer="UBE Machinery")
    rows = {row["category"]: row for row in scene.bom().rows}
    assert sorted(rows) == ["machine.die_casting", "machine.die_casting.door"]
    row = rows["machine.die_casting"]
    assert (row["manufacturer"], row["model"], row["names"]) == ("UBE Machinery", "UB850iS2", ["dcm"])
    # The mechanism is the machine's: no arm on the bill, no cabinet for it, no reach on the drawing.
    assert not any("robot" in category or "manipulator" in category for category in rows)
    drawing = scene.layout(format="svg", title="die casting machine")
    assert "dcm/bed" in drawing and "dcm/axes" not in drawing


def test_without_a_door():
    scene, dcm = machine(door=None)
    assert dcm.door is None and dcm.door_lanes is None
    assert "dcm/door/leaf" not in scene.obstacle_names


def test_the_catalog_pack_gives_the_same_machine():
    pytest.importorskip("huggingface_hub")
    try:
        scene, dcm = machine(catalog="ube_machinery/ub-is2/ub850is2")
    except (OSError, ValueError) as err:
        pytest.skip(f"catalog unavailable: {err}")
    _, built_in = machine()
    for key in ("clamp_kn", "die_stroke", "ejector_stroke", "plunger_stroke", "tip", "sleeve", "pour_kg",
                "centre_height", "shot_height"):
        assert getattr(dcm, key) == pytest.approx(getattr(built_in, key)), key
    row = next(row for row in scene.bom().rows if row["category"] == "machine.die_casting")
    assert row["manufacturer"] and "ub850is2" in row["catalog"]


# A smaller machine as a pack: every figure the generator stands on, and the
# automatic door as an option with its own line.
PACK = """
schema_version: '0.1'
id: acme/dc/dc650/r1
kind: spec
category: machine.die_casting
name: DC650
manufacturer:
  name: ACME Die Casting
distribution: public
specs:
  clamp_force_kn: 6500
  tie_bar_clear_mm: [850, 850]
  tie_bar_diameter_mm: 160
  fixed_platen_mm: [1360, 1320]
  moving_platen_mm: [1330, 1290]
  platen_thickness_mm: [230, 480]
  min_die_mm: [560, 560]
  die_stroke_mm: 660
  die_thickness_mm: [350, 850]
  plunger_stroke_mm: 660
  tip_projection_stroke_mm: 300
  shot_position_mm: -200
  tip_diameter_mm: 80
  tip_diameters_mm: [70, 80, 90]
  ejector_stroke_mm: [0, 110]
  machine_center_height_mm: 1500
  mass_kg: 26000
  layout_mm: {B: 8300, C: 3300, F: 3700, M: 850, N: 1250, control_panel: [1500, 500]}
  ladle: {model: L-04, max_pour_kg: 5.0}
mechanical:
  footprint_mm: [8300, 2600]
  height_mm: 3700
  mass_kg: 26000
  mount: floor
configuration:
  generator: die_casting_machine
  params:
    door:
      values: [air]
      default: air
  components:
    - role: product
      category: machine.die_casting
      part_number: DC650
      mass: {base_kg: 26000.0}
    - role: door
      category: machine.die_casting.door
      part_number: AD-650
      mass: {base_kg: 120.0}
"""


@pytest.fixture
def pack(tmp_path):
    directory = tmp_path / "dc650"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(PACK)
    return directory


def test_a_pack_is_the_machine(pack):
    scene = bt.Scene()
    dcm = bt.parts.die_casting_machine(scene, "dcm", die=(0.250, 0.220), die_size=(0.600, 0.600), catalog=pack)
    assert (dcm.clamp_kn, dcm.die_stroke, dcm.ejector_stroke, dcm.plunger_stroke, dcm.pour_kg) == (
        6500.0, 0.660, 0.110, 0.660, 5.0)
    assert dcm.tip == 0.080 and dcm.sleeve == pytest.approx(0.660 - 0.300 + 0.250)
    assert (dcm.centre_height, dcm.shot_height) == (1.500, pytest.approx(1.300))
    bars = [scene.obstacle_bounds(bar) for bar in dcm.tie_bars]
    assert sorted({round((lo[1] + hi[1]) / 2, 4) for lo, hi in bars}) == [-0.505, 0.505]      # 850 clear + 160
    lo, hi = scene.obstacle_bounds("dcm/fixed_platen")
    assert (hi[1] - lo[1], hi[0] - lo[0]) == (pytest.approx(1.360), pytest.approx(0.230))
    # The door is the pack's option: its drive, its own line on the bill by its number.
    rows = {row["category"]: row for row in scene.bom().rows}
    assert (rows["machine.die_casting"]["model"], rows["machine.die_casting"]["manufacturer"]) == (
        "DC650", "ACME Die Casting")
    door = rows["machine.die_casting.door"]
    assert (door["model"], door["names"]) == ("AD-650", ["dcm/door"])
    assert (door["attributes"]["drive"], door["attributes"]["mass_kg"]) == ("air", 120.0)
    assert all("acme/dc/dc650/r1" in row["catalog"] for row in rows.values())
    # What the pack does not sell, and a die this machine does not take, are refused with its figures.
    with pytest.raises(ValueError, match="door"):
        bt.parts.die_casting_machine(bt.Scene(), "dcm", die=(0.250, 0.220), catalog=pack, door="servo")
    with pytest.raises(ValueError, match="does not pass between the tie bars \\(850 mm apart\\)"):
        bt.parts.die_casting_machine(bt.Scene(), "dcm", die=(0.250, 0.220), die_size=(0.900, 0.600), catalog=pack)
    with pytest.raises(ValueError, match="100 mm plunger tip is not one the machine takes \\(70, 80, 90"):
        bt.parts.die_casting_machine(bt.Scene(), "dcm", die=(0.250, 0.220), tip=0.100, catalog=pack)
    # Without the door the option is simply not ordered.
    bare = bt.Scene()
    assert bt.parts.die_casting_machine(bare, "dcm", die=(0.250, 0.220), catalog=pack, door=None).door is None
    assert [row["category"] for row in bare.bom().rows] == ["machine.die_casting"]


def test_another_generators_pack_is_refused(pack):
    (pack / "manifest.yaml").write_text(PACK.replace("generator: die_casting_machine", "generator: machine_tool"))
    with pytest.raises(ValueError, match="is a `machine_tool` package"):
        bt.parts.die_casting_machine(bt.Scene(), "dcm", catalog=pack)


# ------------------------------------------------------------- the picture
SHAPE_MANIFEST = """
schema_version: '0.1'
id: acme/dc/dc850-reference/r1
category: machine.die_casting
name: DC850 (reference model)
distribution: public
assets:
  usd: usd/model.usda
"""

# A machine drawn at the least die it takes (the platens 400 mm apart), its
# plunger at rest and its door shut: the body, a platen, a plunger of two
# pieces and a door, each a cube where its link stands.
SHAPE_USD = """#usda 1.0
(
    defaultPrim = "Machine"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Machine" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    def Xform "body" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        def Cube "visual_0" { double size = 0.5 }
    }

    def Xform "moving_platen" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (0.4, 0, 1.65)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.2 }
    }

    def Xform "plunger" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (-0.395, 0, 1.4)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.05 }
        def Cube "visual_1" { double size = 0.02 }
    }

    def Xform "door" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (1.0875, -0.946, 1.59)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.1 }
        def Cube "visual_1" { double size = 0.04 }
    }

    def Scope "joints"
    {
        def PhysicsPrismaticJoint "clamp"
        {
            rel physics:body0 = </Machine/body>
            rel physics:body1 = </Machine/moving_platen>
            uniform token physics:axis = "X"
            point3f physics:localPos0 = (0.4, 0, 1.65)
            float physics:lowerLimit = 0
            float physics:upperLimit = 1.31
        }

        def PhysicsPrismaticJoint "shot"
        {
            rel physics:body0 = </Machine/body>
            rel physics:body1 = </Machine/plunger>
            uniform token physics:axis = "X"
            point3f physics:localPos0 = (-0.395, 0, 1.4)
            float physics:lowerLimit = 0
            float physics:upperLimit = 0.75
        }

        def PhysicsPrismaticJoint "door"
        {
            rel physics:body0 = </Machine/body>
            rel physics:body1 = </Machine/door>
            uniform token physics:axis = "X"
            point3f physics:localPos0 = (1.0875, -0.946, 1.59)
            float physics:lowerLimit = 0
            float physics:upperLimit = 2.375
        }
    }
}
"""


@pytest.fixture
def shape(tmp_path):
    directory = tmp_path / "dc850-reference"
    (directory / "usd").mkdir(parents=True)
    (directory / "manifest.yaml").write_text(SHAPE_MANIFEST)
    (directory / "usd" / "model.usda").write_text(SHAPE_USD)
    return directory


def test_the_machine_is_drawn_as_its_model_and_verified_as_its_envelopes(shape, pack):
    """`shape=` is the picture: the model's links ride the mechanism's —
    the platen where this die puts it, whatever die the file was drawn
    for — its door is the leaf, and the envelopes are what collides."""
    plain_scene, plain = machine()
    scene, dcm = machine(shape=shape)
    pictures = [name for name in dcm.obstacles if name.startswith("dcm/shape/")]
    assert pictures == ["dcm/shape/door_1", "dcm/shape/body", "dcm/shape/moving_platen", "dcm/shape/plunger",
                        "dcm/shape/plunger_1"]
    # What is collided is what it was: every envelope, where it stood.
    envelopes = [name for name in dcm.obstacles if name not in pictures]
    assert envelopes == plain.obstacles
    for name in envelopes:
        for got, want in zip(scene.obstacle_bounds(name), plain_scene.obstacle_bounds(name)):
            assert got == pytest.approx(want)
        assert scene.obstacle_enabled(name)
    # What is seen is the model: the pictures, and the door's leaf wearing the model's door.
    assert [name for name in dcm.obstacles if scene.obstacle_visible(name)] == ["dcm/door/leaf", *pictures]
    assert not any(scene.obstacle_enabled(name) for name in pictures)
    assert dcm.door_objects == ["dcm/door/leaf", "dcm/shape/door_1"]
    # The file has the platens 400 mm apart; this die (0.29 + 0.25) shuts 540 mm apart.
    assert scene.obstacle_pose("dcm/shape/moving_platen")[0] == pytest.approx((0.54, 0.0, 1.65))
    assert scene.obstacle_pose("dcm/shape/plunger")[0] == pytest.approx((-0.395, 0.0, 1.4))
    # A plan view still shows the machine: the model's still picture is bound to a box round the
    # envelopes that stand on the floor (and the accumulator, for the height) — out of collision.
    standing = [plain_scene.obstacle_bounds(f"dcm/{tag}")
                for tag in ("bed", "toggle", "control_panel", "injection", "accumulator")]
    lo, hi = scene.obstacle_bounds("dcm/shape/body")
    assert lo == pytest.approx([min(b[0][k] for b in standing) for k in range(3)])
    assert hi == pytest.approx([max(b[1][k] for b in standing) for k in range(3)])
    for key, value in plain_scene.footprint().items():
        assert scene.footprint()[key] == pytest.approx(value), key
    # They ride the mechanism: the platen with the clamp, the plunger with the shot.
    S = bt.seq
    sq = scene.sequence("move")
    sq.step("open and shoot", actions=[S.ramp({"clamp": 0.5, "shot": 0.3}, 1.0, robot=dcm.axes)])
    sq.step("door", actions=[S.move_to(dcm.door, "open")], transition=S.device_done(dcm.door))
    tl = scene.simulate_sequences(["move"], max_duration=30.0)
    end = tl.duration
    assert tl.object_pose("dcm/shape/moving_platen", end)[0] == pytest.approx((1.04, 0.0, 1.65), abs=1e-6)
    assert tl.object_pose("dcm/shape/plunger", end)[0] == pytest.approx((-0.095, 0.0, 1.4), abs=1e-6)
    assert tl.object_pose("dcm/shape/plunger_1", end)[0] == pytest.approx((-0.095, 0.0, 1.4), abs=1e-6)
    shut = scene.obstacle_pose("dcm/shape/door_1")[0]
    assert tl.object_pose("dcm/shape/door_1", end)[0] == pytest.approx((shut[0] + 2.375, shut[1], shut[2]), abs=1e-6)
    # Turned and moved, the pictures go with the machine.
    turned_scene, _ = machine(position=(1.0, 2.0), yaw=math.pi / 2, shape=shape)
    assert turned_scene.obstacle_pose("dcm/shape/moving_platen")[0] == pytest.approx((1.0, 2.54, 1.65))
    # A machine stood without its door draws none; a pack that is not a model is refused.
    _, bare = machine(door=None, shape=shape)
    assert not any("door" in name for name in bare.obstacles)
    with pytest.raises(ValueError, match="die_casting_machine: shape acme/dc/dc650/r1 cannot be read as a model"):
        machine(shape=pack)


# --------------------------------------------------------------- the cycle
def cell(conditions=CONDITIONS, *, run=2, **how):
    """The machine with a casting feeder at its cavity and its cell stubbed:
    a ladle that takes 4 s to pour, an extractor that is in place a second
    after the die opens and out a second after it has the casting, a
    sprayer that takes 15 s — and an operator who casts `run` shots."""
    scene, dcm = machine()
    at, turned = scene.frame(dcm.parting)
    castings = [f"casting/{i}" for i in range(2)]
    for i, name in enumerate(castings):
        scene.add_box(name, (0.05, 0.05, 0.02), (20.0 + i, 0.0, 0.5))
    scene.add_source("caster", castings, park=(20.0, 0.0, 0.5), position=at, pitch=(1.0, 0.0, 0.0),
                     quaternion=turned)
    scene.set_joint_positions(joints(scene, dcm, clamp=conditions.open_m or 0.0), robot=dcm.axes)
    hs = bt.casting.sequence(scene, dcm, conditions, source="caster", castings=["casting"], biscuit=BISCUIT, **how)
    S, sig = bt.seq, hs.signal

    ladle = scene.sequence("ladle")
    ladle.step("wait", transition=S.signal(sig("pour_req")))
    ladle.step("pour", transition=S.elapsed(4.0))
    ladle.step("poured", actions=[S.set_signal(sig("poured"))], transition=S.signal(sig("pour_req"), False))
    ladle.step("back", actions=[S.set_signal(sig("poured"), False)], transition=S.immediately())
    ladle.gates(cycle=True)

    extract = scene.sequence("extract")
    extract.step("out", actions=[S.set_signal(sig("extract_out"))], transition=S.signal(sig("die_open"), False))
    extract.step("wait", transition=S.signal(sig("die_open")))
    extract.step("enter", actions=[S.set_signal(sig("extract_out"), False)], transition=S.elapsed(1.0))
    extract.step("in place", actions=[S.set_signal(sig("extract_ready"))], transition=S.signal(sig("ejected")))
    extract.step("take", actions=[S.set_signal(sig("taken"))], transition=S.signal(sig("released")))
    extract.step("leave", actions=[S.set_signal(sig("extract_ready"), False)], transition=S.elapsed(1.0))
    extract.step("clear", actions=[S.set_signal(sig("taken"), False)], transition=S.immediately())
    extract.gates(cycle=True)

    spray = scene.sequence("spray")
    spray.step("away", actions=[S.set_signal(sig("spray_out"))], transition=S.signal(sig("spray_req")))
    spray.step("spraying", actions=[S.set_signal(sig("spray_out"), False)], transition=S.elapsed(15.0))
    spray.step("done", actions=[S.set_signal(sig("spray_out")), S.set_signal(sig("sprayed"))],
               transition=S.signal(sig("spray_req"), False))
    spray.step("reset", actions=[S.set_signal(sig("sprayed"), False)], transition=S.immediately())
    spray.gates(cycle=True)

    op = scene.sequence("operator")
    op.step("start", actions=[S.set_signal(sig("start"))], transition=S.immediately())
    for k in range(run):
        op.step(f"shot {k + 1}", transition=S.signal(sig("ejected")))
        op.step(f"shot {k + 1} out", transition=S.signal(sig("ejected"), False))
    op.step("stop", actions=[S.set_signal(sig("start"), False)], transition=S.signal(sig("running"), False))
    return scene, dcm, hs, [hs.program, "ladle", "extract", "spray", "operator"]


@pytest.fixture(scope="module")
def baked():
    scene, dcm, hs, programs = cell()
    return scene, dcm, hs, scene.simulate_sequences(programs, max_duration=200.0)


def test_the_cycle_is_the_conditions(baked):
    scene, dcm, hs, tl = baked
    assert (hs.machine, hs.template, hs.program, hs.door, hs.node) == (
        "dcm", "die_casting", "dcm", "dcm/door", "dcm/control")
    steps = bt.casting.cycle(tl, hs)
    took = {name: end - start for name, start, end in steps}
    assert [name for name, _, _ in steps] == [
        "close die", "pour", "poured", "shot slow", "shot fast", "shot decelerating", "cast", "cool", "open die",
        "die open", "eject", "ejected", "release", "spray", "sprayed", "ready"]
    # What the machine does itself takes what the sheet says.
    assert took["close die"] == pytest.approx(2.8, abs=0.02)
    assert took["poured"] == pytest.approx(0.5, abs=0.02)                      # the shot delay
    assert took["shot slow"] == pytest.approx(0.505 / 0.3, abs=0.02)           # 0.3 m/s to 505 mm
    assert took["shot fast"] == pytest.approx(0.110 / 3.0, abs=0.02)           # 3.0 m/s to 615 mm
    assert took["shot decelerating"] == pytest.approx(0.037 / 1.0, abs=0.02)   # 1.0 m/s onto the biscuit
    assert took["cool"] == pytest.approx(10.0, abs=0.02)
    assert took["open die"] == pytest.approx(3.3, abs=0.02)
    assert took["eject"] == pytest.approx(0.5, abs=0.02)
    # What it waits for takes what the cell takes.
    assert took["pour"] == pytest.approx(4.0, abs=0.05)
    assert took["die open"] == pytest.approx(1.0, abs=0.05)
    assert took["spray"] == pytest.approx(15.0, abs=0.05)
    cycle = steps[-1][2] - steps[0][1]
    assert cycle == pytest.approx(sum(took.values()), abs=1e-6) and 38.0 < cycle < 41.0

    # The joints went where the conditions sent them.
    start = {name: begin for name, begin, _ in steps}
    names = scene.robot_of(dcm.axes).joint_names

    def at(t):
        return dict(zip(names, tl.sample(t, robot=dcm.axes)))

    assert at(start["pour"] + 1.0)["clamp"] == pytest.approx(0.0, abs=1e-6)            # shut for the pour
    assert at(start["shot fast"])["shot"] == pytest.approx(0.505, abs=0.01)
    assert at(start["shot decelerating"])["shot"] == pytest.approx(0.615, abs=0.035)
    assert at(start["cool"])["shot"] == pytest.approx(dcm.shot_end - BISCUIT, abs=1e-6)  # on the biscuit
    assert at(start["die open"])["clamp"] == pytest.approx(0.70, abs=1e-6)
    assert at(start["ejected"])["eject"] == pytest.approx(0.10, abs=1e-6)
    assert at(start["sprayed"])["shot"] == pytest.approx(0.0, abs=1e-6)                # the plunger back, under the spray
    assert at(start["sprayed"])["eject"] == pytest.approx(0.0, abs=1e-6)


def test_the_casting_is_born_in_the_die_and_rides_it(baked):
    scene, dcm, hs, tl = baked
    start = {name: begin for name, begin, _ in bt.casting.cycle(tl, hs, which=0)}
    parting = scene.frame(dcm.parting)[0]
    casting = "casting/0"
    # No casting until the plunger has stopped on the biscuit.
    assert not tl.object_visible(casting, start["shot slow"])
    # Then it is in the cavity, at the parting plane ...
    assert tl.object_visible(casting, start["cool"] + 1.0)
    assert tl.object_pose(casting, start["cool"] + 1.0)[0] == pytest.approx(parting, abs=1e-6)
    # ... goes with the moving half as the die opens ...
    opened = tl.object_pose(casting, start["die open"] + 0.5)[0]
    assert opened == pytest.approx((parting[0] + 0.70, parting[1], parting[2]), abs=1e-6)
    # ... and is pushed back off it by the ejector, where the die lets it go.
    ejected = tl.object_pose(casting, start["ejected"])[0]
    assert ejected == pytest.approx((parting[0] + 0.60, parting[1], parting[2]), abs=1e-6)
    assert tl.object_pose(casting, start["spray"] + 5.0)[0] == pytest.approx(ejected, abs=1e-6)
    hold = tl.signal("dcm/cast").high_spans()
    assert hold[0][0] == pytest.approx(start["cool"], abs=0.02)
    assert hold[0][1] == pytest.approx(start["release"], abs=0.02)


def test_the_handshake_is_levels_both_ways(baked):
    _, _, hs, tl = baked
    start = {name: begin for name, begin, _ in bt.casting.cycle(tl, hs)}

    def high(role):
        return tl.signal(hs.signal(role)).high_spans()

    def during(role, t):
        return any(a - 1e-9 <= t <= b + 1e-9 for a, b in high(role))

    # The pour is asked for with the die shut and dropped once poured.
    assert during("die_closed", start["pour"] + 0.1) and during("pour_req", start["pour"] + 0.1)
    assert not during("pour_req", start["shot slow"])
    # The ladle is told a shot is coming a spray ahead of it.
    assert during("ladle_req", start["spray"] + 1.0) and not during("ladle_req", start["cool"])
    # The die opens with nobody inside, and does not shut on anybody.
    assert during("extract_out", start["open die"]) and during("spray_out", start["open die"])
    assert all(during("extract_out", a) and during("spray_out", a) for a, _ in high("die_closed"))
    # The machine lets go only once the extractor says it has the casting.
    released = high("released")[0][0]
    assert during("taken", released) and during("ejected", released)
    # The spray is asked for with the extractor out, and the request drops once it is answered.
    assert during("extract_out", start["spray"] + 0.1) and during("spray_req", start["spray"] + 0.1)
    assert not during("spray_req", start["ready"] + 0.05)


def test_what_guards_the_die_is_on_the_interlock_table():
    scene, _, hs, _ = cell()
    table = scene.interlocks([hs.program]).to_markdown()
    assert "`dcm` on dcm/control" in table
    guard = ("(dcm/start AND dcm/extract_out AND dcm/spray_out AND dcm/part_ok AND dcm/melt_ok AND "
             "dcm/door/closed AND NOT dcm/estop)")
    assert f"| close die | ramp `ramp clamp → 0 (dcm/axes)` | `{guard}` |" in table
    assert "| eject | ramp `ramp eject → 0.1 (dcm/axes)` | `dcm/extract_ready` |" in table
    assert "| release | signal `dcm/cast := FALSE` | `dcm/taken` |" in table


def test_the_die_does_not_shut_on_an_arm_that_is_in():
    scene, _, hs, programs = cell()
    # The extractor never says it is out.
    stuck = scene.sequence("extract")
    stuck.step("in", transition=bt.seq.signal(hs.signal("start"), False))
    with pytest.raises(ValueError, match="dcm.*ready"):
        scene.simulate_sequences(programs, max_duration=30.0)


def test_the_die_does_not_shut_on_metal_left_in_it_or_with_none_to_pour():
    """`part_ok` and `melt_ok` stand up for a cell that has neither a part
    check nor a furnace; a cell that takes one down stops the machine
    before the die closes — and only there: the shot under way is cast."""
    for role in ("part_ok", "melt_ok"):
        scene, _, hs, programs = cell(run=3)
        S, sig = bt.seq, hs.signal
        assert dict(scene.signals)[sig(role)] is True
        # Down as the first casting comes out, never up again.
        watch = scene.sequence("watch")
        watch.step("until a casting is out", transition=S.signal(sig("ejected")))
        watch.step("down", actions=[S.set_signal(sig(role), False)], transition=S.elapsed(60.0))
        programs = [p for p in programs if p != "operator"]
        op = scene.sequence("operator")
        op.step("start", actions=[S.set_signal(sig("start"))], transition=S.elapsed(90.0))
        tl = scene.simulate_sequences([*programs, "watch", "operator"], max_duration=200.0)
        closed = tl.signal(sig("die_closed")).high_spans()
        assert len(closed) == 1, (role, closed)                       # the one shot, and no second
        assert tl.word("dcm.shots").final_value() == 1
        last = max((s for s in tl.step_spans if s[0].startswith("dcm/")), key=lambda s: s[1])
        assert last[0] == "dcm/ready"


def test_a_cold_die_s_first_shots_are_marked():
    """With `warm_up` up the first `warmup` shots are scrap: `scrap` says
    so from the die's closing on each until it closes on the next."""
    conditions = replace(CONDITIONS, warmup=2)
    scene, dcm, hs, programs = cell(conditions, run=4)
    S, sig = bt.seq, hs.signal
    cold = scene.sequence("cold")
    cold.step("a cold start", actions=[S.set_signal(sig("warm_up"))], transition=S.immediately())
    tl = scene.simulate_sequences(["cold", *programs], max_duration=400.0)
    closes = sorted(a for name, a, _ in tl.step_spans if name == "dcm/close die")
    assert len(closes) == 4
    scrap = tl.signal(sig("scrap")).high_spans()
    assert len(scrap) == 1
    # Up as the die closes on the first shot, down as it closes on the third.
    assert scrap[0][0] == pytest.approx(closes[0], abs=0.03)
    assert scrap[0][1] == pytest.approx(closes[2], abs=0.03)
    assert tl.word("dcm.shots").final_value() == 4
    assert tl.word("dcm.warm").final_value() == 2
    # Without the switch nothing is marked, whatever the sheet says.
    scene, dcm, hs, programs = cell(conditions, run=2)
    tl = scene.simulate_sequences(programs, max_duration=200.0)
    assert tl.signal(hs.signal("scrap")).high_spans() == []
    assert tl.word("dcm.warm").final_value() == 0
    assert "| warm-up shots | 2 |" in bt.casting.sheet(dcm, conditions, PUBLISHED, biscuit=BISCUIT)


def test_conditions_the_machine_cannot_run_are_refused_by_name():
    def refused(match, conditions=CONDITIONS, **how):
        with pytest.raises(ValueError, match=match):
            cell(conditions, **how)


    # The die does not open as far as the casting and the hand need — or opens past its stroke.
    refused("the die opens 500 mm \\(open_m\\); the casting and the hand need 600 mm",
            replace(CONDITIONS, open_m=0.50), clearance=0.60)
    refused("open_m = 800 mm is past the die stroke \\(760 mm\\)", replace(CONDITIONS, open_m=0.80))
    refused("eject_m = 150 mm is past the ejector's stroke \\(125 mm\\)", replace(CONDITIONS, eject_m=0.15))
    # A profile that does not fit the plunger: the fast phase set past where the tip stops.
    refused("the fast phase runs from 505 to 700 mm of plunger stroke, and the tip stops on the biscuit at 652 mm",
            replace(CONDITIONS, decel_at_m=0.700))
    refused("the conditions leave out cooling_s, open_m", replace(CONDITIONS, cooling_s=None, open_m=None))
    # A shot the machine cannot cast: more than its ladle pours, or more than its clamp holds.
    heavy = bt.casting.Shot(mass_kg=9.2, product_kg=6.0, projected_m2=0.0936, gate_mm2=565.0)
    refused("the shot is 9.20 kg; the ladle pours 8 kg at most", shot=heavy)
    refused("95 MPa on 936 cm² opens the die with 8892 kN", replace(CONDITIONS, pressure_mpa=95.0), shot=PUBLISHED)
    refused("no role 'core_in' to rename", signals={"core_in": "X1"})


def test_the_roles_take_a_makers_names():
    scene, _, hs, programs = cell(signals={"pour_req": "DCM.Y12", "poured": "LDL.X03"}, program="ub850", node=False)
    assert (hs.program, hs.node) == ("ub850", None)
    assert (hs.signal("pour_req"), hs.signal("poured"), hs.signal("die_open")) == ("DCM.Y12", "LDL.X03", "dcm/die_open")
    assert (hs.signal("door_closed"), hs.signal("estop")) == ("dcm/door/closed", "dcm/estop")
    tl = scene.simulate_sequences(programs, max_duration=200.0)
    assert len(tl.signal("DCM.Y12").high_spans()) == 2 and len(tl.signal("LDL.X03").high_spans()) == 2
    with pytest.raises(KeyError, match="no signal for the role 'core_in'"):
        hs.signal("core_in")


def test_the_setting_sheet(baked):
    _, dcm, hs, tl = baked
    assert bt.casting.Machine.of(dcm) == bt.casting.Machine(clamp_kn=8500.0, tip_mm=100.0, sleeve_m=dcm.sleeve,
                                                            pour_kg=8.0)
    sheet = bt.casting.sheet(dcm, CONDITIONS, PUBLISHED, biscuit=BISCUIT, steps=bt.casting.cycle(tl, hs),
                             title="UB850iS2 — converter case")
    assert sheet.startswith("# UB850iS2 — converter case\n")
    for line in ("| clamping force | 8500 kN |", "| die (fixed + moving) | 290 + 250 mm |",
                 "| sleeve, tip at rest to parting plane | 685 mm |",
                 "| biscuit | 33 mm — the tip stops at 652 mm of stroke |",
                 "| fast speed, from | 3.00 m/s, 505 mm |", "| deceleration, from | 1.00 m/s, 615 mm |",
                 "| casting pressure | 40 MPa |", "| pressure rise | 13 ms |", "| cooling | 10.0 s |",
                 "| die opening | 700 mm |", "| die close / open | 2.8 s / 3.3 s |",
                 "- sleeve: 25.3 % full as the plunger starts", "| cool | 9.10 | 10.00 |"):
        assert line in sheet, line
    assert "shots an hour" in sheet
    # Without a bake it is the sheet alone.
    assert "## Cycle" not in bt.casting.sheet(dcm, CONDITIONS, PUBLISHED, biscuit=BISCUIT)

"""Linear units from parts: a lifter that carries, a guided cylinder, a
single-axis actuator, a linear guide and a sensor on its bracket.

A cylinder that points up can be a lifter: its plate waits under a pallet,
takes it up when it meets it — with the workpiece on it — and sets it
down again where it took it. `bt.parts.cylinder(catalog=)` builds a guided
series as the block it is, with its own plate and guide rods;
`bt.parts.actuator(catalog=)` a slider whose stroke, speed and load come
from its model number; `bt.parts.linear_guide(catalog=)` a rail with its
blocks, whose travel `bt.assembly.check_guides` holds the driving axis
against; and a sensor's `bracket=` puts the bracket under it and on the
bill.

The packs here are written into the test — SMC's MGP-Z and LEFS-F, IKO's
LWL and OMRON's E39-L104 as the catalog packs carry them, cut down — so
nothing is fetched.
"""

import math
from pathlib import Path

import pytest

import botrail as bt

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"

GUIDED = """
schema_version: '0.1'
id: smc/mgp/z/r2
kind: spec
category: actuator.cylinder
name: MGP-Z compact guide cylinder (double acting)
manufacturer:
  name: SMC
distribution: public
specs:
  pressure_max_mpa: 1.0
configuration:
  generator: cylinder
  params:
    bearing: {values: [M, L, A], default: M}
    bore_mm: {values: [12, 20], default: 20}
    switch: {values: [none, M9BW], default: M9BW}
    switch_lead_m: {values: [0.5, 3], default: 0.5}
  components:
    - role: cylinder
      category: actuator.cylinder
      part_number: "MGP{bearing}{bore_mm}-{length_mm}Z"
      length_mm: {min: 1, max: 400, step: 1, default: 50}
      mass:
        table:
          - {bearing: M, bore_mm: 12, length_mm: 10, kg: 0.22}
          - {bearing: M, bore_mm: 12, length_mm: 20, kg: 0.25}
          - {bearing: M, bore_mm: 20, length_mm: 20, kg: 0.59}
          - {bearing: M, bore_mm: 20, length_mm: 30, kg: 0.67}
          - {bearing: M, bore_mm: 20, length_mm: 40, kg: 0.74}
          - {bearing: M, bore_mm: 20, length_mm: 50, kg: 0.82}
          - {bearing: L, bore_mm: 20, length_mm: 30, kg: 0.66}
    - role: switch
      category: sensor.cylinder_switch
      part_number: "D-{switch}{switch_lead_m_code}"
      codes:
        switch_lead_m: {0.5: "", 3: L}
  rules:
    ports: 2
    by_bore:
      12: {rod_mm: 6, body_mm: 29, rod_out_mm: 6, block_mm: [58, 26], plate_mm: [56, 22, 7],
           guide_mm: {M: 8, L: 6, A: 6}, guide_pitch_mm: 41, port: M5x0.8, port_thread: ""}
      20: {rod_mm: 10, body_mm: 37, rod_out_mm: 8, block_mm: [83, 36], plate_mm: [81, 30, 8],
           guide_mm: {M: 12, L: 10, A: 10}, guide_pitch_mm: 54, port: "1/8", port_thread: Rc}
    standard_strokes_mm:
      12: [10, 20, 30, 40, 50]
      20: [20, 30, 40, 50, 75, 100]
    intermediate_stroke: spacer
    stroke_max_mm_by_bore: {12: 250, 20: 400}
    piston_speed_mm_s: [50, 500]
    switch_min_stroke_mm: {M9BW: 10}
    stopper:
      bearing: [M]
      stroke_max_mm_by_bore: {12: 30, 20: 30}
    figures_by:
      bore_mm:
        12: {pressure_min_mpa: 0.12}
        20: {pressure_min_mpa: 0.1}
"""

SLIDER = """
schema_version: '0.1'
id: smc/lefs/f/r2
kind: spec
category: actuator.electric
name: LEFS-F electric actuator, slider type
manufacturer:
  name: SMC
distribution: public
specs:
  supply_v: "DC24 ±10%"
configuration:
  generator: actuator
  params:
    size: {values: [16, 25], default: 25}
    lead: {values: [H, A, B], default: A}
    lock: {values: [none, lock], default: none}
    cable: {values: [S1, S3, R3], default: S3}
    controller: {values: [parallel_npn, ethercat], default: parallel_npn}
  components:
    - role: actuator
      category: actuator.electric
      part_number: "LEFS{size}F{lead}-{length_mm}{lock_code}-{cable}C{controller_code}H7"
      length_mm: {min: 50, max: 800, step: 50, default: 200}
      codes:
        lock: {none: "", lock: B}
        controller: {parallel_npn: "5", ethercat: E}
      mass:
        table:
          - {size: 16, length_mm: 150, kg: 1.00}
          - {size: 16, length_mm: 300, kg: 1.22}
          - {size: 16, length_mm: 500, kg: 1.52}
          - {size: 25, length_mm: 200, kg: 2.12}
          - {size: 25, length_mm: 600, kg: 3.24}
  rules:
    positions_max: 64
    by_size:
      16:
        body_mm: [40, 33]
        table_mm: [72, 39.4, 40]
        origin_mm: 39
        body_extra_mm: 87
        motor_mm: {none: 110, lock: 152}
        height_mm: 46
        strokes_mm: [50, 100, 150, 200, 250, 300, 350, 400, 450, 500]
        lead_mm: {A: 10, B: 5}
        work_load_kg: {A: {horizontal: 14, vertical: 3}, B: {horizontal: 20, vertical: 6}}
        speed_mm_s:
          A: [[400, 10, 800], [500, 10, 700]]
          B: [[400, 5, 400], [500, 5, 360]]
        lock_kg: {none: 0, lock: 0.12}
      25:
        body_mm: [58, 38.5]
        table_mm: [102, 50, 48]
        origin_mm: 54
        body_extra_mm: 120
        motor_mm: {none: 115.5, lock: 160.5}
        height_mm: 57.5
        strokes_mm: [50, 100, 150, 200, 250, 300, 350, 400, 450, 500, 550, 600, 650, 700, 750, 800]
        lead_mm: {H: 20, A: 12, B: 6}
        work_load_kg:
          H: {horizontal: 16, vertical: 3}
          A: {horizontal: 28, vertical: 7.5}
          B: {horizontal: 40, vertical: 15}
        speed_mm_s:
          H: [[400, 20, 1500], [500, 20, 1100], [600, 20, 900], [700, 20, 630], [800, 20, 550]]
          A: [[400, 12, 900], [500, 12, 750], [600, 12, 540], [700, 12, 420], [800, 12, 330]]
          B: [[400, 6, 500], [500, 6, 400], [600, 6, 270], [700, 6, 230], [800, 6, 180]]
        lock_kg: {none: 0, lock: 0.26}
"""

GUIDE = """
schema_version: '0.1'
id: iko/lwl/b/r1
kind: spec
category: linear_motion.guide
name: Linear Way L LWL…B
manufacturer:
  name: IKO
distribution: public
specs:
  material: stainless steel
configuration:
  generator: linear_guide
  params:
    size: {values: [12, 15], default: 15}
    block_length: {values: [short, standard, long], default: standard}
    preload: {values: [T0, standard, T1], default: standard}
    accuracy: {values: [H, P], default: H}
    blocks: {values: [1, 2, 3, 4], default: 1}
  components:
    - role: guide
      category: linear_motion.guide
      part_number: "LWL{block_length_code} {size} C{blocks} R{length_mm} B{preload_code} {accuracy}"
      length_mm: {min: 100, max: 1000, step: 1, default: 320}
      codes:
        block_length: {short: " C", standard: "", long: " G"}
        preload: {T0: " T0", standard: "", T1: " T1"}
  rules:
    by_size:
      12:
        rail_mm: [12, 8]
        height_mm: 13
        clearance_mm: 3
        block_width_mm: 27
        block_length_mm: {short: 25, standard: 34, long: 44}
        standard_lengths_mm: [100, 150, 200, 275, 350, 475]
        length_min_mm: 100
        length_max_mm: 1000
        load_dynamic_n: {short: 2210, standard: 3330, long: 4310}
        load_static_n: {short: 2380, standard: 4290, long: 6200}
        block_kg: {short: 0.022, standard: 0.035, long: 0.051}
        rail_kg_per_m: 0.65
      15:
        rail_mm: [15, 10]
        height_mm: 16
        clearance_mm: 4
        block_width_mm: 32
        block_length_mm: {short: 32, standard: 42, long: 57}
        standard_lengths_mm: [160, 240, 320, 440, 560, 680]
        length_min_mm: 160
        length_max_mm: 1000
        load_dynamic_n: {short: 3490, standard: 4980, long: 6620}
        load_static_n: {short: 3890, standard: 6490, long: 9740}
        block_kg: {short: 0.042, standard: 0.064, long: 0.095}
        rail_kg_per_m: 1.07
"""

BRACKET = """
schema_version: '0.1'
id: omron/e39-l/e3z/r2
kind: spec
category: sensor.hardware
name: E39-L mounting bracket for E3Z photoelectric sensors
manufacturer:
  name: OMRON
distribution: public
specs:
  material: SUS304
configuration:
  generator: item
  params:
    model: {values: [E39-L104], default: E39-L104}
  components:
    - role: bracket
      category: sensor.hardware
      part_number: "{model}"
  rules:
    figures_by:
      model:
        E39-L104: {thickness_mm: 1.2, bracket_length_mm: 29, bracket_width_mm: 13.7, bracket_height_mm: 39,
                   axis_height_mm: 22.7}
"""


def _pack(tmp_path: Path, name: str, manifest: str) -> Path:
    directory = tmp_path / name
    directory.mkdir()
    (directory / "manifest.yaml").write_text(manifest)
    return directory


@pytest.fixture()
def mgp(tmp_path: Path) -> Path:
    return _pack(tmp_path, "mgp", GUIDED)


@pytest.fixture()
def lefs(tmp_path: Path) -> Path:
    return _pack(tmp_path, "lefs", SLIDER)


@pytest.fixture()
def lwl(tmp_path: Path) -> Path:
    return _pack(tmp_path, "lwl", GUIDE)


@pytest.fixture()
def e39(tmp_path: Path) -> Path:
    return _pack(tmp_path, "e39", BRACKET)


def rows(scene) -> dict:
    return {name: row for row in scene.bom().rows for name in row["names"]}


def bounds(scene, name: str):
    lo, hi = scene.obstacle_bounds(name)
    return [round(v, 6) for v in lo], [round(v, 6) for v in hi]


def station(**lift) -> bt.Scene:
    """A pallet with a workpiece on it, over two lifters that wait 8 mm under it."""
    scene = bt.Scene()
    scene.add_box("pallet", size=(0.3, 0.32, 0.012), position=(0.0, 0.0, 0.506))
    scene.add_box("work", size=(0.12, 0.2, 0.02), position=(0.03, 0.0, 0.522))
    scene.add_box("beside", size=(0.05, 0.05, 0.02), position=(0.6, 0.0, 0.51))
    args = dict(stroke=0.03, time=0.3, datum="plate", pad=(0.06, 0.03, 0.008), stops=("down", "up"),
                lifts=(0.3, 0.32, 0.08), lifts_at=(0.0, 0.0))
    args.update(lift)
    for side, y in (("left", 0.14), ("right", -0.14)):
        bt.parts.cylinder(scene, f"lift/{side}", (0.0, y, 0.492), **args)
    return scene


def cycle(scene: bt.Scene, hold: float = 0.2):
    lifters = ("lift/left", "lift/right")
    sq = scene.sequence("cycle")
    for step, stop in (("raise", "up"), ("lower", "down")):
        sq.step(step, actions=[bt.seq.move_to(n, stop) for n in lifters],
                transition=bt.seq.all_of(*(bt.seq.signal(f"{n}/{stop}") for n in lifters)))
        if step == "raise":
            sq.step("hold", transition=bt.seq.elapsed(hold))
    return scene.simulate_sequence("cycle")


# ------------------------------------------------------------- the lifter
def test_a_lifter_takes_up_what_its_plate_meets_and_sets_it_down() -> None:
    scene = station()
    tl = cycle(scene)

    def z(name: str, t: float) -> float:
        return tl.object_pose(name, t)[0][2]

    # The plates rise 10 mm in 0.1 s: 8 of them to reach the pallet.
    assert z("pallet", 0.05) == pytest.approx(0.506, abs=1e-9)
    assert z("pallet", 0.1) == pytest.approx(0.508, abs=1e-9)
    # Up: the 30 mm stroke less the gap — once, though two plates carry it.
    assert z("pallet", 0.4) == pytest.approx(0.528, abs=1e-9)
    # What stands on the pallet rides it; what stands beside the tray does not move.
    assert z("work", 0.4) == pytest.approx(0.544, abs=1e-9)
    with pytest.raises(ValueError, match="not tracked"):
        tl.object_pose("beside", 0.4)
    # Down: both back where they were taken from, the plates under them again.
    end = tl.duration
    assert z("pallet", end) == pytest.approx(0.506, abs=1e-12) and z("work", end) == pytest.approx(0.522, abs=1e-9)
    assert z("lift/left/pad", end) == pytest.approx(0.488, abs=1e-12)


def test_a_lifter_is_written_out_and_made_again(tmp_path: Path) -> None:
    scene = station()
    record = scene.part("lift/left")["generator"]["args"]
    assert (record["datum"], record["lifts"], record["lifts_at"]) == ("plate", [0.3, 0.32, 0.08], [0.0, 0.0])
    # The tray is the device's: it is in the generated Python and the project.
    source = scene.generate_python()
    assert "tray_position=(0.0, 0.0, 0.532), tray_size=(0.3, 0.32, 0.08)" in source
    space: dict = {}
    exec(source.replace("bt.studio(scene)", ""), space)
    again = space["scene"]
    assert cycle(again).object_pose("pallet", 0.4)[0][2] == pytest.approx(0.528, abs=1e-9)
    scene.save_project(tmp_path / "station.botrail")
    opened = bt.Scene.load_project(tmp_path / "station.botrail")
    assert cycle(opened).object_pose("work", 0.4)[0][2] == pytest.approx(0.544, abs=1e-9)
    # A longer stroke lifts further; the plate still waits where it did.
    for name in ("lift/left", "lift/right"):
        bt.parts.rebuild(scene, name, stroke=0.04)
    assert scene.obstacle_pose("lift/left/pad")[0][2] == pytest.approx(0.488)
    assert cycle(scene).object_pose("pallet", 0.5)[0][2] == pytest.approx(0.538, abs=1e-9)


def test_a_lifter_points_up() -> None:
    scene = bt.Scene()
    with pytest.raises(ValueError, match="points up"):
        bt.parts.cylinder(scene, "push", (0.0, 0.0, 0.5), axis=(1.0, 0.0, 0.0), lifts=(0.2, 0.2, 0.1))
    with pytest.raises(ValueError, match="must point up"):
        scene.add_box("plate", size=(0.1, 0.1, 0.01), position=(0.0, 0.0, 0.5))
        scene.add_linear_axis("axis", objects=["plate"], axis=(1.0, 0.0, 0.0), speed=0.1, range=(0.0, 0.1),
                              tray_position=(0.0, 0.0, 0.6), tray_size=(0.2, 0.2, 0.1))
    with pytest.raises(ValueError, match="both tray_position and tray_size"):
        scene.add_linear_axis("axis", objects=["plate"], axis=(0.0, 0.0, 1.0), speed=0.1, range=(0.0, 0.1),
                              tray_size=(0.2, 0.2, 0.1))
    assert scene.device_names == [] and "push/barrel" not in scene.obstacle_names


def test_a_pallet_stops_at_a_blade_beside_its_belt_with_what_it_carries() -> None:
    scene = station()
    scene.set_obstacle_pose("pallet", (-0.3, 0.0, 0.506))
    scene.set_obstacle_pose("work", (-0.27, 0.0, 0.522))
    # A belt narrower than the pallet, running under it; the blade stands
    # outside the belt, under the pallet's overhang.
    scene.add_conveyor("belt", zone_position=(0.0, 0.0, 0.575), zone_size=(1.5, 0.2, 0.15),
                       velocity=(0.15, 0.0, 0.0), running=True)
    bt.parts.stopper(scene, "stopper", (0.16, 0.14, 0.495), stroke=0.02, blade=(0.02, 0.03, 0.013), raised=True)
    sq = scene.sequence("line")
    sq.step("arrive", transition=bt.seq.elapsed(2.6))
    sq.step("lift", actions=[bt.seq.move_to(n, "up") for n in ("lift/left", "lift/right")],
            transition=bt.seq.all_of(bt.seq.signal("lift/left/up"), bt.seq.signal("lift/right/up")))
    sq.step("hold", transition=bt.seq.elapsed(0.5))
    sq.step("lower", actions=[bt.seq.move_to(n, "down") for n in ("lift/left", "lift/right")],
            transition=bt.seq.all_of(bt.seq.signal("lift/left/down"), bt.seq.signal("lift/right/down")))
    sq.step("release", actions=[bt.seq.move_to("stopper", "retracted")], transition=bt.seq.signal("stopper/retracted"))
    sq.step("leave", transition=bt.seq.elapsed(1.0))
    tl = scene.simulate_sequence("line")

    def at(name: str, t: float):
        return tl.object_pose(name, t)[0]

    # The pallet's front (its middle + 150) meets the blade's back face (150).
    assert at("pallet", 2.5)[0] == pytest.approx(0.0, abs=1e-9)
    # The workpiece is carried by the pallet, not by the belt: it stops with it.
    assert at("work", 2.5)[0] == pytest.approx(0.03, abs=1e-9)
    # Up, both are off the belt: it runs under them and does not take them.
    hold = next(s for s in tl.step_spans if s[0] == "hold")
    assert at("pallet", hold[1] + 0.1)[2] == pytest.approx(0.528, abs=1e-9)
    assert at("pallet", hold[2] - 0.1)[0] == pytest.approx(0.0, abs=1e-9)
    # Set down and released, they ride on together.
    end = tl.duration
    assert at("pallet", end)[0] > 0.1 and at("pallet", end)[2] == pytest.approx(0.506, abs=1e-9)
    assert at("work", end)[0] - at("pallet", end)[0] == pytest.approx(0.03, abs=1e-9)


# --------------------------------------------------- the guided cylinder
def test_a_guided_cylinder_is_a_block_with_its_plate_and_rods(mgp: Path) -> None:
    scene = bt.Scene()
    built = bt.parts.cylinder(scene, "lift", (0.0, 0.0, 0.5), catalog=mgp, bearing="L", stroke=0.03, time=0.3,
                              datum="plate", switch_lead_m=3)
    assert built.obstacles == ["lift/barrel", "lift/rod", "lift/guide_a", "lift/guide_b", "lift/plate"]
    # The working face is the plate's top; under it the 8 mm plate, the
    # 8 mm the rods stand out, and the body: 37 + the stroke.
    assert bounds(scene, "lift/plate") == ([-0.0405, -0.015, 0.492], [0.0405, 0.015, 0.5])
    assert bounds(scene, "lift/barrel") == ([-0.0415, -0.018, 0.417], [0.0415, 0.018, 0.484])
    # A ball-bushing's guide rods are 10 mm, 54 mm apart.
    assert bounds(scene, "lift/guide_b")[0][:2] == [0.022, -0.005]
    part = scene.part("lift")
    assert (part["model"], part["attributes"]["mass_kg"]) == ("MGPL20-30Z", 0.66)
    assert (part["attributes"]["port"], part["attributes"]["pressure_min_mpa"]) == ("Rc1/8", 0.1)
    # The switches sit in the body's grooves: two lines, no bracket.
    assert rows(scene)["lift/switches"]["model"] == "D-M9BWL" and "lift/switch_brackets" not in rows(scene)
    # The rods and the plate are what moves.
    tl_scene = scene.sequence("out")
    tl_scene.step("out", actions=[bt.seq.move_to("lift", "extended")], transition=bt.seq.device_done("lift"))
    tl = scene.simulate_sequence("out")
    assert tl.object_pose("lift/plate", tl.duration)[0][2] == pytest.approx(0.526)
    assert tl.object_pose("lift/guide_a", tl.duration)[0][2] - scene.obstacle_pose("lift/guide_a")[0][2] == (
        pytest.approx(0.03))
    with pytest.raises(ValueError, match="not tracked"):
        tl.object_pose("lift/barrel", tl.duration)
    # Turned a quarter, the body's width lies across.
    turned = bt.parts.cylinder(scene, "turned", (1.0, 0.0, 0.5), catalog=mgp, stroke=0.02, yaw=math.pi / 2)
    assert bounds(scene, turned.obstacles[0])[0][:2] == [0.982, -0.0415]
    # A small bore's port is a machine thread, and its lowest pressure higher.
    small = scene.part(bt.parts.cylinder(scene, "small", (2.0, 0.0, 0.5), catalog=mgp, bore=0.012, stroke=0.02).name)
    assert (small["attributes"]["port"], small["attributes"]["pressure_min_mpa"]) == ("M5x0.8", 0.12)


def test_a_pad_is_bolted_on_the_plate_and_a_stopper_is_set_by_its_blade(mgp: Path) -> None:
    scene = bt.Scene()
    built = bt.parts.stopper(scene, "stop", (0.0, 0.0, 0.495), catalog=mgp, stroke=0.02, blade=(0.02, 0.03, 0.013),
                             yaw=math.pi / 2, raised=True)
    assert built.obstacles[-2:] == ["stop/plate", "stop/pad"]
    # Raised: the blade's top is the stroke above where it was asked for.
    assert bounds(scene, "stop/pad") == ([-0.015, -0.01, 0.502], [0.015, 0.01, 0.515])
    assert bounds(scene, "stop/plate")[1][2] == pytest.approx(0.502)
    assert scene.part("stop")["model"] == "MGPM20-20Z" and scene.part("stop")["category"] == "actuator.stopper"
    # Made again (a stopper's record is its cylinder's), it is still turned.
    bt.parts.rebuild(scene, "stop", extended=False)
    assert bounds(scene, "stop/pad") == ([-0.015, -0.01, 0.482], [0.015, 0.01, 0.495])


def test_the_series_says_what_may_stop_parts_and_how_a_stroke_between_is_made(mgp: Path) -> None:
    scene = bt.Scene()
    with pytest.raises(ValueError, match="bearing L cannot be used as a stopper"):
        bt.parts.stopper(scene, "stop", (0.0, 0.0, 0.5), catalog=mgp, bearing="L", stroke=0.02)
    with pytest.raises(ValueError, match="stops parts with a stroke of 30 mm or less, not 50"):
        bt.parts.stopper(scene, "stop", (0.0, 0.0, 0.5), catalog=mgp, stroke=0.05)
    with pytest.raises(ValueError, match="over the 250 mm a 12 mm bore is made to"):
        bt.parts.cylinder(scene, "long", (0.0, 0.0, 0.5), catalog=mgp, bore=0.012, stroke=0.3, time=1.0)
    with pytest.raises(ValueError, match="datum is 'face' or 'plate'"):
        bt.parts.cylinder(scene, "odd", (0.0, 0.0, 0.5), catalog=mgp, datum="rod")
    assert scene.obstacle_names == [] and scene.parts() == []
    # 39 mm is made in the 40 mm body with a spacer: its length and its mass.
    bt.parts.cylinder(scene, "mid", (0.0, 0.0, 0.5), catalog=mgp, stroke=0.039, time=0.3)
    part = scene.part("mid")["attributes"]
    assert scene.part("mid")["model"] == "MGPM20-39Z"
    assert (part["stroke_order"], part["stroke_body_mm"], part["mass_kg"]) == ("spacer", 40.0, 0.74)
    assert scene.obstacle_box("mid/barrel") == pytest.approx((0.083, 0.036, 0.077))
    # A spacer is the series' own way: nothing to confirm with the maker.
    assert [f.code for f in bt.pneumatics.check(scene)] == ["load_unknown"]


# ------------------------------------------------------------ the actuator
def test_an_actuator_takes_its_stroke_speed_and_load_from_its_model(lefs: Path) -> None:
    scene = bt.Scene()
    scene.add_box("head", size=(0.04, 0.04, 0.05), position=(0.02, 0.0, 1.065))
    built = bt.parts.actuator(scene, "scan", (0.0, 0.0, 1.0), catalog=lefs, size=16, stroke=0.3,
                              positions={"p1": 0.02, "p2": 0.15, "p3": 0.28}, at="p1", load_kg=0.6,
                              carries=["head"], cable="R3")
    assert (built.obstacles, built.devices) == (["scan/body", "scan/motor", "scan/table"], ["scan"])
    # The body: the stroke and 87 mm, from 39 mm behind the origin; the
    # motor behind it; the table's top 40 mm above the seat.
    assert bounds(scene, "scan/body") == ([-0.039, -0.02, 1.0], [0.348, 0.02, 1.033])
    assert bounds(scene, "scan/motor") == ([-0.149, -0.02, 1.0], [-0.039, 0.02, 1.046])
    assert bounds(scene, "scan/table") == ([-0.016, -0.0197, 1.033], [0.056, 0.0197, 1.04])
    part = scene.part("scan")
    assert (part["kind"], part["category"], part["model"]) == ("device", "actuator.electric", "LEFS16FA-300-R3C5H7")
    figures = part["attributes"]
    assert (figures["stroke_mm"], figures["lead_mm"], figures["mass_kg"]) == (300.0, 10.0, 1.22)
    assert (figures["speed_min_mm_s"], figures["speed_max_mm_s"], figures["work_load_kg"]) == (10.0, 800.0, 14.0)
    assert len(scene.bom().rows) == 1                       # one order, one line
    # Its positions are where it stops and what the controller reads.
    sq = scene.sequence("scan")
    for stop in ("p2", "p3", "p1"):
        sq.step(f"to_{stop}", actions=[bt.seq.move_to("scan", stop)], transition=bt.seq.signal(f"scan/{stop}"))
    tl = scene.simulate_sequence("scan")
    # 0.13 + 0.13 + 0.26 m at the lead's top speed.
    assert tl.duration == pytest.approx(0.52 / 0.8, abs=0.04)
    assert tl.object_pose("head", tl.signal("scan/p3").high_spans()[0][0])[0][0] == pytest.approx(0.28, abs=1e-6)
    points = {(p.name, p.direction, p.kind) for p in scene.io_points()}
    assert {("scan/p1", "input", "DI"), ("scan", "output", "Word"), ("scan", "input", "Word")} <= points


def test_an_actuator_refuses_what_its_size_is_not_made_for(lefs: Path) -> None:
    scene = bt.Scene()

    def refused(match: str, **kw) -> None:
        with pytest.raises(ValueError, match=match):
            bt.parts.actuator(scene, "bad", (0.0, 0.0, 1.0), catalog=lefs, **kw)

    refused(r"size 16 has no lead H \(A, B\)", size=16, lead="H")
    refused("size 16 is made in strokes of 50, 100, .* mm, not 600", size=16, stroke=0.6)
    refused("800 mm/s — a size 25 lead B runs 6 to 500 mm/s over 200 mm", lead="B", speed=0.8)
    # A long screw whips: the same lead is slower over a long stroke.
    refused("600 mm/s — a size 25 lead A runs 12 to 540 mm/s over 600 mm", stroke=0.6, speed=0.6)
    refused("20 kg is over the 14 kg a size 16 lead A carries lying", size=16, load_kg=20)
    refused("5 kg is over the 3 kg a size 16 lead A carries standing", size=16, load_kg=5, axis=(0, 0, 1),
            normal=(1, 0, 0))
    refused("65 positions — its controller holds 64", positions={f"p{i}": 0.001 * i for i in range(65)})
    refused("position 'far' at 250 mm is off the 200 mm stroke", positions={"far": 0.25})
    refused("a position's name is not empty and has no `/` in it, not 'a/b'", positions={"a/b": 0.1})
    refused("normal .* must be square to axis", normal=(1.0, 0.0, 0.0))
    refused("carries 'ghost', which is not an obstacle", carries=["ghost"])
    assert scene.obstacle_names == [] and scene.device_names == [] and scene.parts() == []


def test_an_actuator_lies_as_it_is_mounted_and_is_made_again(lefs: Path) -> None:
    scene = bt.Scene()
    # On a wall, its table facing -y; set by the table's face.
    bt.parts.actuator(scene, "scan", (0.0, 0.26, 1.0), catalog=lefs, size=16, stroke=0.15,
                      axis=(1.0, 0.0, 0.0), normal=(0.0, -1.0, 0.0), datum="table", speed=0.3)
    lo, hi = bounds(scene, "scan/table")
    assert (lo[1], hi[1]) == (0.26, 0.267) and (lo[2], hi[2]) == (0.9803, 1.0197)
    assert bounds(scene, "scan/body")[1][1] == pytest.approx(0.3)       # its seat is the wall
    # A longer stroke with a lock: the model, the mass, the body and the
    # motor follow, and the speed it was given still has to fit.
    bt.parts.rebuild(scene, "scan", stroke=0.5, lock="lock")
    part = scene.part("scan")
    assert (part["model"], part["attributes"]["mass_kg"]) == ("LEFS16FA-500B-S3C5H7", 1.64)
    assert scene.obstacle_box("scan/body")[0] == pytest.approx(0.587)
    assert scene.obstacle_box("scan/motor")[0] == pytest.approx(0.152)
    with pytest.raises(ValueError, match="runs 10 to 700 mm/s over 500 mm"):
        bt.parts.rebuild(scene, "scan", speed=0.75)
    assert scene.part("scan")["model"] == "LEFS16FA-500B-S3C5H7"       # refused: as it was


def test_an_actuator_without_a_pack_is_a_slider_of_its_own_figures() -> None:
    scene = bt.Scene()
    bt.parts.actuator(scene, "axis", (0.0, 0.0, 0.5), stroke=0.25, speed=0.1, model="XY-250", manufacturer="in-house")
    part = scene.part("axis")
    assert (part["model"], part["category"], part["attributes"]["stroke_mm"]) == ("XY-250", "actuator.electric", 250.0)
    sq = scene.sequence("go")
    sq.step("out", actions=[bt.seq.move_to("axis", "end")], transition=bt.seq.device_done("axis"))
    assert scene.simulate_sequence("go").duration == pytest.approx(2.5, abs=0.02)


# --------------------------------------------------------------- the guide
def test_a_guide_knows_how_far_its_blocks_can_run(lwl: Path) -> None:
    scene = bt.Scene()
    built = bt.parts.linear_guide(scene, "guide", (0.0, 0.0, 0.5), catalog=lwl, length=0.44, blocks=2, spacing=0.09)
    assert built.obstacles == ["guide/rail", "guide/block_1", "guide/block_2"]
    assert scene.obstacle_box("guide/rail") == pytest.approx((0.44, 0.015, 0.010))
    # A block is 42 long and 32 wide; the set stands 16 high, the block 4 off the seat.
    assert bounds(scene, "guide/block_2") == ([0.09, -0.016, 0.504], [0.132, 0.016, 0.516])
    part = scene.part("guide")
    assert (part["kind"], part["category"], part["model"]) == ("group", "linear_motion.guide", "LWL 15 C2 R440 B H")
    figures = part["attributes"]
    # 440 of rail less the blocks' 132: what is left to run.
    assert (figures["travel_mm"], figures["blocks"], figures["rail_length_mm"]) == (308.0, 2, 440.0)
    assert (figures["load_dynamic_n"], figures["load_static_n"]) == (4980.0, 6490.0)
    assert figures["mass_kg"] == pytest.approx(2 * 0.064 + 1.07 * 0.44, abs=1e-3)
    assert "length_order" not in figures
    # The model follows the axes; a length off the list is made to order.
    other = bt.parts.linear_guide(scene, "other", (0.0, 0.3, 0.5), catalog=lwl, size=12, block_length="short",
                                  preload="T1", accuracy="P", length=0.21)
    assert scene.part(other.name)["model"] == "LWL C 12 C1 R210 B T1 P"
    assert scene.part(other.name)["attributes"]["length_order"] == "made to order"
    for match, kw in (("a size 15 rail is made from 160 mm, not 120", dict(length=0.12)),
                      ("length_mm=1200 is out of range", dict(length=1.2)),
                      ("blocks=5 is not available", dict(blocks=5)),
                      ("3 block.s. span 210 mm — more than the 160 mm rail", dict(blocks=3, length=0.16)),
                      ("the blocks start 300 mm along a rail that lets them run 0 to 278 mm", dict(at=0.3)),
                      ("normal .* must be square to axis", dict(normal=(1.0, 0.0, 0.0)))):
        with pytest.raises(ValueError, match=match):
            bt.parts.linear_guide(scene, "bad", (0.0, 1.0, 0.5), catalog=lwl, **kw)
    assert not [n for n in scene.obstacle_names if n.startswith("bad")]
    # On a wall: the rail runs up it, the blocks stand off it.
    wall = bt.parts.linear_guide(scene, "wall", (1.0, 0.0, 0.2), axis=(0.0, 0.0, 1.0), normal=(0.0, -1.0, 0.0),
                                 catalog=lwl, length=0.24)
    assert bounds(scene, wall.obstacles[0]) == ([0.9925, -0.01, 0.2], [1.0075, 0.0, 0.44])
    assert bounds(scene, wall.obstacles[1]) == ([0.984, -0.016, 0.2], [1.016, -0.004, 0.242])


def test_the_axis_that_moves_a_guide_is_held_to_its_rail(lwl: Path, lefs: Path) -> None:
    scene = bt.Scene()
    guide = bt.parts.linear_guide(scene, "guide", (0.0, 0.0, 0.5), catalog=lwl, length=0.32, blocks=2, spacing=0.08)

    def findings() -> list[tuple[str, str]]:
        return [(f.severity, f.code) for f in bt.assembly.check_guides(scene)]

    assert findings() == [("info", "guide_not_driven")]
    bt.parts.actuator(scene, "drive", (0.061, 0.1, 0.5), catalog=lefs, size=16, stroke=0.15, speed=0.3,
                      carries=guide.obstacles[1:])
    # 198 mm of travel, 150 of stroke.
    assert findings() == []
    bt.parts.rebuild(scene, "drive", stroke=0.25)
    (over,) = bt.assembly.check_guides(scene)
    assert (over.code, over.target) == ("guide_overrun", "guide")
    assert over.message == "guide: drive runs its blocks from 0 to 372 mm along a 320 mm rail"
    # A longer rail takes it.
    bt.parts.rebuild(scene, "guide", length=0.44)
    assert findings() == []
    # Where the table stands counts: from 50 mm along, back to its home.
    bt.parts.rebuild(scene, "drive", stroke=0.15, at=0.05)
    assert [f.message for f in bt.assembly.check_guides(scene)] == [
        "guide: drive runs its blocks from -50 to 222 mm along a 440 mm rail"]
    bt.parts.rebuild(scene, "drive", at=0.0, carries=["guide/block_1"])
    assert findings() == [("error", "guide_blocks_split")]
    bt.parts.rebuild(scene, "drive", carries=guide.obstacles[1:], axis=(0.0, 1.0, 0.0), normal=(0.0, 0.0, 1.0))
    assert findings() == [("error", "guide_misaligned")]
    scene.remove_obstacle("guide/block_2")
    assert findings() == [("error", "guide_unreadable")]

    # A cross slide: the axis under it carries the whole guide — rail and
    # block — and runs nothing along it; the axis on it is the one held.
    scene = bt.Scene()
    cross = bt.parts.linear_guide(scene, "cross", (0.0, 0.0, 0.5), axis=(0.0, 1.0, 0.0), catalog=lwl, length=0.32)
    scene.add_linear_axis("x", objects=cross.obstacles, axis=(1.0, 0.0, 0.0), speed=0.1, range=(0.0, 0.5))
    assert findings() == [("info", "guide_not_driven")]
    scene.add_linear_axis("y", objects=["cross/block_1"], axis=(0.0, 1.0, 0.0), speed=0.1, range=(0.0, 0.3))
    assert [f.message for f in bt.assembly.check_guides(scene)] == [
        "cross: y runs its blocks from 0 to 342 mm along a 320 mm rail"]


# -------------------------------------------------------------- the bracket
def test_a_sensor_stands_on_its_bracket(e39: Path) -> None:
    scene = bt.Scene()
    scene.add_box("pallet", size=(0.3, 0.32, 0.012), position=(0.2, 0.0, 0.506))
    built = bt.parts.photoelectric(scene, "present", (0.0, 0.25, 0.506), (0.0, -0.25, 0.506), sensing="through_beam",
                                   watch=["pallet"], bracket=e39)
    assert built.obstacles == ["present/body", "present/receiver", "present/bracket", "present/receiver_bracket"]
    # An angle: the upright on the body's side, the foot turned out from
    # it, its underside 22.7 mm under the beam; 39 mm high, 29 along the beam.
    lo, hi = bounds(scene, "present/bracket")
    assert (lo, hi) == ([0.0055, 0.2455, 0.4833], [0.0192, 0.2745, 0.5223])
    assert bounds(scene, "present/body")[1][0] == pytest.approx(0.0055)
    # One for the emitter and one for the receiver: two of one article.
    row = rows(scene)["present/bracket"]
    assert (row["model"], row["qty"], row["category"]) == ("E39-L104", 2, "sensor.hardware")
    assert sorted(row["names"]) == ["present/bracket", "present/receiver_bracket"]
    assert row["attributes"]["axis_height_mm"] == 22.7
    # On the other side; a bracket of one's own by its figures.
    other = bt.parts.photoelectric(scene, "edge", (1.0, 0.0, 0.5), (1.3, 0.0, 0.5), bracket_side="right",
                                   bracket={"model": "BK-1", "manufacturer": "in-house", "thickness_mm": 2,
                                            "bracket_width_mm": 20, "axis_height_mm": 30})
    lo, hi = bounds(scene, other.obstacles[-1])
    assert (hi[1], lo[2]) == (-0.0055, 0.47) and hi[1] - lo[1] == pytest.approx(0.02)
    assert rows(scene)["edge/bracket"]["manufacturer"] == "in-house"
    # A proximity switch in a plate it passes through.
    switch = bt.parts.proximity(scene, "seated", (2.0, 0.0, 0.5), (0.0, 0.0, 1.0),
                                bracket={"model": "BK-2", "thickness_mm": 3, "setback_mm": 10})
    lo, hi = bounds(scene, switch.obstacles[-1])
    assert (lo[2], hi[2]) == (0.487, 0.49) and rows(scene)["seated/bracket"]["category"] == "sensor.hardware"
    for generator, args in ((bt.parts.photoelectric, ((3.0, 0.0, 0.5), (3.3, 0.0, 0.5))),
                            (bt.parts.proximity, ((3.0, 0.0, 0.5),))):
        with pytest.raises(ValueError, match="bracket is an item pack .catalog=. or a mapping with a model"):
            generator(scene, "bad", *args, bracket={"manufacturer": "nobody"})
    with pytest.raises(ValueError, match="bracket_side is 'left' or 'right'"):
        bt.parts.photoelectric(scene, "bad", (3.0, 0.0, 0.5), (3.3, 0.0, 0.5), bracket_side="up")
    assert not [n for n in scene.obstacle_names if n.startswith("bad")] and "bad" not in scene.sensor_names


# ---------------------------------------------------------------- in a line
def test_a_station_in_a_line_keeps_its_trays_and_its_rails(lefs: Path, lwl: Path) -> None:
    cell = bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))
    for name in ("pallet", "work"):
        cell.add_box(name, **{"pallet": dict(size=(0.3, 0.32, 0.012), position=(1.0, 0.0, 0.506)),
                              "work": dict(size=(0.12, 0.2, 0.02), position=(1.0, 0.0, 0.522))}[name])
    for side, y in (("left", 0.14), ("right", -0.14)):
        bt.parts.cylinder(cell, f"lift/{side}", (1.0, y, 0.492), stroke=0.03, time=0.3, datum="plate",
                          pad=(0.06, 0.03, 0.008), stops=("down", "up"), lifts=(0.3, 0.32, 0.08), lifts_at=(1.0, 0.0))
    guide = bt.parts.linear_guide(cell, "guide", (0.9, -0.3, 0.9), normal=(0.0, 1.0, 0.0), catalog=lwl, size=12,
                                  length=0.2)
    bt.parts.actuator(cell, "scan", (0.917, 0.3, 0.9), normal=(0.0, -1.0, 0.0), catalog=lefs, size=16, stroke=0.15,
                      speed=0.3, carries=guide.obstacles[1:])
    assert bt.assembly.check_guides(cell) == []
    line = bt.line.assemble([bt.line.Placed("b", cell, (5.0, 2.0), yaw=math.pi / 2)])
    # The records are the calls in the line's world.
    lift = line.part("b/lift/left")["generator"]["args"]
    assert lift["position"] == pytest.approx([4.86, 3.0, 0.492]) and lift["lifts_at"] == pytest.approx([5.0, 3.0])
    assert lift["lifts"] == pytest.approx([0.32, 0.3, 0.08])                # a quarter turn swaps its sides
    scan = line.part("b/scan")["generator"]["args"]
    assert scan["axis"] == pytest.approx([0.0, 1.0, 0.0]) and scan["normal"] == pytest.approx([1.0, 0.0, 0.0])
    assert scan["carries"] == ["b/guide/block_1"]
    assert line.part("b/guide")["generator"]["args"]["normal"] == pytest.approx([-1.0, 0.0, 0.0])
    # Nothing moves when a unit is made again where the line put it.
    before = {name: line.obstacle_pose(name) for name in line.obstacle_names}
    for name in ("b/lift/left", "b/lift/right", "b/guide", "b/scan"):
        bt.parts.rebuild(line, name)
    for name, (position, _q) in before.items():
        assert line.obstacle_pose(name)[0] == pytest.approx(position, abs=1e-9), name
    assert bt.assembly.check_guides(line) == []
    # And the trays still lift there.
    sq = line.sequence("raise")
    sq.step("raise", actions=[bt.seq.move_to(n, "up") for n in ("b/lift/left", "b/lift/right")],
            transition=bt.seq.all_of(bt.seq.signal("b/lift/left/up"), bt.seq.signal("b/lift/right/up")))
    tl = line.simulate_sequence("raise")
    assert tl.object_pose("b/pallet", tl.duration)[0] == pytest.approx((5.0, 3.0, 0.528), abs=1e-9)
    assert tl.object_pose("b/work", tl.duration)[0][2] == pytest.approx(0.544, abs=1e-9)
    # A cell turned off the square cannot bring an upright tray along.
    with pytest.raises(bt.line.LineError, match="has a tray, and the cell is turned off the square"):
        bt.line.assemble([bt.line.Placed("c", cell, (0.0, 0.0), yaw=0.3)])

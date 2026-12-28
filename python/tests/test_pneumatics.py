"""An air cylinder you can order, what comes with it, and what it is rated by.

`bt.parts.cylinder(catalog=)` reads a cylinder spec pack: the bore and the
stroke are matched against what the series is made in, the model number
is composed from what was chosen, and what a cylinder takes — its two
auto switches and their brackets, a speed controller for each port, the
valve — is counted as lines of the bill with no body, each from its own
pack. `bt.pneumatics` then rates the cylinder at the supply pressure (the
load against the bore's thrust) and counts the air the baked cycle uses
from the strokes the timeline has.

The packs here are written into the test — SMC's CM2-Z1, AS-FS and SY
tables as the catalog packs carry them — so nothing is fetched.
"""

import math
from pathlib import Path

import pytest

import botrail as bt

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"

CYLINDER = """
schema_version: '0.1'
id: smc/cm2/z1/r2
kind: spec
category: actuator.cylinder
name: CM2-Z1 air cylinder (double acting, single rod)
manufacturer:
  name: SMC
distribution: public
specs:
  pressure_min_mpa: 0.05
  pressure_max_mpa: 1.0
configuration:
  generator: cylinder
  params:
    bore_mm: {values: [20, 25, 32, 40], default: 20}
    mounting: {values: [B, L, F], default: B}
    cushion: {values: [rubber, air], default: rubber}
    port_thread: {values: [Rc, NPT, G], default: Rc}
    switch: {values: [none, M9N, M9BW], default: M9BW}
    switch_lead_m: {values: [0.5, 1, 3, 5], default: 0.5}
  components:
    - role: cylinder
      category: actuator.cylinder
      part_number: "C{switch_code}M2{mounting}{bore_mm}{port_thread_code}-{length_mm}{cushion_code}Z1"
      length_mm: {min: 5, max: 1000, step: 1, default: 50}
      codes:
        switch: {none: "", M9N: D, M9BW: D}
        port_thread: {Rc: "", NPT: TN, G: TF}
        cushion: {rubber: "", air: A}
    - role: switch
      category: sensor.cylinder_switch
      part_number: "D-{switch}{switch_lead_m_code}"
      codes:
        switch_lead_m: {0.5: "", 1: M, 3: L, 5: Z}
    - role: switch_bracket
      category: actuator.cylinder.hardware
      part_number: "BM5-{bore_mm_code}"
      codes:
        bore_mm: {20: "020", 25: "025", 32: "032", 40: "040"}
  rules:
    ports: 2
    by_bore:
      20: {rod_mm: 8, barrel_mm: 28, body_mm: 62, rod_out_mm: 41, port: "1/8"}
      25: {rod_mm: 10, barrel_mm: 33.5, body_mm: 62, rod_out_mm: 45, port: "1/8"}
      32: {rod_mm: 12, barrel_mm: 37.5, body_mm: 64, rod_out_mm: 45, port: "1/8"}
      40: {rod_mm: 14, barrel_mm: 46.5, body_mm: 88, rod_out_mm: 50, port: "1/4"}
    standard_strokes_mm: [25, 50, 75, 100, 125, 150, 200, 250, 300]
    stroke_max_mm_by_bore: {20: 1000, 25: 1000, 32: 1000, 40: 1000}
    piston_speed_mm_s:
      rubber: [50, 750]
      air: [50, 1000]
    mass_basic_kg:
      B: {20: 0.14, 25: 0.21, 32: 0.28, 40: 0.56}
      L: {20: 0.29, 25: 0.37, 32: 0.44, 40: 0.83}
      F: {20: 0.20, 25: 0.30, 32: 0.37, 40: 0.68}
    mass_per_50mm_kg: {20: 0.04, 25: 0.06, 32: 0.08, 40: 0.13}
    switch_min_stroke_mm: {M9N: 15, M9BW: 15}
"""

SPEED_CONTROLLER = """
schema_version: '0.1'
id: smc/as-fs/as2-elbow/r2
kind: spec
category: pneumatic.speed_controller
name: AS-FS speed controller with indicator (elbow, body size 2)
manufacturer:
  name: SMC
distribution: public
specs:
  pressure_min_mpa: 0.1
  pressure_max_mpa: 1.0
configuration:
  generator: item
  params:
    control: {values: [meter_out, meter_in], default: meter_out}
    thread: {values: [R, NPT], default: R}
    port: {values: ["1/8", "1/4"], default: "1/8"}
    tube_mm: {values: [4, 6, 8], default: 6}
    seal: {values: [sealant, none], default: sealant}
  components:
    - role: speed_controller
      category: pneumatic.speed_controller
      part_number: "AS22{control_code}1FS-{thread_code}{port_code}-{tube_mm_code}{seal_code}"
      codes:
        control: {meter_out: "0", meter_in: "1"}
        thread: {R: "", NPT: N}
        port: {"1/8": "01", "1/4": "02"}
        tube_mm: {4: "04", 6: "06", 8: "08"}
        seal: {sealant: S, none: ""}
      variants:
        - {thread: R, port: "1/8", tube_mm: 4, kg: 0.013}
        - {thread: R, port: "1/8", tube_mm: 6, kg: 0.014}
        - {thread: R, port: "1/8", tube_mm: 8, kg: 0.015}
        - {thread: R, port: "1/4", tube_mm: 6, kg: 0.023}
        - {thread: R, port: "1/4", tube_mm: 8, kg: 0.024}
        - {thread: NPT, port: "1/8", tube_mm: 6, kg: 0.013}
"""

VALVE = """
schema_version: '0.1'
id: smc/sy/body-ported/r2
kind: spec
category: pneumatic.valve
name: SY3000 / SY5000 5-port solenoid valve (body ported, single unit, 2 position)
manufacturer:
  name: SMC
distribution: public
specs:
  pressure_max_mpa: 0.7
configuration:
  generator: item
  params:
    series: {values: [SY3000, SY5000], default: SY3000}
    actuation: {values: [single, double], default: single}
    voltage_v: {values: [24, 12], default: 24}
    entry: {values: [G, L], default: L}
    suppressor: {values: [none, Z], default: Z}
    port: {values: [M5, C6, C8], default: C6}
  components:
    - role: valve
      category: pneumatic.valve
      part_number: "SY{series_code}{actuation_code}20-{voltage_v_code}{entry}{suppressor_code}-{port}"
      codes:
        series: {SY3000: "3", SY5000: "5"}
        actuation: {single: "1", double: "2"}
        voltage_v: {24: "5", 12: "6"}
        suppressor: {none: "", Z: Z}
      variants:
        - {series: SY3000, actuation: single, port: C6, entry: L, kg: 0.059}
        - {series: SY3000, actuation: double, port: C6, entry: L, kg: 0.079}
        - {series: SY3000, actuation: double, port: C6, entry: G, kg: 0.074}
        - {series: SY5000, actuation: double, port: C8, entry: L, kg: 0.103}
  rules:
    figures_by:
      actuation:
        single: {pressure_min_mpa: 0.15, coils: 1}
        double: {pressure_min_mpa: 0.1, coils: 2}
"""


def _pack(tmp_path: Path, name: str, manifest: str) -> Path:
    directory = tmp_path / name
    directory.mkdir()
    (directory / "manifest.yaml").write_text(manifest)
    return directory


@pytest.fixture()
def cm2(tmp_path: Path) -> Path:
    return _pack(tmp_path, "cm2", CYLINDER)


@pytest.fixture()
def asfs(tmp_path: Path) -> Path:
    return _pack(tmp_path, "asfs", SPEED_CONTROLLER)


@pytest.fixture()
def sy(tmp_path: Path) -> Path:
    return _pack(tmp_path, "sy", VALVE)


def scene_() -> bt.Scene:
    return bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))


def rows(scene) -> dict:
    return {name: row for row in scene.bom().rows for name in row["names"]}


def shutter(scene, cm2, asfs, sy, **changes):
    """A leaf lifted by a 20 mm CM2 on a foot, as the frame cell has it."""
    if "leaf" not in scene.obstacle_names:
        scene.add_box("leaf", size=(0.9, 0.005, 0.35), position=(1.0, 0.0, 1.1))
    args = dict(stroke=0.35, time=1.4, catalog=cm2, mounting="L", switch_lead_m=3, carries=["leaf"],
                stops=("closed", "open"), load_kg=2.0, tube=(6, 4, 1.5), speed_controller=asfs,
                valve={"catalog": sy})
    args.update(changes)
    return bt.parts.cylinder(scene, "shutter", (1.0, -0.02, 0.5), **args)


def cycle(scene, name: str = "shutter", ends=("closed", "open"), times: int = 1):
    sq = scene.sequence("cycle")
    for i in range(times):
        sq.step(f"out{i}", actions=[bt.seq.move_to(name, ends[1])], transition=bt.seq.device_done(name))
        sq.step(f"back{i}", actions=[bt.seq.move_to(name, ends[0])], transition=bt.seq.device_done(name))
    return scene.simulate_sequence("cycle")


# ------------------------------------------------------------ the cylinder
def test_a_cylinder_from_a_pack_is_one_you_can_order(cm2: Path, asfs: Path, sy: Path) -> None:
    scene = scene_()
    built = shutter(scene, cm2, asfs, sy)
    assert built.devices == ["shutter"] and built.obstacles == ["shutter/barrel", "shutter/rod"]
    by = rows(scene)
    cylinder = by["shutter"]
    # The model number is composed from what was chosen: magnet built in,
    # foot, 20 mm bore, the stroke, rubber bumpers.
    assert (cylinder["model"], cylinder["category"], cylinder["manufacturer"]) == (
        "CDM2L20-350Z1", "actuator.cylinder", "SMC")
    assert cylinder["catalog"] is not None and cylinder["qty"] == 1
    figures = cylinder["attributes"]
    assert (figures["bore_mm"], figures["stroke_mm"], figures["rod_mm"], figures["port"]) == (20, 350, 8, "Rc1/8")
    # Its basic weight on a foot and so much for every 50 mm of stroke.
    assert figures["mass_kg"] == pytest.approx(0.29 + 0.04 * 350 / 50)
    assert (figures["stroke_order"], figures["stroke_standard_max_mm"]) == ("made to order", 300)
    # What comes with it, each a line under its name with no body: the two
    # switches (ordered apart, so the cylinder carries no switch suffix)
    # and their brackets, a speed controller on each port, the valve.
    took = {name: (by[name]["model"], by[name]["qty"], by[name]["category"]) for name in by
            if name.startswith("shutter/")}
    assert took == {
        "shutter/switches": ("D-M9BWL", 2, "sensor.cylinder_switch"),
        "shutter/switch_brackets": ("BM5-020", 2, "actuator.cylinder.hardware"),
        "shutter/speed_controllers": ("AS2201FS-01-06S", 2, "pneumatic.speed_controller"),
        "shutter/valve": ("SY3220-5LZ-C6", 1, "pneumatic.valve"),
    }
    assert all(part["kind"] == "item" and part["parent"] == "shutter"
               for part in scene.parts() if part["target"].startswith("shutter/"))
    assert not any(name.startswith("shutter/") and name not in built.obstacles for name in scene.obstacle_names)
    # The body is the series' own: a 28 mm tube 62 mm and the stroke long
    # behind the front face, an 8 mm rod standing 41 mm off it.
    (ax, _ay, az), (bx, _by, bz) = scene.obstacle_bounds("shutter/barrel")
    assert (bx - ax, bz - az) == pytest.approx((0.028, 0.062 + 0.35)) and bz == pytest.approx(0.5)
    (ax, _ay, az), (bx, _by, bz) = scene.obstacle_bounds("shutter/rod")
    assert bx - ax == pytest.approx(0.008) and bz == pytest.approx(0.5 + 0.041)
    # The leaf rides the rod.
    (_x, _y, low), _ = scene.obstacle_pose("leaf")
    tl = cycle(scene)
    (_x, _y, high), _ = tl.object_pose("leaf", 1.4)
    assert high - low == pytest.approx(0.35, abs=1e-6) and tl.duration == pytest.approx(2.8, abs=0.011)
    assert tl.signal("shutter/open").rising_edges() == pytest.approx([1.4], abs=0.011)
    # The I/O the cylinder brings to the program that drives it: the
    # valve's two coils and its two switches, named by what the ends mean
    # for the machine.
    points = {(p.name, p.direction, p.kind) for p in scene.io_points() if p.name.startswith("shutter")}
    assert points == {("shutter/extend", "output", "DO"), ("shutter/retract", "output", "DO"),
                      ("shutter/closed", "input", "DI"), ("shutter/open", "input", "DI")}


def test_the_pack_refuses_what_the_series_is_not_made_in(cm2: Path) -> None:
    def build(**kwargs):
        args = dict(stroke=0.1, time=0.5, catalog=cm2)
        args.update(kwargs)
        return bt.parts.cylinder(scene_(), "c", (0.5, 0.0, 0.5), **args)

    with pytest.raises(ValueError, match=r"bore_mm=30 is not available — choose from 20 / 25 / 32 / 40"):
        build(bore=0.030)
    with pytest.raises(ValueError, match=r"length_mm=100.5 is off the 1 step — nearest is 10[01]"):
        build(stroke=0.1005)
    # 5 to 1000 mm, in every bore.
    for bore in (0.020, 0.032):
        with pytest.raises(ValueError, match=r"length_mm=1200 is out of range 5\.\.1000"):
            build(stroke=1.2, time=4.0, bore=bore)
    build(stroke=1.0, time=4.0, bore=0.032)
    # The piston runs at 50 to 750 mm/s on rubber bumpers, to 1000 on an air cushion.
    with pytest.raises(ValueError, match="100 mm in 0.1 s is 1000 mm/s — the piston runs at 50 to 750 mm/s"):
        build(time=0.1)
    build(time=0.1, cushion="air")
    with pytest.raises(ValueError, match="the piston runs at 50 to 750"):
        build(time=5.0)
    # Two switches need room on the tube.
    with pytest.raises(ValueError, match="two M9BW switches need a stroke of 15 mm or more, not 10"):
        build(stroke=0.010, time=0.1)
    assert build(stroke=0.010, time=0.1, switch="none").devices == ["c"]
    with pytest.raises(ValueError, match="mounting=X is not available"):
        build(mounting="X")
    # The ends are named for the machine, never after the coils.
    with pytest.raises(ValueError, match="`extend` and `retract` are the coils"):
        build(stops=("retract", "extend"))
    with pytest.raises(ValueError, match="carries 'ghost', which is not an obstacle"):
        build(carries=["ghost"])


def test_the_model_number_follows_the_axes(cm2: Path) -> None:
    def model(**kwargs) -> dict:
        scene = scene_()
        bt.parts.cylinder(scene, "c", (0.5, 0.0, 0.5), catalog=cm2, **kwargs)
        return {name: row["model"] for name, row in rows(scene).items() if name.split("/")[0] == "c"}

    # The pack's own default: 20 mm, 50 mm, basic mounting.
    assert model() == {"c": "CDM2B20-50Z1", "c/switches": "D-M9BW", "c/switch_brackets": "BM5-020"}
    # No switch: no magnet, and no switch lines.
    assert model(switch="none") == {"c": "CM2B20-50Z1"}
    assert model(bore=0.040, stroke=0.2, time=0.5, mounting="F", cushion="air", port_thread="G", switch="M9N",
                 switch_lead_m=5) == {"c": "CDM2F40TF-200AZ1", "c/switches": "D-M9NZ", "c/switch_brackets": "BM5-040"}
    scene = scene_()
    bt.parts.cylinder(scene, "c", (0.5, 0.0, 0.5), catalog=cm2, bore=0.040, stroke=0.1)
    row = rows(scene)["c"]["attributes"]
    assert (row["mass_kg"], row["rod_mm"], row["port"]) == (pytest.approx(0.56 + 0.13 * 2), 14, "Rc1/4")
    # A standard stroke is not "made to order".
    assert "stroke_order" not in row


def test_the_accessories_are_asked_for_what_the_cylinder_decides(cm2: Path, asfs: Path, sy: Path) -> None:
    def took(**kwargs) -> dict:
        scene = scene_()
        shutter(scene, cm2, asfs, sy, **kwargs)
        return {name: (row["model"], row["qty"]) for name, row in rows(scene).items()
                if name in ("shutter/speed_controllers", "shutter/valve")}

    # The port's thread and size and the tube go to the speed controller,
    # the solenoids to the valve.
    assert took() == {"shutter/speed_controllers": ("AS2201FS-01-06S", 2), "shutter/valve": ("SY3220-5LZ-C6", 1)}
    assert took(solenoid="single")["shutter/valve"] == ("SY3120-5LZ-C6", 1)
    assert took(bore=0.040)["shutter/speed_controllers"] == ("AS2201FS-02-06S", 2)
    assert took(port_thread="NPT")["shutter/speed_controllers"] == ("AS2201FS-N01-06S", 2)
    # What the caller says wins, and the pack's own axes are the caller's.
    assert took(speed_controller={"catalog": asfs, "control": "meter_in", "seal": "none"})[
        "shutter/speed_controllers"] == ("AS2211FS-01-06", 2)
    assert took(valve={"catalog": sy, "entry": "G"})["shutter/valve"] == ("SY3220-5GZ-C6", 1)
    # A combination the pack does not sell is refused, whoever asked.
    with pytest.raises(ValueError, match="no speed_controller is sold at thread=R x port=1/4 x tube_mm=4"):
        took(bore=0.040, tube=(4, 2.5, 1.0))
    with pytest.raises(ValueError, match="no valve is sold at series=SY5000 x actuation=double x port=C6"):
        took(valve={"catalog": sy, "series": "SY5000"})
    # ... and refused before anything is built: no half a cylinder is left.
    scene = scene_()
    scene.add_box("leaf", size=(0.9, 0.005, 0.35), position=(1.0, 0.0, 1.1))
    before = (list(scene.obstacle_names), list(scene.device_names), len(scene.parts()))
    for refused in ({"valve": {"catalog": sy, "series": "SY5000"}}, {"carries": ["ghost"]}, {"pad": (0.03, 0.0, 0.006)},
                    {"speed_controller": {"manufacturer": "SMC"}}):
        with pytest.raises(ValueError):
            shutter(scene, cm2, asfs, sy, **refused)
        assert (list(scene.obstacle_names), list(scene.device_names), len(scene.parts())) == before, refused
    # An article named outright, with no pack behind it.
    named = took(valve={"model": "VQZ1220-5L1-C6", "manufacturer": "SMC"}, speed_controller=None)
    assert named == {"shutter/valve": ("VQZ1220-5L1-C6", 1)}
    with pytest.raises(ValueError, match="valve is an item pack"):
        took(valve={"manufacturer": "SMC"})


def test_an_item_is_a_line_with_no_body(sy: Path) -> None:
    scene = scene_()
    scene.add_box("manifold", size=(0.1, 0.05, 0.03), position=(0.5, 0.5, 0.2))
    assert bt.parts.item(scene, "manifold/valves", catalog=sy, qty=4, parent="manifold", actuation="double") == (
        "manifold/valves")
    row = rows(scene)["manifold/valves"]
    assert (row["model"], row["qty"], row["category"], row["manufacturer"]) == (
        "SY3220-5LZ-C6", 4, "pneumatic.valve", "SMC")
    # The figures an axis's value changes: a double valve shifts from 0.1 MPa.
    assert (row["attributes"]["pressure_min_mpa"], row["attributes"]["coils"], row["attributes"]["mass_kg"]) == (
        0.1, 2, 0.079)
    bt.parts.item(scene, "manifold/single", catalog=sy, parent="manifold")
    assert rows(scene)["manifold/single"]["attributes"]["pressure_min_mpa"] == 0.15
    # Without a pack the article is what it is said to be.
    bt.parts.item(scene, "manifold/silencer", parent="manifold", model="AN10-01", manufacturer="SMC",
                  category="pneumatic.silencer", qty=2)
    assert (rows(scene)["manifold/silencer"]["model"], rows(scene)["manifold/silencer"]["qty"]) == ("AN10-01", 2)
    assert scene.obstacle_names == ["manifold"]
    with pytest.raises(ValueError, match="qty must be at least 1"):
        bt.parts.item(scene, "manifold/none", model="x", qty=0)
    with pytest.raises(ValueError, match="is a `cylinder` package — bt.parts.item cannot build it"):
        bt.parts.item(scene, "manifold/wrong", catalog=_pack(sy.parent, "cm2x", CYLINDER))


# ------------------------------------------------------------- the rating
def test_the_load_is_rated_against_the_thrust_at_the_supply(cm2: Path, asfs: Path, sy: Path) -> None:
    def findings(supply: float = 0.5, **kwargs) -> dict:
        scene = scene_()
        shutter(scene, cm2, asfs, sy, **{"stroke": 0.1, "time": 0.5, **kwargs})
        return {f.code: f for f in bt.pneumatics.check(scene, supply_mpa=supply)}

    scene = scene_()
    shutter(scene, cm2, asfs, sy)
    (c,) = bt.pneumatics.cylinders(scene)
    # A 20 mm bore at 0.5 MPa: 157 N out, 132 N back over its 8 mm rod.
    assert c.thrust_n(0.5) == pytest.approx((math.pi / 4 * 400 * 0.5, math.pi / 4 * (400 - 64) * 0.5))
    assert c.thrust_n(0.5) == pytest.approx((157.1, 131.9), abs=0.05)
    # The leaf hangs on the rod: its weight going out, nothing coming back.
    assert c.load_n() == pytest.approx((2.0 * 9.80665, 0.0)) and c.limit() == 0.5
    assert c.load_ratio(0.5) == pytest.approx((0.1248, 0.0), abs=1e-4)
    assert (c.retracted, c.extended, c.time_s) == ("shutter/closed", "shutter/open", 1.4)
    assert c.pressure == {"shutter": (0.05, 1.0), "shutter/speed_controllers": (0.1, 1.0), "shutter/valve": (0.1, 0.7)}

    # Within the ratio a moved load is selected to: nothing to say.
    assert findings() == {}
    # Over it the cylinder still moves; over 1 it does not.
    high = findings(load_kg=10.0)
    assert list(high) == ["load_ratio_high"] and high["load_ratio_high"].severity == "warning"
    assert "a load ratio of 0.62, over the 0.5" in high["load_ratio_high"].message
    stalled = findings(load_kg=20.0)
    assert list(stalled) == ["load_over_thrust"] and stalled["load_over_thrust"].severity == "error"
    assert "196.1 N going out against 157.1 N of thrust" in stalled["load_over_thrust"].message
    # More air, or a larger bore, carries it.
    assert findings(supply=0.7, load_kg=10.0) == {}
    assert findings(load_kg=10.0, bore=0.032) == {}
    # Hanging rod down, the load is on the way back — against the smaller area.
    down = findings(load_kg=10.0, axis=(0.0, 0.0, -1.0))
    assert "going back against 131.9 N" in down["load_ratio_high"].message
    # A horizontal stroke carries no weight: the load rides a guide and
    # the cylinder overcomes its friction, held to a ratio of 1.
    assert findings(load_kg=40.0, friction=0.3, axis=(1.0, 0.0, 0.0)) == {}
    assert list(findings(load_kg=60.0, friction=0.3, axis=(1.0, 0.0, 0.0))) == ["load_over_thrust"]
    slides = findings(load_kg=40.0, axis=(1.0, 0.0, 0.0))
    assert list(slides) == ["friction_unknown"] and slides["friction_unknown"].severity == "info"
    # Nothing declared, nothing rated — and said so.
    assert list(findings(load_kg=None)) == ["load_unknown"]
    # The supply against what each article is made for.
    over = findings(supply=0.8)
    assert list(over) == ["supply_out_of_range"] and over["supply_out_of_range"].target == "shutter/valve"
    assert "0.8 MPa is outside its 0.1 to 0.7 MPa" in over["supply_out_of_range"].message
    assert {f.target for f in bt.pneumatics.check(_low(cm2, asfs, sy), supply_mpa=0.08)
            if f.code == "supply_out_of_range"} == {"shutter/speed_controllers", "shutter/valve"}
    # The stroke against the series' standard strokes.
    assert findings(stroke=0.12, time=0.5)["stroke_made_to_order"].severity == "info"
    long = findings(stroke=0.35, time=1.4)
    assert list(long) == ["stroke_over_standard"] and long["stroke_over_standard"].severity == "warning"
    assert "a 350 mm stroke is over the series' standard strokes (to 300 mm)" in long["stroke_over_standard"].message
    with pytest.raises(ValueError, match="supply_mpa must be positive"):
        bt.pneumatics.check(scene, supply_mpa=0.0)


def _low(cm2, asfs, sy) -> bt.Scene:
    scene = scene_()
    shutter(scene, cm2, asfs, sy, stroke=0.1, time=0.5)
    return scene


def test_the_air_is_counted_from_the_strokes_the_timeline_has(cm2: Path, asfs: Path, sy: Path) -> None:
    scene = scene_()
    shutter(scene, cm2, asfs, sy)
    tl = cycle(scene, times=2)
    air = bt.pneumatics.air_consumption(scene, tl, supply_mpa=0.5)
    (row,) = air["rows"]
    assert (row["name"], row["model"], row["out"], row["back"]) == ("shutter", "CDM2L20-350Z1", 2, 2)
    # One stroke fills the swept volume to the supply pressure — area x
    # stroke x (P + 0.1) / 0.1 — and 1.5 m of 4 mm bore tube with it.
    tube = math.pi / 4 * 4 ** 2 * 1500 * 0.5 / 0.1 * 1e-6
    out = math.pi / 4 * 20 ** 2 * 350 * 6 * 1e-6 + tube
    back = math.pi / 4 * (20 ** 2 - 8 ** 2) * 350 * 6 * 1e-6 + tube
    assert (row["out_l"], row["back_l"], row["tube_l"]) == pytest.approx((out, back, tube), abs=1e-4)
    assert (row["out_l"], row["back_l"]) == pytest.approx((0.754, 0.648), abs=5e-4)
    assert row["total_l"] == pytest.approx(2 * (out + back), abs=1e-3) and air["total_l"] == row["total_l"]
    # What the faster stroke draws while it runs: the valve's to pass.
    assert row["required_l_min"] == pytest.approx(out / 1.4 * 60, abs=0.01)
    assert air["duration_s"] == pytest.approx(5.6, abs=0.011)
    assert air["average_l_min"] == pytest.approx(air["total_l"] / air["duration_s"] * 60, abs=1e-3)
    # More pressure, more air.
    assert bt.pneumatics.air_consumption(scene, tl, supply_mpa=0.7)["total_l"] > air["total_l"]
    # A cylinder that never moved used none.
    idle = scene_()
    shutter(idle, cm2, asfs, sy)
    idle.sequence("cycle").step("wait", transition=bt.seq.elapsed(1.0))
    still = bt.pneumatics.air_consumption(idle, idle.simulate_sequence("cycle"))
    assert (still["rows"][0]["out"], still["rows"][0]["back"], still["total_l"]) == (0, 0, 0.0)

    # The section a cell report takes: the rating, the air, the findings.
    section = bt.pneumatics.report_section(scene, tl, supply_mpa=0.5)
    assert section["title"] == "Pneumatics" and section["json"]["air"]["total_l"] == air["total_l"]
    (rated,) = section["json"]["cylinders"]
    assert (rated["thrust_out_n"], rated["load_out_n"], rated["ratio_out"], rated["limit"]) == (157.1, 19.6, 0.125, 0.5)
    assert [f["code"] for f in section["json"]["findings"]] == ["stroke_over_standard"]
    text = section["markdown"]
    assert "| shutter | CDM2L20-350Z1 | 20 x 350 | 1.4 | 2 | 157.1 / 131.9 | 19.6 / 0.0 | 0.12 / 0.00 | 0.5 |" in text
    assert "| shutter | 2 / 2 | 0.754 / 0.648 | 0.094 | 2.80 | 32.3 |" in text
    assert "| warning | stroke_over_standard |" in text
    assert "air" not in bt.pneumatics.report_section(scene, supply_mpa=0.5)["json"]


def test_a_cylinder_without_a_pack_is_rated_by_what_is_known() -> None:
    scene = scene_()
    bt.parts.cylinder(scene, "clamp", (0.5, 0.0, 0.3), stroke=0.05, time=0.4, bore=0.032, load_kg=1.0)
    (c,) = bt.pneumatics.cylinders(scene)
    # No rod is known, so none is taken off the way back.
    assert (c.bore_mm, c.rod_mm, c.stroke_mm, c.model) == (32, None, 50, None)
    assert c.areas_mm2() == pytest.approx((math.pi / 4 * 32 ** 2,) * 2)
    assert bt.pneumatics.check(scene) == []
    tl = cycle(scene, "clamp", ("retracted", "extended"))
    air = bt.pneumatics.air_consumption(scene, tl)
    assert air["rows"][0]["out_l"] == air["rows"][0]["back_l"] == pytest.approx(
        math.pi / 4 * 32 ** 2 * 50 * 6 * 1e-6, abs=1e-4)
    assert air["rows"][0]["tube_l"] == 0.0
    # A stopper is a cylinder too.
    bt.parts.stopper(scene, "stop", (0.8, 0.0, 0.1))
    assert [c.name for c in bt.pneumatics.cylinders(scene)] == ["clamp", "stop"]
    assert bt.pneumatics.report_section(scene_())["markdown"].endswith("No cylinders.")


# -------------------------------------------------- the switch has a wire
def test_a_dead_switch_stalls_the_program_that_reads_it(cm2: Path, asfs: Path, sy: Path) -> None:
    scene = scene_()
    shutter(scene, cm2, asfs, sy)
    sq = scene.sequence("guard")
    sq.step("open", actions=[bt.seq.move_to("shutter", "open")], transition=bt.seq.device_done("shutter"))
    sq.step("made", transition=bt.seq.signal("shutter/open"))
    sq.step("go", actions=[bt.seq.set_signal("clear")], transition=bt.seq.elapsed(0.1))
    scene.define_signal("clear", False)
    scene.add_scenario("switch_dead", faults=[bt.io.stuck("shutter/open", False)])
    scene.add_scenario("wire_cut", faults=[bt.io.open("shutter/open")])
    scene.add_scenario("switch_welded", faults=[bt.io.stuck("shutter/closed", True)])
    runs = scene.simulate_scenarios(["guard"], max_duration=5.0)
    # The rod arrives all the same; the program waits on a switch that
    # never makes, and the timeout names the force.
    assert set(runs.errors) == {"switch_dead", "wire_cut"}
    for name in ("switch_dead", "wire_cut"):
        assert "`made`" in runs.errors[name] and "forced: shutter/open=false" in runs.errors[name]
    # The other switch stuck on is a level the program does not read.
    assert runs["switch_welded"].signal("shutter/closed").edges == [(0.0, True)]
    assert runs["baseline"].signal("clear").value_at(runs["baseline"].duration)
    # The interlock table names the switch as the pin that denies the step.
    step = next(r for r in scene.interlocks().rows if r["step"] == "go")
    assert step["denial"] == [["shutter/open", False]] and step["inputs"][0]["kind"] == "device_lane"
    # The axis itself is an output, and a coil is no input.
    for target in ("shutter", "shutter/extend"):
        scene.add_scenario("bad", faults=[bt.io.stuck(target, False)])
        refused = scene.simulate_scenarios(["guard"], scenarios=["bad"], max_duration=1.0).errors["bad"]
        assert f"fault target `{target}` is not a sensor or an internal signal" in refused


# ------------------------------------------------------- the record of it
def test_the_cylinder_is_made_again_at_another_stroke(cm2: Path, asfs: Path, sy: Path, tmp_path: Path) -> None:
    scene = scene_()
    shutter(scene, cm2, asfs, sy)
    record = scene.part("shutter")["generator"]
    assert record["name"] == "cylinder" and record["args"]["stroke"] == 0.35
    assert record["args"]["carries"] == ["leaf"] and record["args"]["load_kg"] == 2.0
    # The project keeps the record, so a cell opened again still knows its
    # shutter is this cylinder — and can be rated without its packs.
    path = tmp_path / "cell.botrail"
    scene.save_project(path)
    again = bt.Scene.load_project(path)
    assert again.part("shutter")["generator"] == record
    assert [f.code for f in bt.pneumatics.check(again)] == ["stroke_over_standard"]
    # A standard stroke: the model number, the mass and the finding follow,
    # and what comes with the cylinder is counted once.
    bt.parts.rebuild(again, "shutter", stroke=0.3, time=1.2)
    by = rows(again)
    assert by["shutter"]["model"] == "CDM2L20-300Z1"
    assert by["shutter"]["attributes"]["mass_kg"] == pytest.approx(0.29 + 0.04 * 6)
    assert {name: by[name]["qty"] for name in by if name.startswith("shutter/")} == {
        "shutter/switches": 2, "shutter/switch_brackets": 2, "shutter/speed_controllers": 2, "shutter/valve": 1}
    assert bt.pneumatics.check(again) == []
    assert "leaf" in again.obstacle_names
    tl = cycle(again)
    assert tl.duration == pytest.approx(2.4, abs=0.011)
    # A change the series refuses leaves the cylinder as it was.
    with pytest.raises(ValueError, match=r"out of range 5\.\.1000"):
        bt.parts.rebuild(again, "shutter", stroke=1.5, time=6.0)
    assert rows(again)["shutter"]["model"] == "CDM2L20-300Z1"


def test_a_cylinder_in_a_line_keeps_its_axis_and_what_it_carries(cm2: Path, asfs: Path, sy: Path) -> None:
    cell = scene_()
    cell.add_box("slide", size=(0.1, 0.1, 0.02), position=(0.6, 0.0, 0.3))
    bt.parts.cylinder(cell, "push", (0.4, 0.0, 0.3), axis=(1.0, 0.0, 0.0), stroke=0.1, time=0.5, catalog=cm2,
                      carries=["slide"], load_kg=4.0, friction=0.2, speed_controller=asfs, valve=sy)
    line = bt.line.assemble([bt.line.Placed("b", cell, (5.0, 2.0), yaw=math.pi / 2)])
    args = line.part("b/push")["generator"]["args"]
    # The record is the call in the line's world: where the cylinder
    # stands, the way its rod runs, the name of what it carries.
    assert args["position"] == pytest.approx([5.0, 2.4, 0.3]) and args["axis"] == pytest.approx([0.0, 1.0, 0.0])
    assert args["carries"] == ["b/slide"]
    (c,) = bt.pneumatics.cylinders(line)
    assert (c.name, c.extended) == ("b/push", "b/push/extended") and c.horizontal()
    assert c.load_ratio(0.5)[0] == pytest.approx(0.2 * 4.0 * 9.80665 / 157.08, abs=1e-4)
    before = {name: line.obstacle_pose(name) for name in line.obstacle_names}
    bt.parts.rebuild(line, "b/push")
    for name, (position, _q) in before.items():
        assert line.obstacle_pose(name)[0] == pytest.approx(position, abs=1e-9), name
    assert rows(line)["b/push/valve"]["model"] == "SY3220-5LZ-C6"

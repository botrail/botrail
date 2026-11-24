"""`bt.casting` — measuring a die's meshes and sizing it against a machine.

The figures the arithmetic is held to are UBE Machinery's, published for a
converter-case test die on an 850 t machine (technical report, 2025):
8,500 kN over 936 cm² balances 91 MPa, a 3,340 g pour fills a 100 mm
sleeve to 25.4 %, and the gate ratio is 13.9 — which at the report's fast
shot speed of 3.0 m/s is 41.7 m/s through the gate.
"""

import math

import botrail as bt
import pytest

# UBE UB850iS2 with the report's 100 mm plunger tip. The sleeve's working
# length is not published: 0.685 m is what the report's own figures give
# (a 3,340 g pour at 25.4 % of a 100 mm bore, poured at 2,450 kg/m³), and
# it sits where its shot profile says the stroke ends (decelerating at 615 mm).
UB850 = {"clamp_kn": 8500.0, "tip_mm": 100.0, "sleeve_m": 0.685, "pour_kg": 8.0}
PUBLISHED = bt.casting.Shot(mass_kg=3.340, product_kg=1.960, projected_m2=0.0936, gate_mm2=565.0)
SET = bt.casting.Conditions(pressure_mpa=40.0, fast_mps=3.0, melt_c=660.0, slow_mps=0.3)


def _box_obj(path, size, at=(0.0, 0.0, 0.0)):
    """A closed box, wound outward."""
    sx, sy, sz = size
    corners = [(at[0] + x * sx, at[1] + y * sy, at[2] + z * sz) for z in (0, 1) for y in (0, 1) for x in (0, 1)]
    quads = [(1, 3, 4, 2), (5, 6, 8, 7), (1, 2, 6, 5), (3, 7, 8, 4), (1, 5, 7, 3), (2, 4, 8, 6)]
    lines = [f"v {x} {y} {z}" for x, y, z in corners] + ["f " + " ".join(map(str, q)) for q in quads]
    path.write_text("\n".join(lines) + "\n")
    return path


def test_a_box_measures_as_a_box(tmp_path):
    solid = bt.casting.measure(_box_obj(tmp_path / "box.obj", (0.30, 0.20, 0.10), at=(1.0, -2.0, 0.5)))
    assert solid.volume == pytest.approx(0.006, rel=1e-9)
    assert solid.size == pytest.approx((0.30, 0.20, 0.10))
    assert solid.projected == pytest.approx(0.06, rel=0.01)            # its shadow along Z
    assert solid.mass(2700.0) == pytest.approx(16.2)
    assert solid.triangles == 12
    side = bt.casting.measure(tmp_path / "box.obj", axis=(1.0, 0.0, 0.0))
    assert side.projected == pytest.approx(0.02, rel=0.01)             # and along X
    fine = bt.casting.measure(tmp_path / "box.obj", resolution=0.0001)
    assert fine.projected == pytest.approx(0.06, rel=0.002)


def test_a_shadow_is_not_the_sum_of_its_faces(tmp_path):
    # Two boxes, one over the other and half across: the shadow is the union.
    a = _box_obj(tmp_path / "a.obj", (0.2, 0.1, 0.05)).read_text()
    b = _box_obj(tmp_path / "b.obj", (0.2, 0.1, 0.05), at=(0.1, 0.0, 0.05)).read_text()
    shifted = "\n".join(
        "f " + " ".join(str(int(i) + 8) for i in line.split()[1:]) if line.startswith("f ") else line
        for line in b.splitlines()
    )
    (tmp_path / "two.obj").write_text(a + shifted + "\n")
    solid = bt.casting.measure(tmp_path / "two.obj")
    assert solid.volume == pytest.approx(0.002, rel=1e-9)
    assert solid.projected == pytest.approx(0.03, rel=0.01)            # 0.3 x 0.1, not 2 x 0.02


def test_a_mesh_that_is_not_a_solid_is_refused(tmp_path):
    (tmp_path / "open.obj").write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n")
    with pytest.raises(ValueError, match="closed mesh"):
        bt.casting.measure(tmp_path / "open.obj")
    (tmp_path / "empty.obj").write_text("v 0 0 0\n")
    with pytest.raises(ValueError, match="no faces"):
        bt.casting.measure(tmp_path / "empty.obj")


def test_the_published_die_on_the_published_machine():
    sizing = bt.casting.check(bt.casting.Machine(**UB850), PUBLISHED, SET)
    assert sizing.ok and not sizing.findings
    assert sizing.max_pressure_mpa == pytest.approx(91.0, abs=0.5)     # 型締力とバランスする最大許容鋳造圧力
    assert sizing.opening_kn == pytest.approx(3744.0)                  # 40 MPa on 936 cm²
    assert sizing.clamp_use == pytest.approx(0.44, abs=0.005)
    assert sizing.sleeve_fill == pytest.approx(0.254, abs=0.002)       # スリーブ充填率
    assert sizing.gate_ratio == pytest.approx(13.9, abs=0.02)          # ゲート比
    assert sizing.gate_mps == pytest.approx(41.7, abs=0.1)
    assert sizing.yield_ == pytest.approx(0.587, abs=0.001)
    text = sizing.summary()
    assert "90.8 MPa" in text and "25.3 % full" in text and "41.7 m/s" in text


def test_a_safety_factor_lowers_what_the_clamp_holds():
    machine = bt.casting.Machine(**UB850)
    assert bt.casting.check(machine, PUBLISHED, SET, safety=1.2).max_pressure_mpa == pytest.approx(90.81 / 1.2, abs=0.05)


def test_a_die_the_machine_cannot_hold_shut():
    hot = bt.casting.Conditions(pressure_mpa=95.0, fast_mps=3.0)
    sizing = bt.casting.check(bt.casting.Machine(**UB850), PUBLISHED, hot)
    assert not sizing.ok
    (finding,) = sizing.findings
    assert finding.code == "clamp_short" and finding.severity == "error"
    assert "8892 kN" in finding.message and "90.8 MPa" in finding.message
    # the same pressure is held with a margin on a 1,100 t machine
    bigger = bt.casting.Machine(clamp_kn=11000.0, tip_mm=100.0, sleeve_m=0.685)
    assert bt.casting.check(bigger, PUBLISHED, hot).ok
    # and 80 MPa is held by the 850 t machine as it stands, but not with a 1.2 margin
    firm = bt.casting.Conditions(pressure_mpa=80.0, fast_mps=3.0)
    assert bt.casting.check(bt.casting.Machine(**UB850), PUBLISHED, firm).ok
    assert [f.code for f in bt.casting.check(bt.casting.Machine(**UB850), PUBLISHED, firm, safety=1.2).findings] == [
        "clamp_short"]


def test_a_shot_the_ladle_cannot_carry():
    small = bt.casting.Machine(clamp_kn=8500.0, tip_mm=100.0, sleeve_m=0.685, pour_kg=2.8)   # the 375 t machine's ladle
    sizing = bt.casting.check(small, PUBLISHED, SET)
    assert [f.code for f in sizing.findings] == ["pour_over_ladle"]
    assert not sizing.ok and "2.8 kg" in sizing.findings[0].message


def test_rules_of_thumb_are_warnings_the_caller_moves():
    machine = bt.casting.Machine(**UB850)
    # a bigger tip: emptier sleeve, slower gate... on the same gate
    wide = bt.casting.Machine(clamp_kn=8500.0, tip_mm=130.0, sleeve_m=0.685, pour_kg=8.0)
    sizing = bt.casting.check(wide, PUBLISHED, SET)
    assert sizing.ok
    assert sizing.sleeve_fill == pytest.approx(0.150, abs=0.002)
    assert [f.code for f in sizing.findings] == ["sleeve_fill", "gate_speed"]
    assert all(f.severity == "warning" for f in sizing.findings)
    assert sizing.gate_mps == pytest.approx(3.0 * (130.0 / 100.0) ** 2 * 13.9, rel=0.01)
    # the published case sits under a 30–70 % window, which is the caller's to ask for
    strict = bt.casting.check(machine, PUBLISHED, SET, fill=(0.3, 0.7))
    assert [f.code for f in strict.findings] == ["sleeve_fill"] and strict.ok
    slow = bt.casting.check(machine, PUBLISHED, bt.casting.Conditions(pressure_mpa=40.0, fast_mps=1.6))
    assert [f.code for f in slow.findings] == ["gate_speed"]
    assert slow.gate_mps == pytest.approx(22.2, abs=0.1)


def test_tip_area():
    assert bt.casting.Machine(**UB850).tip_mm2 == pytest.approx(math.pi * 2500.0)


# ---------------------------------------------------------- the shot profile
# UBE's sheet for the same die (table 7): 0.3 m/s to 505 mm, 3.0 m/s from
# there, 1.0 m/s from 615 mm — on a 685 mm sleeve with a 33 mm biscuit the
# tip stops at 652 mm.
SHEET = bt.casting.Conditions(pressure_mpa=40.0, fast_mps=3.0, slow_mps=0.3, fast_at_m=0.505,
                              decel_mps=1.0, decel_at_m=0.615)


def test_the_shot_is_its_phases_by_stroke():
    slow, fast, decel = SHEET.profile(0.652)
    assert slow == ("slow", 0.505, pytest.approx(0.505 / 0.3))
    assert fast == ("fast", 0.615, pytest.approx(0.110 / 3.0))
    assert decel == ("decelerating", 0.652, pytest.approx(0.037 / 1.0))
    # Without a deceleration the fast phase runs onto the biscuit.
    plain = bt.casting.Conditions(pressure_mpa=40.0, fast_mps=3.0, slow_mps=0.3, fast_at_m=0.505)
    assert plain.profile(0.652) == [("slow", 0.505, pytest.approx(0.505 / 0.3)),
                                    ("fast", 0.652, pytest.approx(0.147 / 3.0))]


def test_a_profile_that_does_not_fit_the_stroke_is_refused_by_phase():
    with pytest.raises(ValueError, match="the fast phase runs from 505 to 615 mm .* stops on the biscuit at 600 mm"):
        SHEET.profile(0.600)
    with pytest.raises(ValueError, match="the decelerating phase runs from 615 to 615 mm"):
        SHEET.profile(0.615)
    with pytest.raises(ValueError, match="the slow phase runs from 0 to 505 mm .* stops on the biscuit at 400 mm"):
        SHEET.profile(0.400)
    with pytest.raises(ValueError, match="needs slow_mps and fast_at_m"):
        SET.profile(0.652)
    stopped = bt.casting.Conditions(pressure_mpa=40.0, fast_mps=0.0, slow_mps=0.3, fast_at_m=0.505)
    with pytest.raises(ValueError, match="the fast speed must be positive"):
        stopped.profile(0.652)


# ---- a casting's heat -------------------------------------------------
def _plate(tmp_path):
    """A 300 x 200 x 3 mm plate: thin, as a casting's wall is."""
    return bt.casting.measure(_box_obj(tmp_path / "plate.obj", (0.30, 0.20, 0.003)))


def test_a_solid_is_measured_with_its_skin(tmp_path):
    box = bt.casting.measure(_box_obj(tmp_path / "box.obj", (0.30, 0.20, 0.10)))
    assert box.surface == pytest.approx(2 * (0.06 + 0.03 + 0.02), rel=1e-9)
    plate = _plate(tmp_path)
    assert plate.surface == pytest.approx(2 * 0.06 + 2 * 0.003 * (0.30 + 0.20), rel=1e-9)


def test_a_thin_casting_cools_by_its_skin_and_its_mass(tmp_path):
    """One lump: its heat (density x specific heat x volume) over what its
    skin gives up a degree — minutes in the air, seconds under water."""
    plate, cooling = _plate(tmp_path), bt.casting.Cooling()
    per_degree = 2700.0 * 963.0 * plate.volume                          # J/K
    assert cooling.time_constant(plate, "air") == pytest.approx(per_degree / (12.0 * plate.surface))
    assert cooling.time_constant(plate, "water") == pytest.approx(per_degree / (2500.0 * plate.surface))
    assert 250.0 < cooling.time_constant(plate, "air") < 400.0 and cooling.time_constant(plate, "water") < 2.0
    # Twice as thick holds its heat twice as long (less its edges' share); a shop that blows air on it halves it.
    thick = bt.casting.measure(_box_obj(tmp_path / "thick.obj", (0.30, 0.20, 0.006)))
    ratio = cooling.time_constant(thick, "air") / cooling.time_constant(plate, "air")
    assert ratio == pytest.approx(2.0 * plate.surface / thick.surface) and 1.9 < ratio < 2.0
    blown = bt.casting.Cooling(air=24.0)
    assert blown.time_constant(plate, "air") == pytest.approx(cooling.time_constant(plate, "air") / 2)
    with pytest.raises(ValueError, match='cools in "air" or "water", not \'oil\''):
        cooling.time_constant(plate, "oil")


def test_a_casting_is_as_hot_as_where_it_has_been(tmp_path):
    plate, cooling = _plate(tmp_path), bt.casting.Cooling()
    air, water = cooling.time_constant(plate, "air"), cooling.time_constant(plate, "water")
    heat = bt.casting.cool(plate, 350.0, [(10.0, "die"), (14.0, "air"), (20.0, "water"), (23.0, "air")])
    # On the die it is what the die lets go; before its story begins, the same.
    assert heat.since == 10.0 and [heat.at(t) for t in (0.0, 10.0, 14.0)] == [350.0, 350.0, 350.0]
    # In the air, toward the air; under water, toward the water — each from where the last left it.
    in_air = 25.0 + 325.0 * math.exp(-6.0 / air)
    assert heat.at(20.0) == pytest.approx(in_air)
    dipped = 35.0 + (in_air - 35.0) * math.exp(-3.0 / water)
    assert heat.at(23.0) == pytest.approx(dipped) and 50.0 < dipped < 120.0
    assert heat.at(23.0 + air) == pytest.approx(25.0 + (dipped - 25.0) / math.e)
    # When it is down to a level: in the dip for the hot ones, minutes later in the air for the last.
    assert 20.0 < heat.when(300.0) < heat.when(200.0) < 23.0
    cool_enough = heat.when(60.0)
    assert cool_enough > 23.0 and heat.at(cool_enough) == pytest.approx(60.0)
    assert heat.when(400.0) == heat.since and heat.when(25.0) is None
    # The same temperature told from part way: what it is then, and on as before.
    later = heat.after(21.0)
    assert later.since == 21.0 and later.at(5.0) == later.at(21.0) == pytest.approx(heat.at(21.0))
    assert [later.at(t) for t in (22.0, 23.0, 100.0)] == pytest.approx([heat.at(t) for t in (22.0, 23.0, 100.0)])
    assert later.when(60.0) == pytest.approx(cool_enough) and heat.after(3.0) is heat
    # Never dipped, it is hot for minutes.
    dry = bt.casting.cool(plate, 350.0, [(14.0, "air")])
    assert dry.when(60.0) - 14.0 == pytest.approx(air * math.log(325.0 / 35.0))
    with pytest.raises(ValueError, match="the media's times must rise"):
        bt.casting.cool(plate, 350.0, [(14.0, "air"), (14.0, "water")])
    with pytest.raises(ValueError, match='on the "die", in "air" or in "water", not \'sand\''):
        bt.casting.cool(plate, 350.0, [(14.0, "sand")])


def test_a_casting_is_drawn_in_the_band_it_is_in(tmp_path):
    """On a baked cycle the casting is its own shape in the colour of its
    temperature's band, band after band, and as it is once it can be
    held — with the key the colours are read against."""
    plate = _plate(tmp_path)
    scene = bt.Scene()
    scene.add_mesh("casting", str(tmp_path / "plate.obj"), (0.0, 0.0, 0.5))
    scene.sequence("idle").step("wait", transition=bt.seq.elapsed(900.0))
    tl = scene.simulate_sequences(["idle"], max_duration=1000.0)
    heat = bt.casting.cool(plate, 350.0, [(10.0, "die"), (14.0, "air"), (20.0, "water"), (23.0, "air")])
    shown = bt.casting.show_temperature(scene, tl, "casting", heat)
    stages = [name for name in scene.obstacle_names if name.startswith("casting_cut/")]
    scale = bt.casting.HEAT_SCALE
    for t in (5.0, 12.0, 19.0, 22.9, 24.0, 100.0, heat.when(60.0) + 1.0, 890.0):
        drawn = [name for name in stages if shown.object_visible(name, t)]
        assert len(drawn) == 1, (t, drawn)
        want = bt.casting.heat_band(heat.at(t), scale) if t >= heat.since else None
        got = scene.obstacle_color(drawn[0])
        assert (got is None) == (want is None) and (want is None or got == pytest.approx(want, abs=1e-4)), (t, heat.at(t))
    # As it is before it is cast and once it can be held; the hottest band on the die.
    assert bt.casting.heat_band(350.0) == scale[0][1] and bt.casting.heat_band(59.9) is None
    assert [level for level, _ in scale] == sorted((level for level, _ in scale), reverse=True)
    # One object out of a feeder is one casting after another: each from its own first time.
    again = bt.casting.cool(plate, 350.0, [(400.0, "die"), (404.0, "air")])
    scene2 = bt.Scene()
    scene2.add_mesh("casting", str(tmp_path / "plate.obj"), (0.0, 0.0, 0.5))
    scene2.sequence("idle").step("wait", transition=bt.seq.elapsed(900.0))
    tl2 = scene2.simulate_sequences(["idle"], max_duration=1000.0)
    both = bt.casting.show_temperature(scene2, tl2, "casting", [again, heat])
    stages2 = [name for name in scene2.obstacle_names if name.startswith("casting_cut/")]
    hot = [name for name in stages2 if scene2.obstacle_color(name) == pytest.approx(scale[0][1], abs=1e-4)]
    assert len(hot) == 2 and both.object_visible(hot[0], 12.0) and both.object_visible(hot[1], 402.0)
    assert not both.object_visible(hot[0], 402.0)
    with pytest.raises(ValueError, match="hottest first"):
        bt.casting.show_temperature(scene, tl, "casting", heat, scale=tuple(reversed(scale)))

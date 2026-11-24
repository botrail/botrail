"""The converter case of the die casting examples — the baked meshes under
`examples/assets/converter_case/`, measured against the drawing
(`examples/casting/_converter_case.py`) and against the figures the
drawing was made to: UBE Machinery's published test die (1,960 g as cast,
3,340 g poured, 936 cm² projected, gate ratio 13.9).

The meshes are baked by `scripts/bake_converter_case.py`, which needs a
boolean kernel; these tests read the files with `bt.casting.measure` and
need none. The last one re-bakes and compares, where the kernel is there.
"""

import importlib.util
import math
import sys
from collections import Counter
from pathlib import Path

import botrail as bt
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "examples" / "casting"))

import _converter_case as case

NAMES = ["design", "op10", "as_cast", "trimmed", "shot", "returns", "die_fixed", "die_moving", "trim_nest"]
MM = 1e-3


@pytest.fixture(scope="module")
def solids():
    return {name: bt.casting.measure(case.asset(name)) for name in NAMES}


def _mesh(name):
    vertices, triangles = [], []
    for line in case.asset(name).read_text().splitlines():
        if line.startswith("v "):
            vertices.append(tuple(float(w) for w in line.split()[1:4]))
        elif line.startswith("f "):
            triangles.append(tuple(int(w) - 1 for w in line.split()[1:4]))
    return vertices, triangles


@pytest.mark.parametrize("name", NAMES)
def test_every_mesh_is_closed(name):
    # each edge is walked once each way: a surface with no rim and no flap
    _, triangles = _mesh(name)
    edges = Counter()
    for a, b, c in triangles:
        edges.update([(a, b), (b, c), (c, a)])
    assert max(edges.values()) == 1, "an edge is walked twice the same way"
    assert all((b, a) in edges for a, b in edges), "an edge has no partner"


def test_the_casting_weighs_what_was_published(solids):
    pub = case.PUBLISHED
    assert solids["as_cast"].mass(case.DENSITY) == pytest.approx(pub["product_kg"], rel=0.03)
    assert solids["shot"].mass(case.DENSITY) == pytest.approx(pub["shot_kg"], rel=0.03)
    assert solids["shot"].projected * 1e4 == pytest.approx(pub["projected_cm2"], rel=0.03)
    assert case.sleeve_area_mm2() / case.gate_area_mm2() == pytest.approx(pub["gate_ratio"], rel=0.01)
    # and to what this drawing gives, tightly: a change to the drawing shows here
    assert solids["as_cast"].mass(case.DENSITY) == pytest.approx(1.964, abs=0.002)
    assert solids["shot"].mass(case.DENSITY) == pytest.approx(3.348, abs=0.002)
    assert solids["shot"].projected * 1e4 == pytest.approx(931.5, abs=0.5)


def test_the_finished_part_is_the_drawing(solids):
    design = solids["design"]
    assert design.size == pytest.approx(tuple(v * MM for v in case.PUBLISHED["size_mm"]), abs=1e-6)
    lo, hi = design.bounds
    assert hi[2] == pytest.approx(0.0, abs=1e-9)                       # the sealing face is the frame's XY plane
    assert lo[2] == pytest.approx(-case.DEPTH * MM, abs=1e-9)
    # what machining takes off: the allowance, and the holes
    chips = (solids["as_cast"].volume - design.volume) * case.DENSITY
    assert 0.040 < chips < 0.080
    cast_lo, cast_hi = solids["as_cast"].bounds
    assert cast_hi[2] == pytest.approx(case.FACE_ALLOWANCE * MM, abs=1e-9)
    assert cast_lo[2] == pytest.approx(-(case.DEPTH + case.SEAT_ALLOWANCE) * MM, abs=1e-9)


def test_the_first_operation_leaves_the_far_side_as_cast(solids):
    first, cast, design = (solids[k] for k in ("op10", "as_cast", "design"))
    # The opening's side is the drawing's: the sealing face on the frame's plane ...
    assert first.bounds[1][2] == pytest.approx(0.0, abs=1e-9)
    # ... and the mounting pads and ports still carry their allowance.
    assert first.bounds[0][2] == pytest.approx(-(case.DEPTH + case.SEAT_ALLOWANCE) * MM, abs=1e-9)
    # What it takes: the flange's allowance, the bolt and dowel holes, the board bosses.
    ring = 148.4e-4 * case.FACE_ALLOWANCE * MM
    drilled = (len(case.bolts()) * math.pi * (case.BOLT["pilot"] / 2) ** 2 * case.BOLT["depth"]
               + len(case.dowels()) * math.pi * (case.DOWEL["diameter"] / 2) ** 2 * case.DOWEL["depth"]
               + len(case.pcb_bosses()) * math.pi * (case.PCB["pilot"] / 2) ** 2 * case.PCB["depth"]) * 1e-9
    assert cast.volume - first.volume == pytest.approx(ring + drilled, rel=0.03)
    # The second operation's share is the rest.
    assert design.volume < first.volume < cast.volume
    assert (first.volume - design.volume) * 1e6 == pytest.approx(4.90, abs=0.05)


def test_trimming_splits_the_shot(solids):
    shot, trimmed, returns = (solids[k].volume for k in ("shot", "trimmed", "returns"))
    assert trimmed + returns == pytest.approx(shot, rel=1e-4)
    assert trimmed > solids["as_cast"].volume                          # the stubs
    assert (trimmed - solids["as_cast"].volume) * 1e9 < 1000.0         # ... which are under a cubic centimetre
    assert trimmed / shot == pytest.approx(0.587, abs=0.005)           # yield (59 % published)
    lo, hi = solids["trimmed"].bounds
    assert hi[1] == pytest.approx((case.WIDTH / 2 + case.STUB) * MM, abs=1e-9)
    # the sleeve's axis is where the machine has it: 250 mm under the die centre
    lo, hi = solids["returns"].bounds
    assert lo[1] == pytest.approx((case.SHOT_Y - case.SLEEVE_D / 2) * MM, abs=1e-6)


def test_the_die_closes_on_the_shot(solids):
    zp = case.parting_z() * MM
    fixed, moving = solids["die_fixed"], solids["die_moving"]
    assert fixed.bounds[1][2] == pytest.approx(zp, abs=1e-9)           # both halves meet in the parting plane
    assert fixed.bounds[0][2] == pytest.approx(zp - case.DIE_FIXED_T * MM, abs=1e-9)
    assert moving.bounds[1][2] == pytest.approx(zp + case.DIE_MOVING_T * MM, abs=1e-9)
    assert moving.bounds[0][2] == pytest.approx((-case.body_depth() + case.FLOOR) * MM, abs=1e-9)   # the core's tip
    block = (case.DIE_X[1] - case.DIE_X[0]) * (case.DIE_Y[1] - case.DIE_Y[0]) * MM * MM
    assert fixed.projected == pytest.approx(block - case.sleeve_area_mm2() * MM * MM, rel=1e-3)   # less the sleeve's bore
    # steel + metal + the open sleeve fill the two blocks
    sleeve = case.sleeve_area_mm2() * (case.DIE_FIXED_T - case.BISCUIT_T) * 1e-9
    whole = block * (case.DIE_FIXED_T + case.DIE_MOVING_T) * MM
    assert fixed.volume + moving.volume + solids["shot"].volume + sleeve == pytest.approx(whole, rel=1e-4)
    # the die fits between the tie bars of the machine it is drawn for (UB850iS2: 931 x 931 mm)
    assert max(fixed.size[0], fixed.size[1]) < 0.931


def test_the_trim_nest_seats_the_casting(solids):
    nest = solids["trim_nest"]
    assert nest.bounds[1][2] == pytest.approx(-case.FLANGE_T * MM, abs=1e-9)   # the flange sits on its top face
    assert nest.bounds[0][2] < solids["trimmed"].bounds[0][2]                  # the body hangs clear of its floor
    # everything the press cuts off overhangs the nest
    assert nest.size[0] < (case.LENGTH + 4.0) * MM and nest.size[1] < (case.WIDTH + 4.0) * MM


def test_the_shot_sizes_onto_the_machine():
    shot = bt.casting.Shot.from_meshes(case.asset("shot"), case.asset("as_cast"), gate_mm2=case.gate_area_mm2(),
                                       density=case.DENSITY)
    machine = bt.casting.Machine(clamp_kn=8500.0, tip_mm=case.SLEEVE_D, sleeve_m=0.685, pour_kg=8.0)
    sizing = bt.casting.check(machine, shot, bt.casting.Conditions(pressure_mpa=40.0, fast_mps=3.0))
    assert sizing.ok and not sizing.findings
    pub = case.PUBLISHED
    assert sizing.max_pressure_mpa == pytest.approx(pub["max_pressure_mpa"], rel=0.01)
    assert sizing.sleeve_fill == pytest.approx(pub["sleeve_fill"], abs=0.003)
    assert sizing.gate_mps == pytest.approx(41.7, abs=0.1)


def test_the_bake_is_what_is_committed():
    if importlib.util.find_spec("manifold3d") is None or importlib.util.find_spec("numpy") is None:
        pytest.skip("the boolean kernel (manifold3d) is a tool's dependency; run scripts/bake_converter_case.py --check")
    sys.path.insert(0, str(ROOT / "scripts"))
    import bake_converter_case as bake

    solids = bake.build()
    assert bake.consistency(solids) == []
    for name, solid in solids.items():
        assert bake.obj_text(name, solid) == case.asset(name).read_text(), f"{name}.obj is stale — re-bake"

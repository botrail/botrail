"""The converter case as drawn — the one place its dimensions live.

The part of the die casting examples: an EV DC-DC converter case, a
water-cooled electronics housing with cooling fins under its floor and a
sealing flange round its opening. Its size class is the one UBE Machinery's
technical report casts on an 850 t machine — W320 x H200 x D100 mm, walls
of 3.0–3.5 mm, 1,960 g as cast and 3,340 g poured, 936 cm² projected with
its gating, a gate ratio of 13.9 on a 100 mm sleeve (`PUBLISHED`). The
*shape* is this project's own; only those figures are taken from the
report, and they are what the baked meshes are measured against.

Everything a tool or a die is made from comes out of this one drawing:

    design    the finished part — faced, drilled, tapped (what NC cutting
              is compared with)
    op10      the part as its first operation leaves it: the opening's side
              machined, the mounting pads and ports still as cast (what the
              first machine's part is compared with)
    as_cast   the part as the die leaves it: machining allowance on the
              faces, no holes
    trimmed   as_cast with the stubs the trim press leaves at the gates
              (what the deburring robot takes off)
    shot      trimmed plus biscuit, runner, gates, overflows and chill
              vents — what the machine ejects
    returns   shot minus trimmed: what the trim press cuts off and the
              furnace gets back
    die_fixed / die_moving
              the die halves: a block each, the shot subtracted
    trim_nest the trim press's lower die, the casting's seat

`scripts/bake_converter_case.py` builds those solids (it needs
`trimesh`'s boolean kernel, `manifold3d`) and writes them as closed meshes
under `examples/assets/converter_case/`; the examples only read the baked
files, and measure what they verify (volume, projected area) off them
rather than keeping a second copy of the numbers.

Frame — the part's, and every mesh's: origin at the centre of the finished
sealing face, +Z out of the opening (the moving die's side, the way the
die opens), +X along the long side, -Y toward the shot sleeve (down, in
the machine). Lengths here are millimetres, the drawing's unit; the baked
meshes are metres.
"""

from __future__ import annotations

import math
from pathlib import Path

ASSETS = Path(__file__).resolve().parents[1] / "assets" / "converter_case"

# --- what the report publishes (UBE Machinery technical report, 2025) -------
# https://www.ubemachinery.co.jp/company/rd/pdf/diecast/202507-2_21.pdf
PUBLISHED = {
    "size_mm": (320.0, 200.0, 100.0),
    "wall_mm": (3.0, 3.5),
    "product_kg": 1.960,          # 製品重量
    "shot_kg": 3.340,             # 鋳込重量
    "projected_cm2": 936.0,       # 全投影面積
    "gate_ratio": 13.9,           # sleeve bore area / gate area
    "sleeve_mm": 100.0,
    "sleeve_fill": 0.254,         # 射出開始時のスリーブ充填率
    "max_pressure_mpa": 91.0,     # 型締力 850 t とバランスする最大許容鋳造圧力 (安全率 1.0)
    "cycle_s": 43.1,
}

#: ADC12 (JIS H 5302), solid, kg/m³ — what a mesh's volume is weighed with.
DENSITY = 2700.0

# --- the finished part ------------------------------------------------------
LENGTH, WIDTH, DEPTH = PUBLISHED["size_mm"]     # overall, along X, Y, Z
FLANGE_W = 12.0        # sealing flange: how far it stands out of the wall line
FLANGE_T = 8.0
FLANGE_R = 14.0        # its outer corner radius
BODY_R = 8.0           # the body's outer corner radius, at the flange
WALL = 3.3
FLOOR = 3.5
DRAFT_DEG = 1.5        # every wall the die pulls off
FIN_H = 12.0           # fins under the floor: the body is DEPTH - FIN_H deep

BOLT_INSET = 6.5       # bolt axis in from the flange's outer edge
BOSS_R = 6.2           # the boss under the flange at each bolt and dowel
BOSS_H = 10.0          # how far it hangs below the flange

#: M6 x 12 tapped holes in the sealing face: pilot diameter, pilot depth.
BOLT = {"thread": "M6", "pilot": 5.0, "depth": 14.0}
#: Two 6 H7 dowel holes on the flange's centre line.
DOWEL = {"diameter": 6.0, "depth": 8.0}
#: Board bosses standing on the floor, tapped M4.
PCB = {"radius": 4.5, "height": 20.0, "thread": "M4", "pilot": 3.3, "depth": 10.0}
#: Mounting pads under the floor (flush with the fin tips), tapped M8.
PAD = {"radius": 9.0, "thread": "M8", "pilot": 6.8, "depth": 10.0}
#: Port bosses under the floor (breather, cable gland), tapped M12 x 1.5 through.
PORT = {"radius": 10.0, "thread": "M12x1.5", "pilot": 10.5}

FIN = {"count": 16, "pitch": 10.0, "length": 224.0, "root": 3.4, "tip": 2.6}
#: Two ribs across the floor, wall to wall, between the board bosses.
RIB = {"at_x": (-50.0, 50.0), "height": 20.0, "root": 3.0, "tip": 2.4}

# --- machining allowance: what the casting carries over the drawing ---------
FACE_ALLOWANCE = 0.8   # the sealing face
SEAT_ALLOWANCE = 0.5   # board boss tops, pad and port faces

# --- gating -----------------------------------------------------------------
SLEEVE_D = PUBLISHED["sleeve_mm"]
SHOT_Y = -250.0        # the sleeve's axis below the die centre (UB850iS2 shot position -250)
BISCUIT_T = 33.0
RUNNER_H = 20.0        # runner depth below the parting plane
MAIN_RUNNER_W = 40.0
GATE_RUNNER_W = 18.0   # the cross runner feeding the gate, along Y
GATE_W, GATE_T, GATE_LAND = 282.5, 2.0, 6.0     # 565 mm²: the bore's 7,854 mm² / 13.9
OVERFLOW = {"size": (30.0, 22.0, 12.0), "gate": (20.0, 1.0, 5.0)}
OVERFLOW_TOP_X = (-120.0, -72.0, -24.0, 24.0, 72.0, 120.0)   # on the +Y edge
OVERFLOW_SIDE_Y = (-40.0, 40.0)                              # on each X edge
CHILL_VENT = {"size": (40.0, 50.0, 1.5), "at_x": (-72.0, 72.0)}
STUB = 0.6             # what the trim press leaves standing at a gate

# --- tooling ----------------------------------------------------------------
# The die: 640 x 640 mm (the machine's die-mounting drawing asks for 620 x 620 at
# least, and has 931 mm between its tie bars), centred on the machine with the
# sleeve 250 mm below. The fixed half is 290 mm thick, which with the machine's
# plunger (750 mm of stroke, 355 of it past the platen face) makes the sleeve
# 685 mm long from the tip at rest to the parting plane — where the published
# 25.4 % fill puts it.
DIE_X = (-320.0, 320.0)
DIE_Y = (-370.0, 270.0)
DIE_FIXED_T = 290.0    # behind the parting plane, toward the fixed platen
DIE_MOVING_T = 250.0   # the moving half's block (the core stands out of it)
NEST_CLEARANCE = 1.0   # the trim nest round the casting's body
NEST_H = 122.0         # the nest's block, below the flange


def parting_z() -> float:
    """The parting plane: the sealing face as cast."""
    return FACE_ALLOWANCE


def body_depth() -> float:
    """The box without its fins: sealing face to the floor's underside."""
    return DEPTH - FIN_H


def draft(height: float) -> float:
    """How far a drafted wall leans in over `height`."""
    return height * math.tan(math.radians(DRAFT_DEG))


def bolts() -> list[tuple[float, float]]:
    """The 14 bolt axes in the sealing face: four on the corner arcs, three
    more along each long side, two more along each short one."""
    x, y = LENGTH / 2 - BOLT_INSET, WIDTH / 2 - BOLT_INSET
    corner = (FLANGE_R - BOLT_INSET) / math.sqrt(2.0)
    cx, cy = LENGTH / 2 - FLANGE_R + corner, WIDTH / 2 - FLANGE_R + corner
    out = [(sx * cx, sy * cy) for sx in (-1, 1) for sy in (-1, 1)]
    out += [(px, sy * y) for px in (-77.0, 0.0, 77.0) for sy in (-1, 1)]
    out += [(sx * x, py) for sx in (-1, 1) for py in (-31.3, 31.3)]
    return out


def dowels() -> list[tuple[float, float]]:
    y = WIDTH / 2 - BOLT_INSET
    return [(-115.5, -y), (115.5, y)]


def pcb_bosses() -> list[tuple[float, float]]:
    return [(px, py) for px in (-100.0, 0.0, 100.0) for py in (-55.0, 55.0)]


def pads() -> list[tuple[float, float]]:
    return [(sx * 130.0, sy * 68.0) for sx in (-1, 1) for sy in (-1, 1)]


def ports() -> list[tuple[float, float]]:
    return [(-133.0, 0.0), (133.0, 0.0)]


def fin_rows() -> list[float]:
    """Y of each fin's centre plane."""
    n, pitch = FIN["count"], FIN["pitch"]
    return [(i - (n - 1) / 2) * pitch for i in range(n)]


def pcb_top() -> float:
    """Z of a board boss's finished top."""
    return -body_depth() + FLOOR + PCB["height"]


def gate_area_mm2() -> float:
    return GATE_W * GATE_T


def sleeve_area_mm2() -> float:
    return math.pi * SLEEVE_D ** 2 / 4.0


def asset(name: str) -> Path:
    """A baked mesh by name (`design`, `op10`, `as_cast`, `trimmed`,
    `shot`, `returns`, `die_fixed`, `die_moving`, `trim_nest`)."""
    return ASSETS / f"{name}.obj"

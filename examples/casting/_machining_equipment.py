"""What the machining cell of the die casting examples stands its part in:
the double hand, the turn-over unit, the two fixtures and the washer's
nest — designs of this example, drawn round the converter case
(`_converter_case.py`), with the one bought-in article among them, the
hand's two grippers, at its maker's figures.

Lengths are metres here. A casting's own frame is the drawing's: origin on
the middle of the finished sealing face, +Z out of the opening, +X along
the long side.
"""

from __future__ import annotations

import math

import botrail as bt

import _converter_case as case
from _diecast_equipment import DARK, STEEL, YELLOW, _box, _qmul, _qturn

MM = 1e-3
Quat = tuple[float, float, float, float]
TURNED_OVER: Quat = (1.0, 0.0, 0.0, 0.0)          # about the casting's long axis: the opening down

# --- the casting, as the fixtures and the hand meet it -----------------------
BODY_W = (case.WIDTH - 2 * case.FLANGE_W) * MM    # across the long walls, at the sealing face
LOW = (case.DEPTH + case.SEAT_ALLOWANCE) * MM     # the pad faces, as cast, below the sealing face
FLOOR_UNDER = case.body_depth() * MM              # the floor's underside below the sealing face


def wall_half(depth: float) -> float:
    """Half the width across the long walls, `depth` below the sealing
    face: they lean in by the die's draft."""
    return BODY_W / 2 - case.draft(depth / MM) * MM


def end_half(depth: float) -> float:
    """Half the length across the short walls, `depth` below the sealing face."""
    return (case.LENGTH - 2 * case.FLANGE_W) * MM / 2 - case.draft(depth / MM) * MM


# --- the double hand ---------------------------------------------------------
#: SMC MHL2-32D, a wide-opening parallel air gripper (catalogue 6-3,
#: p. 499 and 507): 70 mm of stroke between 150 and 220 mm over its finger
#: blocks, 228 N of effective gripping force a finger at 0.5 MPa (80 mm
#: out), 2,905 g. Body 110 along the jaws, 82 across, 68 high; the finger
#: blocks 24 x 70 and 32 below it.
GRIPPER = {"manufacturer": "SMC", "model": "MHL2-32D", "stroke": 0.070, "closed": 0.150, "open": 0.220,
           "force_n": 228.0, "mass_kg": 2.905, "body": (0.110, 0.082, 0.068), "block": (0.024, 0.070, 0.032)}
ADAPTER = 0.020           # the plate on the arm's flange
HUB = (0.020, 0.110, 0.215)  # the plate the two grippers are bolted to, back to back: thick, across, along the axis
HUB_AT = 0.180            # the grippers' middle, out from the flange face: a held casting ends in front of the flange
PLATE = 0.010             # a jaw's plate under its finger block
PRONG = 0.065             # a prong, below the plate
PAD = 0.038               # the pad at a prong's end, and how far it stands in from the prong
PAD_IN = 0.0158
PAD_FACE = 0.019          # a pad's face, out from the middle of its finger block
PRONG_T = 0.012
PRONG_AT = 0.0385         # the two prongs of a jaw, either side of the gripper's middle
PRONG_W = 0.030
OVER = 0.015              # the jaw plates stand this far over what the hand comes down on
#: Each jaw's way out from closed: holding the casting by the walls under
#: its flange (the opening up), by the walls above it (turned over), open.
_CLOSED = GRIPPER["closed"] / 2 - GRIPPER["block"][0] / 2 + PAD_FACE   # a pad's face from the middle, closed
GRIP_UP = wall_half(0.030) - _CLOSED
GRIP_DOWN = wall_half(0.070) - _CLOSED
OPEN = GRIPPER["stroke"] / 2
_PLATE_FACE = HUB[0] / 2 + GRIPPER["body"][2] + GRIPPER["block"][2] + PLATE    # a jaw plate's face, from the hand's axis
#: Where a held casting's own frame is from the hand's axis: gripped from
#: its opening's side, and from its fins' side.
REACH_UP = _PLATE_FACE + OVER + case.FACE_ALLOWANCE * MM
REACH_DOWN = _PLATE_FACE + OVER + LOW
JAWS = ("a_jaw_l", "a_jaw_r", "b_jaw_l", "b_jaw_r")


def double_hand() -> bt.Robot:
    """Two grippers back to back on one flange, half a turn of the last
    axis apart: one takes the machined part out, the other puts the next
    one in, and the machine waits for one visit instead of two.

    `mount` bolts to the flange (+Z out of it, the hand's axis). Gripper
    `a` points along the hand's +X, `b` along -X; the jaws of each close
    along Y, two prongs a jaw, a pad at the end of each prong that goes
    under the casting's flange and onto its long wall. The joints `a_grip`
    and `b_grip` are each jaw's way out from closed (0 to `OPEN`; the
    second jaw mirrors the first).

    Four frames say where a held casting is — its own frame, so a target
    is the casting's pose: `a_up` / `b_up` with the hand come down on its
    opening (the jaw plates `OVER` above the sealing face as cast),
    `a_down` / `b_down` with the hand come down on its fins (`OVER` above
    the pad faces as cast). `axis` is the hand's own frame, on the middle
    of the hub and turned as `a_up` is: turn it about its x — the hand's
    axis — and the grippers go round (`hub_pose`)."""
    bw, bd, bh = GRIPPER["body"]
    kw, kd, kh = GRIPPER["block"]
    half = HUB[0] / 2
    rest = GRIPPER["closed"] / 2 - kw / 2            # a finger block's middle, closed
    out = [f"""<?xml version="1.0"?>
<robot name="double_hand">
  <link name="mount">{_box((0.10, 0.10, ADAPTER), (0.0, 0.0, ADAPTER / 2), DARK, "adapter")}</link>
  <link name="hub">{_box(HUB, (0.0, 0.0, ADAPTER + HUB[2] / 2 - HUB_AT), DARK, "hub")}</link>
  <joint name="hub_fixed" type="fixed"><parent link="mount"/><child link="hub"/>
    <origin xyz="0 0 {HUB_AT:.6f}"/></joint>"""]
    for tag, side in (("a", 1.0), ("b", -1.0)):
        body_at = side * (half + bh / 2)
        block_at = side * (half + bh + kh / 2)
        plate_at = side * (half + bh + kh + PLATE / 2)
        prong_at = side * (half + bh + kh + PLATE + PRONG / 2)
        pad_at = side * (half + bh + kh + PLATE + PRONG - PAD / 2)
        out.append(f"""
  <link name="{tag}_body">{_box((bh, bw, bd), (0.0, 0.0, 0.0), STEEL, "gripper")}</link>
  <joint name="{tag}_body_fixed" type="fixed"><parent link="hub"/><child link="{tag}_body"/>
    <origin xyz="{body_at:.6f} 0 0"/></joint>""")
        for jaw, way in (("l", 1.0), ("r", -1.0)):
            # In the jaw's own frame: the finger block's middle at the origin, +Y outward.
            bar = PAD_FACE + PAD_IN                  # a prong's inner face, out from the block's middle
            pieces = [_box((kh, kw, kd), (0.0, 0.0, 0.0), STEEL, "block"),
                      _box((PLATE, kw / 2 + bar + PRONG_T, 0.110),
                           (plate_at - block_at, way * (bar + PRONG_T - kw / 2) / 2, 0.0), DARK, "jaw")]
            for z in (-PRONG_AT, PRONG_AT):
                pieces.append(_box((PRONG, PRONG_T, PRONG_W),
                                   (prong_at - block_at, way * (bar + PRONG_T / 2), z), DARK, "prong"))
                pieces.append(_box((PAD, PAD_IN, PRONG_W),
                                   (pad_at - block_at, way * (PAD_FACE + PAD_IN / 2), z), YELLOW, "pad"))
            mimic = "" if jaw == "l" else f'<mimic joint="{tag}_grip"/>'
            name = f"{tag}_grip" if jaw == "l" else f"{tag}_grip_r"
            out.append(f"""
  <link name="{tag}_jaw_{jaw}">{"".join(pieces)}</link>
  <joint name="{name}" type="prismatic"><parent link="{tag}_body"/><child link="{tag}_jaw_{jaw}"/>
    <origin xyz="{block_at - body_at:.6f} {way * rest:.6f} 0"/><axis xyz="0 {way:.0f} 0"/>
    <limit lower="0" upper="{OPEN:.6f}" effort="500" velocity="0.2"/>{mimic}</joint>""")
        # The casting's frame when held: x along the hand's axis, z toward the
        # gripper (opening up) or away from it (turned over).
        toward = "0 -1.570796 0" if side > 0 else "0 -1.570796 3.141593"
        away = "0 -1.570796 3.141593" if side > 0 else "0 -1.570796 0"
        out.append(f"""
  <link name="{tag}_up"/>
  <joint name="{tag}_up_fixed" type="fixed"><parent link="hub"/><child link="{tag}_up"/>
    <origin xyz="{side * REACH_UP:.6f} 0 0" rpy="{toward}"/></joint>
  <link name="{tag}_down"/>
  <joint name="{tag}_down_fixed" type="fixed"><parent link="hub"/><child link="{tag}_down"/>
    <origin xyz="{side * REACH_DOWN:.6f} 0 0" rpy="{away}"/></joint>""")
    # The hand's own frame for everything in between: the hub's middle, turned
    # as `a_up` is — x along the hand's axis, z back from gripper `a`.
    out.append("""
  <link name="axis"/>
  <joint name="axis_fixed" type="fixed"><parent link="hub"/><child link="axis"/>
    <origin xyz="0 0 0" rpy="0 -1.570796 0"/></joint>
</robot>
""")
    return bt.Robot.from_urdf_string("".join(out))


# --- the turn-over unit ------------------------------------------------------
FLIP_AXIS = 0.95          # the rotor's axis above the floor
FLIP_POST = 0.245         # each post from the middle, along the axis
FLIP_GAP = 0.0005         # a jaw pad off the casting's end wall, the jaws open
FLIP_S = 1.6              # half a turn
FLIP_BASE = (2 * FLIP_POST + 0.26, 0.26, 0.02)   # the plate the two posts stand on: along the axis, across, thick


def flip_unit() -> bt.Robot:
    """The turn-over unit between the two operations: a rotor between two
    posts takes the casting by its two short walls and turns it half a
    turn about its long axis — the opening up as the first machine left
    it, the opening down as the second wants it. The hand comes down on it
    from above both times.

    The frame `seat` is the casting's own, the rotor at 0: the axis runs
    through the casting's middle, half its depth below the sealing face.
    The joint `turn` is the rotor's angle (0 to pi). The posts stand at
    the mechanism's origin on the floor; the plate under them
    (`FLIP_BASE`) is the cell's to place."""
    mid = case.DEPTH * MM / 2
    wall = end_half(mid)                             # an end wall, at the axis's height
    arm = (0.030, 0.150, 0.080)                      # a rotor arm: along the axis, across, high
    pad = (0.018, 0.100, 0.050)                      # ... its pad on the wall, between the flange and the floor
    pieces = []
    for side in (-1.0, 1.0):
        inner = wall + FLIP_GAP
        pieces.append(_box(pad, (side * (inner + pad[0] / 2), 0.0, 0.0), YELLOW, "pad"))
        pieces.append(_box(arm, (side * (inner + pad[0] + arm[0] / 2), 0.0, 0.0), STEEL, "arm"))
        shaft = FLIP_POST - (inner + pad[0] + arm[0]) + 0.02
        pieces.append(_box((shaft, 0.05, 0.05), (side * (FLIP_POST + 0.02 - shaft / 2), 0.0, 0.0), STEEL, "shaft"))
    # The posts end just over the bearings: the arm's forearm comes in over one of them.
    posts = "".join(_box((0.06, 0.16, FLIP_AXIS + 0.04), (side * (FLIP_POST + 0.05), 0.0, (FLIP_AXIS + 0.04) / 2),
                         DARK, "post") for side in (-1.0, 1.0))
    return bt.Robot.from_urdf_string(f"""<?xml version="1.0"?>
<robot name="flip_unit">
  <link name="frame">{posts}</link>
  <link name="rotor">{"".join(pieces)}</link>
  <joint name="turn" type="revolute"><parent link="frame"/><child link="rotor"/>
    <origin xyz="0 0 {FLIP_AXIS:.6f}"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="{math.pi:.6f}" effort="100" velocity="3.0"/></joint>
  <link name="seat"/>
  <joint name="seat_fixed" type="fixed"><parent link="rotor"/><child link="seat"/>
    <origin xyz="0 0 {mid:.6f}"/></joint>
</robot>
""")


# --- the fixtures ------------------------------------------------------------
BASE = (0.420, 0.300, 0.020)   # a fixture's plate on the machine's table
BUTTON = 0.015            # OP10: the rest buttons under the mounting pads
REST = 0.020              # OP20 and the washer: the rests under the sealing face
OP10_SEAT = BASE[2] + BUTTON + LOW          # the casting's frame above the table, the opening up
OP20_SEAT = BASE[2] + REST                  # ... and turned over on its sealing face
CLAMP_GAP = 0.002         # an edge clamp's jaw off the casting, open


def _place(scene, name: str, size, origin, quat: Quat, at, colour) -> str:
    """A box of the fixture, `at` in the frame (`origin`, `quat`)."""
    return scene.add_box(name, size, tuple(o + v for o, v in zip(origin, _qturn(quat, at))), quaternion=quat,
                         color=colour)


def op10_fixture(scene, name: str, origin, quat: Quat) -> list[str]:
    """The first operation's fixture, round a casting standing at `origin`
    turned `quat` with its opening up: a plate, four buttons under the
    mounting pads it stands on as cast, three stops — two on a long wall,
    one on a short one — and an edge clamp opposite each wall that has
    them. Everything stands below the hand's prongs and clear of the
    flange the cutter runs round; the clamps are drawn open (`CLAMP_GAP`
    off the wall: their stroke is not played). Returns the pieces."""
    out = [_place(scene, f"{name}/plate", BASE, origin, quat, (0.0, 0.0, -LOW - BUTTON - BASE[2] / 2), DARK)]
    for i, (x, y) in enumerate(case.pads()):
        out.append(_place(scene, f"{name}/rest_{i}", (0.022, 0.022, BUTTON), origin, quat,
                          (x * MM, y * MM, -LOW - BUTTON / 2), STEEL))
    high = 0.062                                     # a stop stands from the plate up to this far below the sealing face
    tall = LOW + BUTTON - high
    z = -(LOW + BUTTON) + tall / 2
    long_wall, short_wall = wall_half(high), end_half(high)     # the walls where a stop's top edge meets them
    for i, x in enumerate((-0.100, 0.100)):
        out.append(_place(scene, f"{name}/stop_{i}", (0.024, 0.024, tall), origin, quat,
                          (x, -(long_wall + 0.012), z), STEEL))
        out.append(_place(scene, f"{name}/clamp_{i}", (0.030, 0.030, tall), origin, quat,
                          (x, long_wall + CLAMP_GAP + 0.015, z), YELLOW))
    out.append(_place(scene, f"{name}/stop_2", (0.024, 0.024, tall), origin, quat, (-(short_wall + 0.012), 0.0, z), STEEL))
    out.append(_place(scene, f"{name}/clamp_2", (0.030, 0.030, tall), origin, quat,
                      (short_wall + CLAMP_GAP + 0.015, 0.0, z), YELLOW))
    return out


def seat_on_face(scene, name: str, origin, quat: Quat, *, clamps: bool = True) -> list[str]:
    """A seat for the casting turned over on its machined sealing face —
    the second operation's fixture, and the washer's nest: a plate, six
    rests under the flange, the two pins in the dowel holes the first
    operation made, and (`clamps`) an edge clamp on the flange's edge at
    each short end, drawn open. `origin`, `quat` are the casting's frame
    as it stands there, turned over. Returns the pieces."""
    out = [_place(scene, f"{name}/plate", BASE, origin, quat, (0.0, 0.0, REST + BASE[2] / 2), DARK)]
    rests = [(sx * 0.120, sy * 0.093) for sx in (-1, 1) for sy in (-1, 1)] + [(0.0, -0.093), (0.0, 0.093)]
    for i, (x, y) in enumerate(rests):
        out.append(_place(scene, f"{name}/rest_{i}", (0.024, 0.012, REST), origin, quat, (x, y, REST / 2), STEEL))
    for i, (x, y) in enumerate(case.dowels()):
        out.append(_place(scene, f"{name}/pin_{i}", (0.0055, 0.0055, 0.006 + REST), origin, quat,
                          (x * MM, y * MM, (REST - 0.006) / 2), STEEL))
    if clamps:
        edge = case.LENGTH * MM / 2
        for i, side in enumerate((-1.0, 1.0)):
            out.append(_place(scene, f"{name}/clamp_{i}", (0.030, 0.050, REST + 0.010), origin, quat,
                              (side * (edge + CLAMP_GAP + 0.015), 0.0, (REST - 0.010) / 2), YELLOW))
    return out


def turned(quat: Quat) -> Quat:
    """`quat` with the casting turned over about its long axis."""
    return _qmul(quat, TURNED_OVER)


def about_x(angle: float) -> Quat:
    return (math.sin(angle / 2), 0.0, 0.0, math.cos(angle / 2))


#: How the hand is turned about its axis from its own frame for each grip:
#: which gripper is on the casting, and on which side of it the hand is.
GRIPS = {"a_up": (0.0, 1.0, REACH_UP), "b_up": (math.pi, 1.0, REACH_UP),
         "a_down": (math.pi, -1.0, REACH_DOWN), "b_down": (0.0, -1.0, REACH_DOWN)}


def hub_pose(origin, quat: Quat, grip: str, lift: float = 0.0, turn: float = 0.0):
    """Where the hand's `axis` frame stands with a casting at `origin`
    turned `quat` in `grip` (`a_up`, `b_up`, `a_down`, `b_down`) — `lift`
    straight back off it, and turned `turn` more about the hand's axis
    (a quarter turn lays both grippers level)."""
    angle, side, reach = GRIPS[grip]
    away = _qturn(quat, (0.0, 0.0, side * (reach + lift)))
    return tuple(o + v for o, v in zip(origin, away)), _qmul(quat, about_x(angle + turn))

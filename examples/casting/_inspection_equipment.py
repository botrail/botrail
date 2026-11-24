"""What the inspection and packing cell of the die casting examples is
built from: the hand, the two leak test fixtures, the marking station's
housing and the camera's post — designs of this example, drawn round the
converter case (`_converter_case.py`). The bought-in articles among them
(the gripper, the leak testers, the laser marker, the camera) stand at
their makers' figures in the cell that places them.

Lengths are metres here. A casting's own frame is the drawing's: origin on
the middle of the finished sealing face, +Z out of the opening, +X along
the long side. Everywhere in this cell the part stands **turned over**, on
its sealing face, the way the washer left it.
"""

from __future__ import annotations

import math

import botrail as bt

import _converter_case as case
import _machining_equipment as tooling
from _diecast_equipment import DARK, STEEL, YELLOW, _box, _qturn

MM = 1e-3
Quat = tuple[float, float, float, float]
SHEET = (0.80, 0.81, 0.79)        # painted sheet metal
SEAL = (0.10, 0.10, 0.11)         # a rubber seal

# --- the hand ------------------------------------------------------------------
GRIPPER = tooling.GRIPPER         # SMC MHL2-32D, as the machining cell's
ADAPTER = 0.020                   # the plate on the arm's flange
#: A jaw plate's face from the flange face: adapter, gripper body, finger block, plate.
PLATE_FACE = ADAPTER + GRIPPER["body"][2] + GRIPPER["block"][2] + tooling.PLATE
#: The held casting's frame from the flange face: the jaw plates stand
#: `tooling.OVER` above its pad faces, its sealing face is the far end.
REACH = PLATE_FACE + tooling.OVER + tooling.LOW
GRIP = tooling.GRIP_DOWN          # each jaw's way out from closed, on the long walls
OPEN = GRIPPER["stroke"] / 2
#: Let go where there is no room to open: in a bin, beside the part
#: already in it. The pads stand this far off the walls, which lean away
#: from them all the way up.
RELEASE = GRIP + 0.006
JAWS = ("jaw_l", "jaw_r")


def hand() -> bt.Robot:
    """One wide-opening gripper under the flange, come down on the part
    from its fins' side: two prongs a jaw, a pad at the end of each prong
    on the casting's long wall.

    `mount` bolts to the flange (+Z out of it, toward the part). The jaws
    close along Y; the joint `grip` is each jaw's way out from closed (0 to
    `OPEN`; the second jaw mirrors the first). The frame `held` is the
    held casting's own — its +Z away from the flange, its +X the hand's —
    so a target for it is the casting's pose."""
    bw, bd, bh = GRIPPER["body"]                     # along the jaws, across, high
    kw, kd, kh = GRIPPER["block"]                    # along the jaws, across, high
    rest = GRIPPER["closed"] / 2 - kw / 2            # a finger block's middle, closed
    bar = tooling.PAD_FACE + tooling.PAD_IN          # a prong's inner face, out from the block's middle
    block_at = ADAPTER + bh + kh / 2
    out = [f"""<?xml version="1.0"?>
<robot name="inspection_hand">
  <link name="mount">{_box((0.10, 0.10, ADAPTER), (0.0, 0.0, ADAPTER / 2), DARK, "adapter")}
    {_box((bd, bw, bh), (0.0, 0.0, ADAPTER + bh / 2), STEEL, "gripper")}</link>"""]
    for jaw, way in (("l", 1.0), ("r", -1.0)):
        # In the jaw's own frame: the finger block's middle at the origin, +Y outward, +Z toward the part.
        pieces = [_box((kd, kw, kh), (0.0, 0.0, 0.0), STEEL, "block"),
                  _box((0.110, kw / 2 + bar + tooling.PRONG_T, tooling.PLATE),
                       (0.0, way * (bar + tooling.PRONG_T - kw / 2) / 2, kh / 2 + tooling.PLATE / 2), DARK, "jaw")]
        for x in (-tooling.PRONG_AT, tooling.PRONG_AT):
            pieces.append(_box((tooling.PRONG_W, tooling.PRONG_T, tooling.PRONG),
                               (x, way * (bar + tooling.PRONG_T / 2), kh / 2 + tooling.PLATE + tooling.PRONG / 2),
                               DARK, "prong"))
            pieces.append(_box((tooling.PRONG_W, tooling.PAD_IN, tooling.PAD),
                               (x, way * (tooling.PAD_FACE + tooling.PAD_IN / 2),
                                kh / 2 + tooling.PLATE + tooling.PRONG - tooling.PAD / 2), YELLOW, "pad"))
        mimic = "" if jaw == "l" else '<mimic joint="grip"/>'
        name = "grip" if jaw == "l" else "grip_r"
        out.append(f"""
  <link name="jaw_{jaw}">{"".join(pieces)}</link>
  <joint name="{name}" type="prismatic"><parent link="mount"/><child link="jaw_{jaw}"/>
    <origin xyz="0 {way * rest:.6f} {block_at:.6f}"/><axis xyz="0 {way:.0f} 0"/>
    <limit lower="0" upper="{OPEN:.6f}" effort="500" velocity="0.2"/>{mimic}</joint>""")
    out.append(f"""
  <link name="held"/>
  <joint name="held_fixed" type="fixed"><parent link="mount"/><child link="held"/>
    <origin xyz="0 0 {REACH:.6f}"/></joint>
</robot>
""")
    return bt.Robot.from_urdf_string("".join(out))


# --- the leak test fixture -------------------------------------------------------
SEAT_H = 0.900            # the seal plate's face above the floor: the part's sealing face, seated
SEAL_PLATE = (0.360, 0.240, 0.030)
FILLER = (0.270, 0.150, 0.058)     # the block inside the part: less air to fill and to settle
TABLE = (0.560, 0.820, 0.030)      # the fixture's table: along the part, front to back, thick
TABLE_BACK = 0.230                 # ... its middle behind the seat's
SLIDE = 0.360             # the seal head's way from behind the seat to over it
PRESS = 0.050             # ... and down onto the part
SLIDE_S, PRESS_S = 1.0, 0.5
HEAD = (0.320, 0.200, 0.025)       # the head's plate
PUSHER = 0.030            # a pusher's (and a port plug's) length under it
#: The head's cylinder (a design value): 100 mm bore, at the 0.5 MPa of
#: the cell's air. What it has to hold down is the test pressure over the
#: face the seal encloses.
PRESS_BORE, AIR_MPA = 0.100, 0.5
SEALED = ((case.LENGTH - case.FLANGE_W) * MM, (case.WIDTH - case.FLANGE_W) * MM)   # the seal's line: mid-flange


def press_force_n() -> float:
    """What the seal head's cylinder presses with."""
    return math.pi * PRESS_BORE ** 2 / 4 * AIR_MPA * 1e6


def lift_force_n(test_kpa: float) -> float:
    """What the test pressure lifts the part off its seal with."""
    return SEALED[0] * SEALED[1] * test_kpa * 1e3


def leak_fixture() -> bt.Robot:
    """A leak test fixture's moving half: the seal head. A carriage runs
    forward on two rails from behind the seat to over it (`slide`, 0 to
    `SLIDE`), and its cylinder brings the head down (`press`, 0 to
    `PRESS`): four pushers onto the part's mounting pads hold it on the
    seal plate against the test pressure, two plugs close its two ports.
    Drawn back and up, the head leaves the seat open to a hand from above.

    The mechanism's origin is on the floor under the middle of the seat;
    +X along the seated part's long side, +Y to the back, where the
    carriage waits. The table, the seal plate and what stands on it are
    the cell's to place (`leak_seat`)."""
    top = SEAT_H + tooling.LOW                      # the seated part's pad faces, as cast
    plate = top + PRESS + PUSHER                     # the head plate's underside, up
    body = (0.100, 0.100, 0.160)                     # the cylinder's barrel
    barrel = plate + HEAD[2] + PRESS + 0.010         # its underside: the rod is out by the stroke and a little
    beam = barrel + body[2]
    table = SEAT_H - SEAL_PLATE[2]
    column = (0.120, 0.100, beam + 0.050 - table)
    back = 0.210                                     # the column behind the head's middle
    rails = "".join(_box((0.030, SLIDE + 0.300, 0.020), (side * 0.200, TABLE_BACK + 0.130, table + 0.010), STEEL, "rail")
                    for side in (-1.0, 1.0))
    carriage = "".join([
        _box((0.460, 0.160, 0.025), (0.0, back, table + 0.0325), DARK, "saddle"),
        _box(column, (0.0, back, table + 0.045 + (column[2] - 0.045) / 2), DARK, "column"),
        _box((0.120, back + 0.060, 0.050), (0.0, (back + 0.060) / 2 - 0.060, beam + 0.025), DARK, "beam"),
        _box(body, (0.0, 0.0, barrel + body[2] / 2), STEEL, "cylinder"),
    ])
    head = [_box(HEAD, (0.0, 0.0, HEAD[2] / 2), STEEL, "head"),
            _box((0.030, 0.030, PRESS + 0.010), (0.0, 0.0, HEAD[2] + (PRESS + 0.010) / 2), STEEL, "rod")]
    for x, y in case.pads():
        head.append(_box((0.020, 0.020, PUSHER), (x * MM, y * MM, -PUSHER / 2), STEEL, "pusher"))
    for x, y in case.ports():
        head.append(_box((0.026, 0.026, PUSHER), (x * MM, y * MM, -PUSHER / 2), SEAL, "plug"))
    return bt.Robot.from_urdf_string(f"""<?xml version="1.0"?>
<robot name="leak_fixture">
  <link name="frame">{rails}</link>
  <link name="carriage">{carriage}</link>
  <joint name="slide" type="prismatic"><parent link="frame"/><child link="carriage"/>
    <origin xyz="0 {SLIDE:.6f} 0"/><axis xyz="0 -1 0"/>
    <limit lower="0" upper="{SLIDE:.6f}" effort="500" velocity="0.5"/></joint>
  <link name="head">{"".join(head)}</link>
  <joint name="press" type="prismatic"><parent link="carriage"/><child link="head"/>
    <origin xyz="0 0 {plate:.6f}"/><axis xyz="0 0 -1"/>
    <limit lower="0" upper="{PRESS:.6f}" effort="5000" velocity="0.2"/></joint>
</robot>
""")


def _place(scene, name: str, size, origin, quat: Quat, at, colour) -> str:
    """A box `at` in the frame (`origin`, `quat`), z up."""
    return scene.add_box(name, size, tuple(o + v for o, v in zip(origin, _qturn(quat, at))), quaternion=quat,
                         color=colour)


def leak_seat(scene, name: str, floor, quat: Quat) -> dict:
    """A leak test fixture's standing half, at `floor` (the floor point
    under the seat's middle) turned `quat` (+X along the seated part, +Y
    to the back): the table on its legs, the seal plate the part's
    machined sealing face comes down on, the filler block that stands
    inside the part, and the two pins in its dowel holes. Returns the
    pieces a seated part touches (`touch`) and all of them (`pieces`)."""
    table = SEAT_H - SEAL_PLATE[2]
    out = [_place(scene, f"{name}/table", TABLE, floor, quat, (0.0, TABLE_BACK, table - TABLE[2] / 2), DARK)]
    for i, (sx, sy) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        out.append(_place(scene, f"{name}/leg_{i}", (0.060, 0.060, table - TABLE[2]), floor, quat,
                          (sx * (TABLE[0] / 2 - 0.030), TABLE_BACK + sy * (TABLE[1] / 2 - 0.030),
                           (table - TABLE[2]) / 2), DARK))
    touch = [_place(scene, f"{name}/seal", SEAL_PLATE, floor, quat, (0.0, 0.0, SEAT_H - SEAL_PLATE[2] / 2), SEAL),
             _place(scene, f"{name}/filler", FILLER, floor, quat, (0.0, 0.0, SEAT_H + FILLER[2] / 2), STEEL)]
    for i, (x, y) in enumerate(case.dowels()):
        # The part is turned over about its long axis: its y is the fixture's -y.
        touch.append(_place(scene, f"{name}/pin_{i}", (0.0055, 0.0055, 0.006), floor, quat,
                            (x * MM, -y * MM, SEAT_H + 0.003), STEEL))
    return {"touch": touch, "pieces": out + touch}


# --- the marking station ------------------------------------------------------------
MARK_SEAT = 0.900         # the nest's rests' tops above the floor
ROOM = (0.400, 0.380)     # the housing's room inside: along the part, across it
SHEET_T = 0.010
ROOM_TOP = MARK_SEAT + tooling.LOW + 0.060     # where its walls end: the shutter and its rails run over the marking head
WINDOW = (0.160, 0.110)   # the opening the beam comes through: along the part, high
BEAM_Z = MARK_SEAT + 0.055                      # the beam's axis: the middle of the part's long wall
SHUTTER = (ROOM[0] + 0.040, ROOM[1] + 0.040, 0.006)
SHUTTER_GAP = 0.004       # the shutter's underside over the walls' tops
SHUTTER_WAY = ROOM[1] + 0.060
SHUTTER_S = 0.6


def marking_station(scene, name: str, floor, quat: Quat, head_face: float) -> dict:
    """The laser marker's station at `floor` (the floor point under the
    nest's middle) turned `quat` (+X along the seated part, +Y toward the
    marking head): a stand and a light-tight housing round the nest, open
    at the top for the hand, with a window on the head's side and a duct
    from it to the head's face `head_face` out from the nest's middle. The
    nest, the shutter that closes the top and the head are the cell's to
    place. Returns the housing's pieces and the shutter's plate, drawn
    open — parked over the duct and the head."""
    plate_top = MARK_SEAT - tooling.REST
    pieces = [_place(scene, f"{name}/stand", (ROOM[0] + 0.10, ROOM[1] + 0.10, plate_top - tooling.BASE[2]), floor, quat,
                     (0.0, 0.0, (plate_top - tooling.BASE[2]) / 2), DARK)]
    high = ROOM_TOP - plate_top
    for i, (sx, sy) in enumerate(((1, 0), (-1, 0), (0, -1))):
        size = (SHEET_T, ROOM[1] + 2 * SHEET_T, high) if sx else (ROOM[0], SHEET_T, high)
        at = (sx * (ROOM[0] + SHEET_T) / 2, sy * (ROOM[1] + SHEET_T) / 2, plate_top + high / 2)
        pieces.append(_place(scene, f"{name}/wall_{i}", size, floor, quat, at, SHEET))
    # The head's side: the wall round the window, and the duct on to the head.
    y = (ROOM[1] + SHEET_T) / 2
    lo, hi = BEAM_Z - WINDOW[1] / 2, BEAM_Z + WINDOW[1] / 2
    pieces.append(_place(scene, f"{name}/wall_sill", (ROOM[0], SHEET_T, lo - plate_top), floor, quat,
                         (0.0, y, (plate_top + lo) / 2), SHEET))
    pieces.append(_place(scene, f"{name}/wall_lintel", (ROOM[0], SHEET_T, ROOM_TOP - hi), floor, quat,
                         (0.0, y, (hi + ROOM_TOP) / 2), SHEET))
    side = (ROOM[0] - WINDOW[0]) / 2
    for i, sx in enumerate((-1, 1)):
        pieces.append(_place(scene, f"{name}/wall_side_{i}", (side, SHEET_T, WINDOW[1]), floor, quat,
                             (sx * (WINDOW[0] + side) / 2, y, BEAM_Z), SHEET))
    duct = head_face - (y + SHEET_T / 2)
    for i, sz in enumerate((-1, 1)):
        pieces.append(_place(scene, f"{name}/duct_{i}", (WINDOW[0] + 0.02, duct, 0.008), floor, quat,
                             (0.0, y + SHEET_T / 2 + duct / 2, BEAM_Z + sz * (WINDOW[1] / 2 + 0.004)), SHEET))
    for i, sx in enumerate((-1, 1)):
        pieces.append(_place(scene, f"{name}/duct_{i + 2}", (0.008, duct, WINDOW[1]), floor, quat,
                             (sx * (WINDOW[0] / 2 + 0.004), y + SHEET_T / 2 + duct / 2, BEAM_Z), SHEET))
    shutter = _place(scene, f"{name}/shutter_plate", SHUTTER, floor, quat,
                     (0.0, SHUTTER_WAY, ROOM_TOP + SHUTTER_GAP + SHUTTER[2] / 2), DARK)
    for i, sx in enumerate((-1, 1)):
        pieces.append(_place(scene, f"{name}/rail_{i}", (0.016, ROOM[1] + SHUTTER_WAY + 0.04, 0.016), floor, quat,
                             (sx * (SHUTTER[0] / 2 + 0.012), SHUTTER_WAY / 2, ROOM_TOP - 0.010), STEEL))
    return {"pieces": pieces, "shutter": shutter}

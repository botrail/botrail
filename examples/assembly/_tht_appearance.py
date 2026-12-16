"""Pictures carried by the connector line's existing boxes. Dimensions here are mm.

The simulator grasps a single connector and indexes each board as one object.
Give each a single coloured mesh assembled from primitives, so its detailing follows
that same pose in Studio, the project and the USD recording. Only the outlines
and seats in `_sbc_board` are taken from the mechanical drawing.
"""

from __future__ import annotations

import hashlib
import math
import os
from functools import cache
from itertools import product
from pathlib import Path
from tempfile import NamedTemporaryFile

import _sbc_board as board
import botrail as bt

MASK = (0.026, 0.205, 0.092)
TRACE = (0.075, 0.32, 0.155)
COPPER = (0.76, 0.51, 0.17)
PACKAGE = (0.027, 0.033, 0.037)
METAL = (0.60, 0.66, 0.68)
SOCKET = (0.012, 0.017, 0.019)


def header_pins(kind):
    """Pin centres relative to the matching strip and pad field."""
    columns = 20 if kind == "header" else 2
    return [((i - (columns - 1) / 2) * 2.54, side * 1.27)
            for i in range(columns) for side in (-1, 1)]


def carrier():
    """Edge rails and breakaway tabs of the nine-up panel, around the routed slots."""
    w, d = board.panel_size()
    bw, bd = board.BOARD
    rail, gap, t = board.PANEL["rail"], board.PANEL["gap"], board.THICKNESS
    for y in (rail / 2, d - rail / 2):
        yield bt.parts.Box((w, rail, t), (w / 2, y, 0)), MASK
        for x in (rail, w - rail):
            yield bt.parts.Cylinder(1.4, 0.05, (x, y, t / 2)), COPPER
    for x in (rail / 2, w - rail / 2):
        yield bt.parts.Box((rail, d - 2 * rail, t), (x, d / 2, 0)), MASK
    for col, row in board.boards():
        x, y = board.board_origin(col, row)
        if col + 1 < board.PANEL["columns"]:
            for dy in (bd / 3, 2 * bd / 3):
                yield bt.parts.Box((gap, 3, t), (x + bw + gap / 2, y + dy, 0)), MASK
        if row + 1 < board.PANEL["rows"]:
            for dx in (bw / 3, 2 * bw / 3):
                yield bt.parts.Box((3, gap, t), (x + dx, y + bd + gap / 2, 0)), MASK


def pcb():
    """An illustrative populated board. All five insertion sites start bare."""
    w, d = board.BOARD
    core = board.THICKNESS - 0.08
    yield bt.parts.Box((w, d, core), (w / 2, d / 2, 0.12 - core / 2)), (0.30, 0.23, 0.095)
    yield bt.parts.Box((w, d, 0.08), (w / 2, d / 2, 0.16)), MASK
    # Plated mounting lands and their dark bores on the panel beneath.
    for x, y in product((3.5, 61.5), (3.5, d - 3.5)):
        yield bt.parts.Cylinder(2.8, 0.07, (x, y, 0.20)), COPPER
        yield bt.parts.Cylinder(1.35, 0.05, (x, y, 0.27)), SOCKET
    # The solder pads are centred on the same footprints used to teach the arm.
    for kind, part in board.CONNECTORS.items():
        cx, cy = part.centre
        if kind in ('poe', 'header'):
            pads = [(cx + dx, cy + dy) for dx, dy in header_pins(kind)]
        else:
            pads = [(part.x[0] + 1.8 + i * 2, cy + dy) for i in range(3) for dy in (-3, -1, 1, 3)]
        for x, y in pads:
            yield bt.parts.Box((1.7, 1.7, 0.08), (x, y, 0.24)), COPPER
            yield bt.parts.Cylinder(0.45, 0.06, (x, y, 0.28)), SOCKET

    # Surface-mount packages, a metal heat spreader and passives. The traces
    # fan out into the clear space between packages and connector seats.
    for i in range(6):
        y = 20.5 + i * 1.1
        x = 40 + i * 1.15
        yield bt.parts.Box((x - 29, 0.30, 0.06), ((29 + x) / 2, y, 0.23)), TRACE
        yield bt.parts.Box((0.30, 38 - y, 0.06), (x, (38 + y) / 2, 0.23)), TRACE
    for x, y, sx, sy in ((28, 26, 15, 15), (48, 31, 10, 12), (57, 15, 8, 8), (12, 37, 7, 7)):
        yield bt.parts.Box((sx, sy, 0.95), (x, y, 0.675)), PACKAGE
    yield bt.parts.Box((13, 13, 0.55), (28, 26, 1.425)), METAL
    # Low-profile edge sockets are already on the boards as the panel arrives.
    for x, width in ((12, 9), (27, 7), (41, 7)):
        yield bt.parts.Box((width, 6, 2.3), (x, 3.1, 1.35)), METAL
        yield bt.parts.Box((width - 1.0, 0.3, 1.4), (x, 0.10, 1.35)), SOCKET
    for x, y in ((11, 15), (15, 15), (19, 15), (23, 15), (39, 40), (43, 40), (47, 40), (51, 40)):
        yield bt.parts.Box((2.8, 1.4, 0.55), (x, y, 0.475)), METAL
        yield bt.parts.Box((1.8, 1.42, 0.60), (x, y, 0.50)), (0.48, 0.33, 0.17)


def connector(kind):
    """The open face of a shielded socket points toward the board's +X edge."""
    x, y, h = board.CONNECTORS[kind].size
    if kind in ('poe', 'header'):
        yield bt.parts.Box((x, y, 2.5), (0, 0, 1.25)), PACKAGE
        for px, py in header_pins(kind):
            yield bt.parts.Box((0.64, 0.64, h - 2.5), (px, py, (h + 2.5) / 2)), COPPER
        return

    wall = 0.55
    for side in (-1, 1):
        yield bt.parts.Box((x, wall, h), (0, side * (y - wall) / 2, h / 2)), METAL
        yield bt.parts.Box((x, y - 2 * wall, wall), (0, 0, h / 2 + side * (h - wall) / 2)), METAL
    yield bt.parts.Box((x - 6, y - 2 * wall, h - 2 * wall), (-3, 0, h / 2)), SOCKET
    if kind == 'rj45':
        yield bt.parts.Box((6, y - 2 * wall, 2.4), (x / 2 - 3, 0, 1.7)), PACKAGE
        for i in range(8):
            yield bt.parts.Box((4, 0.42, 0.4), (x / 2 - 3.8, (i - 3.5) * 1.02, 3.0)), COPPER
        for side, lens in ((-1, (0.15, 0.45, 0.13)), (1, (0.74, 0.44, 0.05))):
            yield bt.parts.Box((2, 2.4, 1.6), (x / 2 - 1, side * 5.6, h - 1.4)), lens
    else:
        yield bt.parts.Box((x, y - 2 * wall, wall), (0, 0, h / 2)), METAL
        tongue = (0.025, 0.17, 0.60) if kind == 'usb3' else PACKAGE
        for z in (h * 0.29, h * 0.79):
            yield bt.parts.Box((5.6, y - 2.1, 1.45), (x / 2 - 3.2, 0, z)), tongue


def tray(kind):
    """Pocket floors and retaining webs under the parts, including emptied pockets."""
    pattern = board.TRAYS[kind]
    w, d = pattern.size
    top = pattern.plate / 2
    base = (0.04, 0.13, 0.23) if kind in ('poe', 'header') else (0.048, 0.069, 0.089)
    yield bt.parts.Box((w, d, pattern.plate)), base
    sx, sy, _ = board.CONNECTORS[kind].size
    for i, j in pattern.places():
        x, y, _ = pattern.place(i, j)
        yield bt.parts.Box((sx + 3, sy + 3, 0.12), (x, y, top + 0.06)), SOCKET
        for side in (-1, 1):
            yield bt.parts.Box((sx + 4, 1, 1.5), (x, y + side * (sy / 2 + 2), top + 0.75)), (0.11, 0.15, 0.18)


def recipe(kind):
    """A static tooling diagram on the operator displays. The bright footprint
    is the station's primary connector, including when the order changes."""
    yield bt.parts.Box((195, 125, 2)), (0.014, 0.039, 0.050)
    ink, accent = (0.73, 0.83, 0.82), (0.95, 0.62, 0.16)
    yield bt.parts.Box((188, 2, 0.2), (0, 32, 1.1)), (0.08, 0.39, 0.37)
    # Dot-matrix recipe name at the top of the display.
    letters = {
        'P': ('110', '101', '110', '100', '100'), 'O': ('111', '101', '101', '101', '111'),
        'E': ('111', '100', '110', '100', '111'), 'R': ('110', '101', '110', '101', '101'),
        'J': ('111', '001', '001', '101', '111'), '4': ('101', '101', '111', '001', '001'),
        '5': ('111', '100', '111', '001', '111'), 'U': ('101', '101', '101', '101', '111'),
        'S': ('111', '100', '111', '001', '111'), 'B': ('110', '101', '110', '101', '110'),
        '2': ('111', '001', '111', '100', '111'), '3': ('111', '001', '111', '001', '111'),
        'H': ('101', '101', '111', '101', '101'), 'D': ('110', '101', '101', '101', '110'),
    }
    for i, letter in enumerate('HDR' if kind == 'header' else kind.upper()):
        for row, bits in enumerate(letters[letter]):
            for col, bit in enumerate(bits):
                if bit == '1':
                    yield bt.parts.Box((3.2, 3.2, 0.2), (-87 + 16 * i + 4 * col, 55 - 4 * row, 1.1)), ink
    for row in range(board.PANEL['rows']):
        for col in range(board.PANEL['columns']):
            yield bt.parts.Box((15, 10, 0.2), (-79 + 20 * col, 2 - 15 * row, 1.1)), (0.12, 0.43, 0.36)
    # Board outline and seats at full scale in the seven-inch display.
    w, d = board.BOARD
    yield bt.parts.Box((w, d, 0.3), (42, -14, 1.15)), (0.05, 0.22, 0.20)
    for key, part in board.CONNECTORS.items():
        x, y = part.centre
        at = (42 + x - w / 2, -14 + y - d / 2, 1.45)
        yield bt.parts.Box((*part.size[:2], 0.3), at), accent if key == kind else ink


# Outward-wound quads, indexed into product((-1, 1), repeat=3).
_FACES = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))


@cache
def _layer(draw, *args):
    """Pack the solids into one USD mesh per design. The file is shared
    across boards, trays and sweep workers and can be reopened by a saved project."""
    points, counts, indices, colors = [], [], [], []
    for solid, color in draw(*args):
        first = len(points)
        if isinstance(solid, bt.parts.Cylinder):
            # All round features are printed on the top face of the laminate.
            # A single polygon at the ink surface is enough at this scale.
            x, y, z = solid.at
            for i in range(16):
                a = math.tau * i / 16
                points.append((round(x + solid.radius * math.cos(a), 5),
                               round(y + solid.radius * math.sin(a), 5), z + solid.length))
            faces = (range(16),)
        else:
            for signs in product((-1, 1), repeat=3):
                points.append(tuple(round(c + s * w / 2, 5) for c, s, w in zip(solid.at, signs, solid.size)))
            faces = _FACES
        for face in faces:
            counts.append(len(face))
            indices.extend(first + i for i in face)
            colors.append(color)
    data = ('#usda 1.0\n(\n    defaultPrim = "Part"\n    metersPerUnit = 0.001\n    upAxis = "Z"\n)\n'
            'def Mesh "Part" {\n'
            f'    point3f[] points = {points}\n    int[] faceVertexCounts = {counts}\n'
            f'    int[] faceVertexIndices = {indices}\n    color3f[] primvars:displayColor = {colors} (\n'
            '        interpolation = "uniform"\n    )\n    uniform token subdivisionScheme = "none"\n}\n')
    cache = Path(os.environ.get('BOTRAIL_CACHE_DIR', Path.home() / '.cache' / 'botrail')) / 'parts'
    cache.mkdir(parents=True, exist_ok=True)
    dest = cache / f'tht-{hashlib.sha256(data.encode()).hexdigest()[:16]}.usda'
    if not dest.exists():
        with NamedTemporaryFile(mode='w', dir=cache, delete=False, encoding='ascii') as tmp:
            tmp.write(data)
        os.replace(tmp.name, dest)
    return dest


def apply(scene, name, draw, *args, offset=(0, 0, 0), quarter=False, scale=1):
    """Millimetre artwork in the resident's metre frame. The boards and trays
    have world-aligned collision boxes, a quarter turn from their design frame."""
    mm = 0.001 * scale
    xy = (0, mm, 0, 0, -mm, 0, 0, 0) if quarter else (mm, 0, 0, 0, 0, mm, 0, 0)
    scene.set_obstacle_visual_asset(name, _layer(draw, *args), '/Part', (*xy, 0, 0, mm, 0, *offset, 1))

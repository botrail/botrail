"""The single-board computer as drawn — the one place its dimensions live.

An 85 x 56 mm single-board computer whose tall connectors go in through
holes: the part of the through-hole insertion example. The board's outline
and where its connectors stand are read off a mechanical drawing its maker
publishes for any use (Raspberry Pi 4 Model B,
https://datasheets.raspberrypi.com/rpi4/raspberry-pi-4-mechanical-drawing.pdf
and its DXF: the `PARTS_TOP` outlines and the `Z=` heights) — numbers only.
The surface-mount packages, traces and pads in the demo are illustrative.
Raspberry Pi is a trademark of Raspberry Pi Ltd.

What the drawing does not state is this example's own and says so: the
board's thickness, the height of the one connector the drawing gives no
height for, the panel it is built in (how many up, the gaps, the rails),
by which faces a gripper takes each connector, the trays the connectors
come in, and how far off its holes a connector may be set down.

Frames. The board's: origin at the corner by the power and display
sockets, +X along the 85 mm side toward the USB and network connectors, +Y
toward the 40-pin header, +Z up out of the top face. The panel's: the same
directions, origin at the panel's corner, on the top face. A connector's:
the same directions again, origin at the middle of its outline on the
board's top face — where its body sits when it is seated. Lengths are
millimetres, the drawing's unit; `m()` makes metres of them.
"""

from __future__ import annotations

from dataclasses import dataclass

# --- the board ----------------------------------------------------------------
BOARD = (85.0, 56.0)       # the outline, along X and Y
CORNER_R = 3.0
#: Not on the drawing: the usual laminate. Nothing here depends on it but the
#: panel's picture.
THICKNESS = 1.6


@dataclass(frozen=True)
class Connector:
    """A through-hole connector as the drawing outlines it: where its body
    stands on the board (`x`, `y`: from, to) and how high (`height`, above
    the top face). `grip` is this example's: the faces a two-finger gripper
    takes it by — `"x"` the two that end its X (front and back), `"y"` its
    sides."""

    key: str
    name: str
    x: tuple[float, float]
    y: tuple[float, float]
    height: float
    grip: str = "x"

    @property
    def size(self) -> tuple[float, float, float]:
        """Along the board's X, along its Y, up."""
        return (self.x[1] - self.x[0], self.y[1] - self.y[0], self.height)

    @property
    def centre(self) -> tuple[float, float]:
        """The middle of the outline, in the board's frame."""
        return ((self.x[0] + self.x[1]) / 2, (self.y[0] + self.y[1]) / 2)

    @property
    def overhang(self) -> float:
        """How far the body stands out past the board's edge at +X."""
        return max(0.0, self.x[1] - BOARD[0])

    @property
    def gripped(self) -> float:
        """How far apart the two faces the gripper takes it by are."""
        return self.size[0] if self.grip == "x" else self.size[1]


#: The connectors a robot sets in, by outline. The two USB stacks and the
#: network jack stand out 3 mm past the board's edge; the network jack is
#: 4.42 mm from one USB stack and that one 4.86 mm from the other; the small
#: header for power over the network cable stands 2.65 mm behind the network
#: jack and 1.1 mm off the end of the 40-pin header. The drawing gives that
#: small header no height: it is taken here as the 40-pin header's, the same
#: pin strip.
#:
#: The grips follow from those gaps and a finger 3 to 8 mm thick: the USB
#: stacks by front and back, where nothing stands; the network jack by its
#: sides, its back being the small header's; the 40-pin header across its
#: 5 mm, being longer than a gripper opens.
CONNECTORS = {
    "rj45": Connector("rj45", "network jack (RJ45)", (66.65, 88.0), (37.995, 53.505), 13.5, grip="y"),
    "usb3": Connector("usb3", "USB 3.0 stack", (70.5, 88.0), (20.43, 33.57), 16.0),
    "usb2": Connector("usb2", "USB 2.0 stack", (70.3, 88.0), (2.43, 15.57), 16.0),
    "header": Connector("header", "40-pin header", (7.1, 57.9), (50.0, 55.0), 8.5, grip="y"),
    "poe": Connector("poe", "PoE header (2 x 2)", (59.0, 64.0), (43.86, 48.86), 8.5),
}

# --- the panel (this example's) ------------------------------------------------
#: Boards are built several up in one panel and broken out at the end. How
#: this board is panelled is not published; here: three by three, 5 mm
#: between boards — more than the 3 mm a connector overhangs — and a 10 mm
#: rail all round for the conveyor's belts to carry it by.
PANEL = {"columns": 3, "rows": 3, "gap": 5.0, "rail": 10.0}


def panel_size() -> tuple[float, float]:
    """The panel's outline, along its X and Y."""
    columns, rows, gap, rail = (PANEL[k] for k in ("columns", "rows", "gap", "rail"))
    return (2 * rail + columns * BOARD[0] + (columns - 1) * gap,
            2 * rail + rows * BOARD[1] + (rows - 1) * gap)


def boards() -> list[tuple[int, int]]:
    """Every board of the panel as (column, row), column by column."""
    return [(column, row) for column in range(PANEL["columns"]) for row in range(PANEL["rows"])]


def board_origin(column: int, row: int) -> tuple[float, float]:
    """A board's origin in the panel's frame."""
    return (PANEL["rail"] + column * (BOARD[0] + PANEL["gap"]),
            PANEL["rail"] + row * (BOARD[1] + PANEL["gap"]))


def seat(key: str, column: int, row: int) -> tuple[float, float, float]:
    """Where a connector is seated on a board of the panel: its own origin,
    in the panel's frame."""
    ox, oy = board_origin(column, row)
    cx, cy = CONNECTORS[key].centre
    return (ox + cx, oy + cy, 0.0)


# --- the trays (this example's) -------------------------------------------------
@dataclass(frozen=True)
class Tray:
    """A matrix tray: a plate the connectors stand on in rows, turned as they
    go into the board, so a connector is carried from its place in the tray
    to its board without turning. `pitch` is from one connector to the
    next, along the connectors' own X and Y; `border` is from the outermost
    outlines to the plate's edge."""

    key: str
    count: tuple[int, int]
    pitch: tuple[float, float]
    border: float = 12.0
    plate: float = 6.0

    @property
    def size(self) -> tuple[float, float]:
        """The plate's outline, along the connectors' X and Y."""
        sx, sy, _ = CONNECTORS[self.key].size
        return (sx + (self.count[0] - 1) * self.pitch[0] + 2 * self.border,
                sy + (self.count[1] - 1) * self.pitch[1] + 2 * self.border)

    def place(self, i: int, j: int) -> tuple[float, float, float]:
        """The (i, j)-th connector's origin in the tray's frame: origin at
        the middle of the plate's top face, the connectors' directions."""
        return ((i - (self.count[0] - 1) / 2) * self.pitch[0],
                (j - (self.count[1] - 1) / 2) * self.pitch[1], 0.0)

    def places(self) -> list[tuple[int, int]]:
        return [(i, j) for i in range(self.count[0]) for j in range(self.count[1])]


#: One panel's worth each. The pitch leaves 15 mm between a connector and the
#: next along the way its gripper closes — a finger is 8 mm thick where it
#: passes the next one and stands 3 mm off before it closes — and 9 mm the
#: other way.
TRAYS = {
    "rj45": Tray("rj45", (3, 3), (30.5, 30.5)),
    "usb3": Tray("usb3", (3, 3), (32.5, 22.5)),
    "usb2": Tray("usb2", (3, 3), (33.0, 22.5)),
    "header": Tray("header", (3, 3), (60.0, 20.0)),
    "poe": Tray("poe", (3, 3), (20.0, 14.0)),
}

# --- the fit (this example's) ----------------------------------------------------
#: How far off its holes a connector may be set down and still go in: the
#: pins' play in their holes, and — over the length of a row of pins — how far
#: round it may stand.
FIT = {"tolerance_mm": 0.15, "tilt_deg": 0.5, "turn_deg": 0.3}


def m(*lengths: float):
    """Millimetres to metres: one length, or a tuple of several."""
    return lengths[0] / 1e3 if len(lengths) == 1 else tuple(v / 1e3 for v in lengths)

"""What stands round the connector line's robots, as the factory tour shows it.

The conveyor's sheet-metal cover at the aisle, with a touch panel, a button
and labels a station; the portal over the line with its lights, cameras and
monitors; the operator at the end of the line; the machine the panels go on
to; the floor. Boxes and library shapes sized by eye from the tour — none
of it is on a drawing, and none of it is a figure the line is checked for.

The cover and the portal's frame stand where an arm could meet them, and
are in collision: the line is taught and baked with them there. The rest
is drawn, not collided.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import _tht_appearance as look
import botrail as bt
import tht_insertion_demo as cell

SHEET = (0.29, 0.33, 0.35)        # folded sheet metal
SCREEN = (0.04, 0.06, 0.10)
BEZEL = (0.13, 0.16, 0.17)
PAPER = (0.93, 0.93, 0.89)
BUTTON = (0.05, 0.22, 0.70)
MACHINE = (0.86, 0.87, 0.88)
FLOOR = (0.43, 0.46, 0.44)
WALL = (0.78, 0.79, 0.76)

SLOPE = math.radians(15.0)        # the cover falls toward the aisle
COVER = 0.280                     # ... this far down the slope
RISE = 0.025                      # its inner edge above the panel's top
PROFILE = 0.050                   # the portal's aluminium profile
HEADROOM = 2.000                  # under the portal's beams
#: Where the portal's frame stands across the line: behind the robots, between the trays of
#: neighbouring stations, and out over the cover's edge at the aisle.
REAR, FRONT, AISLE = -0.560, 0.140, 0.700


def pitched(angle: float) -> tuple:
    """Turned about the line's direction (+y): what faced up leans toward the aisle."""
    return (0.0, math.sin(angle / 2), 0.0, math.cos(angle / 2))


def drawn(scene: bt.Scene, name: str, size, position, color, quaternion=None) -> str:
    """A box that is a picture: nothing is planned round it."""
    scene.add_box(name, size, position, quaternion=quaternion, color=color)
    scene.set_obstacle_enabled(name, False)
    return name


@dataclass(frozen=True)
class Cover:
    """The cover's top sheet: where its inner edge is across the line."""

    edge: float

    def at(self, down: float, y: float, lift: float = 0.0) -> tuple:
        """A point `down` the slope from the inner edge, `lift` off the sheet."""
        return (self.edge + down * math.cos(SLOPE) + lift * math.sin(SLOPE), y,
                cell.BOARD_Z + RISE - down * math.sin(SLOPE) + lift * math.cos(SLOPE))


def cover(scene: bt.Scene, rail: float, y_from: float, y_to: float, *, maker: str) -> Cover:
    """The conveyor's cover from its aisle-side rail (`rail`: the rail's outer
    face) out and down to the aisle: a lip, the sloped top the operators'
    panels sit on, the skirt below it."""
    made = Cover(rail + 0.004)
    length, y = y_to - y_from, (y_from + y_to) / 2
    scene.add_box("cover/lip", (0.004, length, RISE - 0.004), (rail + 0.002, y, cell.BOARD_Z + 0.004 + (RISE - 0.004) / 2), color=SHEET)
    scene.add_box("cover/top", (COVER, length, 0.003), made.at(COVER / 2, y, -0.0015), quaternion=pitched(SLOPE), color=SHEET)
    foot = made.at(COVER, y)
    scene.add_box("cover/skirt", (0.003, length, foot[2] - 0.300), (foot[0] + 0.0015, y, (foot[2] + 0.300) / 2), color=SHEET)
    for part in ("lip", "top", "skirt"):
        scene.set_obstacle_material(f"cover/{part}", metalness=0.1, roughness=0.6)
    scene.set_part("cover", kind="group", manufacturer=maker, model=f"conveyor cover, sheet steel, {length:.1f} m",
                   category="structure.cover")
    return made


def desk(scene: bt.Scene, on: Cover, key: str, y: float, kind: str, bay: float, *, maker: str) -> None:
    """What an operator has in front of a station on the cover: a touch
    panel, a button, two labels. The emergency stop beside them is the
    line's own (`tht_insertion_line_demo.equip`)."""
    lean = pitched(SLOPE)
    drawn(scene, f"{key}/hmi/bezel", (0.170, 0.240, 0.012), on.at(0.135, y - 0.060, 0.006), BEZEL, lean)
    screen = drawn(scene, f"{key}/hmi/screen", (0.125, 0.195, 0.002), on.at(0.135, y - 0.060, 0.013), SCREEN, lean)
    look.apply(scene, screen, look.recipe, kind, quarter=True)
    scene.set_part(f"{key}/hmi", kind="group", manufacturer=maker, model="touch panel, 7-inch class", category="hmi.panel")
    scene.add_cylinder(f"{key}/button", 0.015, 0.014, on.at(0.190, y + 0.155, 0.007), quaternion=lean, color=BUTTON)
    scene.set_obstacle_enabled(f"{key}/button", False)
    drawn(scene, f"{key}/label/1", (0.100, 0.150, 0.0006), on.at(0.150, y - 0.330, 0.0003), PAPER, lean)
    drawn(scene, f"{key}/label/2", (0.060, 0.090, 0.0006), on.at(0.200, y - 0.200, 0.0003), PAPER, lean)
    for i, width in enumerate((0.110, 0.075, 0.092)):
        drawn(scene, f"{key}/label/legend_{i}", (0.003, width, 0.0004),
              on.at(0.137 + i * 0.014, y - 0.390 + width / 2, 0.0008), BEZEL, lean)
    drawn(scene, f"{key}/label/heading", (0.009, 0.125, 0.0004), on.at(0.117, y - 0.330, 0.0008), BUTTON, lean)

    # Two removable access panels in the skirt under each operator station.
    edge, _, top = on.at(COVER, y)
    face = edge + 0.006
    height = top - 0.330
    for side, offset in (('a', -bay / 4), ('b', bay / 4)):
        name = f"cover/{key}/door_{side}"
        cy = y + offset
        drawn(scene, name, (0.006, bay / 2 - 0.012, height), (face, cy, 0.320 + height / 2), (0.45, 0.48, 0.49))
        drawn(scene, f"{name}_latch", (0.006, 0.066, 0.023), (face + 0.006, cy, top - 0.062), BEZEL)
        for i in range(4):
            drawn(scene, f"{name}_vent_{i}", (0.003, 0.150, 0.006),
                  (face + 0.004, cy, 0.376 + i * 0.017), BEZEL)


def portal(scene: bt.Scene, frames: list[float], stations: list[tuple[float, str]], *, maker: str) -> None:
    """The portal over the line: a frame across it at every `frames` (between
    stations), rails along it at the top, and over every station a member
    that carries two lights and a camera, with a monitor under the rail at
    the aisle."""
    top = HEADROOM + PROFILE / 2

    def extrusion(name, length, centre, rotation=None):
        size = (PROFILE, PROFILE, length)
        post = scene.add_box(f"portal/{name}", size, centre, quaternion=rotation, color=cell.ALUMINIUM)
        bt.parts.appearance(scene, post, "tslot", size)

    for k, y in enumerate(frames):
        for name, x in (("rear", REAR), ("front", FRONT)):
            extrusion(f"post_{k + 1}_{name}", HEADROOM, (x, y, HEADROOM / 2))
            drawn(scene, f"portal/foot_{k + 1}_{name}", (0.11, 0.11, 0.012), (x, y, 0.008), BEZEL)
        extrusion(f"beam_{k + 1}", AISLE - REAR + PROFILE, ((REAR + AISLE) / 2, y, top), pitched(math.pi / 2))
    span = frames[-1] - frames[0] + PROFILE
    for name, x in (("rear", REAR), ("front", FRONT), ("aisle", AISLE)):
        extrusion(f"rail_{name}", span, (x, (frames[0] + frames[-1]) / 2, top + PROFILE),
                  (math.sqrt(0.5), 0, 0, math.sqrt(0.5)))
    for k, (y, kind) in enumerate(stations, 1):
        extrusion(f"member_{k}", AISLE - FRONT - PROFILE, ((FRONT + AISLE) / 2, y, top), pitched(math.pi / 2))
        drawn(scene, f"portal/light_rail_{k}", (0.042, 0.700, 0.025), (0.330, y, HEADROOM - 0.0125), BEZEL)
        for side, dy in (('a', -0.300), ('b', 0.300)):
            lamp = f"portal/light_{k}_{side}"
            drawn(scene, lamp, (0.160, 0.110, 0.034), (0.330, y + dy, HEADROOM - 0.042), BEZEL)
            drawn(scene, f"{lamp}_diffuser", (0.145, 0.095, 0.004), (0.330, y + dy, HEADROOM - 0.061), (0.98, 0.91, 0.76))
        drawn(scene, f"portal/camera_{k}", (0.051, 0.050, 0.054), (0.330, y, HEADROOM - 0.052), (0.13, 0.22, 0.25))
        lens = scene.add_cylinder(f"portal/lens_{k}", 0.018, 0.026, (0.330, y, HEADROOM - 0.092), color=SCREEN)
        scene.set_obstacle_enabled(lens, False)
        my, mz = y + 0.300, HEADROOM - 0.155
        drawn(scene, f"portal/monitor_mount_{k}", (0.030, 0.034, 0.212), (AISLE, my, HEADROOM - 0.052), BEZEL)
        drawn(scene, f"portal/monitor_arm_{k}", (0.095, 0.040, 0.040), (AISLE + 0.032, my, mz), BEZEL)
        angle = math.radians(102)
        lean = pitched(angle)
        drawn(scene, f"portal/monitor_{k}", (0.279, 0.448, 0.026), (AISLE + 0.080, my, mz), BEZEL, lean)
        glass = drawn(scene, f"portal/display_{k}", (0.263, 0.410, 0.004),
                      (AISLE + 0.080 + 0.015 * math.sin(angle), my, mz + 0.015 * math.cos(angle)), SCREEN, lean)
        look.apply(scene, glass, look.recipe, kind, quarter=True, scale=2.1)
    scene.set_part("portal", kind="group", manufacturer=maker, category="structure.frame",
                   model=f"portal, {PROFILE * 1e3:.0f} mm aluminium profile, {len(frames) - 1} bays, with lights, cameras and monitors")


def operator(scene: bt.Scene, y: float) -> None:
    """The operator at the end of the line, at the conveyor: who sets what the
    robots leave, and looks every panel over."""
    bt.parts.person(scene, "operator", (-0.215, y), height=1.72, yaw=0.0, pose="reach", color=(0.90, 0.90, 0.92))


def machine(scene: bt.Scene, y: float, across: float) -> None:
    """Where the panels go on to: the machine that solders the connectors'
    pins from below — an outline, with the mouth the conveyor feeds."""
    scene.add_box("solder/body", (1.100, 1.500, 1.450), (across, y + 0.750, 0.725), color=MACHINE)
    drawn(scene, "solder/gasket", (0.012, 0.980, 0.445), (across + 0.556, y + 0.750, 1.080), BEZEL)
    drawn(scene, "solder/window", (0.004, 0.950, 0.420), (across + 0.564, y + 0.750, 1.080), (0.072, 0.145, 0.155))
    drawn(scene, "solder/door_pull", (0.028, 0.185, 0.022), (across + 0.566, y + 1.115, 0.816), BEZEL)
    for i in range(6):
        drawn(scene, f"solder/intake_{i}", (0.004, 0.260, 0.012),
              (across + 0.552, y + 0.310, 0.290 + i * 0.025), BEZEL)
    drawn(scene, "solder/mouth", (0.330, 0.004, 0.110), (across, y - 0.002, cell.BOARD_Z + 0.020), SCREEN)
    drawn(scene, "solder/hood", (0.365, 0.065, 0.020), (across, y - 0.0325, cell.BOARD_Z + 0.085), cell.ALUMINIUM)


def hall(scene: bt.Scene, x: tuple, y: tuple, height: float = 3.6) -> None:
    """The shop round the line: its floor, the wall behind the robots and the
    wall the line runs toward. The aisle's side and the roof are left open —
    that is where the line is looked at from."""
    drawn(scene, "hall/floor", (x[1] - x[0], y[1] - y[0], 0.002), ((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, 0.001), FLOOR)
    drawn(scene, "hall/wall_rear", (0.020, y[1] - y[0], height), (x[0] - 0.010, (y[0] + y[1]) / 2, height / 2), WALL)
    drawn(scene, "hall/wall_end", (x[1] - x[0], 0.020, height), ((x[0] + x[1]) / 2, y[1] + 0.010, height / 2), WALL)
    for name, z, depth in (("kick_plate", 0.090, 0.180), ("service_duct", 2.38, 0.100)):
        drawn(scene, f"hall/{name}", (0.040, y[1] - y[0], depth), (x[0] + 0.020, (y[0] + y[1]) / 2, z), cell.ALUMINIUM)
    bt.parts.marking(scene, "hall/aisle_edge", line=((AISLE + 0.60, y[0]), (AISLE + 0.60, y[1])), width=0.045, floor=0.002)

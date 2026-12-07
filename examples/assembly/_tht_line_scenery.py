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

import botrail as bt
import tht_insertion_demo as cell

SHEET = (0.30, 0.32, 0.34)        # painted sheet metal
SCREEN = (0.04, 0.06, 0.10)
BEZEL = (0.80, 0.81, 0.82)
PAPER = (0.93, 0.93, 0.89)
BUTTON = (0.05, 0.22, 0.70)
MACHINE = (0.86, 0.87, 0.88)
FLOOR = (0.66, 0.67, 0.68)
WALL = (0.90, 0.91, 0.92)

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


def desk(scene: bt.Scene, on: Cover, key: str, y: float, *, maker: str) -> None:
    """What an operator has in front of a station on the cover: a touch
    panel, a button, two labels. The emergency stop beside them is the
    line's own (`tht_insertion_line_demo.equip`)."""
    lean = pitched(SLOPE)
    drawn(scene, f"{key}/hmi/bezel", (0.170, 0.240, 0.012), on.at(0.135, y - 0.060, 0.006), BEZEL, lean)
    drawn(scene, f"{key}/hmi/screen", (0.125, 0.195, 0.002), on.at(0.135, y - 0.060, 0.013), SCREEN, lean)
    scene.set_part(f"{key}/hmi", kind="group", manufacturer=maker, model="touch panel, 7-inch class", category="hmi.panel")
    scene.add_cylinder(f"{key}/button", 0.015, 0.014, on.at(0.190, y + 0.155, 0.007), quaternion=lean, color=BUTTON)
    scene.set_obstacle_enabled(f"{key}/button", False)
    drawn(scene, f"{key}/label/1", (0.100, 0.150, 0.0006), on.at(0.150, y - 0.330, 0.0003), PAPER, lean)
    drawn(scene, f"{key}/label/2", (0.060, 0.090, 0.0006), on.at(0.200, y - 0.200, 0.0003), PAPER, lean)


def portal(scene: bt.Scene, frames: list[float], stations: list[float], *, maker: str) -> None:
    """The portal over the line: a frame across it at every `frames` (between
    stations), rails along it at the top, and over every station a member
    that carries two lights and a camera, with a monitor under the rail at
    the aisle."""
    top = HEADROOM + PROFILE / 2
    for k, y in enumerate(frames):
        for name, x in (("rear", REAR), ("front", FRONT)):
            scene.add_box(f"portal/post_{k + 1}_{name}", (PROFILE, PROFILE, HEADROOM), (x, y, HEADROOM / 2), color=cell.ALUMINIUM)
        scene.add_box(f"portal/beam_{k + 1}", (AISLE - REAR + PROFILE, PROFILE, PROFILE), ((REAR + AISLE) / 2, y, top),
                      color=cell.ALUMINIUM)
    span = frames[-1] - frames[0] + PROFILE
    for name, x in (("rear", REAR), ("front", FRONT), ("aisle", AISLE)):
        scene.add_box(f"portal/rail_{name}", (PROFILE, span, PROFILE), (x, (frames[0] + frames[-1]) / 2, top + PROFILE),
                      color=cell.ALUMINIUM)
    for k, y in enumerate(stations):
        scene.add_box(f"portal/member_{k + 1}", (AISLE - FRONT - PROFILE, PROFILE, PROFILE), ((FRONT + AISLE) / 2, y, top),
                      color=cell.ALUMINIUM)
        for side in (-1.0, 1.0):
            bt.parts.shaped_box(scene, f"portal/light_{k + 1}_{'ab'[side > 0]}", "highbay", (0.240, 0.240, 0.110),
                                (0.330, y + side * 0.300, HEADROOM - 0.055))
        drawn(scene, f"portal/camera_{k + 1}", (0.050, 0.050, 0.090), (0.330, y, HEADROOM - 0.045), SCREEN)
        drawn(scene, f"portal/monitor_{k + 1}", (0.030, 0.460, 0.270), (AISLE - 0.020, y + 0.300, HEADROOM - 0.170), SCREEN,
              pitched(math.radians(-15.0)))
    for name in scene.obstacle_names:
        if name.startswith("portal/") and name.split("/")[1].split("_")[0] in ("post", "beam", "rail", "member"):
            scene.set_obstacle_material(name, metalness=0.6, roughness=0.45)
    scene.set_part("portal", kind="group", manufacturer=maker, category="structure.frame",
                   model=f"portal, {PROFILE * 1e3:.0f} mm aluminium profile, {len(frames) - 1} bays, with lights, cameras and monitors")


def operator(scene: bt.Scene, y: float) -> None:
    """The operator at the end of the line, at the conveyor: who sets what the
    robots leave, and looks every panel over."""
    bt.parts.person(scene, "operator", (-0.080, y), height=1.72, yaw=0.0, pose="reach", color=(0.90, 0.90, 0.92))


def machine(scene: bt.Scene, y: float, across: float) -> None:
    """Where the panels go on to: the machine that solders the connectors'
    pins from below — an outline, with the mouth the conveyor feeds."""
    scene.add_box("solder/body", (1.100, 1.500, 1.450), (across, y + 0.750, 0.725), color=MACHINE)
    drawn(scene, "solder/window", (0.004, 0.950, 0.420), (across + 0.552, y + 0.750, 1.080), SCREEN)
    drawn(scene, "solder/mouth", (0.330, 0.004, 0.110), (across, y - 0.002, cell.BOARD_Z + 0.020), SCREEN)


def hall(scene: bt.Scene, x: tuple, y: tuple, height: float = 3.6) -> None:
    """The shop round the line: its floor, the wall behind the robots and the
    wall the line runs toward. The aisle's side and the roof are left open —
    that is where the line is looked at from."""
    drawn(scene, "hall/floor", (x[1] - x[0], y[1] - y[0], 0.002), ((x[0] + x[1]) / 2, (y[0] + y[1]) / 2, 0.001), FLOOR)
    drawn(scene, "hall/wall_rear", (0.020, y[1] - y[0], height), (x[0] - 0.010, (y[0] + y[1]) / 2, height / 2), WALL)
    drawn(scene, "hall/wall_end", (x[1] - x[0], 0.020, height), ((x[0] + x[1]) / 2, y[1] + 0.010, height / 2), WALL)

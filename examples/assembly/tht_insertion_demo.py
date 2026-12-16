"""Through-hole insertion by a dual-arm robot: one station of a connector line.

A panel of nine single-board computers stops on an edge conveyor in front
of a dual-arm robot. The robot takes the tall connectors a reflow oven
cannot place — a USB 3.0 stack with its left arm, a USB 2.0 stack with its
right — out of the matrix trays at its sides and sets one of each into
every board; the panel then indexes on, toward the solder that is applied
from below. The scene follows a published factory tour of such a line
(robots at this step, four in a row); what the tour does not show — the
panel, the trays, who places what, the timing — is this example's own, and
the board's dimensions are in `_sbc_board.py`. The four in a row are
`tht_insertion_line_demo.py`, built of this station.

The robot is an ABB IRB 14000 "YuMi" with a Smart Gripper on each arm, both
from the catalog as reference models. It is *one* robot of two arms, and
the cell is three programs:

    station   the conveyor: index the panel in, hold it while the arms
              work, index it out — and the arbiter between the arms
    left      the left arm: nine USB 3.0 stacks, tray to board
    right     the right arm: nine USB 2.0 stacks, tray to board

Each insertion is `bt.assembly.place(..., group=arm)`. Both arms set into
the same panel, so a carry waits for its turn: the arm raises a request as
it lifts its connector (`announce`), the station grants one arm at a time,
and the carry is admitted by the grant and the panel being in place
(`enter`) — rows on the interlock table. The arms pick in parallel and
insert in turn. `--clash` leaves the arbiter out: the arms then meet over
the panel, and the bake stops there with the time and the links.

What the bake is checked for: every connector within the fit's tolerance of
its holes (`bt.assembly.fit_report`: offset, height, tilt and which way
round), the panel carrying all eighteen on when it leaves, no arm in the
conveyor's space while it moves, and — the result replayed tick by tick —
the robot touching nothing but the connector in its own hand.

Two things the geometry decides. The gripper's own fingers are 8 mm thick
where they pass a neighbouring connector and the connectors stand 4.4 to
4.9 mm apart, so a USB stack is taken by its front and back faces, not by
its sides. And every move is a straight line — up, across, down — through
a gate beside the panel: a move interpolated in joints sags into the
connectors already standing in the panel, and the straight line from a
tray to the panel cuts the robot's own corner.

Run with:  python examples/assembly/tht_insertion_demo.py [out.usdc] [--studio] [--clash]
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import _sbc_board as board
import _tht_appearance as look
import botrail as bt

A = bt.assembly
S = bt.seq

YUMI = "abb/irb14000/irb14000-05-05/r1"
GRIPPER = "abb/smart-gripper/servo/r1"
ROBOT = "yumi"
LEFT, RIGHT = "left", "right"
ARMS = (LEFT, RIGHT)
SIDE = {LEFT: 1.0, RIGHT: -1.0}       # which way along the line an arm's own side lies
#: What each arm sets, here.
KIND = {LEFT: "usb3", RIGHT: "usb2"}

# --- a station (metres; its robot stands at the origin, +x toward the aisle,
# +y to its left — the way the line runs; z = 0 is the floor) ---------------
MOUNT = 0.930                 # the bench top: the robot's mounting plane
BOARD_Z = MOUNT + 0.020       # the panel's top face, on the conveyor's belts
#: The panel's corner (its frame's origin) where it stops: its X — the end the
#: connectors are at — points down the line (+y), its Y toward the robot
#: (-x). It stops with its connector rows centred on the robot.
PANEL_AT = (0.418, -0.1785)
PITCH = 0.450                 # one index of this station's conveyor: in from upstream, out downstream
BELT_SPEED = 0.25
TRAY_Z = MOUNT + 0.040        # the trays' top face
TRAY_FRONT = 0.155            # the trays' edge toward the line; an arm's second tray stands behind its first
TRAY_Y = 0.375                # their middle, out to the robot's side
TRAY_GAP = 0.012
#: The conveyor: between its rails, and the length of this station's.
LINE_X = (0.190, 0.450)
LINE_Y = (-0.720, 0.720)
#: An arm is low over the line when its fingers reach into this slab over the
#: panel where it stops: from clear of the connectors standing in it down to a
#: finger's reach of them.
LINE_LOW = (0.020, 0.030)
#: Where an arm stands by with a connector in hand: over the line, off the
#: panel's end on its own side (x, and how far out along the line).
GATE = (0.240, 0.270)
BIN = (0.090, 0.055, 0.040)   # a reject bin: along x, along the line, high

# --- the grasp ---------------------------------------------------------------
GRIP_H = 0.014                # the tool centre point above a connector's seat while it is held:
                              # the fingertips then stand 1.9 mm clear of the board
HOVER = 0.040                 # how far above a grasp the arm arrives and leaves
FINGER_ROOM = 0.003           # how far each finger stands off a connector's face before it closes
FINGER_SPEED = 0.025          # the gripper's, m/s a finger
DOWN = (1.0, 0.0, 0.0, 0.0)   # tool +Z at the floor
QUARTER = (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))   # the panel's and the connectors' frame in the world
#: How the tool is turned about the vertical for each grip (`board.Connector.grip`):
#: the fingers close along the connectors' X — the line's direction — or across it.
YAW = {"x": {LEFT: math.pi / 2, RIGHT: -math.pi / 2}, "y": {LEFT: 0.0, RIGHT: 0.0}}

#: The postures an arm is taught from, by axis (degrees): elbow out, wrist
#: bent forward — the branch whose gripper stays clear of its own forearm —
#: over the panel, and over the trays beside the robot. The left arm's are
#: the right arm's mirrored.
WORK = {1: 80.0, 2: -75.0, 7: -113.0, 3: 25.0, 4: -150.0, 5: 60.0, 6: 0.0}
STOCK = {1: 36.0, 2: -88.0, 7: -110.0, 3: 16.0, 4: -150.0, 5: 16.0, 6: -50.0}
MIRRORED = {1: -1, 2: 1, 7: -1, 3: 1, 4: -1, 5: 1, 6: -1}
#: The robot's calibration position: where the arms rest, folded, between panels.
REST = {1: 0.0, 2: -130.0, 7: -135.0, 3: 30.0, 4: 0.0, 5: 40.0, 6: 0.0}

#: Where the studio opens: from the aisle, looking down the line at the robot.
VIEW = ((1.55, -1.05, 1.75), (0.22, 0.0, MOUNT + 0.08))

# --- how things are drawn -----------------------------------------------------
GREEN = (0.05, 0.42, 0.20)            # a board's solder mask
WEB = (0.03, 0.26, 0.13)              # the panel between and round the boards
SHELL = (0.80, 0.81, 0.82)            # a shielded connector's shell
BLACK = (0.07, 0.07, 0.08)            # a pin header's body
TRAY = (0.13, 0.14, 0.16)
BLUE = (0.10, 0.22, 0.45)
BENCH = (0.84, 0.85, 0.86)            # the robot's stand, in the robot's own colour
ALUMINIUM = (0.66, 0.68, 0.70)
BELT = (0.10, 0.10, 0.11)
RED = (0.72, 0.08, 0.08)
#: A connector's colour, and how metallic and how rough its surface is.
LOOK = {"rj45": (SHELL, 0.35, 0.40), "usb3": (SHELL, 0.35, 0.40), "usb2": (SHELL, 0.35, 0.40),
        "header": (BLACK, 0.0, 0.6), "poe": (BLACK, 0.0, 0.6)}
#: A tray's colour: the pin headers come in blue ones.
TRAYS = {"header": BLUE, "poe": BLUE}


def zrot(angle: float) -> tuple:
    return (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))


def q_mul(a, b) -> tuple:
    """The Hamilton product a ⊗ b, quaternions as (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def on_panel(point_mm, y: float = 0.0) -> tuple:
    """A point of the panel's frame (mm), in the world, with the panel standing
    at the station whose robot is `y` along the line."""
    px, py, pz = board.m(*point_mm)
    return (PANEL_AT[0] - py, y + PANEL_AT[1] + px, BOARD_Z + pz)


def panel_box(y: float = 0.0) -> tuple:
    """A panel's size and middle as a box, standing at the station at `y`."""
    along, across = board.m(*board.panel_size())         # along the line (y), across it (x)
    thick = board.m(board.THICKNESS)
    return (across, along, thick), (PANEL_AT[0] - across / 2, y + PANEL_AT[1] + along / 2, BOARD_Z - thick / 2)


def connector(scene: bt.Scene, name: str, kind: str, middle) -> str:
    """One grippable body, with its shell or pin strip in the same local frame."""
    color, metalness, roughness = LOOK[kind]
    scene.add_box(name, board.m(*board.CONNECTORS[kind].size), middle, quaternion=QUARTER, color=color)
    scene.set_obstacle_material(name, metalness=metalness, roughness=roughness)
    look.apply(scene, name, look.connector, kind, offset=(0, 0, -board.m(board.CONNECTORS[kind].height) / 2))
    return name


def panel(scene: bt.Scene, name: str, y: float = 0.0, boards: str = "boards") -> list[str]:
    """A panel standing at the station at `y`: the box the conveyor carries
    and the connectors go into — and its nine boards drawn on it, plates a
    hair proud of it and out of collision, that ride along (`<boards>/..`).
    Returns every name, the panel's first."""
    size, middle = panel_box(y)
    names = [scene.add_box(name, size, middle, color=WEB)]
    look.apply(scene, name, look.carrier, quarter=True, offset=(size[0] / 2, -size[1] / 2, 0))
    bx, by = board.m(*board.BOARD)
    for column, row in board.boards():
        ox, oy = board.board_origin(column, row)
        at = on_panel((ox + board.BOARD[0] / 2, oy + board.BOARD[1] / 2, 0.0), y)
        names.append(scene.add_box(f"{boards}/{column}{row}", (by, bx, 0.0004), at, color=GREEN))
        scene.set_obstacle_enabled(names[-1], False)
        look.apply(scene, names[-1], look.pcb, quarter=True, offset=(by / 2, -bx / 2, 0))
    return names


@dataclass(frozen=True)
class Job:
    """One connector an arm sets: which kind, into which board of the panel."""

    kind: str
    column: int
    row: int


@dataclass
class Station:
    """One robot's place on a line: where it stands along it, what its things
    are called, and what each arm sets, in order (`jobs`). Building and
    teaching it fill in the rest — the connectors by name, where each waits
    in its tray and where it is to stand, and the fits its programs make."""

    jobs: dict[str, list[Job]]
    key: str = ""                         # what its names begin with: nothing alone, "st2" on a line
    y: float = 0.0                        # where its robot stands along the line
    robot: str = ROBOT
    panel: str = "panel"                  # the panel that stands in front of it while it works
    stock: dict[str, list[str]] = field(default_factory=dict)        # arm -> what else stands in its trays
    last: dict[str, tuple] = field(default_factory=dict)             # arm -> the place of its first tray that is emptied last
    parts: dict[str, list[str]] = field(default_factory=dict)        # arm -> its connectors, in the order it sets them
    kind: dict[str, str] = field(default_factory=dict)               # connector -> its kind
    seats: dict[str, tuple] = field(default_factory=dict)            # connector -> where its body's middle stands, seated
    picks: dict[str, tuple] = field(default_factory=dict)            # connector -> where it waits in its tray
    trays: dict[str, dict[str, str]] = field(default_factory=dict)   # arm -> kind -> that tray's name
    standby: dict[str, list[float]] = field(default_factory=dict)    # arm -> the robot's joints with that arm standing by
    placements: dict[str, list] = field(default_factory=dict)        # arm -> its fits, in order

    def name(self, what: str) -> str:
        """A thing or a signal of this station."""
        return f"{self.key}/{what}" if self.key else what

    def program(self, arm: str) -> str:
        """The arm's program, and what its taught motions begin with."""
        return f"{self.key}_{arm}" if self.key else arm

    def opening(self, part: str, room: float = 0.0) -> float:
        """How far each finger stands from the middle of a gripper holding
        `part` — or `room` off its faces, before it closes."""
        return board.m(board.CONNECTORS[self.kind[part]].gripped) / 2 + room

    def yaw(self, arm: str, part: str) -> float:
        return YAW[board.CONNECTORS[self.kind[part]].grip][arm]


@dataclass
class Cell:
    """What the programs and the checks need of the one-station cell."""

    scene: bt.Scene
    robot: bt.Robot
    station: Station

    parts = property(lambda self: self.station.parts)
    seats = property(lambda self: self.station.seats)
    picks = property(lambda self: self.station.picks)
    placements = property(lambda self: self.station.placements)


# ---------------------------------------------------------------------- build
def tooled_robot() -> bt.Robot:
    """The catalog robot with a catalog gripper on each arm: one model of two
    planning groups, each tipped at its gripper's tool centre point."""
    gripper = bt.Robot.from_catalog(GRIPPER)
    robot = bt.Robot.from_catalog(YUMI)
    for arm in ARMS:
        robot = robot.attach_tool(gripper, group=arm, prefix=f"{arm}_gripper_")
    return robot


def finger(arm: str) -> str:
    return f"{arm}_gripper_finger_joint"


def posture(robot: bt.Robot, by_axis: dict[str, dict[int, float]], fingers: dict[str, float]) -> list[float]:
    """Joint positions from each arm's axis angles (degrees) and finger openings (m)."""
    q = []
    for name in robot.joint_names:
        arm = name.split("_", 1)[0]
        if "_joint_" in name and "finger" not in name:
            q.append(math.radians(by_axis[arm][int(name.rsplit("_", 1)[1])]))
        else:
            q.append(fingers[arm])
    return q


def mirrored(by_axis: dict[int, float]) -> dict[int, float]:
    return {axis: MIRRORED[axis] * value for axis, value in by_axis.items()}


def pockets(tray: board.Tray) -> list[tuple[int, int]]:
    """A tray's places in the order they are emptied: the row toward the line first."""
    return sorted(tray.places(), key=lambda place: (place[1], place[0]))


def build_station(scene: bt.Scene, st: Station) -> None:
    """The bench its robot stands on, the trays at the robot's sides with what
    each arm is to set standing in them, and a sensor an arm that says the
    arm is low over the line."""
    def place(middles: dict, kind: str, k: int) -> tuple:
        """The middle of the connector in a tray's `k`-th place. The trays lie the way the panel
        does: a connector is carried to its board without turning."""
        px, py, _ = board.m(*board.TRAYS[kind].place(*pockets(board.TRAYS[kind])[k]))
        return (middles[kind][0] - py, middles[kind][1] + px, TRAY_Z + board.m(board.CONNECTORS[kind].height) / 2)

    bench = st.name("bench")
    scene.add_box(bench, (0.60, 0.52, MOUNT), (-0.125, st.y, MOUNT / 2), color=BENCH)
    scene.allow_link_obstacle_contact("base_link", bench, robot=st.robot)
    count: dict[str, int] = {}
    for arm in ARMS:
        st.parts[arm], st.trays[arm], st.stock[arm] = [], {}, []
        y = st.y + SIDE[arm] * TRAY_Y
        # A bin beside the robot's foot for what an arm cannot seat: the tour shows them
        # red. A box to the planner, drawn as a tote.
        bin_ = scene.add_box(st.name(f"bin/{arm}"), BIN, (0.130, st.y + SIDE[arm] * 0.2325, MOUNT + BIN[2] / 2), color=RED)
        bt.parts.appearance(scene, bin_, "tote", BIN, tint=True)
        # A tray a kind, the first at the line and the next behind it, on one stand.
        middles, edge, widest = {}, TRAY_FRONT, 0.0
        for kind in dict.fromkeys(job.kind for job in st.jobs[arm]):
            tray = board.TRAYS[kind]
            along, across = board.m(*tray.size)          # along the connectors' X (the world's y), and their Y
            plate = board.m(tray.plate)
            middles[kind] = (edge - across / 2, y)
            st.trays[arm][kind] = st.name(f"tray/{arm}_{kind}")
            scene.add_box(st.trays[arm][kind], (across, along, plate), (edge - across / 2, y, TRAY_Z - plate / 2),
                          color=TRAYS.get(kind, TRAY))
            look.apply(scene, st.trays[arm][kind], look.tray, kind, quarter=True)
            edge, widest = edge - across - TRAY_GAP, max(widest, along)
        if middles:
            depth = TRAY_FRONT - edge - TRAY_GAP + 0.020
            stand = scene.add_box(st.name(f"tray_stand/{arm}"), (depth, widest + 0.020, TRAY_Z - plate),
                                  (TRAY_FRONT + 0.010 - depth / 2, y, (TRAY_Z - plate) / 2), color=ALUMINIUM)
            scene.set_obstacle_material(stand, metalness=0.6, roughness=0.45)

        taken: dict[str, int] = {}
        for job in st.jobs[arm]:
            count[job.kind] = count.get(job.kind, 0) + 1
            name = connector(scene, st.name(f"{job.kind}_{count[job.kind]}"), job.kind,
                             place(middles, job.kind, taken.get(job.kind, 0)))
            taken[job.kind] = taken.get(job.kind, 0) + 1
            ox, oy, oz = on_panel(board.seat(job.kind, job.column, job.row), st.y)
            st.kind[name] = job.kind
            st.picks[name] = scene.obstacle_pose(name)[0]
            st.seats[name] = (ox, oy, oz + board.m(board.CONNECTORS[job.kind].height) / 2)
            st.parts[arm].append(name)
        # The rest of each tray, full: what the fingers have to pass between, and stay where they are.
        for kind, used in taken.items():
            for k in range(used, len(pockets(board.TRAYS[kind]))):
                st.stock[arm].append(connector(scene, st.name(f"stock/{arm}_{kind}_{k + 1}"), kind, place(middles, kind, k)))
        if taken:
            first = next(iter(taken))
            st.last[arm] = place(middles, first, len(pockets(board.TRAYS[first])) - 1)
        # An arm low over the panel — low enough to meet what stands in it: a slab over the panel's
        # stop that whatever of the arm is lower has to cross. Anywhere else over the line an arm
        # travels above it. One sensor an arm: a zone says somebody, not who.
        (across, along, _thick), (x, y_, _z) = panel_box(st.y)
        scene.add_zone_sensor(st.name(f"{arm}/in_line"), position=(x, y_, BOARD_Z + (LINE_LOW[0] + LINE_LOW[1]) / 2),
                              size=(across, along, LINE_LOW[1] - LINE_LOW[0]), watch=[], watch_groups=[(st.robot, arm)])
        for signal in ("request", "request_end", "grant", "grant_end", "done"):
            scene.define_signal(st.name(f"{arm}/{signal}"))


def conveyor(scene: bt.Scene, y_from: float, y_to: float, legs: tuple) -> tuple:
    """The edge conveyor from `y_from` to `y_to`: two rails, a belt on each
    rail's ledge, legs at `legs` — and the device that runs it. Returns the
    line's middle across (x) and the panel's edges there."""
    (across, _along, thick), (middle, _, _) = panel_box()
    near, far = middle - across / 2, middle + across / 2            # the panel's edges, across the line
    length, y = y_to - y_from, (y_from + y_to) / 2
    for side, edge, out in (("near", near, -1.0), ("far", far, 1.0)):
        # A rail stands outside the panel's edge, its top a lip above the panel; the belt runs inside it.
        rail = scene.add_box(f"conveyor/rail_{side}", (0.026, length, 0.060),
                             (edge + out * (0.002 + 0.013), y, BOARD_Z + 0.004 - 0.030), color=ALUMINIUM)
        scene.set_obstacle_material(rail, metalness=0.6, roughness=0.45)
        scene.add_box(f"conveyor/belt_{side}", (0.008, length, 0.006),
                      (edge - out * 0.003, y, BOARD_Z - thick - 0.003), color=BELT)
    for k, at in enumerate(legs):
        for side, x in (("near", near - 0.015), ("far", far + 0.015)):
            scene.add_box(f"conveyor/leg_{k + 1}_{side}", (0.040, 0.040, BOARD_Z - 0.056),
                          (x, at, (BOARD_Z - 0.056) / 2), color=ALUMINIUM)
        scene.add_box(f"conveyor/tie_{k + 1}", (across + 0.070, 0.040, 0.040),
                      (middle, at, BOARD_Z - 0.056 - 0.020), color=ALUMINIUM)
    # The belts carry what lies between them at the panel's height: a panel, and every connector
    # standing in it. A connector still in a gripper is the arm's. The zone stops short of the
    # belts' own boxes — a conveyor moves whatever has its origin inside.
    scene.add_conveyor("conveyor", zone_position=(middle, y, BOARD_Z + 0.004),
                       zone_size=(across - 0.024, length, 0.030), velocity=(0.0, BELT_SPEED, 0.0), running=False)
    return middle, near, far


def in_place(scene: bt.Scene, st: Station, panels: list[str]) -> str:
    """The sensor at the station's stop: a panel's leading edge there."""
    (_across, along, _thick), (middle, _, _) = panel_box()
    name = st.name("panel/in_place")
    scene.add_zone_sensor(name, position=(middle, st.y + PANEL_AT[1] + along - 0.004, BOARD_Z),
                          size=(0.02, 0.004, 0.02), watch=panels)
    return name


def build() -> Cell:
    robot = tooled_robot()
    scene = bt.Scene(robot, base_position=(0.0, 0.0, MOUNT), name=ROBOT)
    st = Station(jobs={arm: [Job(KIND[arm], column, row) for column, row in board.boards()] for arm in ARMS})
    cell = Cell(scene, robot, st)
    build_station(scene, st)
    conveyor(scene, *LINE_Y, legs=(-0.56, 0.56))
    # The panel, a pitch up the line.
    panel(scene, st.panel, -PITCH)
    in_place(scene, st, [st.panel])
    for signal in ("station/work", "station/done"):
        scene.define_signal(signal)
    rest = {RIGHT: REST, LEFT: mirrored(REST)}
    scene.set_joint_positions(posture(robot, rest, {arm: st.opening(st.parts[arm][0], FINGER_ROOM) for arm in ARMS}))
    return cell


# ---------------------------------------------------------------------- teach
def teach(scene: bt.Scene, robot: bt.Robot, st: Station, *, loop: bool = False) -> None:
    """Every pose of both arms of a station, solved against the arm's own
    kinematics with the cell as it stands — the panel in front of the robot,
    whatever already stands in it: over a connector in its tray and down
    onto it, over its seat and down into the board, and the gate beside the
    panel. Each is the solution nearest the posture the arm is taught from
    that touches nothing; a descent continues from the pose above it, so it
    stays a straight line the arm can follow. The other arm is at rest
    meanwhile.

    The motions are straight lines throughout: up, across, down. A move
    interpolated in joints between two poses over the panel sags tens of
    millimetres on the way — into the connectors already standing there —
    and the straight line from a tray to the panel cuts across the robot's
    own corner, hence the gate. An arm is back at its gate before it gives
    up its turn: the other arm's carry is planned against where this one
    stands at that moment.

    The arms come from rest and go back to it; with `loop` they begin
    standing by over their trays and go back there instead — one takt of
    many."""
    names = robot.joint_names
    rest = {RIGHT: REST, LEFT: mirrored(REST)}
    travel = TRAY_Z + GRIP_H + HOVER        # the height an arm crosses at, tray to panel

    def at(arm: str, position, yaw: float, opening: float, *seeds) -> list[float]:
        other = RIGHT if arm == LEFT else LEFT
        resting = posture(robot, rest, {arm: opening, other: opening})
        found = None
        for by_axis in (WORK, STOCK):
            seeds += (posture(robot, {**rest, arm: by_axis if arm == RIGHT else mirrored(by_axis)},
                              {arm: opening, other: opening}),)
        for seed in seeds:
            q = list(resting)
            for joint in robot.group(arm).joints:
                q[names.index(joint)] = seed[names.index(joint)]
            scene.set_joint_positions(q, robot=st.robot)
            result = scene.set_tcp_target(position, q_mul(zrot(yaw), DOWN), robot=st.robot, group=arm)
            if not result.converged:
                found = found or f"{result.pos_error * 1e3:.1f} mm short"
                continue
            # Nothing in the cell may touch: on a line the other robots stand at rest meanwhile.
            touching = scene.check_collisions()
            if not touching:
                return list(scene.joint_positions_of(st.robot))
            found = "it touches " + ", ".join(sorted({f"{a[1]} x {b[1]}" for a, b in touching}))
        where = tuple(round(v, 3) for v in position)
        raise RuntimeError(f"the {arm} arm of `{st.robot}` cannot be taught at {where}: {found}")

    def move(motion: str, arm: str, q: list[float], line: bool = True) -> None:
        scene.add_segment(motion, goal=q, kind="cartesian_line" if line else "joint", robot=st.robot, group=arm)

    before = list(scene.joint_positions_of(st.robot))
    for arm in ARMS:
        if not st.parts[arm]:
            continue
        stem, first = st.program(arm), st.parts[arm][0]
        # Standing by: over its own first tray, out of the line's space.
        x, y, _ = scene.obstacle_pose(st.trays[arm][st.kind[first]])[0]
        standby = at(arm, (x, y, travel), st.yaw(arm, first), st.opening(first, FINGER_ROOM))
        st.standby[arm] = standby
        # The gate: over the line, off the panel's end on the arm's own side. It waits its turn
        # here with a connector in hand, and is out of the other arm's way here.
        gates: dict[float, list[float]] = {}
        here = None                          # the gate the arm stands at, once it has been to one
        for name in st.parts[arm]:
            yaw, room = st.yaw(arm, name), st.opening(name, FINGER_ROOM)
            if yaw not in gates:
                gates[yaw] = at(arm, (GATE[0], st.y + SIDE[arm] * GATE[1], travel), yaw, room, standby)
            gate = gates[yaw]
            (x, y, z), (sx, sy, sz) = st.picks[name], st.seats[name]
            grip = GRIP_H - board.m(board.CONNECTORS[st.kind[name]].height) / 2    # the tool centre point above its middle
            over_pick = at(arm, (x, y, travel), yaw, room, gate, standby)
            pick = at(arm, (x, y, z + grip), yaw, room, over_pick)
            over_seat = at(arm, (sx, sy, sz + grip + HOVER), yaw, room, gate)
            seat = at(arm, (sx, sy, sz + grip), yaw, room, over_seat)
            base = name.rsplit("/", 1)[-1]
            if here is not None and here is not gate:
                move(f"{stem}_over_{base}", arm, gate)      # turned for another kind of connector
            move(f"{stem}_over_{base}", arm, over_pick)
            move(f"{stem}_onto_{base}", arm, pick)
            move(f"{stem}_lift_{base}", arm, over_pick)
            move(f"{stem}_lift_{base}", arm, gate)
            move(f"{stem}_carry_{base}", arm, over_seat)
            move(f"{stem}_seat_{base}", arm, seat)
            move(f"{stem}_clear_{base}", arm, over_seat)
            move(f"{stem}_clear_{base}", arm, gate)
            here = gate
        if loop:
            # Back to where it stood by.
            if here is not gates[st.yaw(arm, first)]:
                move(f"{stem}_home", arm, gates[st.yaw(arm, first)])
            move(f"{stem}_home", arm, standby)
        else:
            # From rest, and back to it: the two moves that are not lines.
            move(f"{stem}_standby", arm, standby, line=False)
            move(f"{stem}_rest", arm, posture(robot, rest, {a: st.opening(first, FINGER_ROOM) for a in ARMS}), line=False)
    scene.set_joint_positions(before, robot=st.robot)


# ------------------------------------------------------------------- programs
def set_connectors(sq, st: Station, arm: str, *, turns: bool = True, ends: bool = False, when=None) -> None:
    """Appends to the arm's program `sq` one fit a connector, in order. With
    `turns` each carry asks for the panel as it lifts and waits to be
    granted it, over a panel in place — and for `when`, a condition of the
    line's, if one is given; without, it carries as soon as it has lifted,
    whoever is over the panel. With `ends` a carry to the arm's own end of
    the panel asks for that end only (`arbiter(ends=True)`)."""
    stem = st.program(arm)
    st.placements[arm] = []
    opened = st.opening(st.parts[arm][0], FINGER_ROOM) if st.parts[arm] else 0.0
    own = board.PANEL["columns"] - 1 if arm == LEFT else 0
    for name, job in zip(st.parts[arm], st.jobs[arm]):
        what = "end" if ends and job.column == own else "panel"
        base = name.rsplit("/", 1)[-1]
        room = st.opening(name, FINGER_ROOM)
        if abs(room - opened) > 1e-9:
            # Another kind of connector than the last: the fingers to its width first.
            sq.step(f"fingers_{base}", actions=[S.ramp({finger(arm): room}, abs(room - opened) / FINGER_SPEED, robot=st.robot)])
        opened = room
        turn = S.all_of(S.signal(st.name(f"{arm}/{GRANT[what]}")), S.signal(st.name("panel/in_place")),
                        *([] if when is None else [when]))
        st.placements[arm].append(A.place(
            sq, name,
            motions={"approach": f"{stem}_over_{base}", "down": f"{stem}_onto_{base}", "up": f"{stem}_lift_{base}",
                     "carry": f"{stem}_carry_{base}", "seat": f"{stem}_seat_{base}", "clear": f"{stem}_clear_{base}"},
            close={finger(arm): st.opening(name)}, open={finger(arm): room}, grip_s=FINGER_ROOM / FINGER_SPEED,
            expected=(st.seats[name], QUARTER), touch=[st.panel], robot=st.robot, group=arm,
            announce=st.name(f"{arm}/{REQUEST[what]}") if turns else None, enter=turn if turns else None))


#: What an arm asks for and is granted: the panel to itself, or its own end of it.
REQUEST = {"panel": "request", "end": "request_end"}
GRANT = {"panel": "grant", "end": "grant_end"}


def arbiter(sq, st: Station, *, ends: bool = False) -> None:
    """One arm over the panel at a time, as rungs of the program `sq`. They
    are scanned in order, so when both arms ask in one scan the left is
    answered; an arm keeps its grant until it drops its request.

    With `ends` an arm may also be granted its own end of the panel — the
    column of boards on its side — which it shares with the other arm at
    the other end, and with nobody who has the panel to itself."""
    for arm, other in ((LEFT, RIGHT), (RIGHT, LEFT)):
        alone = [S.signal(st.name(f"{arm}/request")), S.not_(S.signal(st.name(f"{other}/grant")))]
        if ends:
            alone.append(S.not_(S.signal(st.name(f"{other}/grant_end"))))
        sq.rung(S.all_of(*alone), comment=f"the {arm} arm's turn").coil(st.name(f"{arm}/grant"))
        if ends:
            sq.rung(S.all_of(S.signal(st.name(f"{arm}/request_end")), S.not_(S.signal(st.name(f"{other}/grant")))),
                    comment=f"the {arm} arm at its own end").coil(st.name(f"{arm}/grant_end"))


def programs(cell: Cell, *, arbitrated: bool = True) -> list[str]:
    """The station's program and one an arm. Without `arbitrated` the arms
    carry as soon as they have lifted, whoever is over the panel."""
    scene, st = cell.scene, cell.station
    for arm in ARMS:
        sq = scene.sequence(arm)
        sq.step(f"{arm}_standby", actions=[S.motion(f"{arm}_standby")],
                transition=S.all_of(S.done(), S.signal("station/work")))
        set_connectors(sq, st, arm, turns=arbitrated)
        sq.step(f"{arm}_rest", actions=[S.motion(f"{arm}_rest")])
        sq.step(f"{arm}_done", actions=[S.set_signal(f"{arm}/done")])

    # The conveyor moves only with no arm in its space; the arms work only on a panel in place.
    line_clear = [S.signal(f"{arm}/in_line", False) for arm in ARMS]
    sq = scene.sequence("station")
    sq.step("ready", transition=S.all_of(*line_clear))
    sq.step("index_in", actions=[S.advance("conveyor", PITCH)],
            transition=S.all_of(S.device_done("conveyor"), S.signal("panel/in_place")))
    sq.step("work", actions=[S.set_signal("station/work")],
            transition=S.all_of(*(S.signal(f"{arm}/done") for arm in ARMS), *line_clear))
    sq.step("index_out", actions=[S.set_signal("station/work", False), S.advance("conveyor", PITCH)],
            transition=S.device_done("conveyor"))
    sq.step("done", actions=[S.set_signal("station/done")])
    if arbitrated:
        arbiter(sq, st)
    return ["station", LEFT, RIGHT]


# ----------------------------------------------------------------------- bake
def bake(*, arbitrated: bool = True):
    cell = build()
    # Teach against the panel where it will stand, not where it waits up the line.
    parked = cell.scene.obstacle_pose(cell.station.panel)
    cell.scene.set_obstacle_pose(cell.station.panel, panel_box()[1], parked[1])
    teach(cell.scene, cell.robot, cell.station)
    cell.scene.set_obstacle_pose(cell.station.panel, *parked)
    names = programs(cell, arbitrated=arbitrated)
    timeline = cell.scene.simulate_sequences(names, max_duration=240.0)
    return cell, timeline


def fits(stations: list[Station], timeline) -> list[dict]:
    """One row a connector: where it was let go against its holes."""
    return [A.fit_report(timeline, placement, **board.FIT)
            for st in stations for arm in ARMS for placement in st.placements.get(arm, [])]


def nearest_miss(scene: bt.Scene, stations: list[Station], timeline, dt: float = 0.005, *,
                 span: tuple | None = None, to: list[str] | None = None) -> tuple[float, float, str]:
    """How near the robots come to the work over the baked cycle — the panels,
    the trays, the conveyor, every connector but the one in a robot's own
    hand: `(metres, at what time, to what)`. `span` narrows it to a stretch
    of the cycle, `to` to some of the work.

    The bake stops for two arms meeting, and every planned move is checked
    against the cell as it stands when it starts; this replays the result
    tick by tick instead, with every connector where the bake left it. A
    connector counts as in a hand from its gripper closing on it to the
    gripper open again after the release — the one contact that is meant."""
    in_hand = {p.part: (timeline.step_span(f"{st.program(arm)}/{p.steps['grip']}").start,
                        timeline.step_span(f"{st.program(arm)}/{p.steps['release']}").end)
               for st in stations for arm in ARMS for p in st.placements.get(arm, [])}
    benches = {st.name("bench") for st in stations}
    work = [name for name in scene.obstacle_names if name not in benches] if to is None else list(to)
    robots = [st.robot for st in stations]
    before = ({robot: list(scene.joint_positions_of(robot)) for robot in robots},
              {name: scene.obstacle_pose(name) for name in work})
    stands = dict(before[1])

    def moved(name: str) -> bool:           # the timeline keeps what a hand or the conveyor carried
        try:
            timeline.object_pose(name, 0.0)
        except ValueError:
            return False
        return True

    carried = [name for name in work if moved(name)]

    def stand(t: float) -> list[str]:
        for robot in robots:
            scene.set_joint_positions(timeline.sample(t, robot=robot), robot=robot)
        for name in carried:
            pose = timeline.object_pose(name, t)
            if pose != stands[name]:
                scene.set_obstacle_pose(name, *pose)
                stands[name] = pose
        return [name for name in work
                if not (name in in_hand and in_hand[name][0] - 1e-9 <= t <= in_hand[name][1] + 1e-9)]

    nearest, when = math.inf, 0.0
    t0, t1 = span or (0.0, timeline.duration)
    for k in range(int(t0 / dt), int(min(t1, timeline.duration) / dt) + 1):
        distance = scene.min_obstacle_distance(to=stand(k * dt))
        if distance is not None and distance < nearest:
            nearest, when = distance, k * dt
    def to(name: str) -> float:              # what is drawn but never met (a button's cap) has no distance
        distance = scene.min_obstacle_distance(to=[name])
        return math.inf if distance is None else distance

    what = min(stand(when), key=to)
    for robot, q in before[0].items():
        scene.set_joint_positions(q, robot=robot)
    for name, pose in before[1].items():
        scene.set_obstacle_pose(name, *pose)
    return nearest, when, what


def closest_approach(cell: Cell, timeline, dt: float = 0.005) -> tuple[float, float, str]:
    """`nearest_miss` of the one station."""
    return nearest_miss(cell.scene, [cell.station], timeline, dt)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("out", nargs="?", default=str(HERE / "tht_insertion.usdc"))
    parser.add_argument("--studio", action="store_true")
    parser.add_argument("--clash", action="store_true",
                        help="leave the arbiter out: the arms meet over the panel and the bake says where")
    args = parser.parse_args()

    if args.clash:
        try:
            bake(arbitrated=False)
        except ValueError as err:
            print(f"unarbitrated, the arms are caught:\n   {err}")
            return
        raise SystemExit("expected the arms to meet over the panel")

    cell, tl = bake()
    scene = cell.scene
    print(f"{ROBOT}: {cell.robot.dof} DOF, arms {cell.robot.groups}")
    print(f"cycle {tl.duration:.2f}s — panel in place {tl.step_span('station/work').start:.2f}s, "
          f"leaving {tl.step_span('station/index_out').start:.2f}s")
    for arm in ARMS:
        print(f"  {arm:5s} sets {len(cell.parts[arm])} x {board.CONNECTORS[KIND[arm]].name}: "
              f"moving {tl.busy_seconds(ROBOT, group=arm):.2f}s ({tl.utilization(ROBOT, group=arm):.0%})")
    rows = fits([cell.station], tl)
    worst = max(rows, key=lambda r: r["offset_mm"])
    failed = [r["part"] for r in rows if any(v != "pass" for v in r["checks"].values())]
    print(f"fit: {len(rows) - len(failed)} of {len(rows)} connectors within {board.FIT['tolerance_mm']} mm "
          f"and {board.FIT['turn_deg']}° of their holes (worst {worst['part']}: off {worst['offset_mm']:.3f} mm, "
          f"{worst['height_mm']:+.3f} mm high, turned {worst['turn_deg']:+.3f}°)" + (f" — failed: {failed}" if failed else ""))
    nearest, when, what = closest_approach(cell, tl)
    print(f"closest the robot comes to the work, the connector in hand apart: "
          f"{nearest * 1e3:.1f} mm to `{what}` at {when:.2f}s")

    warnings = tl.export_usd(args.out, fps=60)
    print(f"wrote {args.out}" + (f" ({warnings})" if warnings else ""))
    if args.studio:
        bt.studio(scene, view=VIEW)


if __name__ == "__main__":
    main()

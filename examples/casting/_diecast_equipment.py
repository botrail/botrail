"""What stands round the die casting machine and is not a catalog article.

Built here from primitives, each a drawing of this example's — sized to
the machine and the casting. Where a product stands behind one, its
published figures are what it is drawn to (its outline, its openings,
its strokes); what a maker does not publish is this example's choice and
is said so where it is made. No maker's drawing, mesh or logo is used.

* `ladle` — a swing-arm ladler of the kind a machine maker pairs with
  its machine (UBE's USL-05 pours 8.0 kg at most): a post, a carriage
  that lifts on it, an arm that swings a cup from the furnace's well
  across to the sleeve, and the cup's own tilt. A mechanism of three
  joints: `lift`, `swing` and `tilt`.
* `furnace` — a continuous melting and holding furnace drawn to Daiki
  Engineering's SER-300 (300 kg/h, 1,050 kg): the holding chamber with
  its dip well, the melting tower charged through its top.
* `trim_press` — a horizontal trimming press drawn to the outline Suga
  Machine Industry publishes for its TPH-3D: the trim nest on the fixed
  side, the punch on a ram (one joint), open on both long sides — an arm
  loads from one and another unloads from the other — over a hopper.
* `returns_lift` — an enclosed elevating conveyor that takes what the
  press cuts off up to the melting tower.
* `quench_tank`, `check_station`, `deburr_station`, `ingot_stack` — the
  smaller stations.
* `chuck`, `spray_head`, `casting_gripper`, `ingot_gripper` — the hands.
"""

from __future__ import annotations

import math

import botrail as bt

STEEL = (0.42, 0.44, 0.47)
DARK = (0.18, 0.19, 0.21)
YELLOW = (0.86, 0.66, 0.10)
MELT = (0.93, 0.62, 0.30)
SHELL = (0.66, 0.68, 0.70)        # a furnace's sheet-metal skin
PAINT = (0.30, 0.42, 0.52)        # machine paint
WATER = (0.35, 0.55, 0.70)
INGOT = (0.74, 0.76, 0.78)
GUARD = (0.86, 0.80, 0.30)

Quat = tuple[float, float, float, float]


def _qmul(a: Quat, b: Quat) -> Quat:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def _qturn(q: Quat, v) -> tuple[float, float, float]:
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)

# --- the biscuit chuck ------------------------------------------------------
JAW_OPEN = 0.018          # each jaw's stroke: 18 mm clear of the rim either side
JAW_LENGTH = 0.110
PALM = 0.050
JAW_PAST = 0.012          # the jaws end short of the biscuit's far face: it is set down on that face
CHUCK_REACH = PALM + JAW_LENGTH - JAW_PAST   # mount face to where the biscuit's centre is held
JAWS = ("finger_l", "finger_r")


def _box(size, at=(0.0, 0.0, 0.0), colour=STEEL, name="m") -> str:
    geometry = (f'<origin xyz="{at[0]:.6f} {at[1]:.6f} {at[2]:.6f}"/>'
                f'<geometry><box size="{size[0]:.6f} {size[1]:.6f} {size[2]:.6f}"/></geometry>')
    colour_ = " ".join(f"{c:.3f}" for c in colour)
    return (f'<visual>{geometry}<material name="{name}"><color rgba="{colour_} 1"/></material></visual>'
            f'<collision>{geometry}</collision>')


def chuck(biscuit: float = 0.100) -> bt.Robot:
    """The extraction hand: `mount` bolts to the flange (+Z into the
    hand), two jaws close along X across a biscuit `biscuit` wide, and
    `tip` is where the biscuit's centre is held, `JAW_PAST` short of the
    jaws' ends. The joint `grip` is each jaw's distance from closed (0)
    to open (`JAW_OPEN`); the second jaw mirrors the first."""
    half = biscuit / 2 + 0.0125                      # a jaw's centre, closed on the rim
    return bt.Robot.from_urdf_string(f"""<?xml version="1.0"?>
<robot name="biscuit_chuck">
  <link name="mount"/>
  <link name="palm">{_box((2 * half + 0.085, 0.10, PALM), (0.0, 0.0, PALM / 2), DARK, "palm")}</link>
  <joint name="palm_fixed" type="fixed"><parent link="mount"/><child link="palm"/></joint>
  <link name="finger_l">{_box((0.025, 0.07, JAW_LENGTH), (0.0, 0.0, JAW_LENGTH / 2), STEEL, "jaw")}</link>
  <joint name="grip" type="prismatic"><parent link="palm"/><child link="finger_l"/>
    <origin xyz="{-half:.6f} 0 {PALM:.6f}"/><axis xyz="-1 0 0"/>
    <limit lower="0" upper="{JAW_OPEN:.6f}" effort="2000" velocity="0.1"/></joint>
  <link name="finger_r">{_box((0.025, 0.07, JAW_LENGTH), (0.0, 0.0, JAW_LENGTH / 2), STEEL, "jaw")}</link>
  <joint name="grip_r" type="prismatic"><parent link="palm"/><child link="finger_r"/>
    <origin xyz="{half:.6f} 0 {PALM:.6f}"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="{JAW_OPEN:.6f}" effort="2000" velocity="0.1"/><mimic joint="grip"/></joint>
  <link name="tip"/>
  <joint name="tip_fixed" type="fixed"><parent link="palm"/><child link="tip"/>
    <origin xyz="0 0 {CHUCK_REACH:.6f}"/></joint>
</robot>
""")


# --- the spray head ---------------------------------------------------------
LANCE = 0.45              # flange to the top of the nozzle plate
PLATE = (0.30, 0.05, 0.30)  # across, thick, along the lance


def spray_head() -> bt.Robot:
    """The spray arm's tool: a lance along the flange's +Z with a nozzle
    plate on its end. `tip` is the middle of the plate's face, its +Z
    square to the lance — the way the plate sprays."""
    w, t, h = PLATE
    return bt.Robot.from_urdf_string(f"""<?xml version="1.0"?>
<robot name="spray_head">
  <link name="mount"/>
  <link name="lance">{_box((0.05, 0.05, LANCE), (0.0, 0.0, LANCE / 2), STEEL, "lance")}</link>
  <joint name="lance_fixed" type="fixed"><parent link="mount"/><child link="lance"/></joint>
  <link name="plate">{_box((w, t, h), (0.0, 0.0, h / 2), DARK, "plate")}</link>
  <joint name="plate_fixed" type="fixed"><parent link="lance"/><child link="plate"/>
    <origin xyz="0 0 {LANCE:.6f}"/></joint>
  <link name="tip"/>
  <joint name="tip_fixed" type="fixed"><parent link="plate"/><child link="tip"/>
    <origin xyz="0 {t / 2:.6f} {h / 2:.6f}" rpy="{-math.pi / 2:.9f} 0 0"/></joint>
</robot>
""")


# --- the ladle --------------------------------------------------------------
LADLE_ARM = 1.10          # pivot to the cup's trunnion
LADLE_PIVOT = 2.10        # the pivot above the floor, the carriage down
LADLE_LIFT = 0.55         # the carriage's stroke up the post
LADLE_SHAFT = 0.215       # the cup stands off the arm's plane: the arm swings behind the tie bars' ends
LADLE_POST = 0.260        # the post behind the arm's plane, clear of the furnace's well
CUP = (0.12, 0.18, 0.11)  # along the trunnion, across, deep
WELL_SWING = math.radians(-18.0)


def ladle(scene: bt.Scene, name: str, pour: tuple[float, float, float], *, reach: float = 1.10) -> dict:
    """A swing-arm ladler pouring at the world point `pour` (the sleeve's
    pour hole), standing `reach` to the operator's side of it (-Y; the
    machine stands square to the cell, opening along +X): a post, a
    carriage that lifts on it, an arm that swings from the carriage in
    the vertical plane across the machine, and the cup on a trunnion at
    the arm's end — standing off the arm's plane, so the arm swings
    behind the tie bars' ends while the cup passes between them. One
    swing from a fixed pivot would take the cup through the lower tie
    bar on its way up from the well: the lift is what makes the path a
    ladle's — up out of the metal, across, down to the sleeve.

    The mechanism is `<name>/axes`: `lift` (m, the carriage up the post),
    `swing` (rad, 0 with the arm hanging straight down, positive toward
    the machine) and `tilt` (the cup about its trunnion: `-swing` keeps
    it level, less than that pours toward the machine). Returns its name,
    the swing at the furnace's well and over the sleeve, and where the
    cup's trunnion then is with the carriage down."""
    px, py, _ = pour
    plane = px - LADLE_SHAFT
    pivot = (plane, py - reach, LADLE_PIVOT)
    tall = LADLE_PIVOT + LADLE_LIFT + 0.25
    _, ca, cd = CUP
    shaft = (f'<visual><origin xyz="{LADLE_SHAFT / 2:.6f} 0 0" rpy="0 {math.pi / 2:.9f} 0"/>'
             f'<geometry><cylinder radius="0.018" length="{LADLE_SHAFT:.6f}"/></geometry>'
             f'<material name="shaft"><color rgba="0.42 0.44 0.47 1"/></material></visual>')
    urdf = f"""<?xml version="1.0"?>
<robot name="ladle">
  <link name="base"/>
  <link name="post">{_box((0.14, 0.14, tall), (-LADLE_POST, 0.0, tall / 2), YELLOW, "post")}</link>
  <joint name="post_fixed" type="fixed"><parent link="base"/><child link="post"/></joint>
  <link name="carriage">{_box((LADLE_POST + 0.08, 0.22, 0.26), (-LADLE_POST / 2 - 0.01, 0.0, 0.0), DARK, "carriage")}</link>
  <joint name="lift" type="prismatic"><parent link="post"/><child link="carriage"/>
    <origin xyz="0 0 {LADLE_PIVOT:.6f}"/><axis xyz="0 0 1"/>
    <limit lower="0" upper="{LADLE_LIFT:.6f}" effort="5000" velocity="0.8"/></joint>
  <link name="arm">{_box((0.05, 0.08, LADLE_ARM), (0.0, 0.0, -LADLE_ARM / 2), YELLOW, "arm")}</link>
  <joint name="swing" type="continuous"><parent link="carriage"/><child link="arm"/>
    <axis xyz="1 0 0"/><limit effort="500" velocity="1.5"/></joint>
  <link name="cup">{shaft}{_box(CUP, (LADLE_SHAFT, 0.0, -cd / 2 + 0.02), DARK, "cup")}</link>
  <joint name="tilt" type="continuous"><parent link="arm"/><child link="cup"/>
    <origin xyz="0 0 {-LADLE_ARM:.6f}"/><axis xyz="1 0 0"/><limit effort="200" velocity="2.0"/></joint>
</robot>
"""
    foot = scene.add_box(f"{name}/foot", (0.40, 0.40, 0.02), (pivot[0] - LADLE_POST, pivot[1], 0.01), color=DARK)
    mechanism = scene.add_robot(bt.Robot.from_urdf_string(urdf), name=f"{name}/axes",
                                base_position=(pivot[0], pivot[1], 0.0))
    scene.allow_link_obstacle_contact("post", foot, robot=mechanism)     # the post is bolted to it
    scene.set_part(name, kind="group", category="machine.die_casting.ladle", qty=1,
                   manufacturer="UBE Machinery", model="USL-05",
                   description="automatic ladler, the one the machine's maker pairs with it (8.0 kg at most) — "
                               "its arm is drawn here as this example's own mechanism",
                   max_pour_kg=8.0)

    def cup_at(swing: float, lift: float = 0.0) -> tuple[float, float, float]:
        return (px, pivot[1] + LADLE_ARM * math.sin(swing), LADLE_PIVOT + lift - LADLE_ARM * math.cos(swing))

    # Over the sleeve: the cup's lip just short of the pour hole's centre.
    over = math.asin(min((reach - ca / 2 + 0.01) / LADLE_ARM, 1.0))
    return {"axes": mechanism, "over": over, "well": WELL_SWING, "lift": LADLE_LIFT,
            "cup_over": cup_at(over), "cup_well": cup_at(WELL_SWING), "pivot": pivot}


# --- the furnace --------------------------------------------------------------
#: Daiki Engineering SER-300 "Lumimate" — the catalogue's capacity table and
#: its dimension table (m): A the body's length, holding chamber and melting
#: tower; B its width; C base to the tower's top; D the dip well's block;
#: E x F the well's opening; G the well's rim above the base; H the well's
#: depth; I x J the charging opening in the tower's top. The rim above the
#: floor is set to the machine (the maker's note), and so is not here.
SER300 = {"melting_kg_h": 300.0, "holding_kg": 1050.0, "A": 2.630, "B": 1.630, "C": 2.150, "D": 0.750,
          "E": 0.550, "F": 0.500, "G": 0.690, "H": 0.430, "I": 0.600, "J": 0.450}
FURNACE_TOWER = 1.20      # the tower's share of A, and the chamber's height: not dimensioned, read
FURNACE_CHAMBER = 1.45    # ... off the drawing's proportions


def furnace(scene: bt.Scene, name: str, well: tuple[float, float], rim: float) -> dict:
    """A continuous melting and holding furnace with its dip well's centre
    at the floor point `well` and the well's rim `rim` above the floor,
    drawn to the SER-300's dimension table: the holding chamber stands
    behind the well (-Y of it), the melting tower beyond the chamber
    toward -X, charged through the opening in its top. The well is
    walls and a floor — a ladle's cup goes down into it — and the melt
    in it is a picture.

    Returns where a cell meets it: `opening` (the middle of the charging
    opening, on the tower's top), `opening_size` (along X, along Y),
    `top` (the tower's top above the floor), `base`, and `bounds` (the
    body's footprint: x0, x1, y0, y1)."""
    f = SER300
    wx, wy = well
    base = rim - f["G"]
    x1 = wx + f["D"] / 2 - 0.05                      # the chamber's end, a little short of the well block's
    x0 = x1 - f["A"]
    y1 = wy - 0.30                                   # the body's face toward the machine: the well stands out of it
    y0 = y1 - f["B"]
    tower_x = x0 + FURNACE_TOWER
    top = base + f["C"]

    def box(tag: str, lo, hi, colour=SHELL) -> str:
        size = tuple(b - a for a, b in zip(lo, hi))
        centre = tuple((a + b) / 2 for a, b in zip(lo, hi))
        return scene.add_box(f"{name}/{tag}", size, centre, color=colour)

    box("skid", (x0 + 0.10, y0 + 0.10, 0.0), (x1 - 0.10, y1 - 0.10, base), DARK)
    box("chamber", (tower_x, y0, base), (x1, y1, base + FURNACE_CHAMBER))
    box("tower", (x0, y0, base), (tower_x, y1, top))
    # The charging opening in the tower's top, its lid slid clear.
    ox, oy = (x0 + tower_x) / 2, (y0 + y1) / 2
    box("opening", (ox - f["I"] / 2, oy - f["J"] / 2, top), (ox + f["I"] / 2, oy + f["J"] / 2, top + 0.01), DARK)
    box("lid", (ox - f["I"] / 2 - 0.03, oy - f["J"] / 2 - 0.56, top + 0.01),
        (ox + f["I"] / 2 + 0.03, oy - f["J"] / 2 - 0.04, top + 0.05), STEEL)
    box("melting_burner", (ox - 0.14, y0 - 0.30, base + 0.75), (ox + 0.14, y0, base + 1.03), STEEL)
    box("holding_burner", ((tower_x + x1) / 2 - 0.13, (y0 + y1) / 2 - 0.13, base + FURNACE_CHAMBER),
        ((tower_x + x1) / 2 + 0.13, (y0 + y1) / 2 + 0.13, base + FURNACE_CHAMBER + 0.38), STEEL)
    # The dip well: walls round the opening, a floor under the metal.
    e, w = f["E"] / 2, f["D"] / 2
    yo = wy + f["F"] / 2                               # the opening's far edge
    box("well/floor", (wx - e, y1, base), (wx + e, yo, rim - f["H"]))
    box("well/wall_a", (wx - w, y1, base), (wx - e, yo + 0.125, rim))
    box("well/wall_b", (wx + e, y1, base), (wx + w, yo + 0.125, rim))
    box("well/wall_c", (wx - e, yo, base), (wx + e, yo + 0.125, rim))
    box("well/wall_d", (wx - e, y1, base), (wx + e, wy - f["F"] / 2, rim))
    melt = box("well/melt", (wx - e + 0.01, wy - f["F"] / 2 + 0.01, rim - 0.07), (wx + e - 0.01, yo - 0.01, rim - 0.05),
               MELT)
    scene.set_obstacle_enabled(melt, False)            # the cup dips into it
    scene.set_part(name, kind="group", category="furnace.melting_holding", qty=1,
                   manufacturer="Daiki Engineering", model="SER-300",
                   description="continuous aluminium melting and holding furnace, burner fired — drawn to the "
                               "catalogue's dimension table; the well's rim is set to the machine's ladle",
                   melting_kg_h=f["melting_kg_h"], holding_kg=f["holding_kg"],
                   body_mm=f"{f['A'] * 1e3:.0f}x{f['B'] * 1e3:.0f}x{f['C'] * 1e3:.0f}", well_rim_mm=round(rim * 1e3))
    return {"opening": (ox, oy, top), "opening_size": (f["I"], f["J"]), "top": top, "base": base,
            "bounds": (x0, x1, y0, y1)}


# --- the trimming press ---------------------------------------------------------
#: Suga Machine Industry TPH-3D, the catalogue: a horizontal automatic trimming
#: machine for 80–1,650 t die casting machines, clamping 3–20 t over a stroke of
#: 175–450 mm, sliding doors on both long sides (the helper's by air cylinder,
#: in step with the extraction arm), returns to a cart or a conveyor; and the
#: outline it draws for type TPH-3D-10450L (m). Everything inside that outline
#: is this example's.
TPH3D = {"model": "TPH-3D-10450L", "outline": (3.075, 1.785, 3.735), "stroke": (0.175, 0.450),
         "clamp_t": (3.0, 20.0)}
TRIM_STROKE = 0.45        # the ram's stroke used: the press's longest, so two hands have room in the die space
TRIM_PAST = 0.012         # ... and how far past the parting plane the punch goes, shearing the gates
TRIM_ENTRY = 0.14         # the shot comes in this far in front of its seat: the casting's depth and a margin
TRIM_PLATEN = 0.66        # the fixed platen's face behind the seat: an arm's wrist stands under the nest's riser
TRIM_RISER = (0.24, 0.14)  # the riser's section: an arm's hand passes under it
#: The shot's frame seated in the press: +Z out of the casting's opening toward
#: the ram (-X in the cell), +X toward the loading side (-Y), +Y up.
TRIM_QUAT: Quat = _qmul((0.0, 0.0, 1.0, 0.0), (0.5, 0.5, 0.5, 0.5))


def trim_press(scene: bt.Scene, name: str, seat: tuple[float, float, float], nest: str, *,
               nest_depth: float, flange: tuple[float, float], reach: tuple[float, float, float, float]) -> dict:
    """A horizontal trimming press standing along the cell's X with the
    shot's origin, seated, at `seat` and turned `TRIM_QUAT`: the fixed
    platen on +X carries the trim nest (the mesh `nest`, the casting's
    seat, `nest_depth` from the seat's plane to its back) on a riser,
    the ram on -X carries the punch — a ring round the casting's
    `flange` (long, wide) that reaches out over the gating (`reach`: how
    far it lies past the casting's centre toward the loading side, away
    from it, up and down) — and closes `TRIM_STROKE`. Both long sides
    are open between the tie bars: an arm loads from -Y, another unloads
    from +Y. Under the die space the base is open: what is cut off falls
    through.

    The mechanism is `<name>/axes`: the joint `ram` (0 open; `touch`
    with the punch at the gating; `TRIM_STROKE` through it) and the
    riser's two still halves, the links `bed` and `seat` — what holds a
    shot in the nest is bound to the one, what holds the casting it
    leaves to the other. Returns the names and the points a cell works
    from: `seat`, `entry` (in front of the seat, where a shot comes in
    and where one let go falls into the hopper), `quat`, `touch`,
    `hopper` (the middle of the hole in the base's deck, at deck height)
    and `window` (the die space's opening on each long side: x0, x1, z0,
    z1)."""
    sx, sy, sz = seat
    length, depth, height = TPH3D["outline"]
    half = 0.50                                         # the platens: 1.0 m wide, 1.1 m high
    bars_y, bars_z = 0.42, 0.50
    deck = sz - 0.55
    x_min = sx - TRIM_STROKE + TRIM_PAST - 0.72         # behind the open ram: its plate, its rod, the rear plate
    x_fix = sx + TRIM_PLATEN
    x_max = x_min + length
    guard = (depth - 0.40) / 2                          # the guard frame; the control box stands 0.40 out of it

    def box(tag: str, lo, hi, colour=PAINT) -> str:
        size = tuple(b - a for a, b in zip(lo, hi))
        centre = tuple((a + b) / 2 for a, b in zip(lo, hi))
        return scene.add_box(f"{name}/{tag}", size, centre, color=colour)

    box("fixed_platen", (x_fix, sy - half, deck), (x_fix + 0.15, sy + half, sz + 0.55), STEEL)
    box("rear_plate", (x_min, sy - half, deck), (x_min + 0.10, sy + half, sz + 0.55), STEEL)
    along_x = (0.0, math.sin(math.pi / 4), 0.0, math.cos(math.pi / 4))
    for tag, dy, dz in (("ul", 1, 1), ("ur", -1, 1), ("ll", 1, -1), ("lr", -1, -1)):
        scene.add_cylinder(f"{name}/tie_bar/{tag}", radius=0.035, length=x_fix - x_min,
                           position=((x_fix + x_min) / 2, sy + dy * bars_y, sz + dz * bars_z), quaternion=along_x,
                           color=STEEL)
    # The base: two walls and a deck with a hole under the die space. Its
    # west end is open — the returns conveyor runs out of it.
    box("base/wall_s", (x_min, sy - half, 0.0), (x_fix + 0.15, sy - half + 0.06, deck))
    box("base/wall_n", (x_min, sy + half - 0.06, 0.0), (x_fix + 0.15, sy + half, deck))
    hole = (sx - TRIM_STROKE - 0.12, sx + 0.24)
    box("base/deck_w", (x_min, sy - half, deck - 0.06), (hole[0], sy + half, deck))
    box("base/deck_e", (hole[1], sy - half, deck - 0.06), (x_fix + 0.15, sy + half, deck))
    box("hydraulic_unit", (x_fix + 0.15, sy - half, 0.0), (x_max, sy + half, 1.45))
    box("control_box", (x_fix + 0.35, sy + guard, 0.0), (x_fix + 0.85, sy + guard + 0.40, 1.65), SHELL)
    # The guard frame round the die space, and the air blow's mast over it
    # (the outline's height).
    for tag, x in (("w", x_min + 0.04), ("e", x_fix + 0.11)):
        for side, y in (("s", sy - guard + 0.04), ("n", sy + guard - 0.04)):
            box(f"guard/post_{tag}{side}", (x - 0.04, y - 0.04, 0.0), (x + 0.04, y + 0.04, sz + 0.75), GUARD)
    for side, y in (("s", sy - guard + 0.04), ("n", sy + guard - 0.04)):
        box(f"guard/rail_{side}", (x_min, y - 0.03, sz + 0.69), (x_fix + 0.15, y + 0.03, sz + 0.75), GUARD)
    box("air_blow", (x_fix + 0.03, sy - 0.04, sz + 0.55), (x_fix + 0.11, sy + 0.04, height), STEEL)

    # -- the mechanism: the riser stands still, the ram closes ----------------
    rw, rh = TRIM_RISER
    fl, fw = flange[0] / 2 + 0.0035, flange[1] / 2 + 0.0035      # the punch's opening round the flange
    out, back, up, down = reach
    riser = x_fix - (sx + nest_depth)
    ring = 0.05

    def piece(lo, hi, colour, tag) -> str:
        size = tuple(b - a for a, b in zip(lo, hi))
        centre = tuple((a + b) / 2 for a, b in zip(lo, hi))
        return _box(size, centre, colour, tag)

    # In the ram's frame the punch's face is x = 0 and it reaches back to -x;
    # across it, +y is the cell's +Y (away from the loading side), +z up.
    punch = "".join((
        piece((-ring, -out, fw), (0.0, back, up), STEEL, "punch"),
        piece((-ring, -out, -down), (0.0, back, -fw), STEEL, "punch"),
        piece((-ring, -out, -fw), (0.0, -fl, fw), STEEL, "punch"),
        piece((-ring, fl, -fw), (0.0, back, fw), STEEL, "punch"),
        piece((-ring - 0.06, -0.26, -down), (-ring, 0.26, up), DARK, "plate"),
        piece((-ring - 0.06 - 0.52, -0.06, -0.06), (-ring - 0.06, 0.06, 0.06), STEEL, "rod"),
    ))
    urdf = f"""<?xml version="1.0"?>
<robot name="trim_press">
  <link name="base"/>
  <link name="bed">{_box((riser, rw / 2 - 0.001, rh), (nest_depth + riser / 2, -rw / 4, 0.0), DARK, "riser")}</link>
  <joint name="bed_fixed" type="fixed"><parent link="base"/><child link="bed"/></joint>
  <link name="seat">{_box((riser, rw / 2 - 0.001, rh), (nest_depth + riser / 2, rw / 4, 0.0), DARK, "riser")}</link>
  <joint name="seat_fixed" type="fixed"><parent link="base"/><child link="seat"/></joint>
  <link name="ram">{punch}</link>
  <joint name="ram" type="prismatic"><parent link="base"/><child link="ram"/>
    <origin xyz="{-(TRIM_STROKE - TRIM_PAST):.6f} 0 0"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="{TRIM_STROKE:.6f}" effort="100000" velocity="0.5"/></joint>
</robot>
"""
    mechanism = scene.add_robot(bt.Robot.from_urdf_string(urdf), name=f"{name}/axes", base_position=seat)
    # The riser is bolted to the fixed platen; the ram's rod runs through
    # the rear plate; the punch passes the nest and the casting it shears.
    for still in ("bed", "seat"):
        scene.allow_link_obstacle_contact(still, f"{name}/fixed_platen", robot=mechanism)
        scene.allow_link_obstacle_contact(still, nest, robot=mechanism)
    scene.allow_link_obstacle_contact("ram", f"{name}/rear_plate", robot=mechanism)
    scene.allow_link_obstacle_contact("ram", nest, robot=mechanism)
    lo, hi = TPH3D["stroke"]
    scene.set_part(name, kind="group", category="machine.trimming_press", qty=1,
                   manufacturer="Suga Machine Industry", model=TPH3D["model"],
                   description="horizontal automatic trimming machine — drawn to the outline the catalogue gives "
                               "this type; the die space, the tooling and the strokes are this example's",
                   outline_mm=f"{length * 1e3:.0f}x{depth * 1e3:.0f}x{height * 1e3:.0f}",
                   stroke_mm=round(TRIM_STROKE * 1e3), stroke_range_mm=f"{lo * 1e3:.0f}-{hi * 1e3:.0f}")
    return {"axes": mechanism, "seat": seat, "entry": (sx - TRIM_ENTRY, sy, sz), "quat": TRIM_QUAT,
            "touch": TRIM_STROKE - TRIM_PAST - 0.003, "hopper": ((hole[0] + hole[1]) / 2, sy, deck),
            "hole": hole, "deck": deck, "bounds": (x_min, x_max, sy - half, sy + half),
            "window": (x_min + 0.10, x_fix, sz - bars_z + 0.035, sz + bars_z - 0.035)}


# --- the returns: an enclosed elevating conveyor -----------------------------------
def returns_lift(scene: bt.Scene, name: str, foot: tuple[float, float, float], head: tuple[float, float, float], *,
                 width: float = 0.56, speed: float = 0.25, legs: tuple[float, ...] = ()) -> dict:
    """An elevating conveyor in a casing, running toward -Y from `foot`
    up to `head` (points on its belt's centre line, the same x): what a
    trim press cuts off is hot and sharp, and goes up to the furnace
    under covers. The device `<name>` carries along the belt whatever
    comes into the casing; `legs` are the y at which a leg stands.
    Returns its angle, its length and the casing's height over the belt."""
    x, y0, z0 = foot
    _, y1, z1 = head
    run, rise = y0 - y1, z1 - z0
    length = math.hypot(run, rise)
    angle = math.atan2(rise, run)
    c, s_ = math.cos(angle), math.sin(angle)
    q = (math.sin(-angle / 2), 0.0, 0.0, math.cos(angle / 2))
    mid = (x, (y0 + y1) / 2, (z0 + z1) / 2)
    normal = (0.0, s_, c)                               # square to the belt, upward
    casing = 0.34

    def slab(tag: str, size, across: float, lift: float, colour) -> str:
        at = (mid[0] + across, mid[1] + lift * normal[1], mid[2] + lift * normal[2])
        return scene.add_box(f"{name}/{tag}", size, at, quaternion=q, color=colour)

    slab("belt", (width - 0.06, length, 0.03), 0.0, -0.015, DARK)
    slab("side_a", (0.03, length, casing), width / 2 - 0.015, casing / 2 - 0.03, PAINT)
    slab("side_b", (0.03, length, casing), -(width / 2 - 0.015), casing / 2 - 0.03, PAINT)
    slab("cover", (width, length, 0.02), 0.0, casing - 0.02, PAINT)
    for i, y in enumerate(legs):
        under = z0 + (y0 - y) * math.tan(angle) - 0.05
        for side in (-1, 1):
            scene.add_box(f"{name}/leg_{i}{'ab'[side > 0]}", (0.05, 0.05, under),
                          (x + side * (width / 2 + 0.04), y, under / 2), color=DARK)
    scene.add_conveyor(name, zone_position=(mid[0], mid[1] + 0.16 * normal[1], mid[2] + 0.16 * normal[2]),
                       zone_size=(width - 0.10, length, 0.30), velocity=(0.0, -speed * c, speed * s_),
                       zone_quaternion=q, running=True)
    scene.set_part(name, kind="device", category="conveyor.belt", qty=1, model="returns elevator",
                   description="enclosed elevating conveyor for trim returns, built to order (design of this example)",
                   length_mm=round(length * 1e3), incline_deg=round(math.degrees(angle), 1),
                   speed_m_s=speed)
    return {"angle": angle, "length": length, "casing": casing, "quat": q}


# --- the quench ------------------------------------------------------------------------
def quench_tank(scene: bt.Scene, name: str, at: tuple[float, float], *, size=(0.90, 0.70, 0.75),
                water: float = 0.68, wall: float = 0.02) -> dict:
    """A water tank on the floor at `at`: four walls and a floor, the
    water in it a picture (a casting is lowered through its surface).
    Returns the water's level and the tank's inner floor."""
    x, y = at
    w, d, h = size
    floor = 0.22
    scene.add_box(f"{name}/floor", (w, d, floor), (x, y, floor / 2), color=STEEL)
    for tag, sx_, sy_, sz in (("wall_a", w, wall, 0), ("wall_b", w, wall, 0), ("wall_c", wall, d, 1),
                              ("wall_d", wall, d, 1)):
        sign = -1 if tag[-1] in "ac" else 1
        centre = (x + (sign * (w - wall) / 2 if sz else 0.0), y + (0.0 if sz else sign * (d - wall) / 2),
                  (floor + h) / 2)
        scene.add_box(f"{name}/{tag}", (sx_, sy_, h - floor), centre, color=STEEL)
    surface = scene.add_box(f"{name}/water", (w - 2 * wall, d - 2 * wall, 0.01), (x, y, water), color=WATER)
    scene.set_obstacle_enabled(surface, False)
    scene.set_obstacle_material(surface, metalness=0.0, roughness=0.15, opacity=0.55)
    scene.set_part(name, kind="group", category="tank.quench", qty=1, model="quench tank",
                   description="water tank the casting is dipped in (design of this example)",
                   size_mm=f"{w * 1e3:.0f}x{d * 1e3:.0f}x{h * 1e3:.0f}")
    return {"water": water, "floor": floor, "rim": h}


# --- the casting gripper -------------------------------------------------------------------
PAD_OUT = 0.006           # each pad's stroke outward, onto the wall
PAD_DEPTH = 0.045         # how far the pads reach into the casting
PALM_OFF = 0.012          # the palm's face above the casting's sealing face
GRIPPER_BODY = 0.075      # mount face to the palm's face: short, for the room between the nest and the ram


def casting_gripper(inside: float) -> bt.Robot:
    """The deburring arm's hand: two pads that go into the casting's
    opening and press outward on its two long walls, `inside` apart at
    the opening. `mount` bolts to the flange (+Z into the hand); `tip`
    is the casting's own origin — the middle of its sealing face — with
    +Z into the casting. The joint `grip` is each pad's way outward: 0
    clear of the wall, `PAD_OUT` on it; the second pad mirrors the first.
    The pads lie along the hand's Y."""
    pad = 0.012
    home = inside / 2 - PAD_OUT - pad / 2            # a pad's centre, drawn in
    reach = PALM_OFF + PAD_DEPTH
    return bt.Robot.from_urdf_string(f"""<?xml version="1.0"?>
<robot name="casting_gripper">
  <link name="mount"/>
  <link name="palm">{_box((0.06, 0.06, GRIPPER_BODY - 0.03), (0.0, 0.0, (GRIPPER_BODY - 0.03) / 2), STEEL, "neck")}
    {_box((0.20, inside - 0.03, 0.03), (0.0, 0.0, GRIPPER_BODY - 0.015), DARK, "palm")}</link>
  <joint name="palm_fixed" type="fixed"><parent link="mount"/><child link="palm"/></joint>
  <link name="pad_l">{_box((0.06, pad, reach), (0.0, 0.0, reach / 2), STEEL, "pad")}</link>
  <joint name="grip" type="prismatic"><parent link="palm"/><child link="pad_l"/>
    <origin xyz="0 {-home:.6f} {GRIPPER_BODY:.6f}"/><axis xyz="0 -1 0"/>
    <limit lower="0" upper="{PAD_OUT:.6f}" effort="1000" velocity="0.05"/></joint>
  <link name="pad_r">{_box((0.06, pad, reach), (0.0, 0.0, reach / 2), STEEL, "pad")}</link>
  <joint name="grip_r" type="prismatic"><parent link="palm"/><child link="pad_r"/>
    <origin xyz="0 {home:.6f} {GRIPPER_BODY:.6f}"/><axis xyz="0 1 0"/>
    <limit lower="0" upper="{PAD_OUT:.6f}" effort="1000" velocity="0.05"/><mimic joint="grip"/></joint>
  <link name="tip"/>
  <joint name="tip_fixed" type="fixed"><parent link="palm"/><child link="tip"/>
    <origin xyz="0 0 {GRIPPER_BODY + PALM_OFF:.6f}"/></joint>
</robot>
""")


# --- the deburring spindle -----------------------------------------------------------------
#: ATI's 9150-RC-B-24645 aluminium-cut bur (RCV-250 manual 9610-50-1043), and
#: where the RCV-250's collet nose stands in its mount frame (the maker's
#: reference model: the spindle lies along the mount's +X).
BUR = {"model": "9150-RC-B-24645", "diameter": 0.009525, "cutting_length": 0.015875, "shank": 0.00635,
       "exposed_shank": 0.010}
COLLET_NOSE = (0.164522, 0.0, 0.03646)


def deburr_station(scene: bt.Scene, name: str, tip: tuple[float, float, float], spindle: bt.Robot) -> dict:
    """A deburring spindle standing still on a column, its bur lying
    level along the cell's +X with its tip at `tip`: `spindle` (the
    compliant spindle, a catalog article) bolted down by its mount, an
    aluminium-cut bur in its collet. An arm brings the casting to it and
    runs an edge of the flange across the bur's end: the spindle's body
    lies away from the casting, and the hand that holds the casting from
    inside is nowhere near it. The spindle is the robot `<name>/spindle`
    (no joints); its link `bur_cutter` is the bur and `bur_tcp` its tip,
    +Z back into the tool. Returns the robot's name and the bur's radius
    and cutting length."""
    b = BUR
    bur = bt.tools.rotary_bur(diameter=b["diameter"], cutting_length=b["cutting_length"],
                              shank_diameter=b["shank"], exposed_shank=b["exposed_shank"])
    tool = spindle.attach_tool(bur, flange="mount", mount="mount", tcp="tcp", prefix="bur_",
                               offset_position=COLLET_NOSE,
                               offset_quaternion=(0.0, math.sin(math.pi / 4), 0.0, math.cos(math.pi / 4)))
    # The mount as it is drawn: the spindle's axis along +X, the mounting
    # face underneath.
    stick = b["exposed_shank"] + b["cutting_length"]
    mount = (tip[0] - COLLET_NOSE[0] - stick, tip[1] - COLLET_NOSE[1], tip[2] - COLLET_NOSE[2])
    robot = scene.add_robot(tool, name=f"{name}/spindle", base_position=mount)
    plate = scene.add_box(f"{name}/plate", (0.22, 0.16, 0.02), (mount[0] + 0.04, mount[1], mount[2] - 0.01),
                          color=DARK)
    scene.allow_link_obstacle_contact("mount", plate, robot=robot)       # bolted to it
    scene.add_box(f"{name}/column", (0.12, 0.12, mount[2] - 0.04), (mount[0] + 0.04, mount[1], (mount[2] - 0.04) / 2 + 0.02),
                  color=DARK)
    scene.add_box(f"{name}/foot", (0.45, 0.45, 0.02), (mount[0] + 0.04, mount[1], 0.01), color=DARK)
    scene.set_part(name, kind="group", category="structure.pedestal", qty=1, model="spindle stand",
                   description="column the deburring spindle is bolted to (design of this example)")
    return {"robot": robot, "radius": b["diameter"] / 2, "cutting_length": b["cutting_length"], "mount": mount}


# --- ingots ---------------------------------------------------------------------------------
INGOT_SIZE = (0.58, 0.085, 0.0375)      # an ADC12 ingot of 5 kg: 1.85 l at 2,700 kg/m³
INGOT_KG = 5.0
JAW_GAP = 0.012           # each jaw's stroke open, clear of the ingot's side


INGOT_NECK = 0.30         # the hand's neck: the wrist stays out of the tower's heat, and clear of the forearm


def ingot_gripper() -> bt.Robot:
    """The charging arm's hand: a neck, and two jaws that close across an
    ingot's width. `mount` bolts to the flange; `tip` is the ingot's
    centre, held, +Z down through it; the jaws close along the hand's Y
    and the ingot lies along its X. The joint `grip` is each jaw's
    distance from closed (0) to open."""
    half = INGOT_SIZE[1] / 2 + 0.0075
    jaw = 0.012 + INGOT_SIZE[2] - 0.006               # the jaws end short of what the ingot lies on
    palm = INGOT_NECK + 0.04
    return bt.Robot.from_urdf_string(f"""<?xml version="1.0"?>
<robot name="ingot_gripper">
  <link name="mount"/>
  <link name="palm">{_box((0.05, 0.05, INGOT_NECK), (0.0, 0.0, INGOT_NECK / 2), STEEL, "neck")}
    {_box((0.16, 0.16, 0.04), (0.0, 0.0, INGOT_NECK + 0.02), DARK, "palm")}</link>
  <joint name="palm_fixed" type="fixed"><parent link="mount"/><child link="palm"/></joint>
  <link name="jaw_l">{_box((0.12, 0.015, jaw), (0.0, 0.0, jaw / 2), STEEL, "jaw")}</link>
  <joint name="grip" type="prismatic"><parent link="palm"/><child link="jaw_l"/>
    <origin xyz="0 {-half:.6f} {palm:.6f}"/><axis xyz="0 -1 0"/>
    <limit lower="0" upper="{JAW_GAP:.6f}" effort="1000" velocity="0.1"/></joint>
  <link name="jaw_r">{_box((0.12, 0.015, jaw), (0.0, 0.0, jaw / 2), STEEL, "jaw")}</link>
  <joint name="grip_r" type="prismatic"><parent link="palm"/><child link="jaw_r"/>
    <origin xyz="0 {half:.6f} {palm:.6f}"/><axis xyz="0 1 0"/>
    <limit lower="0" upper="{JAW_GAP:.6f}" effort="1000" velocity="0.1"/><mimic joint="grip"/></joint>
  <link name="tip"/>
  <joint name="tip_fixed" type="fixed"><parent link="palm"/><child link="tip"/>
    <origin xyz="0 0 {palm + 0.012 + INGOT_SIZE[2] / 2:.6f}"/></joint>
</robot>
""")


def ingot_stack(scene: bt.Scene, name: str, at: tuple[float, float, float], count: int = 6) -> dict:
    """A bundle of ingots on a pallet standing at `at` (x, y and the
    height it stands on): the bundle as it came, one
    block, and `count` ingots lying loose on top of it in a row, their
    long side along the cell's X — the ones an arm takes. Returns their
    names and where each lies (its centre)."""
    x, y, floor = at
    bt.parts.pallet(scene, f"{name}/pallet", (x, y, floor), size=(1.2, 0.8, 0.144))
    il, iw, ih = INGOT_SIZE
    layers = 8
    base = floor + 0.144
    top = base + layers * ih
    pitch = iw + 0.04                                  # loose, a jaw's width apart
    scene.add_box(f"{name}/bundle", (2 * il + 0.01, count * pitch, layers * ih), (x, y, base + layers * ih / 2),
                  color=INGOT)
    scene.set_obstacle_material(f"{name}/bundle", metalness=0.9, roughness=0.45)
    scene.set_part(f"{name}/bundle", kind="obstacle", category="material.ingot", model="ADC12 ingot bundle",
                   description=f"{2 * 6 * layers} ingots of {INGOT_KG:g} kg as delivered (one block)",
                   mass_kg=2 * 6 * layers * INGOT_KG)
    names, lies = [], []
    for i in range(count):
        made = scene.add_box(f"ingot/{i}", INGOT_SIZE, (x + il / 2 + 0.005, y + (i - (count - 1) / 2) * pitch,
                                                        top + ih / 2), color=INGOT)
        scene.set_obstacle_material(made, metalness=0.9, roughness=0.45)
        names.append(made)
        lies.append(tuple(scene.obstacle_pose(made)[0]))
    scene.set_part("ingot", kind="group", category="material.ingot", model="ADC12 ingot", qty=count,
                   mass_kg=INGOT_KG, description="aluminium alloy ingot, JIS H 2118 ADC12 (5 kg)")
    return {"ingots": names, "lies": lies, "top": top}

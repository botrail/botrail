"""Two UR5e arms lay a preloaded protective sheet over a gearbox housing.

Run: python examples/cloth/part_cover_demo.py cover.usdc [--studio]
"""

import argparse
import json
import math

import botrail as bt

from tshirt_fold_demo import ARMS, DOWN, OPEN, READY, SHUT, build_cell

TABLE_SIZE = (1.32, 0.84, 0.72)
SHEET = (0.56, 0.52)
SHEET_X = -0.050
PART_X = 0.105
HOUSING_RADIUS = 0.094
AXLE_HEIGHT = 0.125
STEP = 1 / 240
START_HEIGHT = 0.340


def housing(scene, top):
    """Horizontal output shaft, casting, end plates and bolted mounting foot."""
    metal = (0.30, 0.37, 0.43)
    paint = (0.13, 0.31, 0.34)
    names = []

    def box(name, size, offset, color):
        name = f"gearbox/{name}"
        x, y, z = offset
        scene.add_box(name, size, (PART_X + x, y, top + z), color=color)
        names.append(name)

    def axial(name, offset, radius, length, color):
        name = f"gearbox/{name}"
        center = (PART_X + offset, 0.0, top + AXLE_HEIGHT)
        scene.add_cylinder(name, radius, length, center, color=color)
        scene.set_obstacle_pose(
            name, center, (0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5))
        )
        names.append(name)

    box("base", (0.255, 0.22, 0.021), (0, 0, 0.0105), metal)
    box("saddle", (0.16, 0.114, 0.08), (0, 0, 0.055), paint)
    axial("barrel", 0, HOUSING_RADIUS, 0.18, paint)
    for sign, end in ((-1, "rear"), (1, "front")):
        axial(end, sign * 0.097, 0.102, 0.020, metal)
    axial("bearing", 0.117, 0.060, 0.02, paint)
    axial("shaft", 0.146, 0.027, 0.045, metal)
    return names


def teach(scene, top):
    # The cell starts with the opposite hems loaded into the closed grippers.
    # The TCP sits above the grasp frame on the inner finger.
    y = SHEET[1] / 2 - 0.018
    marks = [
        ("loaded", SHEET_X, y, START_HEIGHT + 0.017),
        ("lift", SHEET_X, y + 0.006, 0.385),
        ("cross", PART_X, y + 0.006, 0.370),
        ("lower", PART_X, y - 0.010, 0.220),
        ("lay", PART_X, y - 0.020, 0.155),
        ("retreat", PART_X + 0.018, y + 0.10, 0.25),
    ]
    poses = {}
    for arm, side in zip(ARMS, (1.0, -1.0)):
        seed = [*READY, SHUT]
        poses[arm] = {}
        for label, px, py, pz in marks:
            scene.set_joint_positions(seed, robot=arm)
            sol = scene.set_tcp_target((px, side * py, top + pz), DOWN, robot=arm)
            if not sol.converged:
                raise ValueError(f"{arm} cannot reach {label}: {sol.pos_error:.4f} m")
            seed = list(scene.joint_positions_of(arm))
            poses[arm][label] = seed[:-1]
        scene.set_joint_positions([*poses[arm]["loaded"], SHUT], robot=arm)
    return poses


def build():
    scene = build_cell(TABLE_SIZE)
    top = scene.frame("table/top")[0][2]
    colliders = housing(scene, top)
    poses = teach(scene, top)
    names = scene.robot.joint_names
    seq = scene.sequence("cover")

    def move(label, seconds, jaw):
        seq.step(
            label,
            actions=[
                bt.seq.ramp(
                    dict(zip(names, [*poses[arm][label], jaw])), seconds, robot=arm
                )
                for arm in ARMS
            ],
        )

    seq.step(
        "hold both hems",
        actions=[bt.seq.set_signal(f"grip_{arm}", True) for arm in ARMS],
        transition=bt.seq.elapsed(0.12),
    )
    move("lift", 0.26, SHUT)
    move("cross", 0.60, SHUT)
    move("lower", 0.62, SHUT)
    move("lay", 0.30, SHUT)
    seq.step(
        "release both hems",
        actions=[bt.seq.set_signal(f"grip_{arm}", False) for arm in ARMS]
        + [bt.seq.ramp({names[-1]: OPEN}, 0.30, robot=arm) for arm in ARMS],
    )
    move("retreat", 0.65, OPEN)
    seq.step("settle", transition=bt.seq.elapsed(0.90))
    cloth = bt.cloth.sheet(
        "cover",
        SHEET,
        position=(SHEET_X, 0, top),
        spacing=0.025,
        thickness=0.0024,
        friction=0.38,
        initial_clearance=START_HEIGHT,
        solver="nedo_compact",
        fixed_colliders=colliders,
    )
    bt.cloth.add(
        scene,
        cloth,
        [
            bt.cloth.gripper(
                f"grip_{arm}",
                robot=arm,
                link="kit_gripper/left_grasp",
                radius=0.047,
                compliance=0.004,
            )
            for arm in ARMS
        ],
        step=STEP,
    )
    return scene


def measure(scene, timeline):
    track = timeline.cloth("cover")
    if track.failure:
        raise RuntimeError(f"cloth step failed: {track.failure}")
    top = scene.frame("table/top")[0][2]
    end = timeline.duration
    spans = timeline.signal("grip_north").high_spans()
    if len(spans) != 1 or timeline.signal("grip_south").high_spans() != spans:
        raise ValueError("unmatched gripper signals")
    grasp = spans[0]
    mesh = track.positions(end)
    held = track.held(sum(grasp) / 2)
    held_mid = track.positions(sum(grasp) / 2)
    held_each = [sum(side * held_mid[i][1] > 0 for i in held) for side in (1, -1)]
    # Check all three edges of every triangle. An unstable solve can produce
    # a settled mesh after stretching it far beyond its original dimensions.
    edges = sorted(
        {
            tuple(sorted(pair))
            for a, b, c in track.triangles
            for pair in ((a, b), (a, c), (b, c))
        }
    )
    rest = track.positions(0.0)
    lengths = [math.dist(rest[a], rest[b]) for a, b in edges]
    peak_stretch = 0.0
    for t in track.times:
        points = track.positions(t)
        peak_stretch = max(
            peak_stretch,
            max(
                math.dist(points[a], points[b]) / length - 1.0
                for (a, b), length in zip(edges, lengths)
            ),
        )
    # Points on the central barrel, excluding the raised end plates.
    surface = [
        abs(math.hypot(y, z - top - AXLE_HEIGHT) - HOUSING_RADIUS)
        for x, y, z in mesh
        if abs(x - PART_X) < 0.080 and z > top + AXLE_HEIGHT
    ]
    nearby = sum(d < 0.005 for d in surface)
    covered_sides = [
        sum(
            side * y > 0.092 and abs(x - PART_X) < 0.085 and z < top + AXLE_HEIGHT
            for x, y, z in mesh
        )
        for side in (1, -1)
    ]
    previous = track.positions(end - 0.25)
    drift = math.sqrt(
        sum(math.dist(a, b) ** 2 for a, b in zip(previous, mesh)) / len(mesh)
    )
    fixed = [name for name in scene.obstacle_names if name.startswith("gearbox/")]
    clearance = float(timeline.min_clearance(dt=1 / 30, to=fixed))
    result = dict(
        peak_edge_extension=peak_stretch,
        robot_to_housing_clearance_m=clearance,
        duration_s=end,
        release_s=grasp[1],
        held_per_side=held_each,
        held_at_end=len(track.held(end)),
        crown_vertices_within_5mm=nearby,
        skirt_vertices_per_side=covered_sides,
        final_drift_250ms_m=drift,
        track_warnings=track.warnings,
    )
    if not (
        peak_stretch < 0.20
        and clearance > 0
        and min(held_each) > 0
        and not track.held(end)
        and nearby >= 4
        and min(covered_sides) > 0
        and drift < 0.003
        and end - grasp[1] >= 1.0
    ):
        raise RuntimeError(f"cover did not settle over the housing: {result}")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", nargs="?", default="part-cover.usdc")
    parser.add_argument("--studio", action="store_true")
    parser.add_argument("--port", type=int, default=7000)
    args = parser.parse_args()
    scene = build()
    timeline = scene.simulate_sequence("cover")
    print(json.dumps(measure(scene, timeline), indent=2), flush=True)
    warnings = timeline.export_usd(args.output, fps=30)
    for warning in warnings:
        print(warning)
    if args.studio:
        bt.studio(scene, port=args.port, view=((2.15, -0.80, 1.83), (0, 0, 0.92)))


if __name__ == "__main__":
    main()

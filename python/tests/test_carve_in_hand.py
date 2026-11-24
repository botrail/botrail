"""Material removal on a stock the bake moves: a part an arm holds against
a cutter that stands still is cut where it is at each instant, as a part
at rest under a moving cutter is — `robot` is whichever of the two holds
the cutter — and `window` carves one stretch of a run that brings many
parts to the cutter.

A slide carries a block under a cutter fixed over its way: 2 mm of the
block's top is in the cutter's path, so one pass mills a slot the
cutter's width along the block.
"""

import botrail as bt
import pytest

S = bt.seq
RADIUS, DEPTH = 0.004, 0.002
BLOCK = (0.06, 0.04, 0.02)

SLIDE = """<?xml version="1.0"?>
<robot name="slide">
  <link name="rail"/>
  <link name="carriage">
    <visual><origin xyz="0 0 -0.01"/><geometry><box size="0.1 0.06 0.02"/></geometry></visual>
    <collision><origin xyz="0 0 -0.01"/><geometry><box size="0.1 0.06 0.02"/></geometry></collision>
  </link>
  <joint name="x" type="prismatic"><parent link="rail"/><child link="carriage"/>
    <origin xyz="0 0 0.3"/><axis xyz="1 0 0"/><limit lower="0" upper="0.6" effort="100" velocity="1"/></joint>
</robot>
"""

# The cutter's tip looks down; its frame's +Z points back up into the tool.
CUTTER = """<?xml version="1.0"?>
<robot name="cutter">
  <link name="post"/>
  <link name="tip"/>
  <joint name="tip_fixed" type="fixed"><parent link="post"/><child link="tip"/></joint>
</robot>
"""


def cell():
    scene = bt.Scene()
    scene.add_robot(bt.Robot.from_urdf_string(SLIDE), name="slide")
    # Over the slide's way, 2 mm into where the block's top passes.
    top = 0.3 + BLOCK[2]
    scene.add_robot(bt.Robot.from_urdf_string(CUTTER), name="cutter", base_position=(0.3, 0.0, top - DEPTH))
    # The block stands off the slide until the carriage takes it.
    scene.add_box("block", BLOCK, (0.0, 0.0, 0.3 + BLOCK[2] / 2))
    scene.define_signal("clamp")
    scene.bind_grasp("clamp", robot="slide", parts=["block"], link="carriage", touch_links=["carriage"])
    scene.allow_link_obstacle_contact("tip", "block", robot="cutter")
    sq = scene.sequence("pass")
    sq.step("clamp", actions=[S.set_signal("clamp")], transition=S.elapsed(0.5))
    sq.step("across", actions=[S.ramp({"x": 0.6}, 3.0, robot="slide")])
    sq.step("back", actions=[S.ramp({"x": 0.0}, 3.0, robot="slide")])
    sq.step("let go", actions=[S.set_signal("clamp", False)], transition=S.elapsed(0.5))
    return scene


@pytest.fixture(scope="module")
def baked():
    scene = cell()
    return scene, scene.simulate_sequences(["pass"], max_duration=20.0)


def carve(tl, **how):
    return tl.carve_stock("block", robot="cutter", tcp_link="tip", cutter_radius=RADIUS, cutter_length=0.03, **how)


def test_a_block_carried_past_a_cutter_is_cut_where_it_passes(baked):
    scene, tl = baked
    # A slot the cutter's width and 2 mm deep along the whole block.
    slot = 2 * RADIUS * DEPTH * BLOCK[0]
    whole = carve(tl)
    assert whole.initial_volume == pytest.approx(BLOCK[0] * BLOCK[1] * BLOCK[2], rel=1e-9)
    assert whole.removed_volume == pytest.approx(slot, rel=0.01)
    assert whole.remaining_volume == pytest.approx(whole.initial_volume - whole.removed_volume, abs=1e-15)
    # Where the bake left the block, not where the scene had it.
    assert whole.pose[0] == pytest.approx(tl.object_pose("block", tl.duration)[0], abs=1e-9)
    # The scene itself never moved it: carved there, nothing meets the cutter.
    assert scene.obstacle_pose("block")[0] == pytest.approx((0.0, 0.0, 0.3 + BLOCK[2] / 2))


def test_a_window_carves_the_stretch_it_names(baked):
    _, tl = baked
    spans = {name: (a, b) for name, a, b in tl.step_spans}
    across, back = spans["across"], spans["back"]
    slot = 2 * RADIUS * DEPTH * BLOCK[0]
    # The way across cuts the slot; the way back runs in it and cuts no more.
    assert carve(tl, window=across).removed_volume == pytest.approx(slot, rel=0.01)
    assert carve(tl, window=back).removed_volume == pytest.approx(slot, rel=0.01)
    assert carve(tl, window=(across[0], back[1])).removed_volume == pytest.approx(slot, rel=0.01)
    # Before the block reaches the cutter, nothing; half the way across, half the slot.
    assert carve(tl, window=(0.0, across[0] + 0.5)).removed_volume == 0.0
    half = carve(tl, window=(across[0], (across[0] + across[1]) / 2)).removed_volume
    assert half == pytest.approx(slot / 2, rel=0.12)
    with pytest.raises(ValueError):
        carve(tl, window=(across[1], across[0]))


def test_the_cut_is_shown_on_the_block_as_it_rides(baked):
    scene, tl = baked
    shown = scene.animate_carve(tl, "block", robot="cutter", tcp_link="tip", cutter_radius=RADIUS,
                                cutter_length=0.03, stages=6, tile_size=0.1)
    # The uncut picture stands in for the block until the first cut, the cut one after: both ride it.
    spans = {name: (a, b) for name, a, b in tl.step_spans}
    early, late = spans["clamp"][1] + 0.2, spans["back"][0] + 1.0
    assert shown.object_visible("block_cut/raw", early) and not shown.object_visible("block_cut/raw", late)
    assert shown.object_pose("block_cut/raw", early)[0] == pytest.approx(tl.object_pose("block", early)[0], abs=1e-9)
    tiles = [name for name in scene.obstacle_names if name.startswith("block_cut/t")]
    cut = [name for name in tiles if shown.object_visible(name, late)]
    assert cut and not any(shown.object_visible(name, early) for name in tiles)
    for name in cut:
        assert shown.object_pose(name, late)[0] == pytest.approx(tl.object_pose("block", late)[0], abs=1e-9)
    # The block itself goes on being what is held and collided, where the bake had it.
    assert shown.object_pose("block", late)[0] == pytest.approx(tl.object_pose("block", late)[0], abs=1e-12)

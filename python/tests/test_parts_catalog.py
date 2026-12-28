"""`bt.parts` against a catalog spec pack — equipment bought to size.

A fence is standard parts arranged to a layout: the panels, posts and door
are catalogue items, and what is custom is the run they are built into. So
the catalog ships the configuration (the widths and heights that exist, the
part numbers they compose into, the mass that comes with them) and the
generator lays it out. These tests pin that the fence is built from widths
that exist, that each width lands on the BOM as its own orderable line, and
that a dimension nobody sells is refused with the list of the ones that are.
"""

import json
import math
import re
import sys
import types
from pathlib import Path

import pytest

import botrail as bt

FENCE_ID = "acme/fence/guard/r1"
BELT_ID = "acme/conveyor/belt/r1"
RACK_ID = "acme/rack/shelf/r1"
SHA = "0123abcd0123abcd0123abcd0123abcd0123abcd"

# A spec pack: no geometry, only what you can order and what it weighs.
MANIFEST = """
schema_version: '0.1'
id: acme/fence/guard/r1
kind: spec
category: structure.fence
name: Guard Fence
manufacturer:
  name: ACME Guarding
distribution: public
mechanical:
  footprint_mm: [1000, 30]
  height_mm: 2000
  mass_kg: 11.0
  mount: floor
configuration:
  generator: fence
  params:
    height_mm:
      values: [1600, 2000, 2200]
      default: 2000
    mesh_mm:
      values: ["49x49", "20x20"]
      default: "49x49"
  components:
    - role: panel
      category: structure.fence
      part_number: GP-{height_mm}x{width_mm}
      widths_mm: [200, 400, 600, 800, 1000, 1200]
      dimensions_mm: {thickness: 30}
      mass:
        base_kg: 1.0
        per_m2_kg: 5.0
        area: [height_mm, width_mm]
    - role: post
      category: structure.fence.post
      part_number: GPP-{height_mm}
      dimensions_mm: {section_w: 60, section_d: 40}
      mass:
        base_kg: 1.0
        per_mm: {height_mm: 0.003}
    - role: door
      category: structure.door
      part_number: GPD-{height_mm}x{width_mm}
      widths_mm: [1000]
      mass:
        table:
          - {height_mm: 1600, width_mm: 1000, kg: 15.0}
          - {height_mm: 2000, width_mm: 1000, kg: 18.0}
          - {height_mm: 2200, width_mm: 1000, kg: 19.5}
"""

# Some makers do not write a dimension in the article number as it stands:
# a 2200 mm panel is coded 220, and the post that carries it — a floor gap
# taller — is coded 230. The pack brings the table, per part.
CODED_MANIFEST = """
schema_version: '0.1'
id: acme/fence/coded/r1
kind: spec
category: structure.fence
name: Coded Guard
manufacturer:
  name: ACME Guarding
distribution: public
configuration:
  generator: fence
  params:
    height_mm:
      values: [1900, 2200]
      default: 2200
    post_finish:
      values: [graphite-black, zinc-yellow]
      default: graphite-black
  components:
    - role: panel
      category: structure.fence
      part_number: W322-{height_mm_code}{width_mm_code}
      widths_mm: [250, 400, 800, 1000, 1200, 1500]
      dimensions_mm: {thickness: 30}
      codes:
        height_mm: {1900: "190", 2200: "220"}
        width_mm: {250: "025", 400: "040", 800: "080", 1000: "100", 1200: "120", 1500: "150"}
      mass:
        per_m2_kg: 2.4
        area: [height_mm, width_mm]
        per_mm: {height_mm: 0.0022, width_mm: 0.0022}
    - role: post
      category: structure.fence.post
      part_number: "{post_finish_code}-{height_mm_code}"
      dimensions_mm: {section_w: 50, section_d: 50}
      # Written the way a published manifest carries it: YAML through JSON
      # turns the keys into strings.
      codes:
        height_mm: {"1900": "200", "2200": "230"}
        post_finish: {graphite-black: P31, zinc-yellow: P11}
      mass:
        base_kg: 1.2
        per_mm: {height_mm: 0.0028}
"""

# A conveyor is the other shape of equipment: one model, ordered to a size,
# with a speed the drive has to be able to reach.
BELT_MANIFEST = """
schema_version: '0.1'
id: acme/conveyor/belt/r1
kind: spec
category: conveyor.belt
name: Belt Unit
manufacturer:
  name: ACME Handling
distribution: public
configuration:
  generator: conveyor
  params:
    length_mm: {min: 600, max: 4000, step: 100, default: 2000}
    width_mm: {values: [200, 300, 400], default: 300}
    height_mm: {min: 500, max: 900, step: 50, default: 750}
  components:
    - role: unit
      category: conveyor.belt
      part_number: BU-{width_mm}x{length_mm}
      dimensions_mm: {belt_thickness: 50, rail: 30}
      mass:
        base_kg: 8.0
        per_mm: {length_mm: 0.0075, width_mm: 0.02}
    - role: stand
      category: structure.pedestal
      part_number: BS-{height_mm}
      dimensions_mm: {leg: 50}
      mass:
        base_kg: 2.0
        per_mm: {height_mm: 0.004}
  behavior:
    speed_mps: {min: 0.02, max: 0.5, default: 0.2}
    payload_kg_per_m: 25
  rules:
    stand_span_max_mm: 1500
"""

# Shelving is the third shape: sizes you pick from a list, plus a *count*
# (the levels) that decides how many shelf boards come with it.
RACK_MANIFEST = """
schema_version: '0.1'
id: acme/rack/shelf/r1
kind: spec
category: structure.rack
name: Shelf Rack
manufacturer:
  name: ACME Storage
distribution: public
specs:
  capacity_kg_per_level: 300
configuration:
  generator: rack
  params:
    width_mm: {values: [900, 1200, 1800], default: 1200}
    depth_mm: {values: [450, 600], default: 600}
    height_mm: {values: [1200, 1800, 2400], default: 1800}
    levels: {min: 2, max: 6, step: 1, default: 4}
  components:
    - role: bay
      category: structure.rack
      part_number: SR-{width_mm}x{depth_mm}x{height_mm}
      dimensions_mm: {upright: 40}
      mass:
        base_kg: 4.0
        per_mm: {height_mm: 0.006, width_mm: 0.004}
    - role: shelf
      category: structure.rack.shelf
      part_number: SR-SH-{width_mm}x{depth_mm}
      dimensions_mm: {thickness: 30}
      mass:
        base_kg: 1.0
        per_m2_kg: 8.0
        area: [width_mm, depth_mm]
  rules:
    level_pitch_min_mm: 250
"""

EXAMPLES = Path(__file__).resolve().parents[2] / "examples"
# A 2.4 x 1.6 m cell: both edge lengths need more than one panel width.
# Wire shelving is not sold as a bay: you buy posts (in pairs) and shelves,
# and the same finish is called something different on each of them.
POST_RACK_MANIFEST = """
schema_version: '0.1'
id: acme/shelf/wire/r1
kind: spec
category: structure.rack
name: Wire Shelving
manufacturer:
  name: ACME Storage
distribution: public
configuration:
  generator: rack
  params:
    width_mm:
      values: [900, 1200]
      default: 1200
    depth_mm:
      values: [450, 600]
      default: 450
    height_mm:
      values: [1400, 1900]
      default: 1900
    levels:
      min: 2
      max: 5
      step: 1
      default: 4
    finish:
      values: [chrome, white]
      default: chrome
  components:
    - role: upright
      category: structure.rack
      part_number: B{height_mm_code}P{finish_code}2
      dimensions_mm: {section: 25.4}
      codes:
        height_mm: {1400: "54", 1900: "74"}
        finish: {chrome: S, white: W}
      mass:
        table:
          - {height_mm: 1400, kg: 2.1}
          - {height_mm: 1900, kg: 2.8}
    - role: shelf
      category: structure.rack.shelf
      part_number: B{depth_mm_code}{width_mm_code}{finish_code}1
      dimensions_mm: {thickness: 30}
      codes:
        depth_mm: {450: "18", 600: "24"}
        width_mm: {900: "36", 1200: "48"}
        finish: {chrome: C, white: W}
      mass:
        table:
          - {depth_mm: 450, width_mm: 900, kg: 3.2}
          - {depth_mm: 450, width_mm: 1200, kg: 4.0}
          - {depth_mm: 600, width_mm: 900, kg: 3.9}
          - {depth_mm: 600, width_mm: 1200, kg: 4.8}
  rules:
    uprights_per_pack: 2
    level_pitch_min_mm: 25.4
"""

# Some stands are cut to order and sold in bands: any height from 700 to 799
# is one article, so the code table is read as the low end of a band.
BAND_MANIFEST = """
schema_version: '0.1'
id: acme/stand/cut-pillar/r1
kind: spec
category: structure.pedestal
name: Cut Pillar
manufacturer:
  name: ACME Framing
distribution: public
configuration:
  generator: pedestal
  params:
    height_mm:
      min: 200
      max: 1300
      step: 1
      default: 750
  components:
    - role: pedestal
      category: structure.pedestal
      part_number: ZFR-F03{height_mm_code}
      dimensions_mm: {column: 280, plate: 30, base_w: 485, base_d: 485, top_w: 280, top_d: 280}
      codes:
        height_mm:
          {200: "2", 300: "3", 400: "4", 500: "5", 600: "6", 700: "7",
           800: "8", 900: "9", 1000: A, 1100: B, 1200: C}
      mass:
        base_kg: 30.4
        per_mm: {height_mm: 0.048}
"""

# A stand is the other half of the framing catalogue: the aluminium frame is
# one article and the board on it is another, so the bench takes two lines.
STAND_MANIFEST = """
schema_version: '0.1'
id: acme/stand/frame-bench/r1
kind: spec
category: structure.table
name: Frame Bench
manufacturer:
  name: ACME Framing
distribution: public
configuration:
  generator: table
  params:
    width_mm:
      values: [900, 1200, 1500]
      default: 1200
    depth_mm:
      values: [600, 750]
      default: 600
    height_mm:
      values: [700, 750, 800, 900]
      default: 750
  components:
    - role: frame
      category: structure.table
      part_number: FB-{width_mm}x{depth_mm}x{height_mm}
      dimensions_mm: {leg: 40}
      mass:
        base_kg: 6.0
        per_mm: {width_mm: 0.008, depth_mm: 0.006, height_mm: 0.009}
    - role: top
      category: structure.table
      part_number: FB-TOP-{width_mm}x{depth_mm}
      dimensions_mm: {thickness: 25}
      mass:
        base_kg: 1.0
        per_m2_kg: 14.0
        area: [width_mm, depth_mm]
"""

# A pedestal is one article — what a robot is bolted to.
PILLAR_MANIFEST = """
schema_version: '0.1'
id: acme/stand/robot-pillar/r1
kind: spec
category: structure.pedestal
name: Robot Pillar
manufacturer:
  name: ACME Framing
distribution: public
configuration:
  generator: pedestal
  params:
    height_mm:
      values: [400, 500, 600, 700]
      default: 500
    finish:
      values: [painted, plated]
      default: painted
  components:
    - role: pedestal
      category: structure.pedestal
      part_number: RP-{height_mm}{finish_code}
      dimensions_mm:
        column: 180
        plate: 20
        base_w: 450
        base_d: 450
        top_w: 300
        top_d: 300
      codes:
        finish: {painted: K, plated: P}
      mass:
        base_kg: 12.0
        per_mm: {height_mm: 0.05}
"""

# A control cabinet: the enclosure is the article, the plinth base and the
# mounting plate are articles of their own, and a size nobody sells has no
# row in the mass table.
CABINET_MANIFEST = """
schema_version: '0.1'
id: acme/panel/enclosure/r1
kind: spec
category: structure.cabinet
name: Panel Enclosure
manufacturer:
  name: ACME Panels
distribution: public
mechanical:
  footprint_mm: [800, 600]
  height_mm: 2200
  mass_kg: 150.0
  mount: floor
specs:
  ip_rating: IP55
configuration:
  generator: cabinet
  params:
    width_mm:
      values: [600, 800, 1000]
      default: 800
    height_mm:
      values: [1600, 2100]
      default: 2100
    depth_mm:
      values: [400, 600]
      default: 600
    base_height_mm:
      values: [50, 100]
      default: 100
  components:
    - role: body
      category: structure.cabinet
      part_number: PE{depth_mm_code}-{width_mm_code}{height_mm_code}
      codes:
        depth_mm: {400: "40", 600: "60"}
        width_mm: {600: "6", 800: "8", 1000: "10"}
        height_mm: {1600: "16", 2100: "21"}
      mass:
        table:
          - {width_mm: 600, height_mm: 1600, depth_mm: 400, kg: 84.0}
          - {width_mm: 800, height_mm: 2100, depth_mm: 600, kg: 150.0}
          - {width_mm: 1000, height_mm: 2100, depth_mm: 600, kg: 176.0}
    - role: base
      category: structure.cabinet.base
      part_number: PB-{width_mm_code}{depth_mm_code}{base_height_mm_code}
      codes:
        width_mm: {600: "6", 800: "8", 1000: "10"}
        depth_mm: {400: "40", 600: "60"}
        base_height_mm: {50: "05", 100: "10"}
      mass:
        base_kg: 2.0
        per_mm: {width_mm: 0.008}
    - role: plate
      category: structure.cabinet.plate
      part_number: PP-{width_mm_code}{height_mm_code}
      dimensions_mm: {thickness: 2.3}
      codes:
        width_mm: {600: "6", 800: "8", 1000: "10"}
        height_mm: {1600: "16", 2100: "21"}
      mass:
        base_kg: 0.0
        per_m2_kg: 18.0
        area: [width_mm, height_mm]
"""

# An article number that cannot be composed from the axes — the pack lists
# the sold combinations instead, each with the number it is sold under.
AX_MANIFEST = """
schema_version: '0.1'
id: acme/ax/steel-box/r1
kind: spec
category: structure.cabinet
name: AX Steel Box
manufacturer:
  name: ACME Boxes
distribution: public
configuration:
  generator: cabinet
  params:
    width_mm: {values: [600, 800], default: 800}
    height_mm: {values: [800, 1000], default: 1000}
    depth_mm: {values: [300, 400], default: 300}
  components:
    - role: body
      category: structure.cabinet
      variants:
        - {width_mm: 600, height_mm: 800, depth_mm: 400, part_number: AX 1059.000, kg: 35.5}
        - {width_mm: 800, height_mm: 1000, depth_mm: 300, part_number: AX 1180.000, kg: 49.7}
        - {width_mm: 800, height_mm: 1000, depth_mm: 400, part_number: AX 1181.000, kg: 56.0}
"""

RING = [(-1.2, -0.6), (1.2, -0.6), (1.2, 1.0), (-1.2, 1.0)]


@pytest.fixture()
def pack(tmp_path: Path) -> Path:
    """The package as it sits on disk — how the catalog builder validates one
    before it is published, and what `catalog=<path>` takes."""
    directory = tmp_path / "guard"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(MANIFEST)
    return directory


@pytest.fixture()
def wire(tmp_path: Path) -> Path:
    directory = tmp_path / "wire"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(POST_RACK_MANIFEST)
    return directory


@pytest.fixture()
def coded(tmp_path: Path) -> Path:
    directory = tmp_path / "coded"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(CODED_MANIFEST)
    return directory


@pytest.fixture()
def belt(tmp_path: Path) -> Path:
    directory = tmp_path / "belt"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(BELT_MANIFEST)
    return directory


@pytest.fixture()
def shelving(tmp_path: Path) -> Path:
    directory = tmp_path / "rack"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(RACK_MANIFEST)
    return directory


@pytest.fixture()
def stand(tmp_path: Path) -> Path:
    directory = tmp_path / "bench"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(STAND_MANIFEST)
    return directory


@pytest.fixture()
def pillar(tmp_path: Path) -> Path:
    directory = tmp_path / "pillar"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(PILLAR_MANIFEST)
    return directory


@pytest.fixture()
def enclosure(tmp_path: Path) -> Path:
    directory = tmp_path / "enclosure"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(CABINET_MANIFEST)
    return directory


@pytest.fixture()
def hub(pack: Path, monkeypatch: pytest.MonkeyPatch) -> dict:
    """`catalog=<id>` — the same package reached through the dataset."""
    # The real cache lays a snapshot out as <…>/snapshots/<sha>/<id>, and the
    # revision a package came from is read back off that path.
    repo = pack.parent / "dataset" / "snapshots" / SHA
    (repo / FENCE_ID).mkdir(parents=True)
    (repo / FENCE_ID / "manifest.yaml").write_text(MANIFEST)
    (repo / "index.json").write_text(
        json.dumps(
            {
                "schema_version": "0.1",
                "generated_at": "2026-08-21",
                "products": [
                    {
                        "id": FENCE_ID,
                        "kind": "spec",
                        "category": "structure.fence",
                        "name": "Guard Fence",
                        "manufacturer": "ACME Guarding",
                        "specs": {},
                        "validation_level": "V2",
                        "distribution": "public",
                        "assets": {"urdf": None, "usd": None},
                    }
                ],
            }
        )
    )
    calls: dict = {}
    fake = types.ModuleType("huggingface_hub")

    def dataset_info(repo_id, *, revision=None, timeout=None, files_metadata=False, token=None):
        calls["revision_requested"] = revision
        return types.SimpleNamespace(sha=SHA)

    def hf_hub_download(repo_id, filename=None, repo_type=None, revision=None):
        return str(repo / filename)

    def snapshot_download(repo_id, repo_type=None, revision=None, allow_patterns=None):
        calls["allow_patterns"] = allow_patterns
        return str(repo)

    fake.dataset_info = dataset_info
    fake.hf_hub_download = hf_hub_download
    fake.snapshot_download = snapshot_download
    monkeypatch.setitem(sys.modules, "huggingface_hub", fake)
    return calls


def scene_() -> bt.Scene:
    return bt.Scene(bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf"))


def rows(scene) -> dict:
    return {row["names"][0]: row for row in scene.bom().rows}


def test_the_fence_is_built_from_widths_that_exist(pack: Path) -> None:
    scene = scene_()
    built = bt.parts.fence(scene, "fence", path=RING, catalog=pack, height=2.0)
    # Every panel is one of the catalogue widths, and every edge is covered:
    # a 2.4 m edge takes 1000 + 1000 + 200 and a 1.6 m edge 1000 + 200 + 200
    # (the posts between them count towards the length).
    widths = sorted(
        round((hi[0] - lo[0]) * 1000) if abs(hi[0] - lo[0]) > abs(hi[1] - lo[1])
        else round((hi[1] - lo[1]) * 1000)
        for name in built.obstacles
        if "/panels/" in name
        for lo, hi in [scene.obstacle_bounds(name)]
    )
    assert set(widths) <= {200, 400, 600, 800, 1000, 1200}
    assert widths.count(1000) == 6 and widths.count(200) == 6
    # The run reaches the corners: the panels plus one post per bay fill the
    # edge to within the catalog's tolerance (25 mm).
    for edge, length in ((0, 2.4), (1, 1.6)):
        bays = [
            n for n in built.obstacles
            if "/panels/" in n and n.endswith(tuple(f"/e{edge}_{i}" for i in range(9)))
        ]
        panels = sum(
            max(hi[0] - lo[0], hi[1] - lo[1]) for lo, hi in map(scene.obstacle_bounds, bays)
        )
        assert length - (panels + 0.06 * len(bays)) == pytest.approx(0.0, abs=0.026)


def test_every_width_lands_on_the_bom_as_its_own_orderable_line(pack: Path) -> None:
    scene = scene_()
    bt.parts.fence(scene, "fence", path=RING, catalog=pack, height=2.0, door=(0, 1))
    by = rows(scene)
    # The fence as one product — the layout sheet labels it once, and it
    # carries the configuration. No mass on it: the panels have that.
    fence = by["fence"]
    assert fence["qty"] == 1 and fence["model"] == "Guard Fence"
    assert fence["manufacturer"] == "ACME Guarding"
    assert fence["catalog"].startswith(FENCE_ID)
    assert fence["attributes"]["height_mm"] == "2000"
    assert fence["attributes"]["mesh_mm"] == "49x49"
    assert "mass_kg" not in fence["attributes"]
    # One line per width, with the part number you would order it by.
    panels = {
        name: row for name, row in by.items() if name.startswith("fence/panels/")
    }
    # The door edge is packed around the door: 1000 door + 600 + 600.
    assert {row["model"] for row in panels.values()} == {
        "GP-2000x1000", "GP-2000x600", "GP-2000x200",
    }
    assert by["fence/panels/w1000"]["qty"] == 4 and by["fence/panels/w600"]["qty"] == 2
    assert by["fence/panels/w1000"]["attributes"]["mass_kg"] == pytest.approx(11.0)
    assert by["fence/posts"]["model"] == "GPP-2000"
    assert by["fence/posts"]["attributes"]["mass_kg"] == pytest.approx(7.0)
    # The door is as wide as the catalogue sells and weighs what the table says.
    assert by["fence/door"]["model"] == "GPD-2000x1000"
    assert by["fence/door"]["attributes"]["mass_kg"] == pytest.approx(18.0)
    # Totals are the sum of the parts, not of the fence line.
    total = sum(
        row["qty"] * row["attributes"]["mass_kg"]
        for row in by.values()
        if "mass_kg" in row.get("attributes", {})
    )
    assert scene.bom().total("mass_kg") == pytest.approx(total)


def test_a_height_nobody_sells_is_refused_with_the_ones_that_are(pack: Path) -> None:
    scene = scene_()
    with pytest.raises(ValueError, match="height_mm=1800 is not available.*1600 / 2000 / 2200"):
        bt.parts.fence(scene, "fence", path=RING, catalog=pack, height=1.8)
    # And nothing was left behind by the attempt.
    assert scene.obstacle_names == []


def test_an_edge_that_cannot_be_built_says_what_would_fit(pack: Path) -> None:
    scene = scene_()
    with pytest.raises(ValueError, match="cannot be built.*Nearest buildable: 460 mm / 520 mm"):
        bt.parts.fence(scene, "fence", path=[(0, 0), (0.5, 0)], catalog=pack, closed=False)


def test_parameters_are_chosen_by_name_and_recorded(pack: Path) -> None:
    scene = scene_()
    bt.parts.fence(scene, "fence", path=RING, catalog=pack, height=2.2, mesh_mm="20x20")
    fence = rows(scene)["fence"]
    assert fence["attributes"]["mesh_mm"] == "20x20"
    assert fence["attributes"]["height_mm"] == "2200"
    assert rows(scene)["fence/posts"]["model"] == "GPP-2200"
    with pytest.raises(ValueError, match="mesh_mm=10x10 is not available"):
        bt.parts.fence(scene, "f2", path=RING, catalog=pack, mesh_mm="10x10")


def test_the_bom_carries_the_article_number_the_maker_prints(coded: Path) -> None:
    """A dimension is not always what the article number says. Here 2200 mm
    is written 220 on the panel and 230 on the post — same fence, one order
    code per part — and a colour picks the post's prefix."""
    scene = scene_()
    bt.parts.fence(scene, "fence", path=RING, catalog=coded, post_finish="zinc-yellow")
    by = rows(scene)
    # 2400 mm edge = 1500 + 800 with 50 mm posts; 1600 = 800 + 400 + 250.
    assert {row["model"] for name, row in by.items() if "/panels/" in name} == {
        "W322-220150", "W322-220080", "W322-220040", "W322-220025",
    }
    assert by["fence/posts"]["model"] == "P11-230"
    assert by["fence"]["attributes"]["post_finish"] == "zinc-yellow"
    # Mesh by the square metre, frame by the edge: 2.4 x 2.2 x 1.5 + 0.0022 x 3700
    assert by["fence/panels/w1500"]["attributes"]["mass_kg"] == pytest.approx(16.06)


def test_an_order_code_the_pack_does_not_have_says_so(coded: Path, tmp_path: Path) -> None:
    directory = tmp_path / "holed"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(
        CODED_MANIFEST.replace(', 2200: "230"', "").replace(', "2200": "230"', "")
    )
    scene = scene_()
    with pytest.raises(ValueError, match="post has no order code for height_mm=2200"):
        bt.parts.fence(scene, "fence", path=RING, catalog=directory)


def test_the_panel_pitch_still_caps_the_width(pack: Path) -> None:
    """With a catalog `panel_pitch` is an upper bound, not the pitch itself —
    the widths still come from what is sold."""
    scene = scene_()
    square = [(0, 0), (1.6, 0), (1.6, 1.6), (0, 1.6)]
    bt.parts.fence(scene, "fence", path=square, catalog=pack, panel_pitch=0.6)
    models = {row["model"] for name, row in rows(scene).items() if "/panels/" in name}
    assert models == {"GP-2000x600", "GP-2000x200"}
    # Ask for panels that cannot reach the corners and it says so.
    with pytest.raises(ValueError, match="cannot be built"):
        bt.parts.fence(scene, "wide", path=RING, catalog=pack, panel_pitch=0.6)


def test_the_layout_sheet_still_labels_the_fence_once(pack: Path, tmp_path: Path) -> None:
    """One product, one label — that is why the fence keeps a part of its own
    on top of the per-width lines."""
    scene = scene_()
    built = bt.parts.fence(scene, "fence", path=RING, catalog=pack, door=(0, 1))
    sheet = tmp_path / "layout.svg"
    scene.export_layout(sheet)
    assert sheet.read_text().count("Guard Fence") == 1
    built.remove(scene)
    assert scene.obstacle_names == [] and scene.parts() == []


def test_a_catalog_id_resolves_through_the_dataset_and_pins_the_revision(hub: dict) -> None:
    scene = scene_()
    bt.parts.fence(scene, "fence", path=RING, catalog=FENCE_ID, height=2.0)
    assert hub["allow_patterns"] == [f"{FENCE_ID}/*"]
    fence = rows(scene)["fence"]
    assert fence["catalog"] == f"{FENCE_ID}@{SHA}"


# ------------------------------------------------------------------ conveyor


def test_the_conveyor_is_a_size_you_can_order(belt: Path) -> None:
    scene = scene_()
    built = bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0))
    # Omitted dimensions come from the catalog — including the stand height,
    # which is why (x, y) is enough to place it.
    lo, hi = scene.obstacle_bounds("conv/belt")
    assert hi[0] - lo[0] == pytest.approx(2.0) and hi[1] - lo[1] == pytest.approx(0.3)
    assert hi[2] == pytest.approx(0.75)
    row = rows(scene)["conv"]
    assert row["model"] == "BU-300x2000" and row["description"] == "Belt Unit"
    assert row["category"] == "conveyor.belt"
    assert row["catalog"].startswith(BELT_ID)
    # 8.0 + 0.0075 x 2000 + 0.02 x 300
    assert row["attributes"]["mass_kg"] == pytest.approx(29.0)
    assert row["attributes"]["speed_mps"] == "0.2"
    assert row["attributes"]["payload_kg_per_m"] == "25"
    # The stands are spaced by the catalog's maximum span: 2 m at 1.5 m -> 3.
    stands = rows(scene)["conv/stands"]
    assert (stands["model"], stands["qty"]) == ("BS-750", 3)
    assert stands["attributes"]["mass_kg"] == pytest.approx(5.0)
    assert scene.bom().total("mass_kg") == pytest.approx(29.0 + 3 * 5.0)
    assert built.devices == ["conv"] and sorted(built.frames) == ["conv/infeed", "conv/outfeed"]
    # A longer run needs more stands, and weighs more, without touching the code.
    built.remove(scene)
    bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0), length=4.0, width=0.4)
    assert rows(scene)["conv"]["model"] == "BU-400x4000"
    assert rows(scene)["conv/stands"]["qty"] == 4


def test_a_speed_the_drive_cannot_reach_is_refused(belt: Path) -> None:
    """E2 の受け入れ条件 — `behavior:` は幾何より先に挙動を供給する。"""
    scene = scene_()
    with pytest.raises(ValueError, match=r"speed_mps=0.8 is out of range 0.02..0.5"):
        bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0), speed=0.8)
    assert scene.obstacle_names == []
    # A speed inside the range is set on the device and recorded as ordered.
    bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0), speed=0.35)
    assert rows(scene)["conv"]["attributes"]["speed_mps"] == "0.35"


def test_a_size_the_catalog_does_not_sell_is_refused(belt: Path) -> None:
    scene = scene_()
    with pytest.raises(ValueError, match=r"length_mm=4030 is out of range 600..4000"):
        bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0), length=4.03)
    with pytest.raises(ValueError, match="length_mm=3030 is off the 100 step — nearest is 3000"):
        bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0), length=3.03)
    with pytest.raises(ValueError, match="width_mm=350 is not available.*200 / 300 / 400"):
        bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0), width=0.35)
    with pytest.raises(ValueError, match="height_mm=770 is off the 50 step"):
        bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0, 0.77))


def test_the_conveyor_body_is_still_labelled_once(belt: Path, tmp_path: Path) -> None:
    """The belt and rails are the device's geometry, so the sheet labels them
    with the device — even though the stands make it a nested name. The
    stands have a part of their own, so they keep their line and their
    label."""
    scene = scene_()
    bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.9, 0.0))
    sheet = tmp_path / "layout.svg"
    scene.export_layout(sheet)
    labels = re.findall(r"<text[^>]*>([^<]*)</text>", sheet.read_text())
    assert labels.count("conv") == 1
    assert "stands (BS-750)" in labels
    assert "belt" not in labels and "rail_l" not in labels


def test_a_conveyor_pack_is_not_a_fence_pack(belt: Path, pack: Path) -> None:
    scene = scene_()
    with pytest.raises(ValueError, match="is a `conveyor` package"):
        bt.parts.fence(scene, "fence", path=RING, catalog=belt)
    with pytest.raises(ValueError, match="is a `fence` package"):
        bt.parts.conveyor(scene, "conv", catalog=pack, position=(0.9, 0.0))


# ---------------------------------------------------------------------- rack


def test_the_rack_puts_a_frame_on_every_shelf(shelving: Path) -> None:
    """A rack is where parts sit, so what the cell needs from it is a frame
    per level — that is what a pick aims at."""
    scene = scene_()
    built = bt.parts.rack(scene, "rack", catalog=shelving, position=(1.0, 0.5))
    assert built.frames == [f"rack/level{i}" for i in range(4)]
    # Evenly spaced with the top shelf at the bay height.
    heights = [round(scene.frame(f)[0][2], 3) for f in built.frames]
    assert heights == [0.45, 0.9, 1.35, 1.8]
    for f in built.frames:
        x, y, _ = scene.frame(f)[0]
        assert (round(x, 3), round(y, 3)) == (1.0, 0.5)
    # Four uprights and one board per level.
    assert sum("/uprights/" in n for n in built.obstacles) == 4
    assert sum("/shelves/" in n for n in built.obstacles) == 4


def test_the_shelves_are_their_own_line_counted_from_the_levels(shelving: Path) -> None:
    scene = scene_()
    bt.parts.rack(scene, "rack", catalog=shelving, position=(1.0, 0.5), levels=6, size=(1.8, 0.6, 2.4))
    bay, shelves = rows(scene)["rack"], rows(scene)["rack/shelves"]
    assert bay["model"] == "SR-1800x600x2400" and bay["description"] == "Shelf Rack"
    assert bay["catalog"].startswith(RACK_ID)
    assert bay["attributes"]["levels"] == "6"
    # The datasheet number the generator does not use still reaches the bill.
    assert bay["attributes"]["capacity_kg_per_level"] == "300"
    # 4.0 + 0.006 x 2400 + 0.004 x 1800
    assert bay["attributes"]["mass_kg"] == pytest.approx(25.6)
    assert (shelves["model"], shelves["qty"]) == ("SR-SH-1800x600", 6)
    assert shelves["attributes"]["mass_kg"] == pytest.approx(1.0 + 1.8 * 0.6 * 8.0)
    assert scene.bom().total("mass_kg") == pytest.approx(25.6 + 6 * (1.0 + 1.8 * 0.6 * 8.0))


def test_levels_that_do_not_fit_the_bay_are_refused(shelving: Path) -> None:
    scene = scene_()
    with pytest.raises(ValueError, match="6 levels in 1200 mm leaves 200 mm"):
        bt.parts.rack(scene, "rack", catalog=shelving, position=(1.0, 0.5), levels=6, height_mm=1200)
    with pytest.raises(ValueError, match="width_mm=1300 is not available"):
        bt.parts.rack(scene, "rack", catalog=shelving, position=(1.0, 0.5), size=(1.3, 0.6, 1.8))
    with pytest.raises(ValueError, match=r"levels=8 is out of range 2..6"):
        bt.parts.rack(scene, "rack", catalog=shelving, position=(1.0, 0.5), levels=8)
    assert scene.obstacle_names == []


def test_the_rack_sheet_labels_the_bay_once(shelving: Path, tmp_path: Path) -> None:
    scene = scene_()
    bt.parts.rack(scene, "rack", catalog=shelving, position=(1.0, 0.5))
    sheet = tmp_path / "layout.svg"
    scene.export_layout(sheet)
    labels = re.findall(r"<text[^>]*>([^<]*)</text>", sheet.read_text())
    assert labels.count("rack (SR-1200x600x1800)") == 1
    assert "shelves" not in labels


PARTIAL_MANIFEST = """
schema_version: '0.1'
id: acme/rack/half/r1
kind: spec
category: structure.rack
name: Half Spec Rack
manufacturer:
  name: ACME Storage
distribution: public
configuration:
  generator: rack
  params:
    width_mm: {values: [1200], default: 1200}
  components:
    - role: bay
      category: structure.rack
      part_number: HR-{width_mm}
"""


def test_a_pack_that_sizes_only_some_of_it_leaves_the_rest_to_the_caller(tmp_path: Path) -> None:
    """Not every maker sells every axis from a list. A pack that names only
    the ones it does still builds — the caller supplies the rest, and asking
    for what it cannot size says so."""
    directory = tmp_path / "half"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(PARTIAL_MANIFEST)
    scene = scene_()
    built = bt.parts.rack(scene, "rack", (1.2, 0.6, 1.8), (0.0, 0.0), catalog=directory, levels=3)
    assert len(built.frames) == 3
    assert rows(scene)["rack"]["model"] == "HR-1200"
    # No shelf component: no second line, and the generator keeps its own
    # board thickness.
    assert "rack/shelves" not in rows(scene)
    with pytest.raises(ValueError, match="does not size the depth, height — pass size="):
        bt.parts.rack(scene, "other", catalog=directory, position=(2.0, 0.0))


def test_shelving_bought_as_posts_and_shelves_lists_both(wire: Path) -> None:
    """No bay article to name, so the group line carries the series and the
    posts get their own — four of them, in the pairs they are sold in. The
    finish is one choice with a different code on each part."""
    scene = scene_()
    built = bt.parts.rack(scene, "shelf", catalog=wire, position=(0.0, 0.0))
    assert len(built.frames) == 4
    by = rows(scene)
    series = by["shelf"]
    assert series["model"] == "Wire Shelving" and series["qty"] == 1
    assert "mass_kg" not in series["attributes"]          # 二重計上しない
    assert by["shelf/uprights"]["model"] == "B74PS2"      # ステンレスポール 1900
    assert by["shelf/uprights"]["qty"] == 2               # 4 本 = 2 本入り x 2
    assert by["shelf/uprights"]["attributes"]["mass_kg"] == pytest.approx(2.8)
    assert by["shelf/shelves"]["model"] == "B1848C1"      # 奥行 450 x 間口 1200 クローム
    assert by["shelf/shelves"]["qty"] == 4
    assert scene.bom().total("mass_kg") == pytest.approx(2 * 2.8 + 4 * 4.0)
    # 仕上げは 1 つの軸だが、ポールは S、棚板は C — 部材ごとのコード表が効く
    other = scene_()
    bt.parts.rack(other, "shelf", catalog=wire, position=(0.0, 0.0), finish="white", depth_mm=600)
    assert rows(other)["shelf/uprights"]["model"] == "B74PW2"
    assert rows(other)["shelf/shelves"]["model"] == "B2448W1"


# ------------------------------------------------------------ stand, pedestal


def test_the_bench_is_a_size_you_can_order_and_the_board_is_its_own_line(stand: Path) -> None:
    """An aluminium stand is bought as a frame plus a board — two articles,
    two BOM lines — and the sizes are the ones the maker cuts to."""
    scene = scene_()
    built = bt.parts.table(scene, "bench", catalog=stand, position=(0.0, 0.0))
    # The pack sizes it, so `position` alone was enough.
    lo, hi = scene.obstacle_bounds("bench/top")
    assert (round(hi[0] - lo[0], 3), round(hi[1] - lo[1], 3)) == (1.2, 0.6)
    assert hi[2] == pytest.approx(0.75)
    assert built.frames == ["bench/top"]          # where the work sits
    by = rows(scene)
    frame = by["bench"]
    assert frame["model"] == "FB-1200x600x750" and frame["manufacturer"] == "ACME Framing"
    assert frame["description"] == "Frame Bench"
    assert frame["catalog"].startswith("acme/stand/frame-bench/r1")
    # 6.0 + 0.008x1200 + 0.006x600 + 0.009x750
    assert frame["attributes"]["mass_kg"] == pytest.approx(25.95)
    board = by["bench/top"]
    assert board["model"] == "FB-TOP-1200x600" and board["qty"] == 1
    assert board["attributes"]["mass_kg"] == pytest.approx(11.08)   # 1.0 + 0.72 x 14
    assert scene.bom().total("mass_kg") == pytest.approx(25.95 + 11.08)


def test_a_bench_size_nobody_cuts_is_refused(stand: Path) -> None:
    scene = scene_()
    with pytest.raises(ValueError, match=r"width_mm=1000 is not available — choose from 900 / 1200 / 1500"):
        bt.parts.table(scene, "bench", (1.0, 0.6, 0.75), (0.0, 0.0), catalog=stand)
    with pytest.raises(ValueError, match="height_mm=850 is not available"):
        bt.parts.table(scene, "bench", (1.2, 0.6, 0.85), (0.0, 0.0), catalog=stand)


def test_the_pedestal_names_the_stand_the_robot_is_bolted_to(pillar: Path) -> None:
    """The mount frame is the robot's base pose, and the line under it says
    which stand was ordered — the finish is part of that number."""
    scene = scene_()
    built = bt.parts.pedestal(scene, "ped", catalog=pillar, position=(1.0, 0.0))
    assert built.frames == ["ped/mount"]
    assert scene.frame("ped/mount")[0][2] == pytest.approx(0.5)     # the pack's height
    lo, hi = scene.obstacle_bounds("ped/base")
    assert (round(hi[0] - lo[0], 3), round(hi[1] - lo[1], 3)) == (0.45, 0.45)
    lo, hi = scene.obstacle_bounds("ped/column")
    assert round(hi[0] - lo[0], 3) == 0.18
    row = rows(scene)["ped"]
    assert row["model"] == "RP-500K" and row["attributes"]["finish"] == "painted"
    assert row["attributes"]["mass_kg"] == pytest.approx(37.0)      # 12.0 + 0.05 x 500
    # The finish is an axis of the part number, chosen by name.
    scene2 = scene_()
    bt.parts.pedestal(scene2, "ped", catalog=pillar, position=(0.0, 0.0), height=0.7, finish="plated")
    assert rows(scene2)["ped"]["model"] == "RP-700P"
    with pytest.raises(ValueError, match="height_mm=550 is not available"):
        bt.parts.pedestal(scene_(), "ped", catalog=pillar, position=(0.0, 0.0), height=0.55)


def test_a_stand_pack_without_a_height_leaves_it_to_the_caller(tmp_path: Path) -> None:
    """Not every stand is sold by height (a maker may cut the column to
    order), and the generator says so rather than guessing."""
    directory = tmp_path / "cut"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(
        PILLAR_MANIFEST.replace("""    height_mm:
      values: [400, 500, 600, 700]
      default: 500
""", "")
        .replace("RP-{height_mm}{finish_code}", "RP-CUT{finish_code}")
        .replace("        per_mm: {height_mm: 0.05}\n", "")
    )
    scene = scene_()
    bt.parts.pedestal(scene, "ped", 0.62, (0.0, 0.0), catalog=directory)
    assert scene.frame("ped/mount")[0][2] == pytest.approx(0.62)
    assert rows(scene)["ped"]["model"] == "RP-CUTK"
    with pytest.raises(ValueError, match="does not size the height — pass height="):
        bt.parts.pedestal(scene_(), "ped", catalog=directory, position=(0.0, 0.0))
    # ...and a pack that weighs a part by an axis it does not sell says so,
    # rather than quietly leaving the term out.
    (directory / "manifest.yaml").write_text(
        (directory / "manifest.yaml").read_text().replace(
            "        base_kg: 12.0\n", "        base_kg: 12.0\n        per_mm: {height_mm: 0.05}\n"
        )
    )
    with pytest.raises(ValueError, match="the mass of 'pedestal' needs height_mm"):
        bt.parts.pedestal(scene_(), "ped", 0.62, (0.0, 0.0), catalog=directory)


def test_a_stand_cut_to_order_still_names_one_article(tmp_path: Path) -> None:
    """A height given to the millimetre still lands on a part number, because
    the pack codes the axis in bands — and the mass follows the cut."""
    directory = tmp_path / "cut"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(BAND_MANIFEST)
    scene = scene_()
    bt.parts.pedestal(scene, "ped", 0.75, (0.0, 0.0), catalog=directory)
    row = rows(scene)["ped"]
    assert row["model"] == "ZFR-F037"
    assert row["attributes"]["mass_kg"] == pytest.approx(66.4)      # 30.4 + 0.048 x 750
    for height, code in ((0.2, "2"), (0.799, "7"), (0.8, "8"), (1.0, "A"), (1.3, "C")):
        one = scene_()
        bt.parts.pedestal(one, "ped", height, (0.0, 0.0), catalog=directory)
        assert rows(one)["ped"]["model"] == f"ZFR-F03{code}"
    with pytest.raises(ValueError, match=r"height_mm=1400 is out of range 200\.\.1300"):
        bt.parts.pedestal(scene_(), "ped", 1.4, (0.0, 0.0), catalog=directory)


def test_the_cabinet_names_the_enclosure_and_its_articles(enclosure: Path) -> None:
    """A control cabinet is customised the way the maker sells it: a size
    from the matrix, a plinth base and a mounting plate as articles of their
    own. Three lines, each with the number you would order it by — what is
    *inside* the cabinet is other people's BOM lines."""
    scene = scene_()
    built = bt.parts.cabinet(scene, "cab", catalog=enclosure, position=(1.0, 0.5))
    # The massing: plinth, body on top of it, plate standing inside.
    massing = sorted(n for n in built.obstacles if "/trim/" not in n)
    assert massing == ["cab/base", "cab/body", "cab/plate"]
    lo, hi = scene.obstacle_bounds("cab/body")
    assert (round(hi[0] - lo[0], 3), round(hi[1] - lo[1], 3)) == (0.8, 0.6)
    assert (lo[2], hi[2]) == (pytest.approx(0.1), pytest.approx(2.2))   # on its plinth
    # The door-face frame, floor level — where an operator stands.
    assert built.frames[:1] == ["cab/front"]
    fx, fy, fz = scene.frame("cab/front")[0]
    assert (fx, fy, fz) == (pytest.approx(1.0), pytest.approx(0.2), pytest.approx(0.0))
    # Three orderable lines: enclosure + base + plate.
    table = rows(scene)
    body, plinth, mount = table["cab"], table["cab/base"], table["cab/plate"]
    assert body["model"] == "PE60-821" and body["qty"] == 1
    assert body["attributes"]["mass_kg"] == pytest.approx(150.0)
    assert body["attributes"]["width_mm"] == "800" and body["attributes"]["ip_rating"] == "IP55"
    assert plinth["model"] == "PB-86010"
    assert plinth["attributes"]["mass_kg"] == pytest.approx(8.4)        # 2.0 + 0.008 x 800
    assert mount["model"] == "PP-821"
    assert mount["attributes"]["mass_kg"] == pytest.approx(30.24)       # 0.8 x 2.1 x 18
    # A width nobody sells is refused with the ones that are.
    with pytest.raises(ValueError, match="width_mm=700 is not available — choose from 600 / 800 / 1000"):
        bt.parts.cabinet(scene_(), "cab", (0.7, 0.6, 2.1), (0.0, 0.0), catalog=enclosure)
    # The plinth height is an axis of its own: 50 or 100 mm, in the number.
    low = scene_()
    bt.parts.cabinet(low, "cab", catalog=enclosure, position=(0.0, 0.0), base_height=0.05)
    assert rows(low)["cab/base"]["model"] == "PB-86005"
    lo, hi = low.obstacle_bounds("cab/body")
    assert lo[2] == pytest.approx(0.05)
    with pytest.raises(ValueError, match="base_height_mm=70 is not available"):
        bt.parts.cabinet(scene_(), "cab", catalog=enclosure, position=(0.0, 0.0), base_height=0.07)
    # Leave the articles out and their lines go with them.
    bare = scene_()
    built = bt.parts.cabinet(bare, "cab", catalog=enclosure, position=(0.0, 0.0),
                             base=False, plate=False)
    assert sorted(n for n in built.obstacles if "/trim/" not in n) == ["cab/body"]
    assert {n for n in rows(bare) if n.startswith("cab")} == {"cab"}
    lo, hi = bare.obstacle_bounds("cab/body")
    assert (lo[2], hi[2]) == (pytest.approx(0.0), pytest.approx(2.1))   # straight on the floor


def test_a_cabinet_size_nobody_sells_is_stopped_by_the_mass_table(enclosure: Path) -> None:
    """The axes are independent but the sold sizes are not a full grid — the
    hole in the mass table is what stops a combination nobody sells."""
    with pytest.raises(ValueError, match="no mass row for body"):
        bt.parts.cabinet(scene_(), "cab", (0.6, 0.6, 2.1), (0.0, 0.0), catalog=enclosure)
    # The same size with the depth it is sold in is fine.
    scene = scene_()
    bt.parts.cabinet(scene, "cab", (0.6, 0.4, 1.6), (0.0, 0.0), catalog=enclosure)
    assert rows(scene)["cab"]["model"] == "PE40-616"


def test_a_hand_written_cabinet_is_one_line(enclosure: Path) -> None:
    """Without a catalog the cabinet works like every hand-written part: a
    box (no plinth, no plate, no trim) and one line saying what it is."""
    scene = scene_()
    built = bt.parts.cabinet(scene, "cab", (0.5, 0.4, 1.2), (0.0, 0.0),
                             model="PNL-500", manufacturer="ACME Panels")
    assert built.obstacles == ["cab/body"] and built.frames == ["cab/front"]
    row = rows(scene)["cab"]
    assert row["model"] == "PNL-500" and row["category"] == "structure.cabinet"
    with pytest.raises(ValueError, match="size is required without a catalog"):
        bt.parts.cabinet(scene_(), "cab")


def test_a_variant_table_is_the_article_list(tmp_path: Path) -> None:
    """Some article numbers cannot be composed from the axes (Rittal's
    1050.000 is 500x500x210 — a plain running number). The pack lists each
    sold combination with its number and weight instead, and a combination
    it does not list is refused as *not sold*, not as a missing mass row."""
    directory = tmp_path / "axbox"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(AX_MANIFEST)
    scene = scene_()
    bt.parts.cabinet(scene, "box", catalog=directory, position=(0.0, 2.0, 1.2))
    row = rows(scene)["box"]
    assert row["model"] == "AX 1180.000"
    assert row["attributes"]["mass_kg"] == pytest.approx(49.7)
    # Another sold combination, sized explicitly (width, depth, height).
    scene2 = scene_()
    bt.parts.cabinet(scene2, "box", (0.6, 0.4, 0.8), (1.0, 0.0, 1.2), catalog=directory)
    assert rows(scene2)["box"]["model"] == "AX 1059.000"
    # Every axis value is legal on its own; the combination is what is not sold.
    with pytest.raises(ValueError, match="no body is sold at width_mm=600 x height_mm=1000 x depth_mm=300"):
        bt.parts.cabinet(scene_(), "box", (0.6, 0.3, 1.0), (0.0, 0.0), catalog=directory)


# -------------------------------------------------------------------- detail


def _drawn(scene, tmp_path: Path) -> dict:
    """Every obstacle as (enabled, visible), read back off a saved project."""
    project = tmp_path / "cell.botrail"
    scene.save_project(project)
    data = json.loads(project.read_text())
    return {o["name"]: (o.get("enabled", True), o.get("visible", True)) for o in data["obstacles"]}


def test_full_detail_draws_the_machine_without_changing_what_it_hits(
    pack: Path, belt: Path, shelving: Path, stand: Path, pillar: Path,
    enclosure: Path, tmp_path: Path
) -> None:
    """`detail="full"` is decoration: a mesh panel gets its frame and wire, a
    conveyor its rollers and drive, a rack its beams and braces, a stand its
    rails and feet, a cabinet its doors and handles — all of it out of
    collision, with the massing underneath untouched. How a cell looks never
    changes how it verifies."""
    def build(mode: str):
        scene = scene_()
        bt.parts.fence(scene, "fence", path=RING, catalog=pack, door=(0, 1), detail=mode)
        bt.parts.conveyor(scene, "conv", catalog=belt, position=(0.0, 2.0), detail=mode)
        bt.parts.rack(scene, "rack", catalog=shelving, position=(2.0, 2.0), detail=mode)
        bt.parts.table(scene, "bench", catalog=stand, position=(-2.0, 2.0), detail=mode)
        bt.parts.pedestal(scene, "ped", catalog=pillar, position=(-2.0, -2.0), detail=mode)
        bt.parts.cabinet(scene, "cab", catalog=enclosure, position=(2.0, -2.0), detail=mode)
        return scene

    plain, full = build("plain"), build("full")
    massing = sorted(plain.obstacle_names)
    assert massing == sorted(n for n in full.obstacle_names if "/trim/" not in n)
    assert all(plain.obstacle_bounds(n) == full.obstacle_bounds(n) for n in massing)
    assert plain.bom().to_markdown() == full.bom().to_markdown()
    # Detail is worth having: it is most of what you see, and none of what you hit.
    trim = [n for n in full.obstacle_names if "/trim/" in n]
    assert len(trim) > len(massing)
    flags = _drawn(full, tmp_path)
    assert all(flags[n] == (False, True) for n in trim)          # drawn, not collided
    # The panels themselves stop being drawn — the frame and wire stand in.
    panels = [n for n in massing if "/panels/" in n]
    assert panels and all(flags[n] == (True, False) for n in panels)
    assert {
        "fence/trim/e0_0/frame_t", "conv/trim/drive", "rack/trim/brace_l",
        "bench/trim/rail0", "bench/trim/foot0", "ped/trim/gusset0",
        "cab/trim/door0", "cab/trim/handle0",
    } <= set(trim)


def test_a_hand_written_part_stays_the_plain_massing(shelving: Path, tmp_path: Path) -> None:
    """Without a catalog there are no real sections to draw, so nothing
    changes for anyone who was already calling these."""
    scene = scene_()
    built = bt.parts.rack(scene, "rack", (1.2, 0.6, 1.8), (0.0, 0.0), levels=3)
    assert not any("/trim/" in n for n in built.obstacles)
    # ...and asking for it anyway is allowed.
    bt.parts.rack(scene, "fancy", (1.2, 0.6, 1.8), (3.0, 0.0), levels=3, detail="full")
    assert any("/trim/" in n for n in scene.obstacle_names)
    with pytest.raises(ValueError, match="detail must be one of"):
        bt.parts.rack(scene, "nope", (1.0, 1.0, 1.0), (6.0, 0.0), detail="shiny")


TRIM_PANEL = """<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="panel">
  <xacro:arg name="width" default="1.0"/>
  <xacro:arg name="height" default="2.0"/>
  <xacro:arg name="frame" default="0.03"/>
  <xacro:property name="w" value="$(arg width)"/>
  <xacro:property name="h" value="$(arg height)"/>
  <xacro:property name="f" value="$(arg frame)"/>
  <link name="panel"/>
  <link name="rail">
    <visual>
      <origin xyz="0 0 ${h - f/2}"/>
      <geometry><box size="${w} 0.03 ${f}"/></geometry>
    </visual>
  </link>
  <joint name="j" type="fixed"><parent link="panel"/><child link="rail"/></joint>
</robot>
"""


def test_a_pack_can_bring_its_own_drawing(pack: Path, tmp_path: Path) -> None:
    """The look belongs to the product: a pack that ships a file of
    primitives is drawn from it, expanded to the size at hand, instead of the
    generator's built-in shapes. It is still decoration — the massing and the
    BOM do not move."""
    (pack / "panel.urdf.xacro").write_text(TRIM_PANEL)
    manifest = pack / "manifest.yaml"
    manifest.write_text(
        manifest.read_text().replace(
            "      part_number: GP-{height_mm}x{width_mm}",
            "      part_number: GP-{height_mm}x{width_mm}\n      trim: panel.urdf.xacro",
        )
    )
    scene = scene_()
    bt.parts.fence(scene, "fence", path=RING, catalog=pack, height=2.0)
    drawn = [n for n in scene.obstacle_names if n.startswith("fence/trim/")]
    rails = [n for n in drawn if n.endswith("/rail")]
    # One rail per panel, from the file — the built-in frame and wire are gone.
    assert len(rails) == sum("/panels/" in n for n in scene.obstacle_names)
    assert not any("wire_v" in n for n in drawn)
    # The posts name no file of their own, so they keep the built-in look:
    # the fallback is per part, not per pack.
    assert any(n.startswith("fence/trim/base_") for n in drawn)
    # The rail is as wide as the panel the catalog picked for that bay.
    widths = {round((hi[0] - lo[0]) * 1000) if abs(hi[0] - lo[0]) > abs(hi[1] - lo[1])
              else round((hi[1] - lo[1]) * 1000)
              for lo, hi in map(scene.obstacle_bounds, rails)}
    assert widths <= {200, 400, 600, 800, 1000, 1200}
    # ...and it hangs at the top of the panel, which the file computed.
    lo, hi = scene.obstacle_bounds(rails[0])
    assert hi[2] == pytest.approx(2.0)
    flags = _drawn(scene, tmp_path)
    assert all(flags[n] == (False, True) for n in drawn)


# A light curtain is bought by protective height and resolution, and the
# pair's range goes with the resolution — the finger type reaches less far.
CURTAIN_MANIFEST = """
schema_version: '0.1'
id: acme/curtain/guard/r1
kind: spec
category: sensor.light_curtain
name: Guard Curtain
manufacturer:
  name: ACME Safety
distribution: public
specs:
  range_mm: 10000
  resolution_mm: 14
  ossd: 2
configuration:
  generator: light_curtain
  params:
    resolution_mm: {values: [14, 25], default: 25}
    protective_height_mm: {values: [160, 320, 1200], default: 1200}
    grade: {values: [advanced, standard], default: standard}
  components:
    - role: curtain
      category: sensor.light_curtain
      dimensions_mm: {section_w: 32, section_d: 38}
      variants:
        - {resolution_mm: 14, protective_height_mm: 160, grade: advanced, part_number: LC-A0160-14, kg: 0.4}
        - {resolution_mm: 14, protective_height_mm: 160, grade: standard, part_number: LC-B0160-14, kg: 0.4}
        - {resolution_mm: 25, protective_height_mm: 320, grade: standard, part_number: LC-B0320-25, kg: 0.8}
        - {resolution_mm: 25, protective_height_mm: 1200, grade: standard, part_number: LC-B1200-25, kg: 3.1}
        - {resolution_mm: 25, protective_height_mm: 1200, grade: advanced, part_number: LC-A1200-25, kg: 3.1}
  rules:
    range_mm_by_resolution: {14: 10000, 25: 20000}
"""

# A photoelectric sensor is one series sold in several sensing methods:
# a through-beam pair, a retroreflective one (its reflector a separate
# article), a diffuse one — and a range per model.
EYE_MANIFEST = """
schema_version: '0.1'
id: acme/eye/e3/r1
kind: spec
category: sensor.photoelectric
name: E3 Eye
manufacturer:
  name: ACME Sensing
distribution: public
specs:
  sensing_range_mm: 30000
  ip_rating: IP67
configuration:
  generator: photoelectric
  params:
    sensing: {values: [through_beam, retroreflective, diffuse], default: diffuse}
    sensing_range_mm: {values: [100, 1000, 4000, 15000], default: 1000}
    output: {values: [NPN, PNP], default: NPN}
  components:
    - role: sensor
      category: sensor.photoelectric
      dimensions_mm: {width: 10.8, height: 31, depth: 20}
      variants:
        - {sensing: through_beam, sensing_range_mm: 15000, output: NPN, part_number: E3-T61, kg: 0.12}
        - {sensing: through_beam, sensing_range_mm: 15000, output: PNP, part_number: E3-T81, kg: 0.12}
        - {sensing: retroreflective, sensing_range_mm: 4000, output: NPN, part_number: E3-R61, kg: 0.065}
        - {sensing: diffuse, sensing_range_mm: 100, output: NPN, part_number: E3-D61, kg: 0.065}
        - {sensing: diffuse, sensing_range_mm: 1000, output: NPN, part_number: E3-D62, kg: 0.065}
        - {sensing: diffuse, sensing_range_mm: 1000, output: PNP, part_number: E3-D82, kg: 0.065}
    - role: reflector
      category: sensor.photoelectric
      part_number: E3-REF
      dimensions_mm: {width: 40.3, height: 59.9, thickness: 7.5}
"""


@pytest.fixture()
def curtain(tmp_path: Path) -> Path:
    directory = tmp_path / "curtain"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(CURTAIN_MANIFEST)
    return directory


@pytest.fixture()
def eye(tmp_path: Path) -> Path:
    directory = tmp_path / "eye"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(EYE_MANIFEST)
    return directory


def test_the_light_curtain_is_a_pair_you_can_order(curtain: Path) -> None:
    """The protective height is what you order, the columns stand that
    tall in the maker's section, and the BOM row carries the pair's model
    number, its mass, and the range of the type chosen — what a `range_mm`
    requirement is checked against."""
    scene = scene_()
    built = bt.parts.light_curtain(scene, "lc", frm=(-0.5, 1.0), to=(0.5, 1.0), catalog=curtain)
    assert built.obstacles == ["lc/column_a", "lc/column_b"] and built.sensors == ["lc"]
    lo, hi = scene.obstacle_bounds("lc/column_a")
    assert (round(hi[0] - lo[0], 3), round(hi[1] - lo[1], 3)) == (0.038, 0.032)   # depth along the beam
    assert (lo[2], hi[2]) == (pytest.approx(0.0), pytest.approx(1.2))          # the protective height
    row = rows(scene)["lc"]
    assert row["model"] == "LC-B1200-25" and row["category"] == "sensor.light_curtain"
    assert row["attributes"]["mass_kg"] == pytest.approx(3.1)
    assert row["attributes"]["protective_height_mm"] == pytest.approx(1200.0)
    assert row["attributes"]["range_mm"] == pytest.approx(20000.0)             # the hand type's, not the series'
    assert row["attributes"]["ossd"] == pytest.approx(2.0)
    # A height from the list, a resolution by name, a grade by axis.
    short = scene_()
    bt.parts.light_curtain(short, "lc", frm=(0.0, 0.0), to=(1.0, 0.0), catalog=curtain, height=0.32)
    assert rows(short)["lc"]["model"] == "LC-B0320-25"
    finger = scene_()
    bt.parts.light_curtain(finger, "lc", frm=(0.0, 0.0), to=(1.0, 0.0), catalog=curtain,
                           height=0.16, resolution=14, grade="advanced")
    assert rows(finger)["lc"]["model"] == "LC-A0160-14"
    assert rows(finger)["lc"]["attributes"]["range_mm"] == pytest.approx(10000.0)
    # A height nobody sells, a combination nobody sells, a beam too long.
    with pytest.raises(ValueError, match="protective_height_mm=500 is not available"):
        bt.parts.light_curtain(scene_(), "lc", frm=(0.0, 0.0), to=(1.0, 0.0), catalog=curtain, height=0.5)
    with pytest.raises(ValueError, match="no curtain is sold at"):
        bt.parts.light_curtain(scene_(), "lc", frm=(0.0, 0.0), to=(1.0, 0.0), catalog=curtain, resolution=14)
    with pytest.raises(ValueError, match="spans 25000 mm but the curtain's operating range is 20000 mm"):
        bt.parts.light_curtain(scene_(), "lc", frm=(0.0, 0.0), to=(25.0, 0.0), catalog=curtain)


def test_a_hand_written_light_curtain_is_unchanged(curtain: Path) -> None:
    scene = scene_()
    built = bt.parts.light_curtain(scene, "lc", frm=(-1.0, -2.0), to=(1.0, -2.0), model="SL-V")
    lo, hi = scene.obstacle_bounds("lc/column_a")
    assert (round(hi[0] - lo[0], 3), hi[2]) == (0.04, pytest.approx(1.2))
    assert rows(scene)["lc"]["model"] == "SL-V" and built.sensors == ["lc"]


def test_the_photoelectric_sensor_is_one_series_in_three_methods(eye: Path) -> None:
    """The default is the diffuse 1 m model: a block behind its lens and a
    beam to the target, and the BOM row says the model, its mass and the
    range *of the model chosen* (a `sensing_range_mm` requirement must not
    be answered with the 30 m the through-beam sibling reaches)."""
    scene = scene_()
    built = bt.parts.photoelectric(scene, "eye", frm=(0.0, 0.0, 0.5), to=(0.6, 0.0, 0.5), catalog=eye)
    assert built.obstacles == ["eye/body"] and built.sensors == ["eye"]
    lo, hi = scene.obstacle_bounds("eye/body")
    assert (lo[0], hi[0]) == (pytest.approx(-0.02), pytest.approx(0.0))        # behind the lens
    assert (round(hi[1] - lo[1], 4), round(hi[2] - lo[2], 3)) == (0.0108, 0.031)
    row = rows(scene)["eye"]
    assert row["model"] == "E3-D62" and row["category"] == "sensor.photoelectric"
    assert row["attributes"]["mass_kg"] == pytest.approx(0.065)
    assert row["attributes"]["sensing_range_mm"] == pytest.approx(1000.0)
    assert row["attributes"]["output"] == "NPN" and row["attributes"]["ip_rating"] == "IP67"
    # A through-beam pair puts the receiver at the far end, looking back.
    pair = scene_()
    built = bt.parts.photoelectric(pair, "eye", frm=(0.0, 0.0, 0.5), to=(3.0, 0.0, 0.5), catalog=eye,
                                   sensing="through_beam", sensing_range_mm=15000, output="PNP")
    assert built.obstacles == ["eye/body", "eye/receiver"]
    lo, hi = pair.obstacle_bounds("eye/receiver")
    assert (lo[0], hi[0]) == (pytest.approx(3.0), pytest.approx(3.02))
    assert rows(pair)["eye"]["model"] == "E3-T81"
    # A retroreflective one puts the reflector there — its own line, since
    # the maker sells it separately.
    retro = scene_()
    bt.parts.photoelectric(retro, "eye", frm=(0.0, 0.0, 0.5), to=(2.0, 0.0, 0.5), catalog=eye,
                           sensing="retroreflective", sensing_range_mm=4000)
    table = rows(retro)
    assert table["eye"]["model"] == "E3-R61" and table["eye/reflector"]["model"] == "E3-REF"
    lo, hi = retro.obstacle_bounds("eye/reflector")
    assert (lo[0], hi[0]) == (pytest.approx(2.0), pytest.approx(2.0075))
    # A beam longer than the model reaches, a combination nobody sells.
    with pytest.raises(ValueError, match="spans 2000 mm but the sensing range is 1000 mm"):
        bt.parts.photoelectric(scene_(), "eye", frm=(0.0, 0.0, 0.5), to=(2.0, 0.0, 0.5), catalog=eye)
    with pytest.raises(ValueError, match="no sensor is sold at"):
        bt.parts.photoelectric(scene_(), "eye", frm=(0.0, 0.0, 0.5), to=(0.05, 0.0, 0.5), catalog=eye,
                               sensing="retroreflective", sensing_range_mm=100)


def test_a_hand_written_photoelectric_sensor_is_one_line(eye: Path) -> None:
    scene = scene_()
    built = bt.parts.photoelectric(scene, "eye", frm=(0.0, 0.0, 0.5), to=(0.0, 1.0, 0.5),
                                   model="PZ-G", manufacturer="ACME Sensing")
    assert built.obstacles == ["eye/body"]
    lo, hi = scene.obstacle_bounds("eye/body")
    assert (lo[1], hi[1]) == (pytest.approx(-0.02), pytest.approx(0.0))        # looking along +y
    row = rows(scene)["eye"]
    assert row["model"] == "PZ-G" and row["category"] == "sensor.photoelectric"


# A proximity switch: a thread size, shielded or not, and the few
# millimetres it reaches — one series, the range a function of the size.
PROX_MANIFEST = """
schema_version: '0.1'
id: acme/prox/e2/r1
kind: spec
category: sensor.proximity
name: E2 Switch
manufacturer:
  name: ACME Sensing
distribution: public
specs:
  sensing_range_mm: 16
configuration:
  generator: proximity
  params:
    size: {values: [M8, M12], default: M12}
    shield: {values: [shielded, unshielded], default: shielded}
    sensing_range_mm: {values: [4, 8, 9, 16], default: 9}
    output: {values: [PNP, NPN], default: PNP}
  components:
    - role: sensor
      category: sensor.proximity
      variants:
        - {size: M8, shield: shielded, sensing_range_mm: 4, output: PNP, part_number: E2-X4B8, kg: 0.085}
        - {size: M8, shield: unshielded, sensing_range_mm: 8, output: PNP, part_number: E2-X8MB8, kg: 0.085}
        - {size: M12, shield: shielded, sensing_range_mm: 9, output: PNP, part_number: E2-X9B12, kg: 0.095}
        - {size: M12, shield: shielded, sensing_range_mm: 9, output: NPN, part_number: E2-X9C12, kg: 0.095}
        - {size: M12, shield: unshielded, sensing_range_mm: 16, output: PNP, part_number: E2-X16MB12, kg: 0.095}
  rules:
    body_mm_by_size: {M8: [8, 38], M12: [12, 47]}
"""

# A power supply is one series sold by rating; the box grows with it.
PSU_MANIFEST = """
schema_version: '0.1'
id: acme/psu/s8/r1
kind: spec
category: power_supply
name: S8 Supply
manufacturer:
  name: ACME Power
distribution: public
specs:
  output_v: 24
  output_a: 20
electrical:
  power: {output_v: 24, output_a: 10, output_w: 240, rail: DIN35}
configuration:
  generator: power_supply
  params:
    output_a: {values: [2.5, 10, 20], default: 10}
  components:
    - role: unit
      category: power_supply
      variants:
        - {output_a: 2.5, part_number: S8-060, kg: 0.25}
        - {output_a: 10, part_number: S8-240, kg: 0.7}
        - {output_a: 20, part_number: S8-480, kg: 1.15}
  rules:
    size_mm_by_output_a: {2.5: [32, 90, 90], 10: [38, 122, 124], 20: [60, 122, 124]}
"""

# A remote I/O station: a coupler and as many terminal units as ordered,
# the logic picking the unit models.
RIO_MANIFEST = """
schema_version: '0.1'
id: acme/rio/nx/r1
kind: spec
category: io.remote
name: NX Station
manufacturer:
  name: ACME Control
distribution: public
electrical:
  supply: {voltage_v: 24}
  bus: [ethercat]
  io:
    channels:
      - {id: DI0, kind: di, port: 0}
      - {id: DO0, kind: do, port: 0}
configuration:
  generator: remote_io
  params:
    logic: {values: [PNP, NPN], default: PNP}
    di_units: {min: 0, max: 4, step: 1, default: 1}
    do_units: {min: 0, max: 4, step: 1, default: 1}
  components:
    - role: coupler
      category: io.remote
      part_number: NX-C
      dimensions_mm: {width: 46, height: 100, depth: 71}
      mass: {base_kg: 0.17}
    - role: di
      category: io.remote
      dimensions_mm: {width: 12, height: 100, depth: 71, points: 16}
      variants:
        - {logic: PNP, part_number: NX-ID-P, kg: 0.065}
        - {logic: NPN, part_number: NX-ID-N, kg: 0.065}
    - role: do
      category: io.remote
      dimensions_mm: {width: 12, height: 100, depth: 71, points: 16}
      variants:
        - {logic: PNP, part_number: NX-OD-P, kg: 0.07}
        - {logic: NPN, part_number: NX-OD-N, kg: 0.07}
"""


@pytest.fixture()
def prox(tmp_path: Path) -> Path:
    directory = tmp_path / "prox"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(PROX_MANIFEST)
    return directory


@pytest.fixture()
def psu(tmp_path: Path) -> Path:
    directory = tmp_path / "psu"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(PSU_MANIFEST)
    return directory


@pytest.fixture()
def rio(tmp_path: Path) -> Path:
    directory = tmp_path / "rio"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(RIO_MANIFEST)
    return directory


def test_the_proximity_switch_reaches_as_far_as_its_model_does(prox: Path) -> None:
    """The beam is the model's sensing range, the barrel the thread size,
    and the row records the range chosen — not the series figure."""
    scene = scene_()
    built = bt.parts.proximity(scene, "prox", frm=(0.0, 0.0, 0.5), catalog=prox)
    assert built.obstacles == ["prox/body"] and built.sensors == ["prox"]
    lo, hi = scene.obstacle_bounds("prox/body")
    assert (lo[0], hi[0]) == (pytest.approx(-0.047), pytest.approx(0.0))   # M12 x 47 behind the face
    assert round(hi[1] - lo[1], 3) == 0.012
    row = rows(scene)["prox"]
    assert row["model"] == "E2-X9B12" and row["category"] == "sensor.proximity"
    assert row["attributes"]["sensing_range_mm"] == pytest.approx(9.0)
    assert row["attributes"]["mass_kg"] == pytest.approx(0.095)
    # The axes by name; a barrel standing on end when it looks down.
    small = scene_()
    bt.parts.proximity(small, "prox", frm=(0.0, 0.0, 0.5), direction=(0.0, 0.0, -1.0), catalog=prox,
                       size="M8", sensing_range_mm=4)
    lo, hi = small.obstacle_bounds("prox/body")
    assert (lo[2], hi[2]) == (pytest.approx(0.5), pytest.approx(0.538))
    assert rows(small)["prox"]["model"] == "E2-X4B8"
    with pytest.raises(ValueError, match="no sensor is sold at"):
        bt.parts.proximity(scene_(), "prox", frm=(0.0, 0.0, 0.5), catalog=prox, size="M8", sensing_range_mm=16)


def test_the_power_supply_is_ordered_by_rating(psu: Path) -> None:
    """The rating chosen sizes the box and lands on the row as `output_a` —
    what the cell's `current_a` total is checked against."""
    scene = scene_()
    built = bt.parts.power_supply(scene, "psu", position=(0.0, 0.0, 0.5), catalog=psu)
    assert built.obstacles == ["psu/body"]
    lo, hi = scene.obstacle_bounds("psu/body")
    assert (round(hi[0] - lo[0], 3), round(hi[1] - lo[1], 3), round(hi[2] - lo[2], 3)) == (0.038, 0.122, 0.124)
    assert lo[2] == pytest.approx(0.5)
    row = rows(scene)["psu"]
    assert row["model"] == "S8-240" and row["category"] == "power_supply"
    assert row["attributes"]["output_a"] == pytest.approx(10.0)
    assert row["attributes"]["output_v"] == pytest.approx(24.0)
    assert row["attributes"]["mass_kg"] == pytest.approx(0.7)
    big = scene_()
    bt.parts.power_supply(big, "psu", position=(0.0, 0.0, 0.0), catalog=psu, output_a=20)
    assert rows(big)["psu"]["model"] == "S8-480"
    assert rows(big)["psu"]["attributes"]["output_a"] == pytest.approx(20.0)
    with pytest.raises(ValueError, match="output_a=5 is not available"):
        bt.parts.power_supply(scene_(), "psu", position=(0.0, 0.0, 0.0), catalog=psu, output_a=5)


def test_the_remote_io_station_counts_its_points(rio: Path) -> None:
    """A coupler plus the units ordered: one I/O node with a channel per
    point, the coupler as the part, every unit its own line — merged by
    model with the quantity summed."""
    scene = scene_()
    built = bt.parts.remote_io(scene, "rio", position=(0.0, 0.0, 0.5), catalog=rio, di_units=2, do_units=1)
    assert built.obstacles == ["rio/coupler", "rio/di0", "rio/di1", "rio/do0"] and built.nodes == ["rio"]
    lo, hi = scene.obstacle_bounds("rio/coupler")
    assert (lo[0], hi[0]) == (pytest.approx(-0.023), pytest.approx(0.023))
    lo, hi = scene.obstacle_bounds("rio/do0")
    assert (lo[0], hi[0]) == (pytest.approx(0.047), pytest.approx(0.059))   # after the two DI units
    table = rows(scene)
    assert table["rio"]["model"] == "NX-C" and table["rio"]["category"] == "io.remote"
    assert table["rio"]["attributes"]["di"] == pytest.approx(32.0)
    assert table["rio"]["attributes"]["do"] == pytest.approx(16.0)
    assert table["rio/di0"]["model"] == "NX-ID-P" and table["rio/di0"]["qty"] == 2
    assert table["rio/do0"]["model"] == "NX-OD-P" and table["rio/do0"]["qty"] == 1
    npn = scene_()
    bt.parts.remote_io(npn, "rio", position=(0.0, 0.0, 0.5), catalog=rio, logic="NPN", di_units=0)
    assert rows(npn)["rio/do0"]["model"] == "NX-OD-N"
    assert "rio/di0" not in rows(npn)
    with pytest.raises(ValueError, match="di_units=9 is out of range"):
        bt.parts.remote_io(scene_(), "rio", position=(0.0, 0.0, 0.5), catalog=rio, di_units=9)
    built.remove(scene)
    assert "rio" not in rows(scene)


def test_io_channels_come_from_the_catalog(rio: Path, tmp_path: Path) -> None:
    """`bt.io.from_catalog` reads the manifest's electrical layer: the
    channels listed, or the template it names."""
    chans = bt.io.from_catalog(rio)
    assert chans == [{"id": "DI0", "kind": "di", "port": 0}, {"id": "DO0", "kind": "do", "port": 0}]
    assert bt.io.electrical(rio)["bus"] == ["ethercat"]
    ur = tmp_path / "ur"
    ur.mkdir()
    (ur / "manifest.yaml").write_text("id: acme/arm/ur/r1\nelectrical:\n  io:\n    standard: ur\n")
    assert bt.io.from_catalog(ur) == bt.io.ur_standard()
    bare = tmp_path / "bare"
    bare.mkdir()
    (bare / "manifest.yaml").write_text("id: acme/arm/bare/r1\n")
    with pytest.raises(ValueError, match="no electrical.io.channels"):
        bt.io.from_catalog(bare)


# ------------------------------------------------------------ machine tending

VMC_MANIFEST = """
schema_version: '0.1'
id: fanuc/robodrill/alpha-d21mib5-plus/r1
kind: spec
category: machine_tool.vmc
name: ROBODRILL α-D21MiB5 Plus
manufacturer:
  name: FANUC
distribution: public
specs:
  travel_x_mm: 500
  mass_kg: 2000
mechanical:
  footprint_mm: [1615, 2108]
  height_mm: 2137
  mass_kg: 2000
  mount: floor
  envelope:
    table: {size_mm: [650, 400], height_mm: 900}
    head: {nose_to_table_mm: [250, 580]}
    chamber_mm: 1300
    doors:
      front: {width_mm: 730, height_mm: 869, sill_mm: 827, kind: sliding}
      side: {width_mm: 705, height_mm: 869, sill_mm: 827, kind: sliding, travel_mm: 760}
configuration:
  generator: machine_tool
  params:
    column_mm: {values: [0, 100, 200], default: 0}
    side_door: {values: [air, servo], default: servo}
    door_side: {values: [left, right], default: right}
  components:
    - role: body
      category: machine_tool.vmc
      part_number: "α-D21MiB5 Plus"
      mass: {base_kg: 2000.0}
    - role: side_door
      category: machine_tool.door
      variants:
        - {side_door: air, part_number: "Side auto door (air cylinder)", kg: 80.0}
        - {side_door: servo, part_number: "Side auto door (servo)", kg: 80.0}
    - role: panel
      category: hmi.panel
      part_number: "iHMI operator panel"
    - role: button
      category: hmi.button
      part_number: "iHMI panel switch"
    - role: estop
      category: hmi.button
      part_number: "Emergency stop switch (panel)"
  behavior:
    door_open_s_air: 2.0
    door_open_s_servo: 0.8
interface:
  template: fanuc_ri2
  signals:
    - {id: SI9_6, role: input, meaning: side_door_closed}
    - {id: M60, role: mcode, meaning: service_request}
"""

VF2_MANIFEST = """
schema_version: '0.1'
id: haas/vf/vf-2/r1
kind: spec
category: machine_tool.vmc
name: VF-2
manufacturer:
  name: Haas Automation
distribution: public
specs:
  travel_x_mm: 762
  mass_kg: 3539
mechanical:
  footprint_mm: [2316, 1984]
  height_mm: 2724
  mass_kg: 3539
  mount: floor
  envelope:
    table: {size_mm: [914, 368], height_mm: 853}
    head: {nose_to_table_mm: [102, 610], offset_mm: 101}
    chamber_mm: 1139
    enclosure_height_mm: 1818
    doors:
      front: {width_mm: 939, height_mm: 954, sill_mm: 816, kind: sliding}
      side: {width_mm: 676, height_mm: 749, sill_mm: 819, kind: lift, travel_mm: 595, offset_mm: 50}
    axes:
      travel_mm: [762, 406, 508]
      home_table_mm: [-381, -211.5]
      rapid_m_min: 25.4
      max_feed_m_min: 16.5
      accel_m_s2: 4.9
      tool_change_s: 4.2
      spindle_max_rpm: 8100
configuration:
  generator: machine_tool
  params:
    side_door: {values: [air], default: air}
    door_side: {values: [right], default: right}
  components:
    - role: body
      category: machine_tool.vmc
      part_number: "VF-2"
      mass: {base_kg: 3539.0}
    - role: side_door
      category: machine_tool.door
      part_number: "Auto Window (right side)"
    - role: panel
      category: hmi.panel
      part_number: "Next Generation Control pendant"
    - role: button
      category: hmi.button
      part_number: "Pendant key"
    - role: estop
      category: hmi.button
      part_number: "Emergency stop switch (pendant)"
    - role: door_switch
      category: sensor.limit_switch
      part_number: "Door interlock switch"
interface:
  template: haas_autodoor
  signals:
    - {id: M180, role: mcode, meaning: side_door_open}
    - {id: M181, role: mcode, meaning: side_door_close}
"""

# A parts washer an arm loads from the front: no side door, the front
# door sold as an automatic one.
WASHER_MANIFEST = """
schema_version: '0.1'
id: sugino/jcc/jcc-104-wide/r1
kind: spec
category: machine.washer
name: JCC 104 WIDE
manufacturer:
  name: Sugino Machine
distribution: public
specs:
  wash_pressure_mpa: 50
  mass_kg: 4300
mechanical:
  footprint_mm: [1600, 2700]
  height_mm: 2500
  mass_kg: 4300
  mount: floor
  envelope:
    table: {size_mm: [600, 450], height_mm: 780}
    head: {nose_to_table_mm: [250, 750]}
    chamber_mm: 1300
    doors:
      front: {width_mm: 700, height_mm: 780, sill_mm: 740, kind: sliding}
configuration:
  generator: machine_tool
  params:
    side_door: {values: [none], default: none}
    front_door: {values: [air, manual], default: air}
  components:
    - role: body
      category: machine.washer
      part_number: "JCC 104 WIDE"
      mass: {base_kg: 4300.0}
    - role: front_door
      category: machine_tool.door
      part_number: "Auto slide door"
    - role: door_switch
      category: sensor.limit_switch
      part_number: "Door interlock switch"
interface:
  template: generic
"""

BUTTON_BOX_MANIFEST = """
schema_version: '0.1'
id: botrail/hmi/button-box-22/r1
kind: spec
category: hmi.panel
name: 22 mm Pushbutton Box
manufacturer:
  name: botrail
distribution: public
configuration:
  generator: operator_panel
  params:
    positions: {values: [2, 4, 6], default: 4}
  components:
    - role: box
      category: hmi.panel
      variants:
        - {positions: 2, part_number: "BB22-2", kg: 0.9}
        - {positions: 4, part_number: "BB22-4", kg: 1.4}
        - {positions: 6, part_number: "BB22-6", kg: 1.9}
      dimensions_mm: {thickness: 30, pitch: 45, proud: 10}
    - role: button
      category: hmi.button
      part_number: "PB22-{positions}"
      dimensions_mm: {cap: 28.5, travel: 2.6}
      mass: {base_kg: 0.0, per_mm: {positions: 0.04}}
    - role: estop
      category: hmi.button
      part_number: "ES22-40"
      mass: {base_kg: 0.09}
  rules:
    size_mm_by_positions: {"2": [160, 110], "4": [200, 160], "6": [250, 160]}
"""

VISE_MANIFEST = """
schema_version: '0.1'
id: botrail/fixture/vise-125/r1
kind: spec
category: fixture.vise
name: Precision Machine Vise
manufacturer:
  name: botrail
distribution: public
configuration:
  generator: vise
  params:
    jaw_width_mm: {values: [100, 125, 160], default: 125}
  components:
    - role: vise
      category: fixture.vise
      variants:
        - {jaw_width_mm: 100, part_number: "VQ-100", kg: 8.0}
        - {jaw_width_mm: 125, part_number: "VQ-125", kg: 12.0}
        - {jaw_width_mm: 160, part_number: "VQ-160", kg: 21.0}
      dimensions_mm: {jaw_height: 45, jaw_thickness: 30, body_height: 60, body_length: 360}
  rules:
    max_opening_mm_by_jaw: {"100": 120, "125": 150, "160": 200}
"""


LATHE_MANIFEST = """
schema_version: '0.1'
id: haas/st/st-10/r1
kind: spec
category: machine_tool.lathe
name: ST-10
manufacturer:
  name: Haas
distribution: public
specs:
  chuck_mm: 165
  mass_kg: 3585
mechanical:
  footprint_mm: [3200, 1780]
  height_mm: 2060
  mass_kg: 3585
  mount: floor
  envelope:
    spindle: {x_mm: -550, depth_mm: 500, height_mm: 1050}
    turret: {x_mm: 400, y_mm: 400, z_mm: 450}
    chamber_depth_mm: 1000
    doors:
      front: {width_mm: 900, height_mm: 700, sill_mm: 800, kind: sliding, travel_mm: 950}
configuration:
  generator: lathe
  params:
    front_door: {values: [air, servo], default: air}
  components:
    - role: body
      category: machine_tool.lathe
      part_number: "ST-10"
      mass: {base_kg: 3585.0}
    - role: front_door
      category: machine_tool.door
      variants:
        - {front_door: air, part_number: "Auto door (air)", kg: 60.0}
        - {front_door: servo, part_number: "Auto door (servo)", kg: 65.0}
    - role: panel
      category: hmi.panel
      part_number: "Pendant"
    - role: button
      category: hmi.button
      part_number: "Pendant key"
    - role: estop
      category: hmi.button
      part_number: "Pendant E-stop"
  behavior:
    door_open_s_air: 1.9
    door_open_s_servo: 1.2
interface:
  template: haas_autodoor
  signals:
    - {id: M80, role: mcode, meaning: door_open}
"""

CHUCK_MANIFEST = """
schema_version: '0.1'
id: botrail/fixture/chuck-3j/r1
kind: spec
category: fixture.chuck
name: Three-Jaw Power Chuck
manufacturer:
  name: botrail
distribution: public
configuration:
  generator: chuck
  params:
    diameter_mm: {values: [165, 210, 254], default: 165}
  components:
    - role: body
      category: fixture.chuck
      variants:
        - {diameter_mm: 165, part_number: "PC-06", kg: 22.0}
        - {diameter_mm: 210, part_number: "PC-08", kg: 38.0}
        - {diameter_mm: 254, part_number: "PC-10", kg: 60.0}
  rules:
    max_opening_mm_by_diameter: {"165": 52, "210": 75, "254": 91}
"""

KLT_MANIFEST = """
schema_version: '0.1'
id: vda/bin/klt/r1
kind: spec
category: bin
name: R-KLT (VDA 4500)
manufacturer:
  name: VDA
distribution: public
specs:
  color: RAL 5003
  fill_kg: 20
  albedo_rgb: [0.05, 0.12, 0.35]
configuration:
  generator: bin
  params:
    length_mm: {values: [300, 400], default: 400}
    width_mm: {values: [200, 300], default: 300}
    height_mm: {values: [147, 280], default: 147}
  components:
    - role: bin
      category: bin
      variants:
        - {length_mm: 300, width_mm: 200, height_mm: 147, part_number: R-KLT 3215, kg: 0.57}
        - {length_mm: 400, width_mm: 300, height_mm: 147, part_number: R-KLT 4315, kg: 1.29}
        - {length_mm: 400, width_mm: 300, height_mm: 280, part_number: R-KLT 4329, kg: 1.85}
  rules:
    inner_mm:
      R-KLT 3215: [243, 162, 129.5]
      R-KLT 4315: [346, 265, 109]
      R-KLT 4329: [346, 265, 242]
"""


CAGE_MANIFEST = """
schema_version: '0.1'
id: makitech/roll-box-pallet/mrc-s/r1
kind: spec
category: vehicle.cart
name: Roll box pallet MRC-S (steel deck)
manufacturer:
  name: Makitech
distribution: public
specs:
  deck_height_mm: 243
  load_kg: 500
  albedo_rgb: [0.62, 0.63, 0.66]
configuration:
  generator: roll_container
  params:
    width_mm: {values: [800, 850, 1100], default: 1100}
    depth_mm: {values: [600, 800], default: 800}
    height_mm: {values: [1700], default: 1700}
  components:
    - role: cart
      category: vehicle.cart
      variants:
        - {width_mm: 800, depth_mm: 600, height_mm: 1700, part_number: MRC-S1, kg: 41}
        - {width_mm: 850, depth_mm: 600, height_mm: 1700, part_number: MRC-S2, kg: 42}
        - {width_mm: 1100, depth_mm: 800, height_mm: 1700, part_number: MRC-S5, kg: 52}
"""


ORIKON_MANIFEST = """
schema_version: '0.1'
id: sanko/oricon/oricon/r1
kind: spec
category: bin
name: オリコン (フタ無)
manufacturer:
  name: 三甲
distribution: public
specs:
  fill_kg: 20
  sleeve: orikon
  albedo_rgb: [0.03, 0.15, 0.48]
configuration:
  generator: bin
  params:
    length_mm: {values: [530, 651], default: 530}
    width_mm: {values: [366, 442], default: 366}
    height_mm: {values: [205, 321, 327], default: 321}
  components:
    - role: bin
      category: bin
      variants:
        - {length_mm: 530, width_mm: 366, height_mm: 205, part_number: オリコン30B, kg: 1.955}
        - {length_mm: 530, width_mm: 366, height_mm: 321, part_number: オリコン50B, kg: 2.405}
        - {length_mm: 651, width_mm: 442, height_mm: 327, part_number: オリコン75B, kg: 3.37}
  rules:
    inner_mm:
      オリコン30B: [491, 333, 195]
      オリコン50B: [491, 333, 311]
      オリコン75B: [600, 407, 315]
"""


def _pack(tmp_path: Path, name: str, manifest: str) -> Path:
    directory = tmp_path / name
    directory.mkdir()
    (directory / "manifest.yaml").write_text(manifest)
    return directory


def test_a_bin_is_ordered_by_its_type_number_and_sized_inside_from_the_pack(tmp_path: Path) -> None:
    """A KLT is bought by its VDA type number: the outside is the size
    sold, the walls and floor are what the inside dimensions leave, and
    a size nobody moulds is refused."""
    scene = scene_()
    pack = _pack(tmp_path, "klt", KLT_MANIFEST)
    built = bt.parts.bin(scene, "klt", catalog=pack, position=(1.0, 0.0, 0.75))  # the pack's default: 4315
    lo, hi = scene.obstacle_bounds("klt/floor")
    assert (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) == pytest.approx((0.346, 0.265, 0.038))
    lo, hi = scene.obstacle_bounds("klt/wall2")
    assert (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) == pytest.approx((0.346, 0.0175, 0.147))
    assert scene.frame("klt/floor")[0][2] == pytest.approx(0.788)
    assert scene.obstacle_color("klt/wall0") == pytest.approx((0.05, 0.12, 0.35))
    assert len(built.obstacles) == 6
    row = rows(scene)["klt"]
    assert (row["model"], row["manufacturer"], row["category"]) == ("R-KLT 4315", "VDA", "bin")
    assert row["catalog"] == "vda/bin/klt/r1"
    assert row["attributes"]["mass_kg"] == 1.29 and row["attributes"]["color"] == "RAL 5003"
    small = bt.parts.bin(scene, "small", catalog=pack, size=(0.3, 0.2, 0.147), position=(2, 0))
    assert rows(scene)["small"]["model"] == "R-KLT 3215" and rows(scene)["small"]["attributes"]["mass_kg"] == 0.57
    lo, hi = scene.obstacle_bounds("small/floor")
    assert (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]) == pytest.approx((0.243, 0.162, 0.0175))
    tall = bt.parts.bin(scene, "tall", catalog=pack, height_mm=280, position=(3, 0), color=(0.5, 0.5, 0.5))
    assert rows(scene)["tall"]["model"] == "R-KLT 4329" and len(small.obstacles) == len(tall.obstacles)
    assert scene.obstacle_color("tall/wall0") == pytest.approx((0.5, 0.5, 0.5))
    with pytest.raises(ValueError, match="is sold"):
        bt.parts.bin(scene, "nope", catalog=pack, size=(0.3, 0.2, 0.28), position=(4, 0))
    with pytest.raises(ValueError, match="not available"):
        bt.parts.bin(scene, "nope", catalog=pack, length_mm=500, position=(4, 0))
    assert "nope/floor" not in scene.obstacle_names


def test_a_folding_container_wears_the_sleeve_its_pack_names(tmp_path: Path) -> None:
    """A folding container is a bin with thicker walls (they fold): the
    walls from the inside dimensions, the pack's sleeve drawn round them,
    and a sleeve the caller names wins."""
    import json

    scene = scene_()
    pack = _pack(tmp_path, "oricon", ORIKON_MANIFEST)
    bt.parts.bin(scene, "box", catalog=pack, position=(0.0, 0.0, 0.75))   # the pack's default: 50B
    lo, hi = scene.obstacle_bounds("box/wall0")  # an end wall: (530 - 491) / 2
    assert hi[0] - lo[0] == pytest.approx(0.0195)
    assert scene.frame("box/floor")[0][2] == pytest.approx(0.76)
    looks = {o["name"]: o.get("visual_asset") for o in json.loads(scene._project_json())["obstacles"]}
    assert looks["box/trim/sleeve"]["prim_path"] == "/Shapes/orikon"
    assert scene.obstacle_color("box/wall0") == pytest.approx((0.03, 0.15, 0.48))
    row = rows(scene)["box"]
    assert (row["model"], row["manufacturer"], row["attributes"]["mass_kg"]) == ("オリコン50B", "三甲", 2.405)
    bt.parts.bin(scene, "low", catalog=pack, height_mm=205, position=(1.0, 0.0), sleeve="tote")
    looks = {o["name"]: o.get("visual_asset") for o in json.loads(scene._project_json())["obstacles"]}
    assert looks["low/trim/sleeve"]["prim_path"] == "/Shapes/tote" and rows(scene)["low"]["model"] == "オリコン30B"
    with pytest.raises(ValueError, match="sleeve"):
        bt.parts.bin(scene, "odd", catalog=pack, position=(2.0, 0.0), sleeve="crate")


def test_a_roll_cage_is_ordered_by_its_type_number_with_the_deck_from_the_pack(tmp_path: Path) -> None:
    """A roll box pallet is bought by its type: the width and depth sold,
    the deck where the maker puts it, the type number and mass on the BOM,
    and a size nobody makes refused."""
    scene = scene_()
    pack = _pack(tmp_path, "cage", CAGE_MANIFEST)
    built = bt.parts.roll_container(scene, "cage", catalog=pack, position=(1.0, 2.0))   # the pack's default: MRC-S5
    assert scene.frame("cage/deck")[0] == pytest.approx((1.0, 2.0, 0.243))
    lo, hi = scene.obstacle_bounds("cage/side0")
    assert (hi[0] - lo[0], hi[1] - lo[1], hi[2]) == pytest.approx((0.03, 0.80, 1.70)) and lo[0] == pytest.approx(0.45)
    row = rows(scene)["cage"]
    assert (row["model"], row["manufacturer"], row["category"], row["catalog"]) == (
        "MRC-S5", "Makitech", "vehicle.cart", "makitech/roll-box-pallet/mrc-s/r1")
    assert row["attributes"]["mass_kg"] == 52 and row["attributes"]["load_kg"] == "500"
    assert len(built.obstacles) == 4
    small = bt.parts.roll_container(scene, "small", catalog=pack, size=(0.85, 0.60, 1.70), position=(4.0, 0.0))
    assert rows(scene)["small"]["model"] == "MRC-S2" and rows(scene)["small"]["attributes"]["mass_kg"] == 42
    assert len(small.obstacles) == 4
    with pytest.raises(ValueError, match="is sold"):
        bt.parts.roll_container(scene, "nope", catalog=pack, size=(0.80, 0.80, 1.70), position=(7.0, 0.0))
    with pytest.raises(ValueError, match="not available"):
        bt.parts.roll_container(scene, "nope", catalog=pack, width_mm=1000, position=(7.0, 0.0))
    assert "nope/base" not in scene.obstacle_names


def test_a_machine_tool_is_ordered_from_its_envelope_pack(tmp_path: Path) -> None:
    scene = scene_()
    scene.set_robot_base_pose((4.0, 0.0, 0.0))
    pack = _pack(tmp_path, "vmc", VMC_MANIFEST)
    vmc = bt.parts.machine_tool(scene, "vmc", catalog=pack, column_mm=100, side_door="air", door_side="left")
    # The envelope: body from the footprint plus the column, the opening,
    # the table at 0.90, the head at nose-to-table max.
    assert scene.obstacle_bounds("vmc/shell/top")[1][2] == pytest.approx(2.237)
    lo, hi = scene.obstacle_bounds("vmc/side_door/leaf")
    assert hi[0] < scene.obstacle_bounds("vmc/shell/far")[0][0]      # the door on the left
    assert hi[1] - lo[1] == pytest.approx(0.705 + 0.10)
    assert scene.obstacle_bounds("vmc/table")[1][2] == pytest.approx(0.90)
    assert scene.obstacle_bounds("vmc/head")[0][2] == pytest.approx(1.48)
    assert vmc.door_travel == pytest.approx(0.76) and vmc.door == "vmc/side_door"
    # The interface rides on the built machine, and the template checks it.
    assert vmc.interface["template"] == "fanuc_ri2"
    hs = bt.tending.fanuc_ri2(scene, vmc, cycle_s=1.0)
    assert hs.template == "fanuc_ri2"
    # An air door runs its 760 mm in the published 2 s.
    sq = scene.sequence("door")
    sq.step("open", actions=[bt.seq.move_to(vmc.door, "open")], transition=bt.seq.device_done(vmc.door))
    tl = scene.simulate_sequence("door")
    assert tl.signal("vmc/side_door/open").rising_edges()[0] == pytest.approx(2.0, abs=0.02)
    # The bill: every article with the pack's number and the catalog id.
    by = rows(scene)
    assert (by["vmc"]["model"], by["vmc"]["manufacturer"]) == ("α-D21MiB5 Plus", "FANUC")
    assert by["vmc"]["catalog"].startswith("fanuc/robodrill/alpha-d21mib5-plus/r1")
    assert by["vmc"]["attributes"]["column_mm"] == "100" and by["vmc"]["attributes"]["mass_kg"] == 2000
    assert by["vmc/side_door"]["model"] == "Side auto door (air cylinder)"
    assert by["vmc/panel"]["model"] == "iHMI operator panel"
    # A drive nobody sells is refused with the ones that are.
    with pytest.raises(ValueError, match="side_door=hydraulic is not available"):
        bt.parts.machine_tool(scene, "vmc2", catalog=pack, side_door="hydraulic")
    # The panel's switches carry the pack's names; no side door at all is
    # `door=None` — outside what the pack sells, so nothing is ordered for it.
    assert by["vmc/panel/estop"]["model"] == "Emergency stop switch (panel)"
    assert by["vmc/panel/cycle_start"]["model"] == "iHMI panel switch"
    assert by["vmc/panel/cycle_start"]["catalog"].startswith("fanuc/robodrill/") and by["vmc/panel/cycle_start"]["qty"] == 3
    alone = scene_()
    alone.set_robot_base_pose((4.0, 0.0, 0.0))
    plain = bt.parts.machine_tool(alone, "vmc3", catalog=pack, door=None)
    assert plain.door is None and plain.door_lanes is None and "vmc3/shell/near" in plain.obstacles
    # A door a robot slides is the pack's leaf without its drive: the
    # opening, the sill and the stroke stand, the limit switches read the
    # loose leaf, and no drive is ordered — the row keeps the catalog id.
    byhand = scene_()
    byhand.set_robot_base_pose((4.0, 0.0, 0.0))
    loose = bt.parts.machine_tool(byhand, "vmc4", catalog=pack, door="manual")
    assert loose.door is None and loose.door_lanes == ("vmc4/side_door/closed", "vmc4/side_door/open")
    assert loose.door_travel == pytest.approx(0.76) and "vmc4/side_door/leaf" in loose.obstacles
    row = rows(byhand)["vmc4/side_door"]
    assert row["catalog"].startswith("fanuc/robodrill/") and row["attributes"]["drive"] == "manual"
    assert not row.get("model")
    assert "side_door" not in rows(alone)["vmc3"]["attributes"]
    assert not any(row["category"] == "machine_tool.door" for row in alone.bom().rows)


def test_a_machine_with_a_lifting_window_and_an_open_top_is_read_from_its_pack(tmp_path: Path) -> None:
    """A Haas VF-2: how its side window opens (`kind: lift`), where the
    opening stands along the wall (`offset_mm`) and how tall the enclosure
    is under the open top (`enclosure_height_mm`) are the machine's, so
    they come from the pack and not from the cell's script."""
    scene = scene_()
    scene.set_robot_base_pose((4.0, 0.0, 0.0))
    pack = _pack(tmp_path, "vf2", VF2_MANIFEST)
    vf2 = bt.parts.machine_tool(scene, "vf2", catalog=pack, exchange=(0.381, 0.050))
    # The window lifts its 595 mm at an air door's speed (the pack states
    # no time), on the right — the only side the option is sold for.
    assert vf2.door == "vf2/side_door" and vf2.door_axis == pytest.approx((0.0, 0.0, 1.0))
    assert vf2.door_travel == pytest.approx(0.595)
    lo, _ = scene.obstacle_bounds("vf2/side_door/leaf")
    assert lo[0] > scene.obstacle_bounds("vf2/shell/near_sill")[1][0] and lo[2] == pytest.approx(0.819)
    front, rear = scene.obstacle_bounds("vf2/shell/near_front"), scene.obstacle_bounds("vf2/shell/near_rear")
    assert (front[1][1] - front[0][1], rear[1][1] - rear[0][1]) == pytest.approx((0.3415, 0.1815))
    # The enclosure is open above 1818 mm; the head rises to 2724.
    assert "vf2/shell/top" not in scene.obstacle_names
    assert scene.obstacle_bounds("vf2/shell/far")[1][2] == pytest.approx(1.818)
    assert scene.obstacle_bounds("vf2/head")[1][2] == pytest.approx(2.724)
    assert scene.obstacle_bounds("vf2/table")[1][2] == pytest.approx(0.853)
    sq = scene.sequence("window")
    sq.step("open", actions=[bt.seq.move_to(vf2.door, "open")], transition=bt.seq.device_done(vf2.door))
    tl = scene.simulate_sequence("window")
    assert tl.signal("vf2/side_door/open").rising_edges()[0] == pytest.approx(0.595 / 0.4, abs=0.02)
    # The pack speaks the Haas auto-door template, and the door's own
    # interlock switch is on the bill under the pack's name, like the
    # pendant's keys.
    assert vf2.interface["template"] == "haas_autodoor"
    assert bt.tending.haas_autodoor(scene, vf2, cycle_s=1.0).door == "vf2/side_door"
    by = rows(scene)
    assert (by["vf2"]["model"], by["vf2"]["manufacturer"]) == ("VF-2", "Haas Automation")
    door = by["vf2/side_door"]
    assert (door["model"], door["attributes"]["slide"], door["attributes"]["stroke_mm"]) == (
        "Auto Window (right side)", "up", 595)
    switch = by["vf2/front_door/closed"]
    assert (switch["category"], switch["model"]) == ("sensor.limit_switch", "Door interlock switch")
    assert switch["catalog"].startswith("haas/vf/vf-2/r1") and switch["attributes"]["end"] == "closed"
    # The script may still say otherwise — a leaf that slides to the rear,
    # an opening on the chamber's centre.
    plain = scene_()
    plain.set_robot_base_pose((4.0, 0.0, 0.0))
    slid = bt.parts.machine_tool(plain, "vf2", catalog=pack, door_slide="rear", door_offset=0.0)
    assert slid.door_axis == pytest.approx((0.0, 1.0, 0.0))
    front, rear = plain.obstacle_bounds("vf2/shell/near_front"), plain.obstacle_bounds("vf2/shell/near_rear")
    assert (front[1][1] - front[0][1], rear[1][1] - rear[0][1]) == pytest.approx((0.2915, 0.2315))
    # The window is sold for one side only.
    with pytest.raises(ValueError, match="door_side=left is not available"):
        bt.parts.machine_tool(plain, "nope", catalog=pack, door_side="left")


def test_a_machine_loaded_through_its_front_door_is_read_from_its_pack(tmp_path: Path) -> None:
    """A parts washer: the pack sells no side door and an automatic front
    door, so the machine stands with two driven leaves an arm comes
    through, and they are on the bill under the pack's number."""
    scene = scene_()
    scene.set_robot_base_pose((4.0, 0.0, 0.0))
    pack = _pack(tmp_path, "washer", WASHER_MANIFEST)
    washer = bt.parts.machine_tool(scene, "washer", catalog=pack, panel=None)
    assert washer.door is None and not any(name.startswith("washer/side_door") for name in scene.obstacle_names)
    assert washer.front_doors == ("washer/front_door/left", "washer/front_door/right")
    assert washer.front_door_travel == pytest.approx(0.35) and washer.interface["template"] == "generic"
    assert scene.obstacle_bounds("washer/table")[1][2] == pytest.approx(0.780)
    by = rows(scene)
    body = by["washer"]
    assert (body["category"], body["model"], body["manufacturer"]) == ("machine.washer", "JCC 104 WIDE", "Sugino Machine")
    # The two leaves are one line of two.
    doors = by["washer/front_door/left"]
    assert (doors["names"], doors["qty"]) == (list(washer.front_doors), 2)
    assert (doors["category"], doors["model"], doors["manufacturer"]) == (
        "machine_tool.door", "Auto slide door", "Sugino Machine")
    assert doors["catalog"].startswith("sugino/jcc/jcc-104-wide/r1")
    assert (doors["attributes"]["drive"], doors["attributes"]["stroke_mm"]) == ("air", 350)
    # The handshake a pack like this speaks works the front door.
    hs = bt.tending.generic(scene, washer, cycle_s=1.0)
    assert hs.signal("door_open") == "washer/front_door/left/open"
    # The leaf somebody slides is sold too: no axes, and its closed switch
    # on the bill as the machine's own article.
    plain = scene_()
    plain.set_robot_base_pose((4.0, 0.0, 0.0))
    by_hand = bt.parts.machine_tool(plain, "washer", catalog=pack, panel=None, front_drive="manual")
    assert by_hand.front_doors == () and by_hand.front_door_lane == "washer/front_door/closed"
    switch = rows(plain)["washer/front_door/closed"]
    assert (switch["category"], switch["model"]) == ("sensor.limit_switch", "Door interlock switch")
    assert not any(name.startswith("washer/front_door/left") for name in rows(plain))
    # What the pack does not sell is refused: another drive, a side door.
    with pytest.raises(ValueError, match="front_door=servo is not available"):
        bt.parts.machine_tool(plain, "nope", catalog=pack, front_drive="servo")
    with pytest.raises(ValueError, match="side_door=air is not available"):
        bt.parts.machine_tool(plain, "nope", catalog=pack, door="air")


def test_a_packs_axes_stand_the_machine_as_a_mechanism(tmp_path: Path) -> None:
    """The travels, where the table stands at home and the rates are the
    machine's too: `axes=True` takes them from the pack, and the table
    and the head become a mechanism an NC program runs on."""
    scene = scene_()
    scene.set_robot_base_pose((4.0, 0.0, 0.0))
    pack = _pack(tmp_path, "vf2", VF2_MANIFEST)
    vf2 = bt.parts.machine_tool(scene, "vf2", catalog=pack, exchange=(0.381, 0.050), axes=True)
    assert vf2.axes == "vf2/axes" and vf2.park == pytest.approx((-0.762, -0.1605, 0.0))
    control = scene.nc_machine(vf2.axes)
    assert [v for axis in control["travel"] for v in axis] == pytest.approx([-0.762, 0.0, -0.406, 0.0, -0.508, 0.0])
    assert control["rapid"] == pytest.approx((25.4 / 60,) * 3)
    assert control["max_feed"] == pytest.approx(16.5 / 60) and control["acceleration"] == pytest.approx((4.9,) * 3)
    assert (control["tool_change_s"], control["spindle_max_rpm"]) == (4.2, 8100)
    # The spindle stands 101 mm behind the chamber's centre, the table in
    # line with the window: at home it would be 211.5 mm ahead of the spindle.
    nose, _ = scene.link_pose("head", robot=vf2.axes)
    table, _ = scene.link_pose("table", robot=vf2.axes)
    assert nose[1] - table[1] == pytest.approx(0.101 - 0.050) and nose[2] - table[2] == pytest.approx(0.610)
    # The machine is still one line on the bill, under the pack's number.
    by = rows(scene)
    assert by["vf2"]["model"] == "VF-2" and not any(name.startswith("vf2/axes") for name in by)
    # Without `axes=` the same pack stands as the envelope, the head on
    # the spindle's offset; and a pack that states no axes has none to take.
    still = scene_()
    still.set_robot_base_pose((4.0, 0.0, 0.0))
    envelope = bt.parts.machine_tool(still, "vf2", catalog=pack, exchange=(0.381, 0.050))
    assert envelope.axes is None and still.nc_machine_names == []
    assert still.obstacle_pose("vf2/head")[0][1] == pytest.approx(nose[1])
    bare = _pack(tmp_path, "vmc", VMC_MANIFEST)
    with pytest.raises(ValueError, match="states no axes"):
        bt.parts.machine_tool(still, "vmc", catalog=bare, axes=True)


# A machine as its maker's CAD would come out of the catalog builder, in
# small: the root frame `machine` on the floor under the middle of the
# body, the body's own frame 0.5 m up, the moving bodies named for what
# they are, and the right-hand window drawn where the CAD left it — up.
MACHINE_SHAPE_MANIFEST = """
schema_version: '0.1'
id: haas/vf/vf-2-cad/r1
category: machine_tool.vmc
name: VF-2 (manufacturer geometry)
distribution: recipe_only
assets:
  usd: usd/model.usda
"""

MACHINE_SHAPE_USD = """#usda 1.0
(
    defaultPrim = "Machine"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Machine" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    def Xform "machine" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
    }

    def Xform "body" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (0, 0.2, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.4 }
    }

    def Xform "saddle" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (0, -0.47, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.2 }
    }

    def Xform "table" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (-0.381, -0.47, 0.85)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.1 }
        def Cube "visual_1" { double size = 0.05 }
    }

    def Xform "head" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (0, -0.26, 1.46)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.2 }
    }

    def Xform "side_door_right" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (1.15, -0.29, 1.41)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.05 }
    }

    def Xform "side_door_left" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {
        double3 xformOp:translate = (-1.15, -0.29, 1.41)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "visual_0" { double size = 0.05 }
    }

    def Scope "joints"
    {
        def PhysicsFixedJoint "machine_joint"
        {
            rel physics:body0 = </Machine/machine>
            rel physics:body1 = </Machine/body>
            point3f physics:localPos0 = (0, 0.2, 0.5)
        }

        def PhysicsPrismaticJoint "y"
        {
            rel physics:body0 = </Machine/body>
            rel physics:body1 = </Machine/saddle>
            uniform token physics:axis = "Y"
            point3f physics:localPos0 = (0, -0.67, 0)
            float physics:lowerLimit = 0
            float physics:upperLimit = 0.406
        }

        def PhysicsPrismaticJoint "x"
        {
            rel physics:body0 = </Machine/saddle>
            rel physics:body1 = </Machine/table>
            uniform token physics:axis = "X"
            point3f physics:localPos0 = (-0.381, 0, 0.35)
            float physics:lowerLimit = 0
            float physics:upperLimit = 0.762
        }

        def PhysicsPrismaticJoint "z"
        {
            rel physics:body0 = </Machine/body>
            rel physics:body1 = </Machine/head>
            uniform token physics:axis = "Z"
            point3f physics:localPos0 = (0, -0.46, 0.96)
            float physics:lowerLimit = -0.508
            float physics:upperLimit = 0
        }

        def PhysicsPrismaticJoint "side_door_right"
        {
            rel physics:body0 = </Machine/body>
            rel physics:body1 = </Machine/side_door_right>
            uniform token physics:axis = "Z"
            point3f physics:localPos0 = (1.15, -0.49, 0.91)
            float physics:lowerLimit = -0.595
            float physics:upperLimit = 0
        }

        def PhysicsPrismaticJoint "side_door_left"
        {
            rel physics:body0 = </Machine/body>
            rel physics:body1 = </Machine/side_door_left>
            uniform token physics:axis = "Z"
            point3f physics:localPos0 = (-1.15, -0.49, 0.91)
            float physics:lowerLimit = -0.595
            float physics:upperLimit = 0
        }
    }
}
"""


def _shape_pack(tmp_path: Path) -> Path:
    directory = _pack(tmp_path, "vf2-cad", MACHINE_SHAPE_MANIFEST)
    (directory / "usd").mkdir()
    (directory / "usd" / "model.usda").write_text(MACHINE_SHAPE_USD)
    return directory


def test_a_machines_geometry_package_is_what_its_links_are_drawn_from(tmp_path: Path) -> None:
    """A robot read from USD says which gprim each link is drawn from and
    where it stands — what lets the picture of a link be bound to
    something else that stands there."""
    robot = bt.Robot.from_package(_shape_pack(tmp_path), format="usd")
    home = robot.link_poses()
    assert home["/Machine/machine"][0] == pytest.approx((0.0, 0.0, 0.0))
    assert home["/Machine/table"][0] == pytest.approx((-0.381, -0.47, 0.85))
    # Joints at a value: the table goes with its X, the head with its Z.
    q = [{"x": 0.5, "z": -0.3}.get(name.rsplit("/", 1)[-1], 0.0) for name in robot.joint_names]
    moved = robot.link_poses(q)
    assert moved["/Machine/table"][0] == pytest.approx((0.119, -0.47, 0.85))
    assert moved["/Machine/head"][0] == pytest.approx((0.0, -0.26, 1.16))
    with pytest.raises(ValueError, match="joint"):
        robot.link_poses([0.0])
    shots = robot.visuals()
    assert [(s["link"], s["asset"][1]) for s in shots if "table" in s["link"]] == [
        ("/Machine/table", "/Machine/table/visual_0"), ("/Machine/table", "/Machine/table/visual_1")]
    table = next(s for s in robot.visuals(q) if s["link"] == "/Machine/table")
    assert table["position"] == pytest.approx((0.119, -0.47, 0.85))
    assert Path(table["asset"][0]).name == "model.usda" and len(table["asset"][2]) == 16
    # A URDF robot is drawn from primitives and mesh files, not from prims.
    arm = bt.Robot.from_urdf(EXAMPLES / "assets" / "simple_arm.urdf")
    assert arm.visuals() and all(shot["asset"] is None for shot in arm.visuals())


def test_a_machine_is_drawn_as_its_makers_geometry_and_verified_as_its_envelopes(tmp_path: Path) -> None:
    """`shape=` is the picture: the maker's bodies ride the mechanism and
    the door, the envelopes stay what is collided — unseen — and nothing
    the cell verifies changes."""
    pack = _pack(tmp_path, "vf2", VF2_MANIFEST)
    shape = _shape_pack(tmp_path)

    def cell(**options):
        scene = scene_()
        scene.set_robot_base_pose((4.0, 0.0, 0.0))
        return scene, bt.parts.machine_tool(scene, "vf2", catalog=pack, exchange=(0.381, 0.050),
                                            axes=True, **options)

    plain, envelope = cell()
    scene, vf2 = cell(shape=shape)
    pictures = [name for name in vf2.obstacles if name.startswith("vf2/shape/")]
    assert pictures == ["vf2/shape/body", "vf2/shape/saddle", "vf2/shape/table", "vf2/shape/table_1",
                        "vf2/shape/head", "vf2/shape/side_door_left"]
    # The pictures are out of collision; every envelope box is still
    # collided, and none of them is seen — except the door's leaf, which
    # is what the maker's window is drawn on.
    assert not any(scene.obstacle_enabled(name) for name in pictures)
    boxes = [name for name in vf2.obstacles if name not in pictures]
    assert all(scene.obstacle_enabled(name) == plain.obstacle_enabled(name) for name in boxes)
    assert [name for name in boxes if scene.obstacle_visible(name)] == ["vf2/side_door/leaf"]
    assert {name: scene.obstacle_bounds(name) for name in boxes if plain.obstacle_enabled(name)} == {
        name: plain.obstacle_bounds(name) for name in boxes if plain.obstacle_enabled(name)}
    assert (vf2.park, vf2.door_travel, scene.frame("vf2/table")) == (
        envelope.park, envelope.door_travel, plain.frame("vf2/table"))
    # The file stands at machine home: the table's picture is at the
    # exchange position with the table, 762 mm along X and 160.5 along Y
    # from where the file has it, the saddle's with its Y only, the head's
    # where it was.
    assert scene.obstacle_pose("vf2/shape/table")[0] == pytest.approx((-0.381 + 0.762, -0.47 + 0.1605, 0.85))
    assert scene.obstacle_pose("vf2/shape/saddle")[0] == pytest.approx((0.0, -0.47 + 0.1605, 0.5))
    assert scene.obstacle_pose("vf2/shape/head")[0] == pytest.approx((0.0, -0.26, 1.46))
    # The window the file draws lifted stands shut on both sides: the far
    # one on its own, the near one as the picture of the leaf.
    assert scene.obstacle_pose("vf2/shape/side_door_left")[0] == pytest.approx((-1.15, -0.29, 1.41 - 0.595))
    # The body's picture is carried by a box the size of the machine, so
    # a plan view still shows the footprint.
    lo, hi = scene.obstacle_bounds("vf2/shape/body")
    assert (hi[0] - lo[0], hi[1] - lo[1], hi[2]) == pytest.approx((2.316, 1.984, 2.724))
    # The pictures go where the axes and the door go.
    sq = scene.sequence("run")
    target = {"x": -0.381, "y": -0.3, "z": -0.25}
    sq.step("move", actions=[bt.seq.ramp(target, 1.0, robot=vf2.axes), bt.seq.move_to(vf2.door, "open")],
            transition=bt.seq.all_of(bt.seq.done(), bt.seq.device_done(vf2.door)))
    tl = scene.simulate_sequence("run")
    end = tl.duration
    assert tl.object_pose("vf2/shape/table", end)[0] == pytest.approx((0.0, -0.47 + 0.3, 0.85), abs=1e-6)
    assert tl.object_pose("vf2/shape/table_1", end)[0] == pytest.approx((0.0, -0.47 + 0.3, 0.85), abs=1e-6)
    assert tl.object_pose("vf2/shape/saddle", end)[0] == pytest.approx((0.0, -0.47 + 0.3, 0.5), abs=1e-6)
    assert tl.object_pose("vf2/shape/head", end)[0] == pytest.approx((0.0, -0.26, 1.46 - 0.25), abs=1e-6)
    assert tl.object_pose("vf2/side_door/leaf", end)[0][2] - scene.obstacle_pose("vf2/side_door/leaf")[0][2] == (
        pytest.approx(0.595, abs=1e-6))
    # The machine is one line on the bill either way, and the plan view
    # is the same cell.
    assert rows(scene)["vf2"] == rows(plain)["vf2"]
    # Turned, the pictures turn with the machine.
    turned = scene_()
    turned.set_robot_base_pose((4.0, 0.0, 0.0))
    bt.parts.machine_tool(turned, "vf2", position=(1.0, 2.0), yaw=math.pi / 2, catalog=pack,
                          exchange=(0.381, 0.050), axes=True, shape=shape)
    assert turned.obstacle_pose("vf2/shape/head")[0] == pytest.approx((1.0 + 0.26, 2.0, 1.46))
    # The picture is the machine at home, so it needs the axes that say
    # where home is; and a package that is no model has no picture in it.
    with pytest.raises(ValueError, match="build it with its axes"):
        bt.parts.machine_tool(scene_(), "bare", catalog=pack, shape=shape)
    with pytest.raises(ValueError, match="cannot be read as a model package"):
        bt.parts.machine_tool(scene_(), "bare", catalog=pack, axes=True, shape=pack)


def test_a_pushbutton_box_is_ordered_by_its_positions(tmp_path: Path) -> None:
    scene = scene_()
    pack = _pack(tmp_path, "box", BUTTON_BOX_MANIFEST)
    panel = bt.parts.operator_panel(scene, "hmi", (0.0, 0.6, 1.0), catalog=pack,
                                    buttons=("cycle_start", "clamp", "unclamp", "estop"))
    # A 4-position box: 200 x 160 face, 45 mm pitch, 2.6 mm of travel.
    lo, hi = scene.obstacle_bounds("hmi/plate")
    assert (hi[0] - lo[0], hi[2] - lo[2]) == pytest.approx((0.20, 0.16))
    (ax, _, _), _ = scene.frame("hmi/cycle_start")
    (bx, _, _), _ = scene.frame("hmi/clamp")
    assert bx - ax == pytest.approx(0.045)
    by = rows(scene)
    assert (by["hmi"]["model"], by["hmi"]["attributes"]["mass_kg"]) == ("BB22-4", 1.4)
    # The buttons merge into one line of the pack's article, the E-stop is its own.
    button_rows = [r for r in scene.bom().rows if r["category"] == "hmi.button"]
    assert sorted((r["model"], r["qty"]) for r in button_rows) == [("ES22-40", 1), ("PB22-4", 3)]
    assert all(r["catalog"].startswith("botrail/hmi/button-box-22/r1") for r in button_rows)
    with pytest.raises(ValueError, match="positions=3 is not available"):
        bt.parts.operator_panel(scene, "hmi2", (0.0, 1.6, 1.0), catalog=pack, buttons=("a", "b", "c"))
    assert panel.sensors == ["hmi/cycle_start", "hmi/clamp", "hmi/unclamp", "hmi/estop"]


def test_a_vise_is_ordered_by_its_jaw_width(tmp_path: Path) -> None:
    scene = scene_()
    pack = _pack(tmp_path, "vise", VISE_MANIFEST)
    bt.parts.vise(scene, "vise", (1.0, 0.5, 0.9), catalog=pack, jaw_width=0.160, opening=0.18)
    fixed = scene.obstacle_bounds("vise/jaw_fixed")
    assert fixed[1][0] - fixed[0][0] == pytest.approx(0.16)
    assert fixed[1][2] - fixed[0][2] == pytest.approx(0.045)      # the pack's jaw height
    by = rows(scene)
    assert (by["vise"]["model"], by["vise"]["attributes"]["mass_kg"], by["vise"]["attributes"]["max_opening_mm"]) == ("VQ-160", 21.0, 200)
    # An opening past what that jaw width allows, and a width nobody sells.
    with pytest.raises(ValueError, match="opens 150 mm at most"):
        bt.parts.vise(scene, "v2", (2.0, 0.5, 0.9), catalog=pack, opening=0.18)
    with pytest.raises(ValueError, match="jaw_width_mm=140 is not available"):
        bt.parts.vise(scene, "v3", (3.0, 0.5, 0.9), catalog=pack, jaw_width=0.14)


def test_a_lathe_and_a_chuck_are_ordered_from_their_packs(tmp_path: Path) -> None:
    scene = scene_()
    scene.set_robot_base_pose((-0.55, -3.0, 0.0))
    pack = _pack(tmp_path, "lathe", LATHE_MANIFEST)
    lathe = bt.parts.lathe(scene, "lathe", catalog=pack, front_door="servo")
    # The envelope from the pack: body, opening, spindle, stroke.
    assert scene.obstacle_bounds("lathe/rear")[1][2] == pytest.approx(2.06)
    lo, hi = scene.obstacle_bounds("lathe/front_door/leaf")
    assert hi[0] - lo[0] == pytest.approx(1.0) and (lo[2], hi[2]) == pytest.approx((0.75, 1.55))
    (sp, _), _ = scene.frame("lathe/spindle"), None
    assert sp == pytest.approx((-0.55, -0.89 + 0.06 + 0.50, 1.05), abs=1e-6)
    assert lathe.door == "lathe/front_door" and lathe.door_travel == pytest.approx(0.95)
    assert lathe.interface["template"] == "haas_autodoor"
    # A servo door runs its 950 mm in the published 1.2 s.
    sq = scene.sequence("door")
    sq.step("open", actions=[bt.seq.move_to(lathe.door, "open")], transition=bt.seq.device_done(lathe.door))
    tl = scene.simulate_sequence("door")
    assert tl.signal("lathe/front_door/open").rising_edges()[0] == pytest.approx(1.2, abs=0.02)
    # The template the pack states runs on it; the other is refused.
    hs = bt.tending.haas_autodoor(scene, lathe, cycle_s=1.0)
    assert hs.template == "haas_autodoor" and hs.signal("door_open") == "lathe/front_door/open"
    with pytest.raises(ValueError, match="speaks `haas_autodoor`"):
        bt.tending.fanuc_ri2(scene, lathe)
    by = rows(scene)
    assert by["lathe"]["catalog"].startswith("haas/st/st-10/r1") and by["lathe"]["model"] == "ST-10"
    assert by["lathe/front_door"]["model"] == "Auto door (servo)"
    assert by["lathe/panel/estop"]["model"] == "Pendant E-stop"
    # A door a robot slides: the pack's leaf, no drive ordered.
    other = scene_()
    other.set_robot_base_pose((-0.55, -3.0, 0.0))
    loose = bt.parts.lathe(other, "lathe", catalog=pack, door="manual")
    assert loose.door is None and loose.door_lanes == ("lathe/front_door/closed", "lathe/front_door/open")
    assert not rows(other)["lathe/front_door"].get("model")
    # The chuck: its diameter matched against the ones sold, the maximum
    # opening from the pack; a size nobody sells is refused with the list.
    cpack = _pack(tmp_path, "chuck", CHUCK_MANIFEST)
    chuck = bt.parts.chuck(other, "chuck", *other.frame("lathe/spindle"), catalog=cpack, diameter=0.210, opening=0.070)
    row = rows(other)["chuck"]
    assert row["model"] == "PC-08" and row["attributes"]["mass_kg"] == 38 and row["attributes"]["max_opening_mm"] == 75
    assert chuck.frames == ["chuck/face"]
    with pytest.raises(ValueError, match="diameter_mm=200 is not available"):
        bt.parts.chuck(other, "c2", (0.0, 3.0, 1.0), catalog=cpack, diameter=0.200)
    with pytest.raises(ValueError, match="past the 52 mm maximum opening"):
        bt.parts.chuck(other, "c3", (0.0, 3.0, 1.0), catalog=cpack, opening=0.060)


# ------------------------------------------------------------ controller


CONTROLLER_MANIFEST = """\
id: test/controller/r-30ib-plus/r1
kind: spec
category: robot_controller
name: R-30iB Plus
manufacturer:
  name: FANUC
specs:
  ip_rating: IP54
mechanical:
  footprint_mm: [600, 470]
  height_mm: 500
  mass_kg: 130
  mount: floor
electrical:
  supply:
    input: AC 200-575 V 3-phase
  io:
    channels:
      - {id: DI101, kind: di, port: 101}
      - {id: DI102, kind: di, port: 102}
      - {id: DO101, kind: do, port: 101}
  cable:
    standard_m: 7
    options_m: [14, 20, 30]
configuration:
  generator: controller
  params:
    variant:
      values: [A-cabinet, B-cabinet, Mate]
      default: A-cabinet
  components:
    - role: body
      category: robot_controller
      variants:
        - {variant: A-cabinet, part_number: A05B-2600-A, kg: 130}
        - {variant: B-cabinet, part_number: A05B-2600-B, kg: 190}
        - {variant: Mate, part_number: A05B-2650-M, kg: 40}
  rules:
    size_mm_by_variant:
      A-cabinet: [600, 470, 500]
      B-cabinet: [740, 550, 1100]
      Mate: [470, 402, 400]
    clearance_mm: {front: 600, sides: 100, rear: 100}
    mount: [floor, stacked]
"""


def test_a_controller_is_ordered_in_the_enclosure_the_maker_sells(tmp_path: Path) -> None:
    """A controller spec pack: the variant picks the enclosure — its size,
    part number and mass — the standard robot cable rides on the line, an
    option length must be one the pack lists, the pack's I/O table becomes
    the node's channels, and the maker's service clearance is recorded
    for the layout check."""
    import json

    pack = _pack(tmp_path, "r30ib", CONTROLLER_MANIFEST)
    scene = scene_()
    box = bt.parts.controller(scene, "R30iB", robots=["simple_arm"], catalog=pack, position=(2.0, 0.0))
    lo, hi = scene.obstacle_bounds("R30iB/body")
    assert hi[0] - lo[0] == pytest.approx(0.6) and hi[1] - lo[1] == pytest.approx(0.47) and hi[2] == pytest.approx(0.5)
    row = next(r for r in scene.bom().rows if r["names"] == ["R30iB"])
    assert (row["category"], row["manufacturer"], row["model"]) == ("robot_controller", "FANUC", "A05B-2600-A")
    assert row["catalog"].startswith("test/controller/r-30ib-plus/r1")
    assert row["description"] == "R-30iB Plus"
    assert row["attributes"] == {
        "cable_m": 7.0, "ip_rating": "IP54", "mass_kg": 130.0, "mount": "floor",
        "service_clearance_mm": 600.0, "variant": "A-cabinet",
    }
    node = next(n for n in json.loads(scene.io_map().to_json())["nodes"] if n["name"] == "R30iB")
    assert [c["id"] for c in node["channels"]] == ["DI101", "DI102", "DO101"]
    assert node["place"] == "R30iB/body" and node["model"] == "A05B-2600-A"
    # The pack's drawing is absent, so the generic door is drawn — decoration only.
    assert "R30iB/trim/door0" in box.obstacles and "R30iB/trim/handle0" in box.obstacles
    assert [r["names"][0] for r in scene.bom().unidentified()] == ["simple_arm"]
    box.remove(scene)

    # Another enclosure of the same controller, a longer cable, stacked.
    bt.parts.controller(scene, "R30iB", robots=["simple_arm"], catalog=pack, position=(2.0, 0.0),
                        variant="B-cabinet", cable_m=14, mount="stacked", detail="plain")
    lo, hi = scene.obstacle_bounds("R30iB/body")
    assert (hi[0] - lo[0], hi[1] - lo[1], hi[2]) == pytest.approx((0.74, 0.55, 1.1))
    row = next(r for r in scene.bom().rows if r["names"] == ["R30iB"])
    assert row["model"] == "A05B-2600-B" and row["attributes"]["mass_kg"] == 190.0
    assert row["attributes"]["cable_m"] == 14.0 and row["attributes"]["mount"] == "stacked"

    # What the pack does not sell is refused: an enclosure, a cable, a mounting.
    with pytest.raises(ValueError, match="variant"):
        bt.parts.controller(scene, "x", robots=["simple_arm"], catalog=pack, variant="C-cabinet")
    with pytest.raises(ValueError, match="no 9 m robot cable"):
        bt.parts.controller(scene, "x", robots=["simple_arm"], catalog=pack, cable_m=9)
    with pytest.raises(ValueError, match="not a way this cabinet is installed"):
        bt.parts.controller(scene, "x", robots=["simple_arm"], catalog=pack, mount="wall")
    # A pack with one enclosure sizes the body from its fixed dimensions.
    single = CONTROLLER_MANIFEST.split("configuration:")[0] + (
        "configuration:\n  generator: controller\n  components:\n"
        "    - role: body\n      category: robot_controller\n      part_number: UR-CB-E\n"
        "      dimensions_mm: {width: 460, depth: 449, height: 254}\n      mass: {base_kg: 12}\n"
    )
    one = _pack(tmp_path, "cb", single)
    bt.parts.controller(scene, "CB", robots=["simple_arm"], catalog=one, position=(-2.0, 0.0), detail="plain")
    lo, hi = scene.obstacle_bounds("CB/body")
    assert (hi[0] - lo[0], hi[1] - lo[1], hi[2]) == pytest.approx((0.46, 0.449, 0.254))
    row = next(r for r in scene.bom().rows if r["names"] == ["CB"])
    assert row["model"] == "UR-CB-E" and row["attributes"]["mass_kg"] == 12.0
    with pytest.raises(ValueError, match="drop variant="):
        bt.parts.controller(scene, "CB2", robots=["simple_arm"], catalog=one, variant="A-cabinet")


# ------------------------------------------------------------ frame units
# A maker's profile system as the catalog sells it: profiles cut to the
# millimetre (the range, the step and the kg/m are MISUMI's for HFS6-3030),
# the bracket a joint takes, its bolts and nuts, the caps and the feet.
FRAME_MANIFEST = """
schema_version: '0.1'
id: misumi/hfs/6-series/r1
kind: spec
category: structure.frame
name: Aluminium frame 6 series
manufacturer:
  name: MISUMI
distribution: public
configuration:
  generator: frame_unit
  params:
    finish:
      values: [clear, black]
      default: clear
  components:
    - role: profile_3030
      category: structure.frame.profile
      part_number: "{finish_code}6-3030-{length_mm}"
      length_mm: {min: 50, max: 4000, step: 0.5, default: 1000}
      dimensions_mm: {w: 30, d: 30, slot: 8}
      codes:
        finish: {clear: HFS, black: HFSB}
      mass:
        per_mm: {length_mm: 0.0009}
    - role: profile_3060
      category: structure.frame.profile
      part_number: "{finish_code}6-3060-{length_mm}"
      length_mm: {min: 50, max: 4000, step: 0.5, default: 1000}
      dimensions_mm: {w: 30, d: 60, slot: 8}
      codes:
        finish: {clear: HFS, black: HFSB}
      mass:
        per_mm: {length_mm: 0.0016}
    - role: bracket
      category: structure.frame.hardware
      part_number: HBLFS6
      mass: {base_kg: 0.03}
    - role: bolt
      category: structure.frame.hardware
      part_number: CBM6-12
      mass: {base_kg: 0.006}
    - role: nut
      category: structure.frame.hardware
      part_number: HNTT6-6
      mass: {base_kg: 0.004}
    - role: cap
      category: structure.frame.hardware
      part_number: HFC6-3030-B
      mass: {base_kg: 0.002}
    - role: foot
      category: structure.frame.hardware
      part_number: AJ-M12-30
      dimensions_mm: {height: 30, pad: 50}
      mass: {base_kg: 0.08}
  rules:
    joint: butt
    brackets_per_joint: 1
    nuts_per_bracket: 2
"""


@pytest.fixture()
def profiles(tmp_path: Path) -> Path:
    directory = tmp_path / "hfs6"
    directory.mkdir()
    (directory / "manifest.yaml").write_text(FRAME_MANIFEST)
    return directory


def test_the_frame_unit_reproduces_the_makers_set_contents(profiles: Path) -> None:
    """MISUMI publishes what its standard unit HAUBA6-3030-W620-D480-H570 is
    made of: HFS6-3030 620 x2, 560 x2, 420 x4, 540 x4, 24 brackets, 48 bolts,
    48 nuts, 4 caps. The template cuts the same list from the same size."""
    scene = scene_()
    built = bt.parts.frame_unit(scene, "stand", (0.62, 0.48, 0.57), (0.0, 0.0), catalog=profiles, feet=False)
    assert built.frames == ["stand/top"]
    assert scene.frame("stand/top")[0] == pytest.approx([0.0, 0.0, 0.57])
    by = rows(scene)
    unit = by["stand"]
    assert unit["model"] == "table 620x480x570 (30x30)" and unit["manufacturer"] == "MISUMI"
    assert unit["description"] == "Aluminium frame 6 series"
    assert unit["catalog"].startswith("misumi/hfs/6-series/r1")
    assert (unit["attributes"]["template"], unit["attributes"]["finish"]) == ("table", "clear")
    cuts = {
        (row["model"], row["qty"]): row["attributes"]["mass_kg"]
        for name, row in by.items() if name.startswith("stand/profiles/")
    }
    assert cuts == {
        ("HFS6-3030-620", 2): pytest.approx(0.558),
        ("HFS6-3030-560", 2): pytest.approx(0.504),
        ("HFS6-3030-540", 4): pytest.approx(0.486),
        ("HFS6-3030-420", 4): pytest.approx(0.378),
    }
    hardware = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("stand/hardware/")}
    assert hardware == {"HBLFS6": 24, "CBM6-12": 48, "HNTT6-6": 48, "HFC6-3030-B": 4}
    assert scene.bom().total("mass_kg") == pytest.approx(6.788)
    # The two width rails on top run the full width and sit on the legs.
    lo, hi = scene.obstacle_bounds("stand/profiles/3030/l620/rail_top_x0")
    assert (round(lo[0], 3), round(hi[0], 3), round(lo[2], 3), round(hi[2], 3)) == (-0.31, 0.31, 0.54, 0.57)
    lo, hi = scene.obstacle_bounds("stand/profiles/3030/l540/leg0")
    assert (round(lo[2], 3), round(hi[2], 3)) == (0.0, 0.54)


def test_a_length_the_pack_does_not_cut_is_refused(profiles: Path) -> None:
    scene = scene_()
    with pytest.raises(ValueError, match=r"length_mm=620.3 is off the 0.5 step — nearest is 620.5"):
        bt.parts.frame_unit(scene, "stand", (0.6203, 0.48, 0.57), catalog=profiles)
    with pytest.raises(ValueError, match=r"length_mm=4200 is out of range 50..4000"):
        bt.parts.frame_unit(scene, "stand", (4.2, 0.48, 0.57), catalog=profiles)
    # The same match, asked of the pack directly — a bracket has no length to cut.
    from botrail._spec import Spec

    spec = Spec.load(profiles)
    assert spec.choose("length_mm", 1140.5, role="profile_3030") == 1140.5
    with pytest.raises(ValueError, match="component 'bracket' keeps no 'length_mm'"):
        spec.choose("length_mm", 100, role="bracket")
    assert spec.part_number("profile_3030", finish="black", length_mm=1140.5) == "HFSB6-3030-1140.5"


def test_the_plan_is_the_cut_list_before_anything_is_built() -> None:
    """The template's arithmetic is a pure function — what the makers' set
    contents are checked against, with no scene in the way."""
    plan = bt.parts.frame_unit_plan("table", (0.62, 0.48, 0.57), 0.03)
    assert plan.lengths() == {0.62: 2, 0.56: 2, 0.54: 4, 0.42: 4}
    assert len(plan.joints) == 24 and len(plan.caps) == 4 and plan.feet == () and plan.board is None
    # A foot under each leg shortens the legs by its height; a board goes on the ring.
    footed = bt.parts.frame_unit_plan("table", (0.62, 0.48, 0.57), 0.03, foot=0.03, top=0.02)
    assert footed.lengths()[0.51] == 4 and footed.feet == ("leg0", "leg1", "leg2", "leg3")
    assert footed.board == ((0.62, 0.48, 0.02), (0.0, 0.0, pytest.approx(0.58)))
    # No lower ring: eight members and twelve joints.
    open_ = bt.parts.frame_unit_plan("table", (0.62, 0.48, 0.57), 0.03, lower_rails=None)
    assert len(open_.members) == 8 and len(open_.joints) == 12
    with pytest.raises(ValueError, match="template must be one of table"):
        bt.parts.frame_unit_plan("cover", (0.62, 0.48, 0.57), 0.03)
    with pytest.raises(ValueError, match="no room for rails"):
        bt.parts.frame_unit_plan("table", (0.05, 0.48, 0.57), 0.03)
    with pytest.raises(ValueError, match="not tall enough"):
        bt.parts.frame_unit_plan("table", (0.62, 0.48, 0.05), 0.03)


def test_a_black_frame_takes_the_black_article_and_the_feet_the_pack_sells(profiles: Path) -> None:
    scene = scene_()
    bt.parts.frame_unit(scene, "stand", (1.2, 0.8, 0.75), catalog=profiles, finish="black")
    by = rows(scene)
    assert by["stand"]["attributes"]["finish"] == "black"
    cuts = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("stand/profiles/")}
    # Legs: 750 less the rail on top and the 30 mm adjuster underneath.
    assert cuts == {"HFSB6-3030-1200": 2, "HFSB6-3030-1140": 2, "HFSB6-3030-740": 4, "HFSB6-3030-690": 4}
    assert by["stand/hardware/feet"]["model"] == "AJ-M12-30" and by["stand/hardware/feet"]["qty"] == 4
    lo, _ = scene.obstacle_bounds("stand/profiles/3030/l690/leg0")
    assert round(lo[2], 3) == 0.03


def test_frame_hardware_is_decoration_and_the_bill_does_not_care(profiles: Path, tmp_path: Path) -> None:
    """Brackets, caps and feet are drawn in full detail and never collided;
    bolts and nuts are not drawn at all but still counted — as items of the
    unit, lines with no body in the scene. Either way the members are all a
    robot can hit and the bill is the same."""
    def build(mode: str):
        scene = scene_()
        bt.parts.frame_unit(scene, "stand", (1.2, 0.8, 0.75), catalog=profiles, detail=mode)
        return scene

    plain, full = build("plain"), build("full")
    assert sorted(plain.obstacle_names) == sorted(full.obstacle_names)
    assert plain.bom().to_markdown() == full.bom().to_markdown()
    members = [n for n in full.obstacle_names if "/profiles/" in n]
    assert len(members) == 12
    for scene in (plain, full):
        assert all(scene.obstacle_enabled(n) for n in members)
        assert not any(scene.obstacle_enabled(n) for n in scene.obstacle_names if "/hardware/" in n)
        assert all(plain.obstacle_bounds(n) == full.obstacle_bounds(n) for n in members)
        # Nothing stands in the scene for the bolts and the nuts.
        assert not any(n.startswith(("stand/hardware/bolts", "stand/hardware/nuts")) for n in scene.obstacle_names)
        for lot in ("stand/hardware/bolts", "stand/hardware/nuts"):
            assert (scene.part(lot)["kind"], scene.part(lot)["parent"], scene.part(lot)["qty"]) == ("item", "stand", 48)
        assert scene.part("stand/hardware/brackets")["kind"] == "group"
    assert not any(plain.obstacle_visible(n) for n in plain.obstacle_names if "/hardware/" in n)
    drawn = [n for n in full.obstacle_names if "/hardware/" in n and full.obstacle_visible(n)]
    assert len(drawn) == 24 + 4 + 4  # brackets, caps, feet
    # In full detail every member is drawn as the library's T-slot extrusion,
    # tinted the finish, its length turned along the member; plain keeps boxes.
    by_full = {o["name"]: o for o in json.loads(full._project_json())["obstacles"]}
    by_plain = {o["name"]: o for o in json.loads(plain._project_json())["obstacles"]}
    for n in members:
        asset = by_full[n]["visual_asset"]
        assert asset["prim_path"] == "/Shapes/tslot" and asset["color_override"] is True
        assert "visual_asset" not in by_plain[n]
    rail = by_full["stand/profiles/3030/l1200/rail_top_x0"]["visual_asset"]["transform"]
    assert rail[:3] == pytest.approx([0.0, 0.03, 0.0]) and rail[8:11] == pytest.approx([1.2, 0.0, 0.0])
    leg = by_full["stand/profiles/3030/l690/leg0"]["visual_asset"]["transform"]
    assert leg[:3] == pytest.approx([0.03, 0.0, 0.0]) and leg[8:11] == pytest.approx([0.0, 0.0, 0.69])
    # A bracket is the library's L, scaled to 28 x 28 x 20 on a 30 mm system
    # and set in the inside corner of its joint: the first joint is leg0
    # (at -x, -y) to the top width rail at -y, so the bracket hangs under
    # the rail on the leg's +x face, its fold corner where the two meet.
    bracket = by_full["stand/hardware/brackets/0"]["visual_asset"]
    assert bracket["prim_path"] == "/Shapes/bracket" and not bracket.get("color_override")
    lo, hi = full.obstacle_bounds("stand/hardware/brackets/0")
    assert lo == pytest.approx([-0.57, -0.395, 0.692]) and hi == pytest.approx([-0.542, -0.375, 0.72])
    assert "visual_asset" not in by_plain["stand/hardware/brackets/0"]
    # ...and the pinning survives a project round trip (every line stands on a resident).
    project = tmp_path / "cell.botrail"
    full.save_project(project)
    assert len(bt.Scene.load_project(project).bom().rows) == len(full.bom().rows)


def test_a_free_form_frame_counts_what_you_join(profiles: Path) -> None:
    scene = scene_()
    unit = bt.parts.FrameUnit(scene, "rig", catalog=profiles, finish="black")
    leg = unit.member("leg", (0.0, 0.0, 0.0), (0.0, 0.0, 0.72))
    beam = unit.member("beam", (0.0, 0.0, 0.72), (1.14, 0.0, 0.72))
    unit.joint(leg, beam)
    unit.cap(beam, "to")
    unit.frame("tip", (1.14, 0.0, 0.72))
    built = unit.build()
    assert built.frames == ["rig/tip"]
    by = rows(scene)
    assert by["rig"]["model"] == "frame unit 1155x30x735 (30x30)"
    assert by["rig/profiles/3030/l720"]["model"] == "HFSB6-3030-720"
    assert by["rig/profiles/3030/l1140"]["attributes"]["mass_kg"] == pytest.approx(1.026)
    hardware = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("rig/hardware/")}
    assert hardware == {"HBLFS6": 1, "CBM6-12": 2, "HNTT6-6": 2, "HFC6-3030-B": 1}
    with pytest.raises(ValueError, match="no member 'post' to join"):
        unit.joint("post", beam)
    with pytest.raises(ValueError, match="must run along one axis"):
        unit.member("brace", (0.0, 0.0, 0.0), (0.5, 0.0, 0.5))
    with pytest.raises(ValueError, match="no profile '4040'"):
        unit.member("fat", (0.0, 0.0, 0.0), (0.0, 0.0, 0.5), section="4040")


def test_the_items_of_a_frame_leave_with_it(profiles: Path) -> None:
    scene = scene_()
    built = bt.parts.frame_unit(scene, "stand", (0.62, 0.48, 0.57), catalog=profiles, feet=False)
    targets = [(row["kind"], row["name"]) for row in rows(scene)["stand/hardware/bolts"]["targets"]]
    assert targets == [("item", "stand/hardware/bolts")]
    built.remove(scene)
    assert scene.obstacle_names == [] and scene.parts() == []
    # By name, too — a unit that came back from a project has no `Built`.
    bt.parts.frame_unit(scene, "stand", (0.62, 0.48, 0.57), catalog=profiles, feet=False)
    scene.add_box("standby", size=(0.1, 0.1, 0.1), position=(2.0, 0.0, 0.05))
    bt.parts.remove(scene, "stand")
    assert scene.obstacle_names == ["standby"] and scene.parts() == [] and "stand/top" not in scene.frames


def test_a_frame_unit_is_rebuilt_from_its_record(profiles: Path, tmp_path: Path) -> None:
    """The template's call is on the unit's part, and it is still there
    after a project file: a cell opened again knows its stand is a
    `frame_unit` of this size, and builds it at another."""
    def stand(size, scene=None):
        scene = scene or scene_()
        bt.parts.frame_unit(scene, "stand", size, (1.0, 0.5), catalog=profiles, feet=False, finish="black")
        return scene

    scene = stand((0.62, 0.48, 0.57))
    record = scene.part("stand")["generator"]
    assert record["name"] == "frame_unit"
    args = record["args"]
    assert (args["size"], args["position"], args["template"]) == ([0.62, 0.48, 0.57], [1.0, 0.5], "table")
    assert (args["finish"], args["feet"], args["catalog"]) == ("black", False, str(profiles))
    # How it was made is no column of the bill.
    assert "frame_unit" not in scene.bom().to_csv() and "generator" not in scene.bom().to_csv()

    path = tmp_path / "cell.botrail"
    scene.save_project(path)
    reloaded = bt.Scene.load_project(path)
    assert reloaded.part("stand")["generator"] == record
    # The generated script lists the boxes, and says how they were made.
    code = reloaded.generate_python()
    assert 'generator=("frame_unit", json.loads(' in code
    namespace: dict = {}
    exec(code.replace("bt.studio(scene)", ""), namespace)  # noqa: S102 — our own generated code
    assert namespace["scene"].parts() == scene.parts()

    built = bt.parts.rebuild(reloaded, "stand", size=(0.8, 0.48, 0.57))
    wider = stand((0.8, 0.48, 0.57))
    assert rows(reloaded) == rows(wider) and reloaded.parts() == wider.parts()
    assert sorted(reloaded.obstacle_names) == sorted(wider.obstacle_names) == sorted(built.obstacles)
    cuts = {row["model"] for name, row in rows(reloaded).items() if name.startswith("stand/profiles/")}
    assert "HFSB6-3030-800" in cuts and "HFSB6-3030-620" not in cuts
    assert reloaded.frame("stand/top")[0] == pytest.approx([1.0, 0.5, 0.57])
    # A change the pack refuses leaves the unit as it was recorded.
    with pytest.raises(ValueError):
        bt.parts.rebuild(reloaded, "stand", size=(0.8003, 0.48, 0.57))
    assert rows(reloaded) == rows(wider) and sorted(reloaded.obstacle_names) == sorted(wider.obstacle_names)
    # Only what a generator recorded can be rebuilt.
    reloaded.add_box("crate", size=(0.1, 0.1, 0.1), position=(2.0, 2.0, 0.05))
    reloaded.set_part("crate", model="X-1")
    with pytest.raises(ValueError, match="no generator record"):
        bt.parts.rebuild(reloaded, "crate")
    reloaded.set_part("crate", model="X-1", generator=("lathe", {}))
    with pytest.raises(ValueError, match="does not rebuild"):
        bt.parts.rebuild(reloaded, "crate")


def test_a_frame_in_a_line_is_rebuilt_where_its_cell_stands(profiles: Path) -> None:
    """A record is the generator's call in the cell's own world; a line
    moves it with the cell, so a unit made again there stands where it
    stood — the template and the free-form frame alike."""
    cell = scene_()
    bt.parts.frame_unit(cell, "stand", (0.62, 0.48, 0.57), (1.0, 0.5), catalog=profiles, feet=False)
    unit = bt.parts.FrameUnit(cell, "rig", catalog=profiles, position=(2.0, 0.0), yaw=0.3)
    unit.joint(unit.member("leg", (0.0, 0.0, 0.0), (0.0, 0.0, 0.72)),
               unit.member("beam", (0.0, 0.0, 0.72), (1.14, 0.0, 0.72)))
    unit.build()
    line = bt.line.assemble([bt.line.Placed("b", cell, (5.0, 2.0), yaw=math.pi / 2)])
    args = line.part("b/stand")["generator"]["args"]
    assert args["position"] == pytest.approx([5.0 - 0.5, 2.0 + 1.0]) and args["yaw"] == pytest.approx(math.pi / 2)
    assert line.part("b/rig")["generator"]["args"]["yaw"] == pytest.approx(0.3 + math.pi / 2)
    before = {name: line.obstacle_pose(name) for name in line.obstacle_names}
    bt.parts.rebuild(line, "b/stand")
    bt.parts.rebuild(line, "b/rig")
    after = {name: line.obstacle_pose(name) for name in line.obstacle_names}
    assert sorted(after) == sorted(before) and len(before) > 8
    for name, (position, quaternion) in before.items():
        assert after[name][0] == pytest.approx(position, abs=1e-9), name
        assert abs(sum(a * b for a, b in zip(after[name][1], quaternion))) == pytest.approx(1.0, abs=1e-9), name


def test_a_free_form_frame_records_what_was_placed(profiles: Path, tmp_path: Path) -> None:
    def rig(position):
        scene = scene_()
        unit = bt.parts.FrameUnit(scene, "rig", catalog=profiles, position=position, finish="black")
        leg = unit.member("leg", (0.0, 0.0, 0.0), (0.0, 0.0, 0.72))
        beam = unit.member("beam", (0.0, 0.0, 0.72), (1.14, 0.0, 0.72))
        unit.joint(leg, beam)
        unit.cap(beam, "to")
        unit.frame("tip", (1.14, 0.0, 0.72))
        unit.build()
        return scene

    scene = rig((0.0, 0.0))
    record = scene.part("rig")["generator"]
    assert record["name"] == "FrameUnit"
    assert [m[0] for m in record["args"]["members"]] == ["leg", "beam"]
    assert record["args"]["joints"] == [["leg", "beam"]] and record["args"]["params"]["finish"] == "black"
    path = tmp_path / "rig.botrail"
    scene.save_project(path)
    reloaded = bt.Scene.load_project(path)
    bt.parts.rebuild(reloaded, "rig", position=(0.5, 0.25))
    moved = rig((0.5, 0.25))
    assert rows(reloaded) == rows(moved) and reloaded.parts() == moved.parts()
    assert reloaded.frame("rig/tip")[0] == pytest.approx([1.64, 0.25, 0.72])
    for name in moved.obstacle_names:
        assert reloaded.obstacle_bounds(name) == pytest.approx(moved.obstacle_bounds(name))


def test_a_hand_written_frame_unit_is_one_line() -> None:
    scene = scene_()
    built = bt.parts.frame_unit(
        scene, "hand", (1.0, 0.6, 0.7), section=0.04, model="HFS8-4040 frame", manufacturer="MISUMI"
    )
    assert len([n for n in built.obstacles if "/members/" in n]) == 12
    assert not any("/hardware/" in n for n in built.obstacles)
    by = rows(scene)
    assert by["hand"]["model"] == "HFS8-4040 frame" and by["hand"]["manufacturer"] == "MISUMI"
    assert [name for name in by if name.startswith("hand")] == ["hand"]
    with pytest.raises(ValueError, match="section \\(metres\\) is required"):
        bt.parts.frame_unit(scene, "bare", (1.0, 0.6, 0.7))
    with pytest.raises(ValueError, match="size is required"):
        bt.parts.frame_unit(scene, "bare", section=0.04)


def test_an_enclosure_is_the_box_clad_in_its_bays() -> None:
    """The guard template: the table's box with its lower ring at the
    bottom, a panel set 6 mm into the slots around every bay, an opening
    framed by the members its sides need, and a leaf over it."""
    plan = bt.parts.frame_unit_plan("enclosure", (1.1, 1.0, 1.0), 0.03)
    # Twelve members cut the way the table's are, a panel on each of five faces.
    assert plan.lengths() == {1.1: 2, 1.04: 2, 0.97: 4, 0.94: 4}
    assert len(plan.joints) == 24 and plan.feet == () and plan.board is None and plan.door is None
    panels = {tag: (size, at) for tag, size, at in plan.panels}
    assert sorted(panels) == ["back", "front", "left", "right", "top"]
    assert panels["back"][0] == pytest.approx((1.052, 0.005, 0.952))  # 1040 x 940 inside, 6 mm into each slot
    assert panels["back"][1] == pytest.approx((0.0, 0.485, 0.5))  # on the members' centre line
    assert panels["top"][0] == pytest.approx((1.052, 0.952, 0.005))
    # A loading window across the front from the lower ring up to 450 mm:
    # a mid-rail across its top, the panel above it, the leaf over it.
    window = bt.parts.frame_unit_plan(
        "enclosure", (1.1, 1.0, 1.0), 0.03, openings={"front": ((None, None), (None, 0.45))}, door="front"
    )
    assert window.lengths()[1.04] == 3 and len(window.joints) == 26
    front = [(size, at) for tag, size, at in window.panels if tag.startswith("front")]
    assert front == [(pytest.approx((1.052, 0.005, 0.502)), pytest.approx((0.0, -0.485, 0.725)))]
    size, at, face = window.door
    assert face == "front" and size == pytest.approx((1.07, 0.005, 0.45))  # half a member over every edge
    assert at == pytest.approx((0.0, -0.5125, 0.24))  # 10 mm proud of the face
    # A door in the middle of a side: two full-height mid-posts and a
    # mid-rail over it, panels beside it and above it.
    side = bt.parts.frame_unit_plan(
        "enclosure", (1.1, 1.0, 1.0), 0.03, panels=("left",), openings={"left": ((-0.2, 0.3), (None, 0.8))}
    )
    assert [m.tag for m in side.members if m.tag.startswith("left_")] == ["left_post0", "left_post1", "left_rail1"]
    assert [tag for tag, _, _ in side.panels] == ["left0", "left1", "left2"]
    assert len(side.joints) == 24 + 6


def test_an_enclosure_refuses_what_it_cannot_frame() -> None:
    size = (1.1, 1.0, 1.0)
    with pytest.raises(ValueError, match="front opening .* does not fit its face"):
        bt.parts.frame_unit_plan("enclosure", size, 0.03, openings={"front": ((-0.53, 0.2), (None, 0.45))})
    with pytest.raises(ValueError, match="needs an opening on that face"):
        bt.parts.frame_unit_plan("enclosure", size, 0.03, door="back")
    with pytest.raises(ValueError, match="side face, not the top"):
        bt.parts.frame_unit_plan("enclosure", size, 0.03, openings={"top": ((-0.2, 0.2), (-0.2, 0.2))}, door="top")
    with pytest.raises(ValueError, match="a face is one of"):
        bt.parts.frame_unit_plan("enclosure", size, 0.03, panels=("bottom",))
    with pytest.raises(ValueError, match="flush with its bottom"):
        bt.parts.frame_unit_plan("enclosure", size, 0.03, lower_rails=None)
    with pytest.raises(ValueError, match="belong to template='enclosure'"):
        bt.parts.frame_unit_plan("table", size, 0.03, panels=("back",))


def test_an_enclosure_counts_its_panels_and_its_door_after_the_frame(profiles: Path, tmp_path: Path) -> None:
    scene = scene_()
    built = bt.parts.frame_unit(
        scene, "guard", (1.1, 1.0, 1.0), (0.0, 0.0, 0.76), catalog=profiles, template="enclosure",
        finish="black", openings={"front": ((None, None), (None, 0.45))}, door="front",
    )
    by = rows(scene)
    assert by["guard"]["model"] == "enclosure 1100x1000x1000 (30x30)"
    cuts = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("guard/profiles/")}
    assert cuts == {"HFSB6-3030-1100": 2, "HFSB6-3030-1040": 3, "HFSB6-3030-970": 4, "HFSB6-3030-940": 4}
    # Two more joints for the mid-rail, and no feet: a guard stands on its base.
    hardware = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("guard/hardware/")}
    assert hardware == {"HBLFS6": 26, "CBM6-12": 52, "HNTT6-6": 52, "HFC6-3030-B": 4}
    # The sheets after the frame: one line per size, then the door.
    sheets = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("guard/panels/")}
    assert sheets == {"PC panel 1052x502 t5": 1, "PC panel 1052x952 t5": 2, "PC panel 952x952 t5": 2}
    assert list(by)[-1] == "guard/door" and by["guard/door"]["category"] == "structure.door"
    assert by["guard/door"]["model"] == "PC door 1070x450 t5"
    # Every sheet collides and is drawn see-through; the leaf hangs closed.
    clad = [n for n in built.obstacles if "/panels/" in n or n == "guard/door"]
    assert len(clad) == 6
    assert all(scene.obstacle_enabled(n) and scene.obstacle_opacity(n) == pytest.approx(0.16) for n in clad)
    assert "guard/door" in built.frames
    lo, hi = scene.obstacle_bounds("guard/door")
    assert lo == pytest.approx([-0.535, -0.515, 0.775]) and hi == pytest.approx([0.535, -0.51, 1.225])
    project = tmp_path / "guard.botrail"
    scene.save_project(project)
    assert len(bt.Scene.load_project(project).bom().rows) == len(scene.bom().rows)
    # Without a catalog the frame is one line; the sheets are still counted.
    hand = scene_()
    bt.parts.frame_unit(hand, "box", (0.8, 0.6, 0.7), section=0.03, template="enclosure",
                        panels=("back", "top"), panel=0.003, panel_material="aluminium composite")
    by = rows(hand)
    assert by["box"]["model"] == "enclosure 800x600x700"
    sheets = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("box/panels/")}
    assert sheets == {"aluminium composite panel 752x652 t3": 1, "aluminium composite panel 752x552 t3": 1}
    assert hand.obstacle_opacity("box/panels/aluminium_composite-752x652/back") is None


def test_a_pack_that_ships_its_own_profile_is_drawn_with_it(profiles: Path, tmp_path: Path) -> None:
    """The look is the product's data: a pack may ship the maker's cross-section
    (`visual`, authored at real section and one metre long, `visual_scale:
    length`), and the members are drawn with it — only the length scaled, the
    section as authored. Packs without one keep the library's generic T-slot."""
    import shutil

    own = profiles.parent / "hfs6-own"
    shutil.copytree(profiles, own)
    (own / "visual").mkdir()
    shutil.copy(bt.parts.shape_path("tslot"), own / "visual" / "hfs6-3030.usda")
    text = (own / "manifest.yaml").read_text()
    text = text.replace(
        "      dimensions_mm: {w: 30, d: 30, slot: 8}\n",
        "      dimensions_mm: {w: 30, d: 30, slot: 8}\n"
        "      visual: visual/hfs6-3030.usda#/Shapes/tslot\n"
        "      visual_scale: length\n",
        1,
    )
    (own / "manifest.yaml").write_text(text)
    scene = scene_()
    bt.parts.frame_unit(scene, "stand", (1.2, 0.8, 0.75), catalog=own, feet=False)
    by = {o["name"]: o for o in json.loads(scene._project_json())["obstacles"]}
    rail = by["stand/profiles/3030/l1200/rail_top_x0"]["visual_asset"]
    assert rail["url"].endswith("visual/hfs6-3030.usda") and rail["prim_path"] == "/Shapes/tslot"
    assert rail["color_override"] is True
    # The section is authored at size (scale 1); the length alone is stretched, along x here.
    assert rail["transform"][:3] == pytest.approx([0.0, 1.0, 0.0])
    assert rail["transform"][4:7] == pytest.approx([0.0, 0.0, 1.0])
    assert rail["transform"][8:11] == pytest.approx([1.2, 0.0, 0.0])
    leg = by["stand/profiles/3030/l720/leg0"]["visual_asset"]
    assert leg["transform"][:3] == pytest.approx([1.0, 0.0, 0.0]) and leg["transform"][8:11] == pytest.approx([0.0, 0.0, 0.72])
    # ...and the generic library shape scales the section as well.
    generic = scene_()
    bt.parts.frame_unit(generic, "stand", (1.2, 0.8, 0.75), catalog=profiles, feet=False)
    asset = {o["name"]: o for o in json.loads(generic._project_json())["obstacles"]}["stand/profiles/3030/l1200/rail_top_x0"]["visual_asset"]
    assert asset["url"].endswith("_shapes/tslot.usda") and asset["transform"][:3] == pytest.approx([0.0, 0.03, 0.0])


def test_rectangular_rails_stand_on_edge_and_the_legs_are_cut_for_them(profiles: Path) -> None:
    """A 30 x 60 rail on a 30 mm leg: the rails stand on edge (60 tall), the
    legs lose a rail's height, the depth rails a rail's width each end, and
    the cut list says which profile every length is cut from."""
    plan = bt.parts.frame_unit_plan("table", (0.62, 0.48, 0.57), 0.03, rails=(0.03, 0.06), rails_role="profile_3060", role="profile_3030")
    assert plan.lengths() == {0.62: 2, 0.56: 2, 0.51: 4, 0.42: 4}
    by_tag = {m.tag: m for m in plan.members}
    assert by_tag["rail_top_x0"].size((0.03, 0.06)) == pytest.approx([0.62, 0.03, 0.06])
    assert by_tag["leg0"].role == "profile_3030" and by_tag["rail_low_y1"].role == "profile_3060"
    scene = scene_()
    bt.parts.frame_unit(scene, "stand", (0.62, 0.48, 0.57), catalog=profiles, rails="3060", feet=False)
    by = rows(scene)
    assert by["stand"]["model"] == "table 620x480x570 (30x30 + 30x60)"
    cuts = {row["model"]: row["qty"] for name, row in by.items() if name.startswith("stand/profiles/")}
    assert cuts == {"HFS6-3060-620": 2, "HFS6-3060-560": 2, "HFS6-3060-420": 4, "HFS6-3030-510": 4}
    assert by["stand/profiles/3060/l620"]["attributes"]["mass_kg"] == pytest.approx(0.992)
    lo, hi = scene.obstacle_bounds("stand/profiles/3060/l620/rail_top_x0")
    assert (round(lo[1], 3), round(hi[1], 3), round(lo[2], 3), round(hi[2], 3)) == (-0.24, -0.21, 0.51, 0.57)
    lo, hi = scene.obstacle_bounds("stand/profiles/3060/l420/rail_top_y0")
    assert (round(lo[0], 3), round(hi[0], 3), round(lo[1], 3), round(hi[1], 3)) == (-0.31, -0.28, -0.21, 0.21)
    # Drawn as the library's 1 : 2 T-slot: x the short side, y the long one, z the cut.
    asset = {o["name"]: o for o in json.loads(scene._project_json())["obstacles"]}
    rail = asset["stand/profiles/3060/l620/rail_top_x0"]["visual_asset"]
    assert rail["prim_path"] == "/Shapes/tslot_2"
    assert rail["transform"][:3] == pytest.approx([0.0, 0.03, 0.0]) and rail["transform"][4:7] == pytest.approx([0.0, 0.0, 0.06])
    assert rail["transform"][8:11] == pytest.approx([0.62, 0.0, 0.0])
    side = asset["stand/profiles/3060/l420/rail_top_y0"]["visual_asset"]["transform"]
    assert side[:3] == pytest.approx([0.03, 0.0, 0.0]) and side[4:7] == pytest.approx([0.0, 0.0, 0.06])
    assert side[8:11] == pytest.approx([0.0, -0.42, 0.0])  # turned so the frame stays right-handed
    # Rectangular legs turn their wide side along the width.
    legged = scene_()
    bt.parts.frame_unit(legged, "stand", (0.62, 0.48, 0.57), catalog=profiles, legs="3060", feet=False)
    lo, hi = legged.obstacle_bounds("stand/profiles/3060/l540/leg0")
    assert (round(hi[0] - lo[0], 3), round(hi[1] - lo[1], 3)) == (0.06, 0.03)
    cuts = {row["model"]: row["qty"] for name, row in rows(legged).items() if name.startswith("stand/profiles/")}
    assert cuts == {"HFS6-3030-620": 2, "HFS6-3030-500": 2, "HFS6-3030-420": 4, "HFS6-3060-540": 4}
    with pytest.raises(ValueError, match="legs= and rails= name a pack's profiles"):
        bt.parts.frame_unit(scene_(), "hand", (1.0, 0.6, 0.7), section=0.04, rails="3060")
    with pytest.raises(ValueError, match="wide must be an axis across the member"):
        bt.parts.FrameUnit(scene_(), "rig", catalog=profiles).member("beam", (0.0, 0.0, 0.7), (1.0, 0.0, 0.7), wide=0)


def test_caps_follow_the_section_where_the_pack_sells_them_that_way(profiles: Path) -> None:
    """A pack may sell a cap per section (`cap_3030`, `cap_3060`): each cap
    is the article of the member it sits on, on its own BOM line."""
    import shutil

    per_section = profiles.parent / "hfs6-caps"
    shutil.copytree(profiles, per_section)
    text = (per_section / "manifest.yaml").read_text()
    text = text.replace(
        "    - role: cap\n      category: structure.frame.hardware\n      part_number: HFC6-3030-B\n      mass: {base_kg: 0.002}\n",
        "    - role: cap_3030\n      category: structure.frame.hardware\n      part_number: HFC6-3030-B\n      mass: {base_kg: 0.002}\n"
        "    - role: cap_3060\n      category: structure.frame.hardware\n      part_number: HFC6-3060-B\n"
        "      dimensions_mm: {thickness: 4}\n      mass: {base_kg: 0.004}\n",
        1,
    )
    (per_section / "manifest.yaml").write_text(text)
    scene = scene_()
    bt.parts.frame_unit(scene, "stand", (0.62, 0.48, 0.57), catalog=per_section, rails="3060", feet=False)
    by = rows(scene)
    assert by["stand/hardware/caps/3060"]["model"] == "HFC6-3060-B" and by["stand/hardware/caps/3060"]["qty"] == 4
    assert not any(name.startswith("stand/hardware/caps/3030") for name in by)
    # The cap is a plate the section's size, the pack's thickness, just past the cut end.
    lo, hi = scene.obstacle_bounds("stand/hardware/caps/3060/0")
    assert lo == pytest.approx([-0.314, -0.24, 0.51]) and hi == pytest.approx([-0.31, -0.21, 0.57])
    unit = bt.parts.FrameUnit(scene_(), "rig", catalog=per_section)
    post = unit.member("post", (0.0, 0.0, 0.0), (0.0, 0.0, 0.5))
    unit.cap(post, "to")
    unit.build()
    by = rows(unit.scene)
    assert by["rig/hardware/caps/3030"]["model"] == "HFC6-3030-B" and by["rig/hardware/caps/3030"]["qty"] == 1


def test_a_pack_that_ships_its_bracket_and_caps_is_drawn_with_them(profiles: Path) -> None:
    """The bracket's picture is authored with its fold corner at the origin,
    the flanges along +x and +y, the width on z; a cap's as a plate in its
    section's frame with the outer face toward +z. The generator turns
    them onto the joint and the cut end."""
    import shutil

    own = profiles.parent / "hfs6-hardware"
    shutil.copytree(profiles, own)
    (own / "visual").mkdir()
    shutil.copy(bt.parts.shape_path("bracket"), own / "visual" / "hblfs6.usda")
    shutil.copy(bt.parts.shape_path("panel"), own / "visual" / "hfc6.usda")
    text = (own / "manifest.yaml").read_text()
    text = text.replace(
        "      part_number: HBLFS6\n",
        "      part_number: HBLFS6\n      dimensions_mm: {leg: 28, width: 20, thickness: 4.5}\n"
        "      visual: visual/hblfs6.usda#/Shapes/bracket\n",
        1,
    ).replace(
        "      part_number: HFC6-3030-B\n",
        "      part_number: HFC6-3030-B\n      visual: visual/hfc6.usda#/Shapes/panel\n",
        1,
    )
    (own / "manifest.yaml").write_text(text)
    scene = scene_()
    unit = bt.parts.FrameUnit(scene, "rig", catalog=own)
    leg = unit.member("leg", (0.0, 0.0, 0.0), (0.0, 0.0, 0.72))
    beam = unit.member("beam", (0.0, 0.0, 0.72), (1.14, 0.0, 0.72))
    unit.joint(leg, beam)
    unit.cap(beam, "to")
    unit.build()
    by = {o["name"]: o for o in json.loads(scene._project_json())["obstacles"]}
    # The joint's corner is under the beam on the leg's +x face; the bracket's
    # resident is its 28 x 28 x 20 box there, and the picture is bound with
    # its x turned down the leg, its y along the beam and its corner at the
    # box's corner.
    lo, hi = scene.obstacle_bounds("rig/hardware/brackets/0")
    assert lo == pytest.approx([0.015, -0.01, 0.677]) and hi == pytest.approx([0.043, 0.01, 0.705])
    bracket = by["rig/hardware/brackets/0"]["visual_asset"]
    assert bracket["url"].endswith("visual/hblfs6.usda") and bracket["prim_path"] == "/Shapes/bracket"
    t = bracket["transform"]
    assert t[:3] == pytest.approx([0.0, 0.0, -1.0]) and t[4:7] == pytest.approx([1.0, 0.0, 0.0])
    assert t[8:11] == pytest.approx([0.0, -1.0, 0.0]) and t[12:15] == pytest.approx([-0.014, 0.0, 0.014])
    # The cap on the beam's far end: +z outward along +x, x and y across the section.
    cap = by["rig/hardware/caps/0"]["visual_asset"]
    assert cap["url"].endswith("visual/hfc6.usda") and not cap.get("color_override")
    t = cap["transform"]
    assert t[:3] == pytest.approx([0.0, 1.0, 0.0]) and t[4:7] == pytest.approx([0.0, 0.0, 1.0])
    assert t[8:11] == pytest.approx([1.0, 0.0, 0.0]) and t[12:15] == pytest.approx([0.0, 0.0, 0.0])
    lo, hi = scene.obstacle_bounds("rig/hardware/caps/0")
    assert lo == pytest.approx([1.14, -0.015, 0.705]) and hi == pytest.approx([1.143, 0.015, 0.735])

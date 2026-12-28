"""Reads a STEP file with OCCT for botrail's CAD import — as a process of its own.

`botrail.cad` runs this file; nothing imports it, and it imports nothing of
botrail. The kernel's failures are crashes rather than exceptions, a big
assembly takes minutes and gigabytes, and the kernel is an optional
dependency (`pip install botrail[cad]`: `cadquery-ocp-novtk` and `numpy`) — so the
read happens out here, once per file, and leaves plain files behind:

    python _step_reader.py check
    python _step_reader.py read <file.step> <outdir> [--lin M] [--ang RAD] [--codepage CODEC]
    python _step_reader.py pictures <outdir> <unit|part|body>
    python _step_reader.py sample <out.step> [--revision 2]

`read` writes `manifest.json` (the tree, the names, the parts and their
bodies) and `mesh.npz` (every body's triangles, once per part definition, in
metres). `pictures` turns those into the OBJ files of one granularity,
placed, with their colours in an MTL beside them. `sample` writes a small
assembly to try the import with.

Words: a *part* is a leaf of the file's product structure; a *body* is a
solid inside it (what a CAD that keeps many bodies in one component calls
the part); a *unit* is a child of the first assembly that branches.
"""

from __future__ import annotations

import hashlib
import json
import re
import sys
import time
from pathlib import Path

FORMAT = 1
MM = 1e-3      # the kernel works in millimetres; what this script writes is in metres
# Names OCCT gives the shapes it makes up — never a product's own name.
AUTO_NAMES = {"COMPOUND", "COMPSOLID", "SOLID", "SHELL", "FACE", "WIRE", "EDGE", "VERTEX"}
DEFAULT_COLOR = (0.72, 0.75, 0.79)


def _rss_mb() -> float:
    """The most memory this process has held, in megabytes — 0 where the platform does not say."""
    try:
        import resource
    except ImportError:      # Windows
        return 0.0
    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return round(peak / (1024.0 * 1024.0 if sys.platform == "darwin" else 1024.0), 1)      # bytes on macOS, kilobytes on Linux


def _arg(flag: str, default):
    if flag in sys.argv:
        return type(default)(sys.argv[sys.argv.index(flag) + 1]) if default is not None else sys.argv[sys.argv.index(flag) + 1]
    return default


def _recode(text: str, codec: str | None) -> str:
    """A name read with the kernel passing bytes through one to one (ISO
    8859-1), decoded with the code page the file was written in. Characters
    that came from the STEP escapes are already what they are and stay."""
    if codec is None or not any("\x80" <= ch <= "\xff" for ch in text):
        return text
    out: list[str] = []
    run = bytearray()
    for ch in text:
        if ord(ch) <= 0xFF:
            run.append(ord(ch))      # ASCII too: a Shift-JIS trail byte can be one
            continue
        if run:
            out.append(bytes(run).decode(codec, "replace"))
            run.clear()
        out.append(ch)
    if run:
        out.append(bytes(run).decode(codec, "replace"))
    return "".join(out)


def _text_facts(path: Path) -> dict:
    """What the file says about itself before the kernel opens it."""
    data = path.read_bytes()
    head = data[:20000]
    facts: dict = {"bytes": len(data), "sha256": hashlib.sha256(data).hexdigest()}
    m = re.search(rb"FILE_SCHEMA\s*\(\s*\(\s*'([^']*)'", head)
    facts["schema"] = m.group(1).decode("latin-1").split("{")[0].strip() if m else None
    m = re.search(rb"FILE_NAME\s*\((.*?)\)\s*;", head, re.S)
    fields = [f.decode("latin-1") for f in re.findall(rb"'((?:[^']|'')*)'", m.group(1))] if m else []
    facts["time_stamp"] = fields[1] if len(fields) > 1 else None
    facts["preprocessor"] = fields[-3] if len(fields) >= 3 else None      # author and organisation are not read
    facts["originating_system"] = fields[-2] if len(fields) >= 2 else None
    # Do the bodies carry names at all? Looking one up costs a scan of the transfer record each.
    facts["bodies_named"] = any(
        m.group(1).strip() for m in re.finditer(rb"=\s*(?:MANIFOLD_SOLID_BREP|BREP_WITH_VOIDS|SHELL_BASED_SURFACE_MODEL)\s*\(\s*'((?:[^']|'')*)'", data)
    )
    high = re.search(rb"[\x80-\xff]", data) is not None
    facts["raw_bytes"] = high
    if high:
        try:
            data.decode("utf-8")
            facts["raw_bytes_utf8"] = True
        except UnicodeDecodeError:
            facts["raw_bytes_utf8"] = False
    return facts


# ------------------------------------------------------------------------------------- read


def read(path: Path, outdir: Path, lin: float, ang: float, codepage: str | None) -> None:
    import numpy as np
    from OCP.BRep import BRep_Builder, BRep_Tool
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepLib import BRepLib_ToolTriangulatedShape
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.gp import gp_Pnt, gp_Trsf
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.Interface import Interface_Static
    from OCP.Quantity import Quantity_ColorRGBA
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label, TDF_LabelSequence, TDF_Tool
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS, TopoDS_Compound
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_ColorTool, XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

    seconds: dict[str, float] = {}
    notes: list[str] = []
    t = time.perf_counter()
    facts = _text_facts(path)
    seconds["text"] = round(time.perf_counter() - t, 2)
    if facts["raw_bytes"] and not facts.get("raw_bytes_utf8") and codepage is None:
        notes.append(
            "names in this file hold bytes above ASCII that are not UTF-8 and not written with the STEP escapes — "
            "they come out garbled; say which code page the exporting CAD used (codepage=\"cp932\" for Japanese, \"gbk\", \"cp1252\" …)"
        )

    t = time.perf_counter()
    reader = STEPCAFControl_Reader()
    # The kernel's own unit, whatever the file is written in: nothing is rescaled on the way in.
    if not Interface_Static.SetCVal_s("xstep.cascade.unit", "MM"):
        raise SystemExit("could not set the kernel's unit to millimetres")
    # With a code page named, the kernel passes bytes through one to one and the names are decoded here:
    # its own Shift-JIS conversion cuts a name at the first full-width symbol.
    Interface_Static.SetCVal_s("read.step.codepage", "iso8859-1" if codepage else "UTF8")
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if reader.ReadFile(str(path)) != IFSelect_RetDone:
        print(f"the kernel could not read {path.name} as a STEP file", file=sys.stderr)
        raise SystemExit(4)
    seconds["read_file"] = round(time.perf_counter() - t, 2)
    t = time.perf_counter()
    document = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    if not reader.Transfer(document):
        print(f"the kernel could not transfer the contents of {path.name}", file=sys.stderr)
        raise SystemExit(4)
    seconds["transfer"] = round(time.perf_counter() - t, 2)

    t = time.perf_counter()
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(document.Main())
    transfer = reader.Reader().WS().TransferReader()
    name_id = TDataStd_Name.GetID_s()

    def name_of(label: TDF_Label) -> str | None:
        # Asking a label for an attribute it does not have kills the process in this binding: look first.
        if not label.IsAttribute(name_id):
            return None
        attr = TDataStd_Name()
        if not label.FindAttribute(name_id, attr):
            return None
        text = _recode(str(TCollection_AsciiString(attr.Get()).ToCString()), codepage).strip()
        return text or None

    def entry(label: TDF_Label) -> str:
        text = TCollection_AsciiString()
        TDF_Tool.Entry_s(label, text)
        return str(text.ToCString())

    def rgb(color: Quantity_ColorRGBA) -> tuple[float, float, float]:
        c = color.GetRGB()
        return (round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4))

    def label_color(label: TDF_Label):
        color = Quantity_ColorRGBA()
        for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
            if XCAFDoc_ColorTool.GetColor_s(label, kind, color):
                return rgb(color)
        return None

    def shape_color(shape):
        color = Quantity_ColorRGBA()
        for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen):
            if color_tool.GetColor(shape, kind, color):
                return rgb(color)
        return None

    def matrix(location: TopLoc_Location):
        """A placement as a 3 x 4 matrix, in the kernel's millimetres."""
        trsf = location.Transformation()
        return np.array([[trsf.Value(r, c) for c in (1, 2, 3, 4)] for r in (1, 2, 3)], dtype=np.float64)

    def metres(m):
        m = m.copy()
        m[:, 3] *= MM
        return m

    def body_name(shape) -> str | None:
        """The name of the file entity a body was made from, by the reader's own transfer record."""
        if not facts["bodies_named"]:
            return None
        for mode in (1, -1):
            try:
                ent = transfer.EntityFromShapeResult(shape, mode)
            except Exception:  # noqa: BLE001 - raises when nothing was recorded under that mode
                continue
            if ent is not None and hasattr(ent, "Name") and ent.Name() is not None:
                text = _recode(str(ent.Name().ToCString()), codepage).strip()
                return text or None
        return None

    def made_up(label: TDF_Label) -> bool:
        """An occurrence the kernel made up to hold a product's shape: no name of its own, pointing at
        something named after its shape type. Its geometry belongs to the product above it."""
        referred = TDF_Label()
        if not XCAFDoc_ShapeTool.GetReferredShape_s(label, referred) or XCAFDoc_ShapeTool.IsAssembly_s(referred):
            return False
        own = name_of(label)
        return (own is None or own.startswith("=>")) and (name_of(referred) or "") in AUTO_NAMES

    # --- the tree -----------------------------------------------------------------------------
    nodes: list[dict] = []
    definitions: dict[str, dict] = {}
    empty: list[str] = []

    def define(key: str, name: str | None, pieces: list) -> dict | None:
        """`pieces` are (unlocated shape, 3x4 placement inside the part or None, label) triples."""
        if key in definitions:
            return definitions[key]
        if all(shape.IsNull() for shape, _, _ in pieces):
            return None
        definitions[key] = {"k": len(definitions), "name": name, "pieces": [p for p in pieces if not p[0].IsNull()]}
        return definitions[key]

    def walk(label: TDF_Label, parent_location: TopLoc_Location, parent: int | None, inherited) -> None:
        world = parent_location.Multiplied(XCAFDoc_ShapeTool.GetLocation_s(label))
        referred = TDF_Label()
        target = referred if XCAFDoc_ShapeTool.GetReferredShape_s(label, referred) else label
        own, defined = name_of(label), name_of(target)
        usable = own is not None and not own.startswith("=>") and not re.fullmatch(r"NAUO\d+", own)
        # The product's name names the part; the occurrence's is kept beside it.
        name = defined or (own if usable else None) or "unnamed"
        if name in AUTO_NAMES and not usable and parent is not None:
            name = nodes[parent]["name"]      # a made-up level beside real children: the product's own shape
        node = {"id": len(nodes), "parent": parent, "name": name,
                "occurrence": own if usable else None, "matrix": [round(float(v), 9) for v in metres(matrix(world)).ravel()]}
        nodes.append(node)
        color = label_color(label) or label_color(target) or inherited
        node["color"] = color
        components = TDF_LabelSequence()
        if XCAFDoc_ShapeTool.IsAssembly_s(target):
            XCAFDoc_ShapeTool.GetComponents_s(target, components)
        children = [components.Value(i) for i in range(1, components.Length() + 1)]
        if children and all(made_up(child) for child in children):
            pieces = []
            for child in children:
                inner = TDF_Label()
                XCAFDoc_ShapeTool.GetReferredShape_s(child, inner)
                pieces.append((XCAFDoc_ShapeTool.GetShape_s(inner), matrix(XCAFDoc_ShapeTool.GetLocation_s(child)), inner))
            definition = define(entry(target), defined, pieces)
        elif children:
            node["kind"] = "assembly"
            for child in children:
                walk(child, world, node["id"], color)
            return
        else:
            definition = define(entry(target), defined, [(XCAFDoc_ShapeTool.GetShape_s(target), None, target)])
        if definition is None:
            node["kind"] = "empty"
            empty.append(node["name"])
            return
        node["kind"] = "part"
        node["definition"] = definition["k"]

    free = TDF_LabelSequence()
    shape_tool.GetFreeShapes(free)
    for i in range(1, free.Length() + 1):
        walk(free.Value(i), TopLoc_Location(), None, None)
    seconds["tree"] = round(time.perf_counter() - t, 2)

    # --- every body of every definition, once -------------------------------------------------
    palette: dict[tuple[float, float, float], int] = {}
    v_blocks: list = []
    n_blocks: list = []
    f_blocks: list = []
    c_blocks: list = []
    v_total = f_total = 0
    seconds["mesh"] = seconds["extract"] = seconds["names"] = 0.0
    lost = {"faces": 0, "area_mm2": 0.0, "slivers": 0, "recovered": 0}
    to_metres = gp_Trsf()
    to_metres.SetScale(gp_Pnt(0.0, 0.0, 0.0), MM)

    def again(face):
        """A face the mesher gave up on, built again and meshed alone — or None. Seen on a Fusion export:
        the full-turn cones of its countersinks get no triangles as the translator leaves them, and all of
        them do once the face has been through a scaling copy (here: into metres), which rebuilds its
        curves. Splitting the closed face brings most of them back; the kernel's own fixes bring none."""
        try:
            bare = face.Located(TopLoc_Location())      # where it sits is applied afterwards, as for every other face
            copy = TopoDS.Face_s(BRepBuilderAPI_Transform(bare, to_metres, True).Shape())
            BRepMesh_IncrementalMesh(copy, lin, False, ang, False)
        except Exception:  # noqa: BLE001 - whatever the kernel throws, the face stays lost
            return None
        found = BRep_Tool.Triangulation_s(copy, TopLoc_Location())
        return copy if found is not None and found.NbTriangles() else None

    def color_index(color) -> int:
        if color is None:
            return -1
        return palette.setdefault(color, len(palette))

    def triangles(shape, placement, fallback):
        """One body's faces as arrays in the part's frame, in metres: vertices, normals, triangles, colour per triangle."""
        vs, ns, fs, cs = [], [], [], []
        offset = faces = 0
        explorer = TopExp_Explorer(shape, TopAbs_FACE)
        while explorer.More():
            face = original = TopoDS.Face_s(explorer.Current())
            faces += 1
            location = TopLoc_Location()
            tri = BRep_Tool.Triangulation_s(face, location)
            explorer.Next()
            scale = 1.0
            if tri is None or tri.NbTriangles() == 0:
                # Most faces the mesher gives up on are slivers thinner than the tolerance, and nothing to see.
                # One with an area is a hole in the picture: it is tried again, and said if it stays one.
                try:
                    props = GProp_GProps()
                    BRepGProp.SurfaceProperties_s(face, props)
                    area = abs(props.Mass())
                except Exception:  # noqa: BLE001 - a face too broken to measure is too broken to miss
                    area = 0.0
                if area <= 1.0:
                    lost["slivers"] += 1
                    continue
                face = again(face)
                if face is None:
                    lost["faces"] += 1
                    lost["area_mm2"] += area
                    continue
                lost["recovered"] += 1
                scale = MM
                tri = BRep_Tool.Triangulation_s(face, TopLoc_Location())
            BRepLib_ToolTriangulatedShape.ComputeNormals_s(face, tri)
            count = tri.NbNodes()
            points = np.empty((count, 3))
            normals = np.empty((count, 3))
            for k in range(1, count + 1):
                p = tri.Node(k)
                points[k - 1] = (p.X(), p.Y(), p.Z())
                d = tri.Normal(k)
                normals[k - 1] = (d.X(), d.Y(), d.Z())
            index = np.array([tri.Triangle(k).Get() for k in range(1, tri.NbTriangles() + 1)], dtype=np.int64) - 1
            m = matrix(location)
            points = (points / scale) @ m[:, :3].T + m[:, 3]      # millimetres, in the piece's frame
            if placement is not None:
                m = np.hstack([placement[:, :3] @ m[:, :3], np.zeros((3, 1))])
                points = points @ placement[:, :3].T + placement[:, 3]
            points *= MM
            normals = normals @ m[:, :3].T
            flipped = (face.Orientation() == TopAbs_REVERSED) != (np.linalg.det(m[:, :3]) < 0)
            if face.Orientation() == TopAbs_REVERSED:
                normals = -normals
            if flipped:
                index = index[:, ::-1]
            vs.append(points)
            ns.append(normals)
            fs.append(index + offset)
            cs.append(np.full(len(index), color_index(shape_color(original) or fallback), dtype=np.int16))
            offset += count
        if not vs:
            return None, faces
        return (np.vstack(vs), np.vstack(ns), np.vstack(fs), np.concatenate(cs)), faces

    for definition in definitions.values():
        bodies: list[dict] = []
        for shape, placement, label in definition["pieces"]:
            t = time.perf_counter()
            BRepMesh_IncrementalMesh(shape, lin / MM, False, ang, True)
            seconds["mesh"] += time.perf_counter() - t
            piece_color = label_color(label)
            found: list[tuple] = []
            explorer = TopExp_Explorer(shape, TopAbs_SOLID)
            while explorer.More():
                found.append((explorer.Current(), False))
                explorer.Next()
            # Faces that belong to no solid — a part handed over as surfaces — are one body.
            builder, rest, loose = BRep_Builder(), TopoDS_Compound(), 0
            builder.MakeCompound(rest)
            explorer = TopExp_Explorer(shape, TopAbs_FACE, TopAbs_SOLID)
            while explorer.More():
                builder.Add(rest, explorer.Current())
                loose += 1
                explorer.Next()
            if loose:
                found.append((rest, True))
            for body, surfaces in found:
                t = time.perf_counter()
                name = None if surfaces else body_name(body)
                seconds["names"] += time.perf_counter() - t
                t = time.perf_counter()
                arrays, faces = triangles(body, placement, (None if surfaces else shape_color(body)) or piece_color)
                seconds["extract"] += time.perf_counter() - t
                if arrays is None:
                    continue
                v, n, f, c = arrays
                lo, hi = v.min(axis=0), v.max(axis=0)
                used = c[c >= 0]
                bodies.append({
                    "name": name, "surfaces": surfaces, "faces": faces, "triangles": int(len(f)),
                    "box": [round(float(x), 6) for x in (*lo, *hi)],
                    "color": int(np.bincount(used).argmax()) if len(used) else -1,
                    "v": [v_total, int(len(v))], "f": [f_total, int(len(f))],
                })
                v_blocks.append(v.astype(np.float32))
                n_blocks.append(n.astype(np.float32))
                f_blocks.append(f.astype(np.int32))
                c_blocks.append(c)
                v_total += len(v)
                f_total += len(f)
        definition["bodies"] = bodies
        del definition["pieces"]
    # A definition whose faces all failed to mesh is a part without a picture: treat it as empty.
    kept = {d["k"] for d in definitions.values() if d["bodies"]}
    for node in nodes:
        if node.get("kind") == "part" and node["definition"] not in kept:
            node["kind"] = "empty"
            empty.append(node["name"])
            del node["definition"]
    for key in ("mesh", "extract", "names"):
        seconds[key] = round(seconds[key], 2)
    lost["area_mm2"] = round(lost["area_mm2"], 1)
    if lost["faces"]:
        notes.append(f"{lost['faces']} face(s), {lost['area_mm2'] / 100.0:.1f} cm2 in all, got no triangles from the kernel and are missing from the picture")

    # --- units: the children of the first assembly that branches --------------------------------
    kids: dict[int | None, list[int]] = {}
    for node in nodes:
        kids.setdefault(node["parent"], []).append(node["id"])
    holds: dict[int, bool] = {}

    def has_parts(i: int) -> bool:
        if i not in holds:
            holds[i] = nodes[i].get("kind") == "part" or any(has_parts(k) for k in kids.get(i, []))
        return holds[i]

    sys.setrecursionlimit(max(10000, len(nodes) + 100))
    level = [i for i in kids.get(None, []) if has_parts(i)]
    split = None
    while len(level) == 1 and nodes[level[0]].get("kind") == "assembly":
        split = level[0]
        level = [i for i in kids.get(split, []) if has_parts(i)]
    units = set(level)

    def unit_of(i: int) -> int:
        while i not in units:
            i = nodes[i]["parent"]
        return i

    if not units:
        print(f"{path.name} holds no shape that could be meshed", file=sys.stderr)
        raise SystemExit(4)
    # The extent of everything, from the vertices where they stand: a box of the bodies' boxes would
    # overshoot wherever a part is turned, and a machine stood on the floor by it would float.
    v_all = np.vstack(v_blocks)
    lo = np.full(3, np.inf)
    hi = np.full(3, -np.inf)
    by_k = {d["k"]: d for d in definitions.values()}
    for node in nodes:
        if node.get("kind") != "part":
            continue
        node["unit"] = unit_of(node["id"])
        m = np.array(node["matrix"]).reshape(3, 4)
        for body in by_k[node["definition"]]["bodies"]:
            start, count = body["v"]
            placed = v_all[start:start + count] @ m[:, :3].T + m[:, 3]
            lo, hi = np.minimum(lo, placed.min(axis=0)), np.maximum(hi, placed.max(axis=0))

    t = time.perf_counter()
    outdir.mkdir(parents=True, exist_ok=True)
    order = sorted(palette, key=palette.get)
    np.savez(outdir / "mesh.npz", v=v_all, n=np.vstack(n_blocks), f=np.vstack(f_blocks), c=np.concatenate(c_blocks),
             palette=np.array(order, dtype=np.float32).reshape(-1, 3))
    seconds["write"] = round(time.perf_counter() - t, 2)
    manifest = {
        "format": FORMAT,
        "source": {"name": path.name, "bytes": facts["bytes"], "sha256": facts["sha256"]},
        "header": {k: facts[k] for k in ("schema", "originating_system", "preprocessor", "time_stamp")},
        "reader": {"linear_deflection": lin, "angular_deflection": ang, "codepage": codepage, "seconds": seconds, "peak_rss_mb": _rss_mb()},
        "split": split,
        "units": sorted(units),
        "box": [round(float(x), 6) for x in (*lo, *hi)],
        "unmeshed": lost,
        "counts": {
            "assemblies": sum(1 for n in nodes if n.get("kind") == "assembly"),
            "parts": sum(1 for n in nodes if n.get("kind") == "part"),
            "empty": len(empty),
            "definitions": len(kept),
            "bodies": sum(len(by_k[n["definition"]]["bodies"]) for n in nodes if n.get("kind") == "part"),
            "triangles": sum(b["triangles"] for n in nodes if n.get("kind") == "part" for b in by_k[n["definition"]]["bodies"]),
        },
        "nodes": nodes,
        "definitions": sorted((d for d in definitions.values() if d["k"] in kept), key=lambda d: d["k"]),
        "empty": empty,
        "notes": notes,
    }
    (outdir / "manifest.json").write_text(json.dumps(manifest, ensure_ascii=False))


# --------------------------------------------------------------------------------- pictures


def pictures(outdir: Path, level: str) -> None:
    """The OBJ files of one granularity, placed in the file's own frame, with one MTL of the colours."""
    import numpy as np

    manifest = json.loads((outdir / "manifest.json").read_text())
    mesh = np.load(outdir / "mesh.npz")
    v_all, n_all, f_all, c_all, palette = mesh["v"], mesh["n"], mesh["f"], mesh["c"], mesh["palette"]
    nodes = manifest["nodes"]
    definitions = {d["k"]: d for d in manifest["definitions"]}
    target = outdir / "pictures" / level
    target.mkdir(parents=True, exist_ok=True)

    # What goes into each file: (part node, body index) pairs.
    groups: dict[str, list[tuple[dict, int]]] = {}
    for node in nodes:
        if node.get("kind") != "part":
            continue
        for j in range(len(definitions[node["definition"]]["bodies"])):
            name = {"unit": f"u{node['unit']}", "part": f"p{node['id']}", "body": f"p{node['id']}_b{j}"}[level]
            groups.setdefault(name, []).append((node, j))

    colors: dict[tuple, int] = {}

    def material(index: int, node: dict) -> int:
        color = tuple(float(x) for x in palette[index]) if index >= 0 else tuple(node.get("color") or DEFAULT_COLOR)
        return colors.setdefault(tuple(round(x, 4) for x in color), len(colors))

    index: list[dict] = []
    for name, members in groups.items():
        vs, ns, fs, ms = [], [], [], []
        offset = 0
        for node, j in members:
            body = definitions[node["definition"]]["bodies"][j]
            (v0, vn), (f0, fn) = body["v"], body["f"]
            m = np.array(node["matrix"]).reshape(3, 4)
            v = v_all[v0:v0 + vn].astype(np.float64) @ m[:, :3].T + m[:, 3]
            n = n_all[v0:v0 + vn].astype(np.float64) @ m[:, :3].T
            f = f_all[f0:f0 + fn].astype(np.int64)
            if np.linalg.det(m[:, :3]) < 0:      # a mirrored occurrence: the triangles face the other way
                f = f[:, ::-1]
            c = c_all[f0:f0 + fn]
            mats = np.empty(len(c), dtype=np.int64)
            for value in np.unique(c):
                mats[c == value] = material(int(value), node)
            vs.append(v)
            ns.append(n)
            fs.append(f + offset)
            ms.append(mats)
            offset += vn
        v, n, f, mats = np.vstack(vs), np.vstack(ns), np.vstack(fs) + 1, np.concatenate(ms)
        order = np.argsort(mats, kind="stable")
        f, mats = f[order], mats[order]
        with (target / f"{name}.obj").open("w") as out:
            out.write("mtllib colors.mtl\n")
            for start in range(0, len(v), 200000):
                block = v[start:start + 200000]
                out.write(("v %.5f %.5f %.5f\n" * len(block)) % tuple(block.ravel().tolist()))
            for start in range(0, len(n), 200000):
                block = n[start:start + 200000]
                out.write(("vn %.3f %.3f %.3f\n" * len(block)) % tuple(block.ravel().tolist()))
            starts = np.flatnonzero(np.r_[True, mats[1:] != mats[:-1]])
            for a, b in zip(starts, np.r_[starts[1:], len(mats)]):
                out.write(f"usemtl c{int(mats[a])}\n")
                for start in range(a, b, 200000):
                    block = np.repeat(f[start:min(b, start + 200000)], 2, axis=1)
                    out.write(("f %d//%d %d//%d %d//%d\n" * len(block)) % tuple(block.ravel().tolist()))
        lo, hi = v.min(axis=0), v.max(axis=0)
        first, j = members[0]
        index.append({"file": f"{name}.obj", "node": first["unit"] if level == "unit" else first["id"], "body": j if level == "body" else None,
                      "triangles": int(len(f)), "box": [round(float(x), 6) for x in (*lo, *hi)]})
    with (target / "colors.mtl").open("w") as out:
        for color, i in sorted(colors.items(), key=lambda item: item[1]):
            out.write(f"newmtl c{i}\nKd {color[0]:.4f} {color[1]:.4f} {color[2]:.4f}\n")
    (target / "index.json").write_text(json.dumps({"format": FORMAT, "level": level, "pictures": index}))


# ----------------------------------------------------------------------------------- sample


def sample(out: Path, revision: int) -> None:
    """A small machine to try the import with: a base of two rails and a plate, a slide of several
    bodies, a guard. `--revision 2` is the same machine a week later — the slide moved, a body
    resized, a part renamed, a bolt gone and a sensor added."""
    from OCP.BRep import BRep_Builder
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
    from OCP.gp import gp_Pnt, gp_Trsf, gp_Vec
    from OCP.Interface import Interface_Static
    from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
    from OCP.STEPCAFControl import STEPCAFControl_Writer
    from OCP.STEPControl import STEPControl_AsIs
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS_Compound
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool

    document = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
    XCAFApp_Application.GetApplication_s().InitDocument(document)
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(document.Main())
    mm = 1.0      # the file is written in millimetres

    def name(label, text: str) -> None:
        TDataStd_Name.Set_s(label, TCollection_ExtendedString(text, True))

    def box(x, y, z, at=(0.0, 0.0, 0.0)):
        return BRepPrimAPI_MakeBox(gp_Pnt(at[0] * mm, at[1] * mm, at[2] * mm), x * mm, y * mm, z * mm).Shape()

    def at(x, y, z) -> TopLoc_Location:
        trsf = gp_Trsf()
        trsf.SetTranslation(gp_Vec(x * mm, y * mm, z * mm))
        return TopLoc_Location(trsf)

    def part(text: str, shape, color=None, bodies=()):
        label = shapes.AddShape(shape, False)
        name(label, text)
        if color is not None:
            colors.SetColor(label, Quantity_Color(*color, Quantity_TOC_RGB), XCAFDoc_ColorGen)
        for solid, body_name, body_color in bodies:
            sub = shapes.AddSubShape(label, solid)
            name(sub, body_name)
            if body_color is not None:
                colors.SetColor(sub, Quantity_Color(*body_color, Quantity_TOC_RGB), XCAFDoc_ColorGen)
        return label

    def assembly(text: str, members) -> object:
        label = shapes.NewShape()
        name(label, text)
        for member, where in members:
            shapes.AddComponent(label, member, where)
        return label

    later = revision >= 2
    steel, alu, dark, red = (0.35, 0.37, 0.40), (0.70, 0.72, 0.74), (0.05, 0.05, 0.06), (0.60, 0.05, 0.03)
    rail = part("HFS6-3030-600", box(600, 30, 30), alu)
    plate = part("天板 A5052 t10", box(600, 300, 10 if not later else 12), alu)
    bolt = part("CBM6-12", BRepPrimAPI_MakeCylinder(3 * mm, 12 * mm).Shape(), dark)
    bolts = [(bolt, at(x, y, 40)) for x in (20, 580) for y in (15, 285)]
    base = assembly("base", [(rail, at(0, 0, 0)), (rail, at(0, 270, 0)), (plate, at(0, 0, 30)), *(bolts[:-1] if later else bolts)])

    # One component holding several bodies, the way a CAD that models in place hands a unit over.
    carriage = box(120, 100, 20)
    guide = box(400, 20, 15, at=(-140, 40, -15))
    knob = BRepPrimAPI_MakeCylinder(8 * mm, 25 * mm).Shape().Moved(at(60, 50, 20))
    lump = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(lump)
    for solid in (carriage, guide, knob):
        builder.Add(lump, solid)
    slide = part("スライド_rev2（仮）" if later else "スライド_rev1（仮）", lump, steel, bodies=[
        (carriage, "carriage_A5052_t20", alu), (guide, "LWL12 R400 リニアガイド", steel), (knob, "knob_M8", red)])

    post = part("post", box(20, 20, 250), alu)
    sheet = part("PET sheet 5t", box(5, 300, 200), (0.75, 0.85, 0.90))
    guard = assembly("guard", [(post, at(0, 0, 0)), (post, at(0, 280, 0)), (sheet, at(7, 0, 40))])
    members = [(base, at(0, 0, 0)), (slide, at(260 if later else 200, 100, 55)), (guard, at(580, 0, 40))]
    if later:
        members.append((part("E3Z-T61 sensor", box(20, 11, 31), dark), at(100, 0, 42)))
    assembly("sample machine", members)
    shapes.UpdateAssemblies()

    writer = STEPCAFControl_Writer()
    Interface_Static.SetIVal_s("write.stepcaf.subshapes.name", 1)
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    if not writer.Transfer(document, STEPControl_AsIs) or writer.Write(str(out)) != 1:
        raise SystemExit(f"could not write {out}")


def main() -> None:
    import faulthandler
    import os

    faulthandler.enable()
    command = sys.argv[1] if len(sys.argv) > 1 else ""
    # The kernel reports to standard output in its own words; what this script answers goes to the
    # caller's standard output, the kernel's chatter to standard error.
    sys.stdout.flush()
    answer = os.dup(1)
    os.dup2(2, 1)
    try:
        import numpy
        import OCP
    except ImportError as err:
        print(f"missing: {err.name}", file=sys.stderr)
        raise SystemExit(3) from None
    if command == "check":
        os.write(answer, (json.dumps({"ocp": getattr(OCP, "__version__", "?"), "numpy": numpy.__version__}) + "\n").encode())
    elif command == "read":
        read(Path(sys.argv[2]), Path(sys.argv[3]), _arg("--lin", 0.0002), _arg("--ang", 0.45), _arg("--codepage", None))
    elif command == "pictures":
        pictures(Path(sys.argv[2]), sys.argv[3])
    elif command == "sample":
        sample(Path(sys.argv[2]), _arg("--revision", 1))
    else:
        print(__doc__, file=sys.stderr)
        raise SystemExit(2)


if __name__ == "__main__":
    main()

"""CAD assemblies as pictures and parts: STEP in, names that hold, a report of what changed.

A machine that was designed in CAD arrives as one STEP file. `load_step`
stands it in the scene the way botrail holds everything else: **pictures**
that are drawn (one mesh per unit, by default, taking no part in collision
checks), and **parts** that are counted — one record per part of the file's
product structure, or per body inside the parts, each under a name made of
the CAD's own names so that a script can say what it is::

    machine = bt.cad.load_step(scene, "machine", "machine.step", up="+y", stand=True)
    machine.identify(scene, "CBM6-12*", manufacturer="MISUMI", model="CBM6-12", category="fastener.bolt")

The file is read by a CAD kernel (OCCT) in a process of its own, once per
file — the result is cached by the file's hash, so the next run and the
next cell that uses the same file do not read it again. The kernel is an
optional dependency: `pip install botrail[cad]`.

When the design moves on and the file is exported again, `diff` pairs the
parts of the two files and says what was added, removed, moved, reshaped
and renamed — and `bt.parts.rebuild` on an imported unit attaches that
report to what it returns.

What a STEP file does not carry is not invented: no part numbers (a name
that looks like one is still a name — `identify` is how a part gets its
identity), no joints, no materials.
"""

from __future__ import annotations

import fnmatch
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional, Sequence, Union

from . import parts as _parts

__all__ = [
    "CadBody", "CadDiff", "CadModel", "CadPart", "Change", "Imported", "ImportedPart", "StepInfo",
    "diff", "inspect", "load_step", "read_step", "reader_available", "write_sample",
]

_READER = Path(__file__).with_name("_step_reader.py")
_FORMAT = 1
_SUFFIXES = (".step", ".stp")
PICTURES = ("unit", "part", "body")
PARTS = ("part", "body", None)
_NAME_LENGTH = 48

Quaternion = tuple[float, float, float, float]
_H = math.sqrt(0.5)
# What turns the file's up axis onto +Z (x, y, z, w).
_UP: dict[str, Quaternion] = {
    "+z": (0.0, 0.0, 0.0, 1.0), "-z": (1.0, 0.0, 0.0, 0.0),
    "+y": (_H, 0.0, 0.0, _H), "-y": (-_H, 0.0, 0.0, _H),
    "+x": (0.0, -_H, 0.0, _H), "-x": (0.0, _H, 0.0, _H),
}


def _quat_mul(a: Quaternion, b: Quaternion) -> Quaternion:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)


def _rotate(q: Quaternion, v: Sequence[float]) -> tuple[float, float, float]:
    x, y, z, w = q
    vx, vy, vz = v
    tx, ty, tz = 2.0 * (y * vz - z * vy), 2.0 * (z * vx - x * vz), 2.0 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)


# ------------------------------------------------------------------------------- inspect

_STR = rb"'((?:[^']|'')*)'"


def _step_text(raw: bytes) -> str:
    """A STEP string as text: line breaks a writer put inside it dropped, the
    `\\X2\\` and `\\X\\` escapes decoded. Bytes above ASCII written as they are
    come out as UTF-8 where they are UTF-8, and one to one otherwise."""
    raw = raw.replace(b"\r", b"").replace(b"\n", b"").replace(b"''", b"'")
    if b"\\X" in raw:
        raw = re.sub(rb"\\X2\\([0-9A-Fa-f]*)\\X0\\", lambda m: bytes.fromhex(m.group(1).decode()).decode("utf-16-be", "replace").encode(), raw)
        raw = re.sub(rb"\\X4\\([0-9A-Fa-f]*)\\X0\\", lambda m: bytes.fromhex(m.group(1).decode()).decode("utf-32-be", "replace").encode(), raw)
        raw = re.sub(rb"\\X\\([0-9A-Fa-f]{2})", lambda m: bytes.fromhex(m.group(1).decode()).decode("latin-1").encode(), raw)
    try:
        return raw.decode("utf-8")
    except UnicodeDecodeError:
        return raw.decode("latin-1")


@dataclass(frozen=True)
class StepInfo:
    """What a STEP file says about itself, read as text — no CAD kernel, a few
    seconds for a file of a hundred megabytes. The counts are the file's own:
    the kernel may see a little more or less (it folds and drops things)."""

    path: Path
    bytes: int
    schema: Optional[str]
    exporter: Optional[str]            # the system that wrote the file, by its header
    unit: Optional[str]                # "mm", "inch", "m" — what lengths are written in
    assemblies: int
    parts: int                         # leaves of the product structure, every occurrence counted
    definitions: int                   # … and the distinct parts they are occurrences of
    depth: int
    bodies: int                        # solids
    faces: int
    bodies_named: int
    names_beyond_ascii: int
    raw_bytes: bool                    # names written as raw bytes of some code page, not UTF-8
    notes: tuple[str, ...] = ()

    @property
    def bodies_per_part(self) -> float:
        return self.bodies / self.definitions if self.definitions else 0.0

    def summary(self) -> str:
        lines = [
            f"{self.path.name}: {self.bytes / 1e6:.1f} MB, {self.schema or 'schema not stated'}, written by {self.exporter or 'an unnamed system'}"
            + (f", lengths in {self.unit}" if self.unit else ""),
            f"  {self.parts} part(s) of {self.definitions} kind(s) in {self.assemblies} assembl{'y' if self.assemblies == 1 else 'ies'}, {self.depth} deep",
            f"  {self.bodies} bod{'y' if self.bodies == 1 else 'ies'} ({self.bodies_named} named), {self.faces} faces"
            + (f" — {self.bodies_per_part:.1f} bodies a part" if self.definitions else ""),
        ]
        return "\n".join(lines + [f"  note: {note}" for note in self.notes])


def inspect(path: Union[str, Path]) -> StepInfo:
    """Reads a STEP file as text and counts what is in it: the parts and
    assemblies of its product structure, the bodies inside the parts, how
    the names are written. Needs nothing but the file — it is what to look
    at before the read that takes minutes::

        print(bt.cad.inspect("sample.step").summary())
        # sample.step: 0.1 MB, AUTOMOTIVE_DESIGN, written by Open CASCADE 7.9, lengths in mm
        #   11 part(s) of 6 kind(s) in 3 assemblies, 2 deep
        #   8 bodies (3 named), 42 faces — 1.3 bodies a part

    The notes say what the import will want to be told: that the parts hold
    many bodies each (`parts="body"`), that names are written in a code page
    (`codepage=`)."""
    path = _step_path(path)
    data = path.read_bytes()
    head = data[:20000]
    m = re.search(rb"FILE_SCHEMA\s*\(\s*\(\s*'([^']*)'", head)
    schema = m.group(1).decode("latin-1").split("{")[0].strip() if m else None
    m = re.search(rb"FILE_NAME\s*\((.*?)\)\s*;", head, re.S)
    fields = [_step_text(f) for f in re.findall(_STR, m.group(1))] if m else []
    exporter = fields[-2].strip() or None if len(fields) >= 2 else None
    if re.search(rb"CONVERSION_BASED_UNIT\s*\(\s*'INCH'", data, re.I):
        unit: Optional[str] = "inch"
    elif re.search(rb"SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.", data):
        unit = "mm"
    elif re.search(rb"SI_UNIT\s*\(\s*\$\s*,\s*\.METRE\.", data):
        unit = "m"
    else:
        unit = None

    products = {int(m.group(1)): m.group(3) for m in re.finditer(rb"#(\d+)\s*=\s*PRODUCT\s*\(\s*" + _STR + rb"\s*,\s*" + _STR, data)}
    formations = {int(m.group(1)): int(m.group(2)) for m in re.finditer(
        rb"#(\d+)\s*=\s*PRODUCT_DEFINITION_FORMATION(?:_WITH_SPECIFIED_SOURCE)?\s*\(\s*'(?:[^']|'')*'\s*,\s*(?:'(?:[^']|'')*'|\$)\s*,\s*#(\d+)", data)}
    definitions = {int(m.group(1)): int(m.group(2)) for m in re.finditer(
        rb"#(\d+)\s*=\s*PRODUCT_DEFINITION(?:_WITH_ASSOCIATED_DOCUMENTS)?\s*\(\s*'(?:[^']|'')*'\s*,\s*(?:'(?:[^']|'')*'|\$)\s*,\s*#(\d+)", data)}
    children: dict[int, list[int]] = {}
    used: set[int] = set()
    for m in re.finditer(rb"=\s*NEXT_ASSEMBLY_USAGE_OCCURRENCE\s*\(\s*" + _STR + rb"\s*,\s*" + _STR + rb"\s*,\s*(?:'(?:[^']|'')*'|\$)\s*,\s*#(\d+)\s*,\s*#(\d+)", data):
        children.setdefault(int(m.group(3)), []).append(int(m.group(4)))
        used.add(int(m.group(4)))
    memo: dict[int, tuple[int, int, int]] = {}

    def expand(pd: int) -> tuple[int, int, int]:
        """(leaf occurrences, assembly occurrences, depth) under one definition."""
        if pd not in memo:
            memo[pd] = (1, 0, 0)        # a loop in a broken file ends here
            kids = children.get(pd, [])
            if kids:
                leaves = assemblies = depth = 0
                for kid in kids:
                    a, b, c = expand(kid)
                    leaves, assemblies, depth = leaves + a, assemblies + b, max(depth, c + 1)
                memo[pd] = (leaves, assemblies + 1, depth)
        return memo[pd]

    limit = sys.getrecursionlimit()
    sys.setrecursionlimit(max(limit, 20000))
    try:
        totals = [expand(pd) for pd in definitions if pd not in used]
    finally:
        sys.setrecursionlimit(limit)
    leaf_definitions = [pd for pd in definitions if not children.get(pd)]
    body_names = [m.group(1) for m in re.finditer(rb"=\s*(?:MANIFOLD_SOLID_BREP|BREP_WITH_VOIDS)\s*\(\s*" + _STR, data)]
    names = [products[formations[f]] for pd, f in definitions.items() if not children.get(pd) and formations.get(f) in products]
    beyond = sum(1 for raw in [*names, *body_names] if b"\\X" in raw or any(b >= 0x80 for b in raw))
    raw_bytes = False
    for raw in [*products.values(), *body_names]:
        if any(b >= 0x80 for b in raw):
            try:
                raw.decode("utf-8")
            except UnicodeDecodeError:
                raw_bytes = True
                break
    info = dict(
        path=path, bytes=len(data), schema=schema, exporter=exporter, unit=unit,
        assemblies=sum(t[1] for t in totals), parts=sum(t[0] for t in totals), definitions=len(leaf_definitions),
        depth=max((t[2] for t in totals), default=0), bodies=len(body_names), faces=data.count(b"ADVANCED_FACE"),
        bodies_named=sum(1 for raw in body_names if raw.strip()), names_beyond_ascii=beyond, raw_bytes=raw_bytes,
    )
    notes: list[str] = []
    per_part = info["bodies"] / info["definitions"] if info["definitions"] else 0.0
    if per_part >= 2.0:
        notes.append(f"the parts hold {per_part:.1f} bodies each on average — `parts=\"body\"` lists the bodies")
    if raw_bytes:
        notes.append("names are written as raw bytes of a code page — say which with `codepage=` (\"cp932\" for Japanese, \"gbk\", \"cp1252\" …)")
    if not definitions:
        notes.append("no product structure was found in the text — the kernel may still read it")
    return StepInfo(notes=tuple(notes), **info)


# ------------------------------------------------------------------------------ the reader


def _step_path(path: Union[str, Path]) -> Path:
    path = Path(path).expanduser()
    if path.suffix.lower() not in _SUFFIXES:
        raise ValueError(f"{path.name}: not a STEP file (.step / .stp)")
    if not path.is_file():
        raise ValueError(f"{path}: no such file")
    return path.resolve()


def _python() -> str:
    """The Python that runs the reader: this one, or — where the kernel is
    installed apart from the cell's environment — `BOTRAIL_CAD_PYTHON`."""
    return os.environ.get("BOTRAIL_CAD_PYTHON") or sys.executable


_MISSING = (
    "STEP import needs a CAD kernel (the module `OCP`) and `numpy`, which botrail does not depend on — install them with "
    "`pip install botrail[cad]` (Python 3.10 or later), or point BOTRAIL_CAD_PYTHON at a Python that has them"
)


def _run(args: Sequence[str], timeout: float, what: str) -> subprocess.CompletedProcess:
    try:
        done = subprocess.run([_python(), "-I", str(_READER), *args], capture_output=True, text=True, timeout=timeout, errors="replace")
    except subprocess.TimeoutExpired:
        raise RuntimeError(f"{what}: the STEP reader was stopped after {timeout:g} s — a bigger file needs a longer `timeout=`") from None
    except OSError as err:
        raise ValueError(f"{what}: could not start the STEP reader with `{_python()}` — {err}") from None
    if done.returncode == 0:
        return done
    tail = " | ".join(line.strip() for line in done.stderr.strip().splitlines()[-3:])[:600]
    if done.returncode == 3:
        raise ValueError(_MISSING)
    if done.returncode == 4:
        raise ValueError(f"{what}: {tail or 'the kernel could not read it'}")
    if done.returncode < 0:
        raise RuntimeError(f"{what}: the STEP reader was killed by signal {-done.returncode} (the kernel crashed on this file) — {tail}")
    raise RuntimeError(f"{what}: the STEP reader failed ({done.returncode}) — {tail}")


_AVAILABLE: dict[str, bool] = {}


def reader_available() -> bool:
    """Whether the Python that runs the reader has the kernel (the module
    `OCP`) and `numpy` — what `pip install botrail[cad]` brings."""
    python = _python()
    if python not in _AVAILABLE:
        try:
            _run(["check"], 120.0, "check")
            _AVAILABLE[python] = True
        except (ValueError, RuntimeError):
            _AVAILABLE[python] = False
    return _AVAILABLE[python]


def write_sample(path: Union[str, Path], *, revision: int = 1) -> Path:
    """Writes a small machine as a STEP file to try the import with: a base
    of two rails, a plate and four bolts, a slide modelled as three named
    bodies of one component, a guard — in millimetres, with Japanese names
    among them. `revision=2` is the same machine a week later: the slide
    moved and renamed, the plate thicker, a bolt gone and a sensor added —
    what `diff` is for. Written by the kernel, so it needs the reader."""
    path = Path(path).expanduser()
    if path.suffix.lower() not in _SUFFIXES:
        raise ValueError(f"{path.name}: not a STEP file name (.step / .stp)")
    _run(["sample", str(path), "--revision", str(int(revision))], 300.0, path.name)
    return path


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as fh:
        for block in iter(lambda: fh.read(1 << 22), b""):
            digest.update(block)
    return digest.hexdigest()


def _cache(sha: str, tolerance: float, angle: float, codepage: Optional[str]) -> Path:
    options = hashlib.sha256(json.dumps([_FORMAT, tolerance, angle, codepage]).encode()).hexdigest()[:8]
    return _parts._cache_dir("cad") / f"{sha[:20]}-{options}"


# -------------------------------------------------------------------------------- the model


@dataclass(frozen=True)
class CadBody:
    """One body of a part: a solid, or the part's faces that belong to no solid (`surfaces`)."""

    name: Optional[str]                 # the body's own name in the file, where it has one
    faces: int
    triangles: int
    box: tuple[float, ...]              # in the part's own frame, metres
    surfaces: bool = False

    @property
    def shape(self) -> tuple[int, ...]:
        """What two bodies of the same shape share: the number of faces and the sorted extents to 0.01 mm."""
        return (self.faces, *sorted(round((self.box[i + 3] - self.box[i]) * 1e5) for i in range(3)))


@dataclass(frozen=True)
class CadPart:
    """One occurrence of a part — a leaf of the file's product structure."""

    node: int                           # its number in this file's tree; another export numbers anew
    name: str                           # the product's name
    path: tuple[str, ...]               # the names from its unit down to itself
    unit: int
    definition: int                     # occurrences of one part share it
    matrix: tuple[float, ...]           # 3 x 4, row by row: where it sits in the file's frame, metres
    bodies: tuple[CadBody, ...]

    @property
    def box(self) -> tuple[float, ...]:
        return (*(min(b.box[i] for b in self.bodies) for i in range(3)), *(max(b.box[i + 3] for b in self.bodies) for i in range(3)))

    @property
    def shape(self) -> tuple[int, ...]:
        box = self.box
        return (sum(b.faces for b in self.bodies), *sorted(round((box[i + 3] - box[i]) * 1e5) for i in range(3)))

    def at(self, point: Sequence[float]) -> tuple[float, float, float]:
        """A point of the part's own frame in the file's frame."""
        m = self.matrix
        return tuple(m[4 * r] * point[0] + m[4 * r + 1] * point[1] + m[4 * r + 2] * point[2] + m[4 * r + 3] for r in range(3))  # type: ignore[return-value]

    def anchors(self, body: Optional[CadBody] = None) -> tuple[tuple[float, float, float], ...]:
        """Where the part — or one body of it — sits, in the file's frame: the middle of its box and
        its two opposite corners. A thing that grew on one side has kept one of the three."""
        box = (body or self).box
        return (self.at([(box[i] + box[i + 3]) / 2.0 for i in range(3)]), self.at(box[:3]), self.at(box[3:]))


class CadModel:
    """A STEP file as it was read: its parts and their bodies, the units it
    falls into, and where the pictures are. `read_step` returns one."""

    def __init__(self, path: Path, directory: Path, manifest: dict) -> None:
        self.path = path
        self.directory = directory
        self.manifest = manifest
        nodes = manifest["nodes"]
        definitions = {d["k"]: d for d in manifest["definitions"]}
        split = manifest["split"]
        parts: list[CadPart] = []
        for node in nodes:
            if node.get("kind") != "part":
                continue
            names: list[str] = []
            at: Optional[int] = node["id"]
            while at is not None and at != split:
                names.append(nodes[at]["name"])
                at = nodes[at]["parent"]
            bodies = tuple(
                CadBody(name=b["name"], faces=b["faces"], triangles=b["triangles"], box=tuple(b["box"]), surfaces=bool(b["surfaces"]))
                for b in definitions[node["definition"]]["bodies"]
            )
            parts.append(CadPart(node=node["id"], name=node["name"], path=tuple(reversed(names)), unit=node["unit"],
                                 definition=node["definition"], matrix=tuple(node["matrix"]), bodies=bodies))
        self.parts: list[CadPart] = parts

    @property
    def name(self) -> str:
        return self.manifest["source"]["name"]

    @property
    def sha256(self) -> str:
        return self.manifest["source"]["sha256"]

    @property
    def exporter(self) -> Optional[str]:
        return self.manifest["header"].get("originating_system")

    @property
    def root(self) -> str:
        """The name of the file's top product."""
        nodes = self.manifest["nodes"]
        return nodes[0]["name"] if nodes else self.name

    @property
    def units(self) -> list[str]:
        """The names of the units — the children of the first assembly that branches."""
        return [self.manifest["nodes"][i]["name"] for i in self.manifest["units"]]

    @property
    def box(self) -> tuple[float, ...]:
        """Everything's extent in the file's own frame, metres: (x0, y0, z0, x1, y1, z1)."""
        return tuple(self.manifest["box"])

    @property
    def bodies(self) -> int:
        return self.manifest["counts"]["bodies"]

    @property
    def triangles(self) -> int:
        return self.manifest["counts"]["triangles"]

    @property
    def empty(self) -> list[str]:
        """Parts the file names without any shape in them — listed, not imported."""
        return list(self.manifest["empty"])

    @property
    def notes(self) -> list[str]:
        return list(self.manifest["notes"])

    def summary(self) -> str:
        counts = self.manifest["counts"]
        seconds = self.manifest["reader"]["seconds"]
        lines = [
            f"{self.name}: {counts['parts']} part(s) of {counts['definitions']} kind(s) in {len(self.manifest['units'])} unit(s), "
            f"{counts['bodies']} bod{'y' if counts['bodies'] == 1 else 'ies'}, {counts['triangles']} triangles"
            + (f" — written by {self.exporter}" if self.exporter else ""),
            f"  read in {sum(seconds.values()):.0f} s"
            + (f" ({self.manifest['reader']['peak_rss_mb'] / 1024.0:.1f} GB at its peak)" if self.manifest["reader"]["peak_rss_mb"] else "") + "; "
            f"extent {' x '.join(f'{(self.box[i + 3] - self.box[i]) * 1e3:.0f}' for i in range(3))} mm in the file's frame",
        ]
        if counts["empty"]:
            lines.append(f"  {counts['empty']} part(s) are named with no shape in them and were left out")
        return "\n".join(lines + [f"  note: {note}" for note in self.notes])


def read_step(
    path: Union[str, Path], *, tolerance: float = 0.0002, angle: float = 0.45, codepage: Optional[str] = None, timeout: float = 1800.0,
) -> CadModel:
    """Reads a STEP file with the CAD kernel — or takes the last read of the
    same file out of the cache — and returns what is in it.

    `tolerance` (metres) and `angle` (radians) are how far the triangles
    may stray from the surfaces. `codepage` names the code page a CAD wrote
    its names in where it did not use the STEP escapes ("cp932" for a
    Japanese SOLIDWORKS export; any Python codec). `timeout` (seconds) is
    how long the reader may take: a hundred megabytes of free-form surfaces
    is two to three minutes and a gigabyte or two of memory, once.

    The read runs in a process of its own, so a file the kernel cannot
    stand is an error here and not the end of the session. The result is
    cached under `~/.cache/botrail/cad/` (`BOTRAIL_CACHE_DIR`) by the file's
    hash: a file that has not changed is not read again, whatever its name."""
    path = _step_path(path)
    if codepage is not None:
        try:
            "".encode(codepage)
        except LookupError:
            raise ValueError(f"codepage={codepage!r}: not a codec this Python knows") from None
    directory = _cache(_sha256(path), tolerance, angle, codepage)
    manifest = _manifest(directory)
    if manifest is None:
        partial = directory.with_name(f"{directory.name}.partial-{os.getpid()}")
        shutil.rmtree(partial, ignore_errors=True)
        args = ["read", str(path), str(partial), "--lin", repr(float(tolerance)), "--ang", repr(float(angle))]
        if codepage is not None:
            args += ["--codepage", codepage]
        try:
            _run(args, timeout, path.name)
            shutil.rmtree(directory, ignore_errors=True)
            try:
                partial.rename(directory)
            except OSError:      # another process read the same file meanwhile: its result is as good
                if _manifest(directory) is None:
                    raise
        finally:
            shutil.rmtree(partial, ignore_errors=True)
        manifest = _manifest(directory)
        if manifest is None:
            raise RuntimeError(f"{path.name}: the STEP reader left no result behind")
    return CadModel(path, directory, manifest)


def _manifest(directory: Path) -> Optional[dict]:
    try:
        manifest = json.loads((directory / "manifest.json").read_text())
    except (OSError, ValueError):
        return None
    return manifest if manifest.get("format") == _FORMAT and (directory / "mesh.npz").is_file() else None


def _pictures(model: CadModel, level: str, timeout: float) -> list[dict]:
    """The mesh files of one granularity — made on first use, kept beside the read."""
    index = model.directory / "pictures" / level / "index.json"
    for attempt in (0, 1):
        try:
            found = json.loads(index.read_text())
            if found.get("format") == _FORMAT:
                return found["pictures"]
        except (OSError, ValueError):
            pass
        if attempt == 0:
            _run(["pictures", str(model.directory), level], timeout, model.name)
    raise RuntimeError(f"{model.name}: the STEP reader left no pictures behind")


# -------------------------------------------------------------------------------- the names

Key = Union[None, str, Callable[[str], str]]


def _keyed(key: Key) -> Callable[[str], str]:
    """A CAD name as the key it is known by: the name, less what `key` takes
    off — a pattern (everything it matches is removed) or a function."""
    if key is None:
        return lambda name: name
    if callable(key):
        return key
    pattern = re.compile(key)
    return lambda name: pattern.sub("", name)


def _slug(text: str) -> str:
    """A CAD name as one step of a scene name: no `/` (it is what separates
    the steps), no control characters, at most 48 characters."""
    text = re.sub(r"\s+", " ", "".join(" " if ord(ch) < 32 or ch == "\x7f" else ch for ch in text.replace("/", "_"))).strip()
    return text[:_NAME_LENGTH].rstrip() or "part"


def _unique(base: str, taken: set[str]) -> str:
    name, serial = base, 2
    while name in taken:
        name, serial = f"{base}#{serial}", serial + 1
    taken.add(name)
    return name


@dataclass(frozen=True)
class _Named:
    """Where one part goes under the import's own name: its steps, its unit's step, its bodies' steps."""

    part: CadPart
    steps: tuple[str, ...]              # from the unit down to the part
    bodies: tuple[str, ...]

    @property
    def target(self) -> str:
        return "/".join(self.steps)


def _names(model: CadModel, key: Key) -> list[_Named]:
    """The scene names of a file's parts, relative to the name it is imported
    under: the CAD's names from the unit down, each made a step, repeats
    among one parent's children numbered `#2`, `#3` in the file's order."""
    keyed = _keyed(key)
    nodes = model.manifest["nodes"]
    split = model.manifest["split"]
    step_of: dict[int, str] = {}
    taken: dict[Optional[int], set[str]] = {}
    out: list[_Named] = []
    for part in model.parts:
        chain: list[int] = []
        at: Optional[int] = part.node
        while at is not None and at != split:
            chain.append(at)
            at = nodes[at]["parent"]
        for node in reversed(chain):
            if node not in step_of:
                step_of[node] = _unique(_slug(keyed(nodes[node]["name"])), taken.setdefault(nodes[node]["parent"], set()))
        used: set[str] = set()
        bodies = tuple(
            _unique(_slug(keyed(body.name)) if body.name else ("surfaces" if body.surfaces else "body"), used) for body in part.bodies
        )
        out.append(_Named(part, tuple(step_of[node] for node in reversed(chain)), bodies))
    return out


# ------------------------------------------------------------------------------- load_step


@dataclass(frozen=True)
class ImportedPart:
    """One record the import left in the scene, and what it stands for in the file."""

    target: str                         # the name it is pinned to in the scene
    name: str                           # the CAD's name for it: a part's, or a body's
    part: str                           # the CAD's name of the part it is, or is a body of
    body: Optional[int] = None          # which body of the part, where the record is a body's


@dataclass
class Imported(_parts.Built):
    """What `load_step` put in the scene: the pictures (`obstacles`), the
    records (`parts`), and what there is to say about the file (`notes`).
    After a `bt.parts.rebuild` of a file that has changed, `changes` is the
    report of what moved on."""

    model: Optional[CadModel] = None
    parts: list[ImportedPart] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    changes: Optional["CadDiff"] = None

    def find(self, pattern: str) -> list[str]:
        """The records whose CAD name matches a shell-style pattern (`*M5x25*`), by scene name."""
        return [p.target for p in self.parts if fnmatch.fnmatchcase(p.name, pattern)]

    def identify(self, scene, pattern: str, **identity: Any) -> list[str]:
        """Says what the parts called `pattern` are — `scene.set_part` on every
        record whose CAD name matches, keeping its description::

            machine.identify(scene, "*M5x25*", manufacturer="MISUMI", model="CBM5-25", category="fastener.bolt")

        A pattern that matches nothing is refused: a name that has changed
        in the CAD should not pass in silence."""
        found = self.find(pattern)
        if not found:
            raise ValueError(f"{self.name}: no imported part is called {pattern!r}")
        names = {p.target: p.name for p in self.parts}
        for target in found:
            scene.set_part(target, **{"description": names[target], **identity})
        return found

    def summary(self) -> str:
        lines = [f"{self.name}: {len(self.obstacles)} picture(s), {len(self.parts)} part record(s)"]
        if self.model is not None:
            lines.append("  " + self.model.summary().replace("\n", "\n  "))
        return "\n".join(lines + [f"  note: {note}" for note in self.notes if self.model is None or note not in self.model.notes])


def load_step(
    scene,
    name: str,
    path: Union[str, Path],
    *,
    position: tuple[float, float, float] = (0.0, 0.0, 0.0),
    quaternion: Optional[Quaternion] = None,
    up: str = "+z",
    stand: bool = False,
    picture: str = "unit",
    parts: Optional[str] = "part",
    collide: bool = False,
    key: Key = None,
    tolerance: float = 0.0002,
    angle: float = 0.45,
    codepage: Optional[str] = None,
    timeout: float = 1800.0,
) -> Imported:
    """Stands a STEP assembly in the scene under `name`: pictures to look at,
    and a record for every part.

    **Where.** `position` is where the file's origin goes and `quaternion`
    (x, y, z, w) how it is turned. `up` is the file's up axis ("+z", "+y",
    …): a STEP file does not say, and CADs differ. A CAD origin is rarely
    on the floor — `stand=True` lifts or lowers the machine so that its
    lowest point is at `position`'s height.

    **Pictures.** `picture="unit"` (the default) draws one mesh per unit — a
    child of the first assembly that branches; `"part"` one per part of the
    file's product structure, `"body"` one per body inside the parts. The
    count is what a viewer pays for: a machine of a million triangles is
    drawn in a frame's time as twenty meshes and at fifteen frames a second
    as eight hundred. Pictures take no part in collision checks unless
    `collide=True` — stand boxes where the cell has to keep clear.

    **Parts.** `parts="part"` (the default) leaves one record per part,
    `"body"` one per body — what to choose where the CAD keeps bolts and
    plates as bodies of one component (`bt.cad.inspect` says) — and `None`
    only the record of the whole. A record finer than the pictures is a
    line of the bill with no body in the scene (an item) under the picture
    it is drawn in. Each carries the CAD's name as its description and no
    part number: `Imported.identify` and `scene.set_part` give it one.

    **Names.** Everything is named by the CAD's own names, from the unit
    down: `machine/base/HFS6-3030-600`, the second of the same name under
    one parent `…#2`. A `/` in a name becomes `_`, and a name is cut at 48
    characters; the whole name stays in the record's description. `key`
    takes off what a designer changes from one export to the next, so that
    the names hold: a pattern (`key=r"_rev\\d+.*"` — everything it matches
    is removed) or a function of the name.

    The unit records how it was imported, so a project file opened again
    can `bt.parts.rebuild(scene, "machine")` — from the file as it is now,
    or from another export (`path="machine_rev3.step"`). Where the file is
    no longer the one that was imported, what `rebuild` returns carries the
    report of what changed (`changes`, as `bt.cad.diff` makes it).

    `tolerance`, `angle`, `codepage` and `timeout` are `read_step`'s."""
    if picture not in PICTURES:
        raise ValueError(f"picture={picture!r} — one of {', '.join(PICTURES)}")
    if parts not in PARTS:
        raise ValueError(f"parts={parts!r} — \"part\", \"body\" or None")
    if up not in _UP:
        raise ValueError(f"up={up!r} — one of {', '.join(_UP)}")
    taken = [n for n in scene.obstacle_names if n == name or n.startswith(name + "/")]
    if taken:
        raise ValueError(f"load_step: `{name}` is already in the scene ({taken[0]}{' …' if len(taken) > 1 else ''}) — `bt.parts.rebuild` builds it again")
    model = read_step(path, tolerance=tolerance, angle=angle, codepage=codepage, timeout=timeout)
    files = _pictures(model, picture, timeout)
    named = _names(model, key)

    turn = _quat_mul(tuple(quaternion) if quaternion is not None else (0.0, 0.0, 0.0, 1.0), _UP[up])
    box = model.box
    low = min(_rotate(turn, (box[x], box[y], box[z]))[2] for x in (0, 3) for y in (1, 4) for z in (2, 5))
    origin = (float(position[0]), float(position[1]), float(position[2]) - (low if stand else 0.0))
    built = Imported(name=name, model=model, notes=list(model.notes))
    if not stand and origin[2] + low < -1e-3:
        built.notes.append(
            f"the machine reaches {-(origin[2] + low) * 1e3:.0f} mm below z = 0 where it is placed — "
            "`stand=True` puts its lowest point at the position's height"
        )

    by_node = {n.part.node: n for n in named}
    unit_step = {n.part.unit: n.steps[0] for n in named}
    for entry in files:
        if picture == "unit":
            target = f"{name}/{unit_step[entry['node']]}"
        elif picture == "part":
            target = f"{name}/{by_node[entry['node']].target}"
        else:
            target = f"{name}/{by_node[entry['node']].target}/{by_node[entry['node']].bodies[entry['body']]}"
        made = scene.add_mesh(target, model.directory / "pictures" / picture / entry["file"], origin, quaternion=turn)
        if not collide:
            scene.set_obstacle_enabled(made, False)
        built.obstacles.append(made)

    recorded = None if callable(key) else _parts._record("cad.load_step", {
        "path": str(model.path), "position": list(position), "quaternion": list(quaternion) if quaternion is not None else None,
        "up": up, "stand": stand, "picture": picture, "parts": parts, "collide": collide, "key": key,
        "tolerance": tolerance, "angle": angle, "codepage": codepage, "sha256": model.sha256,
    })
    counts = model.manifest["counts"]
    scene.set_part(
        name, kind="group", category="assembly.cad", model=model.root, description=f"imported from {model.name}", generator=recorded,
        parts=counts["parts"], bodies=counts["bodies"], **({"exporter": model.exporter} if model.exporter else {}),
    )
    if parts is not None:
        for n in named:
            unit = f"{name}/{n.steps[0]}"
            whole = f"{name}/{n.target}"
            if parts == "part":
                # What the name already stands for decides how the record is pinned: the picture itself,
                # the group of its bodies' pictures, or — inside a unit's picture — nothing: an item.
                if picture == "part" or (picture == "unit" and len(n.steps) == 1):
                    scene.set_part(whole, kind="obstacle", description=n.part.name)
                elif picture == "body":
                    scene.set_part(whole, kind="group", description=n.part.name)
                else:
                    scene.set_part(whole, kind="item", parent=unit, description=n.part.name)
                built.parts.append(ImportedPart(whole, n.part.name, n.part.name))
                continue
            for j, (body, step) in enumerate(zip(n.part.bodies, n.bodies)):
                target = f"{whole}/{step}"
                label = body.name or n.part.name
                if picture == "body":
                    scene.set_part(target, kind="obstacle", description=label)
                else:
                    scene.set_part(target, kind="item", parent=whole if picture == "part" else unit, description=label)
                built.parts.append(ImportedPart(target, label, n.part.name, j))
    return built


def _reload(scene, name: str, *, sha256: Optional[str] = None, **recorded: Any) -> Imported:
    """`bt.parts.rebuild` of an imported unit: the import again — and, where
    the file is no longer the one that was imported and that read is still
    in the cache, the report of what changed since."""
    built = load_step(scene, name, **recorded)
    if sha256 is not None and built.model is not None and sha256 != built.model.sha256:
        before = _manifest(_cache(sha256, recorded.get("tolerance", 0.0002), recorded.get("angle", 0.45), recorded.get("codepage")))
        if before is None:
            built.notes.append("the file has changed since it was imported, and the earlier read is no longer cached — "
                               "`bt.cad.diff(old_file, new_file)` compares two files")
        else:
            earlier = CadModel(Path(before["source"]["name"]), built.model.directory, before)
            built.changes = diff(earlier, built.model, parts=recorded.get("parts") or "part", key=recorded.get("key"))
    return built


_parts._REBUILD["cad.load_step"] = _reload


# ------------------------------------------------------------------------------------ diff


def _plain(target: Optional[str]) -> str:
    """A scene name without the numbers that tell namesakes apart."""
    return re.sub(r"#\d+(?=/|$)", "", target or "")


@dataclass(frozen=True)
class Change:
    """One part (or body) of the earlier file and the one it is in the later
    file — or one that is only in one of them."""

    old: Optional[str]                  # its name under the import, in the earlier file
    new: Optional[str]                  # … and in the later one
    name: str                           # the CAD's name (the later one's, where there is one)
    was: Optional[str] = None           # the CAD's earlier name, where it differs
    moved_mm: float = 0.0
    reshaped: bool = False
    by: str = ""                        # what paired the two: "name", "place", "shape"

    @property
    def renamed(self) -> bool:
        return self.old is not None and self.new is not None and self.old != self.new

    @property
    def kind(self) -> str:
        if self.old is None:
            return "added"
        if self.new is None:
            return "removed"
        marks = [word for word, on in (("renamed", self.renamed), ("moved", self.moved_mm > 0.0), ("reshaped", self.reshaped)) if on]
        return " and ".join(marks) or "unchanged"


@dataclass
class CadDiff:
    """What changed between two exports of one design, part by part (or body
    by body). `changes` holds every pairing; the properties sort them."""

    old: str
    new: str
    level: str
    changes: list[Change] = field(default_factory=list)

    def _of(self, test) -> list[Change]:
        return [c for c in self.changes if test(c)]

    @property
    def added(self) -> list[Change]:
        return self._of(lambda c: c.old is None)

    @property
    def removed(self) -> list[Change]:
        return self._of(lambda c: c.new is None)

    @property
    def renamed(self) -> list[Change]:
        """Paired, but under another scene name — what a script refers to has to follow."""
        return self._of(lambda c: c.renamed)

    @property
    def moved(self) -> list[Change]:
        return self._of(lambda c: c.old is not None and c.new is not None and c.moved_mm > 0.0)

    @property
    def reshaped(self) -> list[Change]:
        return self._of(lambda c: c.old is not None and c.new is not None and c.reshaped)

    @property
    def unchanged(self) -> list[Change]:
        return self._of(lambda c: c.kind == "unchanged")

    @property
    def same(self) -> bool:
        return len(self.unchanged) == len(self.changes)

    def summary(self, limit: int = 12) -> str:
        """The report: the counts, then the changes by kind — at most `limit`
        lines of each. Repeats are folded: twelve bolts of one name that went
        are one line, and thirty bodies that follow a renamed part are one."""
        noun = "bodies" if self.level == "body" else "parts"
        was = sum(1 for c in self.changes if c.old is not None)
        now = sum(1 for c in self.changes if c.new is not None)
        lines = [f"{self.new} against {self.old}: {now} {noun} (were {was}) — {len(self.unchanged)} unchanged, {len(self.moved)} moved, "
                 f"{len(self.reshaped)} reshaped, {len(self.renamed)} renamed, {len(self.added)} added, {len(self.removed)} removed"]

        def show(title: str, rows: list[Change], key) -> None:
            """`key` gives the line a change is told on; changes of one line are counted."""
            folded: dict[str, int] = {}
            for c in rows:
                text = key(c)
                folded[text] = folded.get(text, 0) + 1
            if not folded:
                return
            lines.append(f"  {title}:")
            lines.extend(f"    {text}" + (f"   x{n}" if n > 1 else "") for text, n in list(folded.items())[:limit])
            if len(folded) > limit:
                lines.append(f"    … and {len(folded) - limit} more")

        def renamed(c: Change) -> str:
            before, after = _plain(c.old).split("/"), _plain(c.new).split("/")
            tail = 0
            while tail < min(len(before), len(after)) and before[-1 - tail] == after[-1 - tail]:
                tail += 1
            if tail == len(before) == len(after):
                return "the same name, another number among its namesakes"
            how = f"  (paired by {c.by})" if c.by != "name" else ""
            if tail:      # it follows something above it that was renamed
                return f"{'/'.join(before[:-tail])}/… -> {'/'.join(after[:-tail])}/…{how}"
            return f"{'/'.join(before)} -> {'/'.join(after)}{how}"

        def moved(c: Change) -> str:
            name = _plain(c.new)
            return f"{name.rsplit('/', 1)[0]}/…  {c.moved_mm:.1f} mm" if "/" in name else f"{name}  {c.moved_mm:.1f} mm"

        show("renamed (a script that names the old one has to follow)", self.renamed, renamed)
        show("removed", self.removed, lambda c: _plain(c.old))
        show("added", self.added, lambda c: _plain(c.new))
        show("moved", self.moved, moved)
        show("reshaped", self.reshaped, lambda c: _plain(c.new))
        # Names that differ only in a number — a copy's index, a revision — are the commonest reason two things stay unpaired.
        gone: dict[str, int] = {}
        for c in self.removed:
            digits = re.sub(r"\d+", "0", c.name)
            gone[digits] = gone.get(digits, 0) + 1
        alike = 0
        for c in self.added:
            digits = re.sub(r"\d+", "0", c.name)
            if gone.get(digits):
                gone[digits] -= 1
                alike += 1
        if alike:
            lines.append(f"  note: {alike} of the removed and of the added have names that differ from one another only in their digits — "
                         "a `key=` that takes those off would pair them")
        return "\n".join(lines)

    def __str__(self) -> str:
        return self.summary()


@dataclass(frozen=True)
class _Entry:
    target: str                          # the scene name below the import's own name
    key: tuple[str, ...]                 # the keyed names from the unit down (bodies: … and the body's)
    own: tuple[str, ...]                 # what it is called whatever it sits under: a body with no name is its part's
    name: str
    shape: tuple[int, ...]
    anchors: tuple[tuple[float, float, float], ...]

    @property
    def place(self) -> tuple[int, ...]:
        return tuple(round(v * 1e4) for v in self.anchors[0])      # to 0.1 mm


def _entries(model: CadModel, level: str, key: Key) -> list[_Entry]:
    keyed = _keyed(key)
    out: list[_Entry] = []
    for n in _names(model, key):
        path = tuple(keyed(step) for step in n.part.path)
        if level == "part":
            out.append(_Entry(n.target, path, path[-1:], n.part.name, n.part.shape, n.part.anchors()))
            continue
        for body, step in zip(n.part.bodies, n.bodies):
            label = keyed(body.name) if body.name else ("surfaces" if body.surfaces else "body")
            out.append(_Entry(f"{n.target}/{step}", (*path, label), (label,) if body.name else (path[-1], label),
                              body.name or n.part.name, body.shape, n.part.anchors(body)))
    return out


_PLACE_MM = 0.1


def _apart(a: _Entry, b: _Entry) -> float:
    """How far a thing has moved, in millimetres: the least its middle or either corner of its box has."""
    return min(math.dist(p, q) for p, q in zip(a.anchors, b.anchors)) * 1e3


def diff(old: Union[str, Path, CadModel], new: Union[str, Path, CadModel], *, parts: str = "part", key: Key = None, **read: Any) -> CadDiff:
    """Pairs the parts of two exports of one design and says what changed::

        print(bt.cad.diff("sample.step", "sample_later.step", parts="body", key=r"_rev\\d+.*"))
        # sample_later.step against sample.step: 13 bodies (were 13) — 8 unchanged, 3 moved, 1 reshaped, 0 renamed, 1 added, 1 removed
        #   removed:
        #     base/CBM6-12/body
        #   added:
        #     E3Z-T61 sensor/body
        #   moved:
        #     スライド/…  60.0 mm   x3
        #   reshaped:
        #     base/天板 A5052 t10/body

    `parts` is what is compared — `"part"`, or `"body"` where the CAD keeps
    its parts as bodies. `key` is `load_step`'s: what to take off the names
    before they are compared. `old` and `new` are files (read through the
    cache; `read=` arguments go to `read_step`) or what `read_step` returned.

    No one key says "the same part" across two exports — names repeat,
    a note in a parent's name breaks every path below it, bolts share a
    shape and things move — so the pairing goes in steps, each over what
    the one before left: the same names from the unit down (where several
    share them, the nearest first); the same name under another parent; the
    same shape in the same place; the same shape, where there is one of it
    on each side. What is left is `removed` and `added`. A pair is `moved`
    past a tenth of a millimetre, `reshaped` when its face count or its
    extents differ, `renamed` when its scene name is no longer the same."""
    if parts not in ("part", "body"):
        raise ValueError(f"parts={parts!r} — \"part\" or \"body\"")
    before = old if isinstance(old, CadModel) else read_step(old, **read)
    after = new if isinstance(new, CadModel) else read_step(new, **read)
    a, b = _entries(before, parts, key), _entries(after, parts, key)
    left_a, left_b = set(range(len(a))), set(range(len(b)))
    pairs: list[tuple[int, int, str]] = []

    def match(key_of, by: str, *, unique: bool = False) -> None:
        """Pairs what is left by a shared key: within one key, the nearest first."""
        groups_a: dict[Any, list[int]] = {}
        groups_b: dict[Any, list[int]] = {}
        for i in sorted(left_a):
            groups_a.setdefault(key_of(a[i]), []).append(i)
        for j in sorted(left_b):
            groups_b.setdefault(key_of(b[j]), []).append(j)
        for k, mine in groups_a.items():
            theirs = groups_b.get(k)
            if not theirs or (unique and (len(mine) > 1 or len(theirs) > 1)):
                continue
            candidates = sorted((_apart(a[i], b[j]), i, j) for i in mine for j in theirs)
            for _, i, j in candidates:
                if i in left_a and j in left_b:
                    left_a.discard(i)
                    left_b.discard(j)
                    pairs.append((i, j, by))

    match(lambda e: e.key, "name")
    match(lambda e: e.own, "name")
    match(lambda e: (e.shape, e.place), "place")
    match(lambda e: e.shape, "shape", unique=True)

    out = CadDiff(before.name, after.name, parts)
    for i, j, by in sorted(pairs, key=lambda p: p[1]):
        moved = _apart(a[i], b[j])
        out.changes.append(Change(
            old=a[i].target, new=b[j].target, name=b[j].name, was=a[i].name if a[i].name != b[j].name else None,
            moved_mm=round(moved, 2) if moved > _PLACE_MM else 0.0, reshaped=a[i].shape != b[j].shape, by=by,
        ))
    out.changes.extend(Change(old=a[i].target, new=None, name=a[i].name) for i in sorted(left_a))
    out.changes.extend(Change(old=None, new=b[j].target, name=b[j].name) for j in sorted(left_b))
    return out

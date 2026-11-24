# converter_case — the part of the die casting examples

An EV DC-DC converter case and the tooling made from it, as closed
meshes (OBJ + `converter_case.mtl`, metres). All of them share the part's
frame: origin at the centre of the finished sealing face, +Z out of the
opening (the moving die's side), +X along the long side, −Y toward the
shot sleeve.

| file | what it is |
| --- | --- |
| `design.obj` | the finished part: faced, drilled (machined faces are a material of their own) |
| `op10.obj` | the part as its first operation leaves it: the sealing face, the flange's holes and the board bosses machined, the mounting pads and ports still as cast |
| `as_cast.obj` | the part as the die leaves it: 0.8 mm on the sealing face, 0.5 mm on boss tops, pads and ports, no holes |
| `trimmed.obj` | `as_cast` with the 0.6 mm stubs the trim press leaves at the gates |
| `shot.obj` | what the machine ejects: the casting with biscuit, runners, gate, overflows and chill vents |
| `returns.obj` | what the trim press cuts off (`shot` less `trimmed`) |
| `die_fixed.obj`, `die_moving.obj` | the die halves — 640 x 640 mm blocks, 290 and 250 mm thick — with the shot subtracted |
| `trim_nest.obj` | the trim press's lower die |

The drawing — every dimension — is `examples/casting/_converter_case.py`;
`scripts/bake_converter_case.py` builds the solids from it and writes
these files. The examples only read them, and measure what they verify
(weight, projected area) off them with `bt.casting.measure`.

```bash
uv run --no-project --python 3.12 --with manifold3d==3.5.3 --with numpy \
    python scripts/bake_converter_case.py            # re-bake
uv run --no-project --python 3.12 --with manifold3d==3.5.3 --with numpy \
    python scripts/bake_converter_case.py --check    # compare with these files
```

## Provenance

The shape is this project's own design, under the repository's license.
It is drawn to the *figures* UBE Machinery publishes for
a converter-case test die on an 850 t machine — W320 x H200 x D100 mm,
3.0–3.5 mm walls, 1,960 g as cast, 3,340 g poured, 936 cm² projected, a
gate ratio of 13.9 on a 100 mm sleeve
([technical report, 2025](https://www.ubemachinery.co.jp/company/rd/pdf/diecast/202507-2_21.pdf)) —
and not to that die's shape, which is not reproduced here. The bake
prints the meshes against those figures (as cast 1.964 kg, shot 3.348 kg,
931.6 cm²), and `python/tests/test_converter_case.py` holds them there.

The gating (runner, gate, overflows, chill vents) is a representative
layout sized to those totals. It is not a casting plan: nothing here says
the die would fill.

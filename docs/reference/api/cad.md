# CAD import (`bt.cad`)

A STEP assembly as pictures and part records under the CAD's own names,
and a report of what changed when the design is exported again. The file
is read by a CAD kernel in a process of its own, once per file
(`pip install botrail[cad]`). See [STEP import](../../guides/step-import.md).

```python
print(bt.cad.inspect("machine.step").summary())                # the text alone: parts, bodies, how names are written

machine = bt.cad.load_step(scene, "machine", "machine.step",   # one mesh per unit, one record per part
                           up="+y", stand=True, key=r"_rev\d+.*")
machine.identify(scene, "CBM6-12*", manufacturer="MISUMI", model="CBM6-12", category="fastener.bolt")

print(bt.cad.diff("machine_rev1.step", "machine.step"))        # moved, reshaped, renamed, added, removed
machine = bt.parts.rebuild(scene, "machine")                    # the file as it is now; .changes is the report
```

::: botrail.cad

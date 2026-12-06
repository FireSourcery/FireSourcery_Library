# Findings

What we measured or learned, dated: harness runs, build and size comparisons, codegen probes,
source reads. Findings are the evidence behind [../Decisions/](../Decisions/README.md). A later
finding may supersede an earlier one; say so in both.

---

## Entry shape

`YYYY-MM-DD_Title.md`, so the folder reads in order.

```markdown
# Title

**Question** — what we wanted to know.
**Method** — the harness, build, probe or source; enough to run it again.
**Result** — the numbers.
**Conclusion** — what it means, and which decisions it bears on.
```

---

## Records

| Record | About |
|---|---|
| [2026-10-18_StatorModelChecks.md](2026-10-18_StatorModelChecks.md) | The stator model layer, built standalone before any integration, matched a float plant to within its quantization once the caller filters i and v alike, and the observer's two SMO step orders emit the same correction. |
| [2026-10-20_AlignasPerDeclarator.md](2026-10-20_AlignasPerDeclarator.md) | `alignas(4) T a, b;` aligns every declarator in the list, not the pair, so each `fract16_t` declared that way takes 4 bytes. |
| [2026-11-22_StructSemanticsPriorArt.md](2026-11-22_StructSemanticsPriorArt.md) | The shape/meaning split behind [StructSemantics.md](../Principles/StructSemantics.md) and its same-shape, distinct-type rule are 1972–1989 prior art; the kind table and binding the kind to the type have no stated precedent in the sources reviewed. |

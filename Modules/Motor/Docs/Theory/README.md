# Theory

Facts that remain true regardless of implementation: the physics and math the motor code rests on,
such as a motor model, a derivation or a definition. The test is whether the note would still be
true if the code were rewritten (the owner, 2026-12-20). A note that explains a choice made in
this code is [Design](../Design/README.md).

---

## Entry shape

One file per topic, named for what it is (`PhaseInductance.md`), with its figure beside it under
the same name.

```markdown
---
type: theory
---

# <Topic>

The fact, in a sentence, under no heading; the index quotes it.

## <Sections>
The model, the derivation, the definitions: each under a heading that names it (`## Mechanism`, `## Model`).

## In code
Optional. Where the code holds or uses the result, by path. The fact does not depend on it.

## Source
The published model or derivation, or the owner's definition with its date.
```

The fields are derived from the general form in the entry contract, [Docs/README.md](../../../../Docs/README.md#entry-contract); the
shape has no published source. The script behind a computed figure goes in
[Simulation/](../Simulation/README.md). `PhaseInductance.md` was written before this shape and takes
its front matter and fields when next touched.

---

## Written

| File | Fact |
|---|---|
| [PhaseInductance.md](PhaseInductance.md) | Ld, Lq and Ls are each phase A's inductance in a different circuit: Ls is phase A alone, terminal to neutral with B and C open; Ld and Lq are phase A with B and C returning its current, the rotor's d or q axis on A. |

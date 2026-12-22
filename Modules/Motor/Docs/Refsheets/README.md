# Refsheets

Sheets a reader looks things up on: a convention, a set of values, a map. The folder is named for
the format and the content (the owner, 2026-12-19). A sheet states what is the case, densely, in
tables, lists and a figure. It carries no history and no reasoning, and links to the
[Design](../Design/README.md) note that has the why.

Two tests place a sheet here:

| The sheet | Otherwise |
|---|---|
| belongs to no one feature | A feature's own sheet stays in that feature's Design folder, beside the notes that explain it (`Design/Sensorless/Sensorless.md`). This tie-break is not the owner's; it follows where the owner put Sensorless |
| covers more than one source file | What a single source file or folder does is described in an `.md` beside it |

---

## Entry shape

One file per sheet, named for what it covers (`PwmConvention.md`).

```markdown
---
type: refsheet
---

# <Topic>

What the sheet covers, in a sentence, under no heading; the index quotes it. Links to the notes
that explain it follow.

## <Sections>
The content, densest first: a table, a list or a figure, each under a heading that names it
(`## Duty`, `## Counter events`). Code is named by identifier.

## Source
Optional. What the sheet was derived from, dated: the call chains, a script, a published convention.
```

The shape follows Diátaxis's reference, which describes and does not explain (diataxis.fr). The
entry contract is in [Docs/README.md](../../../../Docs/README.md#entry-contract). The sheets here were written before this
shape and gain front matter when next touched. The board project keeps its own sheets in a folder
of the same name.

---

## Written

| File | Covers |
|---|---|
| [ControlCycleDataFlow.md](ControlCycleDataFlow.md) | One control cycle of the current loop, from the ADC's counts to the PWM compare registers, one lane per thread: which `FOC_T` / `Motor_Context_T` field holds each value and in what unit. |
| [DependencyGraph.md](DependencyGraph.md) | Include graph of the `Motor/Motor` and `Motor/MotorController` headers. |
| [PwmConvention.md](PwmConvention.md) | The convention the motor layer writes duties in, and the counter events it relies on. |
| [SpeedUnits.md](SpeedUnits.md) | The motor holds an electrical speed in two units: speed pu, a fraction of the speed base, which the back-EMF sets, and angle dt, the electrical angle per control period. |
| [ThreadOwnership.md](ThreadOwnership.md) | Every `Motor_Context_T`, `FOC_T` and `MotorController_Context_T` field that one thread writes and another reads: the writer's context, the reader, the field's width, and whether the store is one word. |

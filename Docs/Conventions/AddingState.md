---
type: convention
---

# Adding State

A struct gains a field only when no data it already has can carry the fact: a condition is derived from a value already held, a flag the capture already consumes, or the state machine's structure.

## Backed by

A principle to write: one authoritative copy of each fact (DRY, Hunt and Thomas, *The Pragmatic Programmer*, 1999). [ConfigStateRef.md](../Design/ConfigStateRef.md) applies it to Config; this applies it to runtime state.

## Instead of

A mark, flag or counter added beside the data that already says the same thing.

## Instance

`EmfObserver_IsIndeterminate` ([Modules/Motor/Motor/Stator/EmfObserver.h](../../Modules/Motor/Motor/Stator/EmfObserver.h)) reads the PLL magnitude against `MagFloor`; no stored flag.

## From

The owner, 2026-11-05: removed a write mark (`IsFocWritten`) and an uncorrected-cycle counter added for the sensorless correction, then stated the rule with the PASSIVE fixes.

## Cases

The sources, in the order they are tried:

| # | Derive from | Replaces | Instance |
|---|---|---|---|
| 1 | A value already held: a predicate over it | an `Is*` field beside the value | `EmfObserver_IsIndeterminate`: \|ê\| ≤ `MagFloor`, from `AnglePll_IsIndeterminate` |
| 2 | A flag the capture already consumes | a write mark set by the writer and cleared by the reader | |
| 3 | The state machine's structure: a state or substate, and the state timer | a mode flag, or a count kept in sensor state | `SENSORLESS_COAST`, a PASSIVE substate; `Motor_Sensorless_StartUpState` reads `ControlTimerBase` ([Motor_Sensorless.c](../../Modules/Motor/Motor/RotorSensor/Sensorless/Motor_Sensorless.c)) |
| 4 | None of these: a new field | | the proposal says why it is essential, and the owner decides |

- **One-shot progress lives in its owner.** A calibration step or a count to N belongs to the state machine or timer that runs the procedure, not to a flag or accumulator in ISR-hot sensor state, unless every consumer on the pulse path needs it.
- **On/off and yes/no.** A `bool` is never the field: [BooleanState.md](BooleanState.md).

## Why

- A field that restates existing data is a second copy. Every writer has to keep it in step, and the two drift apart when one is missed.
- A derived predicate reads as the condition itself (`Magnitude <= MagFloor`). A stored flag hides the condition behind the code that sets it.
- A state already holds the time spent in it. Counting the same time in a sensor struct puts workflow state on the ISR path and duplicates the state timer.

Rejected instances: `IsFocWritten`; the uncorrected-cycle counter of the sensorless correction (both 2026-11-05).

Related: [AddingLogic.md](AddingLogic.md), the same rule for logic; [BooleanBlindness.md](../Principles/BooleanBlindness.md).

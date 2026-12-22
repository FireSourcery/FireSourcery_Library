---
type: design
status: open
---

# Config, State, Ref

`Config_T` is the storage boundary, and only a hardware module has one: each persisted value has one writable copy there, in the form the control loop runs on, and a module with no hardware takes its parameters as a `Tuning_T` that a Config nests.

**From** — the owner. The storage boundary at the hardware module layers is on trial from 2026-12-21, with `PID_Tuning_T` its first instance; the rest is settled.

## Quick Reference

| Kind | Holds | Lives in | Written by |
|---|---|---|---|
| `Module_Config_T` | persisted values, declarative: read back as written | a hardware module: its NVM partition, and the working copy its runtime holds | the user, the protocol, an NVM load |
| `Module_Tuning_T` | the parameters of a module with no hardware | a member of a hardware module's `Config_T` | through that Config |
| Ref: derived fields, or a `Module_Ref_T` | the forms a runtime computes from a Config | the runtime that runs them | Init/Reinit only |
| State | what the module steps | the runtime | its module |

- **One writable copy** of each persisted value, at the address its NVM partition maps.
- **The stored form is the runtime form**, a `fract16_t` or ADC counts: nothing converts it on the device, in the loop or at Init.
- **Several runtime forms of one fact** are the exception: the device stores their one source and derives each form in Init/Reinit.
- **Violation:** `PID_T` still holds a second copy of its tuning.

## Storage Boundary

### Where a Module's Parameters Are Stored, by Layer

| The module | Its parameters are | Persisted | In code |
|---|---|---|---|
| binds hardware: `Motor`, `Transducer`, `Peripheral` | a `Module_Config_T` | as an NVM partition | `Motor_Config_T`, `VBus_Config_T`, `Encoder_Config_T`, `Hall_Config_T` |
| has no hardware: `Math`, `Framework`, an algorithm such as FOC | a `Module_Tuning_T`, or a Ref its caller builds | only as a member of a hardware module's `Config_T` | `PID_Tuning_T` at `Motor_Config_T.PidSpeed` and `.PidI`; `AnglePll_FilterTuning_T` and `PID_Tuning_T` in `EmfObserver_Config_T` |

The layers are those of [ARCHITECTURE.md](../../ARCHITECTURE.md#layers).

#### The hardware module holds the one source that the algorithms run forms of.
`Motor_Config_T` holds one `LqInv`, in `Motor_Electrical_T`. FOC runs it as `Lq` at the turn base, and the observer's winding runs it as `L` at the rad base and as `G`, 1/L. A `Config_T` on each algorithm would persist those forms one by one, free to disagree. At the hardware module the fact is written once, and each algorithm receives its form at Init ([What the Device Stores](#what-the-device-stores)).

#### A module with no `Config_T` cannot hold the second copy.
The duplication takes a runtime that holds its own `Config_T` and another `Config_T` that nests it ([Duplication Conditions](#duplication-conditions)). A `Tuning_T` has no partition and no var interface of its own: it is written through the Config that nests it, and its module's runtime holds what it derives from it.

## What the Device Stores

### What Is Stored, by the Value's Runtime Forms

| The value has | The device stores | Converted on the device | Computed by |
|---|---|---|---|
| one runtime form | that form | never | the app, from the user's figure |
| several runtime forms | the one source they derive from | once per form, in Init/Reinit | the device |

#### The stored form is the form the control loop runs on.
A current limit is stored per unit (`ILimitMotoring_Pu`), an input's rest point in ADC counts (`UserAIn_Config_T.AdcZero`). Nothing converts the value in the loop or at Init, and the device adds no rounding of its own: the one conversion from the user's figure is the app's. The user's units are the app's, so no speed is stored in rpm. `Motor_Electrical_T` stores 1/ψ as `PsiInv` [angle16/s / V]; Kv, rpm and µH are views at the user boundary.

#### The app computes what it can, so the device's concern is execution.
The remote app holds the user's figures and the same conversions, so it can, in principle, compute any derived configuration. The split is [InformationExpert.md](../Principles/InformationExpert.md): execution is the device's question; units and presentation are the app's.

#### Several runtime forms of one fact derive from one stored source, on the device.
Here deriving at Init is required, not a convenience. Written one by one from the app, the forms could disagree after a partial write or a write from an older app, and a form computed from another form's rounded value loses bits the source still has. The device keeps the source and derives every form from it.

| Source | Forms derived from it |
|---|---|
| `LqInv` | FOC's `Lq` at the turn base (`Motor_Lq_PuTurn`, in `Motor_FOC_InitParams`); the winding's `L` at the rad base and `G`, 1/L (`g_l_pu_turn`), both from the one `l_turn` in `Stator_Winding_Init` |
| `PsiInv` | FOC's ψ (`Motor_Psi_PuTurn`, in `Motor_FOC_InitParams`); the speed base (`Motor_SpeedBase_AngleFreq`); the rated speed (`Motor_Speed_AngleFreqOfVBus`) |
| `IfwLimit` | `Motor_FieldWeakening_IdLimit` and `Motor_FieldWeakening_IqLimit` |

## Duplication Conditions

Two writable copies appear when both hold:

1. a runtime struct holds its `Config_T`, and
2. another `Config_T` nests that `Config_T`.

Break either one. The storage boundary says which: a hardware module holds its `Config_T` and its Configs do not nest (Option 1); a module with no hardware has no `Config_T` to hold (Option 2). Breaking neither is the bug class: the var interface writes one copy, NVM saves the other (VBus before 2026-10, `VBus_T.Config.MonitorConfig` and `VBus_T.MonitorState.Config`).

## Option 1 — Configs Do Not Nest (Flat Partitions)

The runtime struct holds its own `Config_T`, which is its NVM partition. A composite holds sibling runtimes, each with its own partition.

```c
typedef struct VBus
{
    VMonitor_State_T MonitorState;  /* holds the monitor partition, MonitorState.Config */
    VBus_Config_T Config;           /* VSupplyNominal_V, derate floors */
    ...
}
VBus_T;

void VBus_InitMonitor(VBus_T *, const VMonitor_Config_T *);  /* per partition: load, Reinit */
void VBus_InitBase(VBus_T *, const VBus_Config_T *);
void VBus_Reinit(VBus_T *);                                  /* derive from both held partitions */
```

- Config functions take one `Config_T` and do not re-derive. The caller re-derives (`VBus_Reinit`).
- An invariant across partitions is on the runtime holding both: `VBus_Config_Set(VBus_T *, id, value)` re-anchors the monitor thresholds when VSupplyNominal is written, after `VBus_ConfigId_Set(VBus_Config_T *, ...)`.
- Validity is per partition: `VBus_Config_IsValid`, `VBus_MonitorConfig_IsValid`.
- A runtime never holds a pointer to its Config. One layer doing the NVM mapping is enough; decomposing collaborators further to avoid a copy (splitting the `Hysteresis_T` thresholds) was rejected as unwieldy layers.
- Derivations across partitions make the Init order matter. The VBus derate slopes divide by monitor threshold spans, so the monitor partition loads first.
- Used by: VBus, VMonitor, HeatMonitor, Hall, Encoder.

### Overlap Between Standalone Modules

A module that operates on its own keeps its whole Config, even when the composite holding it also holds the source of a field. The composite overrides that field from its source on every init. The module's copy is a mirror: persisted with it, rewritten on load, and authoritative only when the module runs standalone.

| Mirror | Source | Overridden in |
|---|---|---|
| `[VMonitor_Config_T]` `.Nominal` | `[VBus_Config_T]` `.VSupplyNominal_V` | `VBus_Reinit` |
| `[Encoder_Config_T]` `.AngleFreqBase` | `[RotorSensor_UnitRef_T]` `.AngleFreqBase / .PolePairs` | `Encoder_RotorSensor_InitUnits` |

Keep the overlap to a field or two. More overlap means the composite is re-implementing the module.

## Option 2 — Runtime Holds a Ref, Not a Config

The `Config_T` tree nests freely and lives with its owner or the NVM layer. The runtime struct holds only what is derived from it, re-derived on init and on write.

```c
typedef struct Motor_Config { Motor_Electrical_T Electrical; Motor_FieldWeakeningTuning_T FieldWeakening; ... } Motor_Config_T;   /* persisted */
typedef struct FOC { FOC_Electrical_T Electrical; FOC_FieldWeakeningTuning_T FieldWeakening; fract16_t IdFw; ... } FOC_T;    /* derived, no Config */

void Motor_FOC_InitParams(Motor_T *);  /* Foc.Electrical from Motor_Electrical's tick views, Foc.FieldWeakening from the tuning, the observer's winding via EmfObserver_InitWinding */
```

- Hold the derived fields directly. A separate `Ref_T` earns its place only for a collective property or chunked operation, as `FOC_Electrical_T` passed whole to FOC, or to set fixed-after-init tuning apart from live state, as `FOC_FieldWeakeningTuning_T` beside the integrator `IdFw`.
- Raw values the runtime needs as stored are read from the Config at the call site, not copied into the Ref.
- A runtime that takes per-unit values holds no base. The model returns per-unit values in its own terms, the composite that holds both assembles the Ref, and the runtime derives its own coefficients: Motor_Electrical's tick views into `FOC_Electrical_T` in `Motor_FOC_InitParams`, Lq into the observer's winding and gain in `EmfObserver_InitWinding`. The model header names no algorithm type.
- Used by: FOC, which has no Config. PID in part: `Motor_Config_T` nests its `PID_Tuning_T` (`PidI` shared by Iq and Id), and `PID_T` derives `Kp` and `KiPerTick` from it, but still holds a copy ([Violations](#violations)). Available for AngleCounter (caller-built `AngleCounter_Ref_T`, nothing persisted).

## Choosing

| Runtime needs from its config | Option |
|---|---|
| values as stored | 1, flat partition held by the runtime |
| a transform of them, or one config shared by several runtimes | 2, Ref held by the runtime |
| parameters, and the module has no hardware | 2, its `Tuning_T` nested in a hardware module's Config |

```mermaid
flowchart LR
    NVM1["NVM partition"] -- load --> C1["Runtime.Config"]
    C1 -- Reinit --> D1["Runtime derived state"]
    W1["Var write"] --> C1

    NVM2["NVM partition"] -- load --> C2["Owner Config tree"]
    C2 -- Init/Resolve --> R2["Runtime Ref"]
    W2["Var write"] --> C2
```

## Config Interface

- `Module_ConfigId_Get/Set` take `Module_Config_T *`. The holder writes, then re-derives (`VMonitor_ConfigId_Set` = `RangeMonitor_ConfigId_Set` + `RangeMonitor_InitFrom`).
- The id-keyed functions (`Module_ConfigId_T` and the `Get/Set` that switch on it) serve the protocol mapping only. Internal callers use a typed setter: calibration commits through `UserAIn_SetAdcZero`, not `UserAIn_Config_Set(..., USER_AIN_ZERO_ADCU, ...)`.
- Derivation never overwrites a value the user set. Invalid thresholds resolve the mode to DISABLED, `Config.IsEnabled` keeps what was written. A mirror field is the exception, rewritten from its source (above).
- On/off is a mode on an enum, not a dedicated `bool`, unless a value that already bounds the logic carries it as its 0 ([BooleanState.md](BooleanState.md)). The poll `switch`es on it, and a runtime hold is one more state, never a Config write (written to Config, it would persist on the next NVM save):

```mermaid
stateDiagram-v2
    [*] --> DISABLED
    DISABLED --> ACTIVE: InitFrom, enabled and valid
    ACTIVE --> DISABLED: InitFrom, disabled or invalid
    ACTIVE --> PAUSED: Pause
    PAUSED --> ACTIVE: Resume, or InitFrom
    PAUSED --> DISABLED: InitFrom, disabled or invalid
```

  `[RangeMonitor_Mode_T]`, held as `RangeMonitor_T.Mode`. Same shape as `[Monitor_Mode_T]` (DISABLED on the direction), `[Timer_Mode_T]` (DISABLED, STOPPED) and `[UserDIn_Mode_T]`.
- An argument bundle that is never persisted is not a Config. Pass the built Ref (`AngleCounter_InitFrom(p_counter, AngleCounter_Ref(fs, cpr, base))`).

## Violations

### Code That Breaks the Storage Boundary

| Where | What | Waits on |
|---|---|---|
| `PID_T.Tuning` | a second writable copy beside `Motor_Config_T.PidSpeed` and `.PidI`: `_Motor_Tuning_SetSpeedKp` and `_Motor_FOC_Tuning_SetIKp` write both by hand | the gain bounds checked at the Config: `PID_InitFrom` clamps into its own copy today, and `PID_GetKp_Fixed32` reads that copy back |

## Alternatives

| Alternative | What it was | Why not | Reopens when |
|---|---|---|---|
| A `Config_T` on every module | `PID_Config_T`, held by `PID_T` and nested in `Motor_Config_T` | both duplication conditions at once, under a name that claims a partition the module does not have | a `Math` or `Framework` module is persisted on its own, under no hardware module |
| `PID_Coeffs_T` | the other name offered for `PID_Tuning_T` | `Coeffs` already names a part's curve constants (`Thermistor_Coeffs_T`); a gain is chosen by tuning a loop, as in `AnglePll_FilterTuning_T` | PID stores the per-tick gains it runs |

## Open

- **The trial itself:** PID is its one instance. Dropping the copy in `PID_T` is the test of whether a module runs from a `Tuning_T` it does not hold.
- **Which side of the boundary:** `Socket_Config_T` is in `Framework`, NVM backed and written through the socket's own protocol. `EmfObserver_Config_T` belongs to an algorithm and loads as the sensorless sensor's partition. Neither is ruled.
- **PID's stored form:** `PID_Tuning_T` holds Q17.15 gains per second, converted to `fract16e_t` per tick at Init, which is not the form the loop runs on: [FixedPoint.md](../Conventions/FixedPoint.md#open), Open.
- **A user unit in a Config:** `VBus_Config_T.VSupplyNominal_V` is in volts: [StructSemantics.md](../Principles/StructSemantics.md), Implications.

## Source

- **One writable copy:** Don't Repeat Yourself (Hunt and Thomas, *The Pragmatic Programmer*, 1999).
- **The storage boundary:** the Aggregate (Evans, *Domain-Driven Design*, 2003, ch. 6): a cluster of objects stored and loaded as one unit through its root, which alone has a repository and keeps the invariants across its members.
- **A controller that takes its parameters and stores nothing:** AUTOSAR CP R22-11, *Specification of Extended Fixed Point Routines*, §8.5.3.1: the caller holds `Efx_ParamPI_Type` and `Efx_StatePI_Type` and passes both to `Efx_PITyp1Calc`.
- **The stored form is the form the code consumes:** AUTOSAR and ASAM A2L, cited in [StructSemantics.md](../Principles/StructSemantics.md).
- **Where this differs:** Evans draws the boundary around an invariant; here it is drawn by layer, at the modules that bind hardware.

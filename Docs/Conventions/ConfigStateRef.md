---
type: convention
---

# Config, State, Ref

`Config_T` is declarative data: persisted, written by the user or protocol, read back as written. Runtime state is a separate concern. Each persisted value has **one writable copy**, at the address its NVM partition maps. Anything else derived from it is written only by an Init/Reinit.

## What the device stores

The remote app can, in principle, compute any derived configuration: it holds the user's figures and the same conversions. It computes as much of it as it can, so that the device's concern is execution. Config holds each value in the form the control loop runs on, and the user's units are the app's: no speed is stored in rpm. `Motor_Electrical_T` stores 1/ψ as `AngleFreqPerVolt` [angle16/s / V], which `MOTOR_VAR_ELECTRICAL_PSI` writes raw; Kv, rpm and µH are views at the user boundary.

The exception is a user value that several derived values come from. The device keeps that value and derives the rest itself, so the derived values stay consistent with each other. Written one by one from the app, they could disagree after a partial write or a write from an older app.

| A user value gives | Computed by | The device stores |
|---|---|---|
| one value the device runs on | the app | that value |
| several | the device, in Init/Reinit | the user value, in its stored form |

- `AngleFreqPerVolt` gives FOC's ψ (`Motor_Psi_PuTurn`, in `Motor_FOC_InitParams`), the speed base (`Motor_SpeedBase_AngleFreq`) and the rated speed (`Motor_Speed_AngleFreqOfVBus`).
- `IfwLimit` gives both `Motor_FieldWeakening_IdLimit` and `Motor_FieldWeakening_IqLimit`.

The split is [InformationExpert.md](../Principles/InformationExpert.md): execution is the device's question; units and presentation are the app's.

## Duplication conditions

Two writable copies appear when both hold:

1. a runtime struct holds its `Config_T`, and
2. another `Config_T` nests that `Config_T`.

Break either one. Breaking neither is the bug class: the var interface writes one copy, NVM saves the other (VBus before 2026-10, `VBus_T.Config.MonitorConfig` and `VBus_T.MonitorState.Config`).

## Option 1 — Configs do not nest (flat partitions)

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

### Overlap between standalone modules

A module that operates on its own keeps its whole Config, even when the composite holding it also holds the source of a field. The composite overrides that field from its source on every init. The module's copy is a mirror: persisted with it, rewritten on load, and authoritative only when the module runs standalone.

| Mirror | Source | Overridden in |
|---|---|---|
| `[VMonitor_Config_T]` `.Nominal` | `[VBus_Config_T]` `.VSupplyNominal_V` | `VBus_Reinit` |
| `[Encoder_Config_T]` `.AngleFreqBase` | `[RotorSensor_UnitRef_T]` `.AngleFreqBase / .PolePairs` | `Encoder_RotorSensor_InitUnits` |

Keep the overlap to a field or two. More overlap means the composite is re-implementing the module.

## Option 2 — Runtime holds a Ref, not a Config

The `Config_T` tree nests freely and lives with its owner or the NVM layer. The runtime struct holds only what is derived from it, re-derived on init and on write.

```c
typedef struct Motor_Config { Motor_Electrical_T Electrical; Motor_FieldWeakeningTuning_T FieldWeakening; ... } Motor_Config_T;   /* persisted */
typedef struct FOC { FOC_Electrical_T Electrical; FOC_FieldWeakeningTuning_T FieldWeakening; fract16_t IdFw; ... } FOC_T;    /* derived, no Config */

void Motor_FOC_InitParams(Motor_T *);  /* Foc.Electrical from Motor_Electrical's tick views, Foc.FieldWeakening from the tuning, the observer's winding via EmfObserver_InitWinding */
```

- Hold the derived fields directly. A separate `Ref_T` earns its place only for a collective property or chunked operation, as `FOC_Electrical_T` passed whole to FOC, or to set fixed-after-init tuning apart from live state, as `FOC_FieldWeakeningTuning_T` beside the integrator `IdFw`.
- Raw values the runtime needs as stored are read from the Config at the call site, not copied into the Ref.
- A runtime that takes per-unit values holds no base. The model returns per-unit values in its own terms, the composite that holds both assembles the Ref, and the runtime derives its own coefficients: Motor_Electrical's tick views into `FOC_Electrical_T` in `Motor_FOC_InitParams`, Lq into the observer's winding and gain in `EmfObserver_InitWinding`. The model header names no algorithm type.
- Used by: FOC, which has no Config. Available for PID (Kp to gain and shift; `PidI` shared by Iq and Id) and AngleCounter (caller-built `AngleCounter_Ref_T`, nothing persisted).

## Choosing

| Runtime needs from its config | Option |
|---|---|
| values as stored | 1, flat partition held by the runtime |
| a transform of them, or one config shared by several runtimes | 2, Ref held by the runtime |

```mermaid
flowchart LR
    NVM1["NVM partition"] -- load --> C1["Runtime.Config"]
    C1 -- Reinit --> D1["Runtime derived state"]
    W1["Var write"] --> C1

    NVM2["NVM partition"] -- load --> C2["Owner Config tree"]
    C2 -- Init/Resolve --> R2["Runtime Ref"]
    W2["Var write"] --> C2
```

## Config interface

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

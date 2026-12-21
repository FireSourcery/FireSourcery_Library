---
type: design
---

# Enum Ids

A function or a struct is selected by its pointer, not by an enum id that a `switch` or a table maps back to it; an id stays only where its value is fixed from outside, and it is resolved to the pointer once, where it enters.

**From** — the owner's ruling, 2026-12-18: a preference, with the fixed-value exception. `Motor_Traction.c` breaks it for now ([Violations](#violations)).

## Quick reference

| An enum id would | Instead | In code |
|---|---|---|
| mark a type: say which variant a struct is | the `const` struct is the variant, and its pointer the identity | `State_T *`, compared by pointer; `NvMemory_OpControl_T *` |
| name a function: a `switch` maps it to a call | pass or store the function | the visitors given to `ApplyUpUntil`; `START_CMD`, `FORCE_ALIGN` |
| name a struct: a table maps it to an instance | hold the pointer | `p_OpControl`, `p_ReqActive`, `p_ActiveSensor` |
| carry a value fixed from outside | **the exception**: keep the enum, resolve it once | `MotPacket_Id_T`, through the `PROTOCOL_REQ` table |

- **Not an id:** an enum whose enumerators are the values themselves, such as a mode a poll reads or a named quantity ([Enums that stay](#enums-that-stay)).
- **A uniform private signature** with slots some targets ignore is accepted, and already written up: [ParameterizedFunction.md](../Patterns/ParameterizedFunction.md), behind the API.
- **A passed function folds** into its caller at `-O2` and `-O3`, and stays an indirect call at `-Os` and `-O0`.
- **Violations:** seven `switch`es over three mode enums in `Motor_Traction.c`, waiting on a unified interface.

## Selection by pointer

### What an id adds over the pointer

| | Enum id | Pointer |
|---|---|---|
| **Names for the thing** | two: the function and its id | one |
| **To add one** | the enumerator, and a `case` in every `switch` on it | the function; the routine that takes it is untouched |
| **The shared routine** | lists every behavior and depends on each | knows a signature |
| **A missing `case`** | compiles, and reads as the default | cannot occur: there is no map |
| **At run time** | a `switch` | an indirect call, folded where the pointer is constant and the level inlines |

#### The pointer already identifies the function or the struct.
An id is a second name for it, and a second name needs a map back. The map is a `switch` or a table that nothing ties to the enum, so the two are edited together by hand, and the compiler accepts them out of step.

#### A routine that takes the function stays closed.
`ApplyUpUntil` walks the state tree and calls what it is given. A new operation is a new function and one call: the loop is not edited and does not name it. Given an id, the loop would hold a `switch` over every operation. This is [OpenClosed.md](../Principles/OpenClosed.md) at the routine.

#### The preference is about where an edit lands, not about speed.
A `switch` can be the smaller and faster form. Its cost is that each new kind edits every function that switches on it.

## Fixed values

### What fixes an id's value

| Fixed by | Example |
|---|---|
| The wire | `MotPacket_Id_T` (`MOT_PACKET_PING = 0xA0U`), `MotVarId_T` |
| A standard | the CANopen object indexes behind `OD_Area_T` |
| NVM, or a host that writes the field | a Config mode such as `Config.SensorMode` |

The owner named the packet id. The other rows apply the same test, a value the program does not choose, and are this document's reading.

### Where a fixed id is resolved

| Id | Resolved | Then held as |
|---|---|---|
| `packet_id_t` off the wire | `_Protocol_SearchReqTable`, once per request | `Protocol_ReqState_T.p_ReqActive` |
| `Config.SensorMode` | `RotorSensor_Of(&SENSOR_TABLE, SensorMode)`, once at `Motor` init | `p_ActiveSensor` |
| a command `MotVarId_T`, such as `Motor_Var_OpenLoopCmd_T` | `_Motor_Var_OpenLoopCmd_Call`, once per write, in `Motor_Var.c` | not held: a call to the typed function, `Motor_OpenLoop_SetJog`; the state module declares no id |
| `State_T.ID` | never: it is only sent out | — |

#### The exception keeps the id, not a `switch` on it at each use.
The id crosses the boundary, one table maps it, and control flow runs on the pointer from there. `State_T` says so at its field: "Id for serialization", "control flow should remain on `State_T *`".

## Instances

### The state tree traversal

```c
/* The traversal takes the operation itself */
ApplyUpUntil(p_start, p_end, p_context, TransitionOfOutputVisitor, 0);

/* Not: an id the traversal maps back, with a switch inside the loop */
ApplyUpUntil(p_start, p_end, p_context, STATE_VISIT_TRANSITION_OF_OUTPUT, 0);
```

#### One loop serves every operation because it takes the operation.
In [_State_Node.c](../../Modules/Framework/StateMachine/_State_Node.c), three visitors (`AcceptInputVisitor`, `TransitionOfOutputVisitor`, `ExitVisitor`) reach `ApplyUpUntil` from five callers, each with its own bound.

#### The visitor type carries a slot each operation ignores.
`State_Visitor_T` takes `p_context` and `opt`; `AcceptInputVisitor` drops the first and `TransitionOfOutputVisitor` the second. An optional parameter is refused on an API. Here the type is file-`static`, so no caller sees a slot: [ParameterizedFunction.md](../Patterns/ParameterizedFunction.md), behind the API.

#### The pointer folds at `-O2` and `-O3`, and stays a call at `-Os`.

| Level | `ApplyUpUntil` and the visitors | Visitor reached by | `.text` of the file |
|---|---|---|---|
| `-O2`, `-O3` | folded into each `State_*` function | inlined code | 1316 B, 1448 B |
| `-Os` | out of line, one copy | an indirect call per node | 554 B |

A build at `-O0` inlines nothing. Folded, each API function carries its own copy of the loop. Measured on `_State_Node.c` alone: arm-none-eabi-gcc 15.2.1, Cortex-M0+ for the sizes and Cortex-M4 for the same result, `NDEBUG`, no LTO, `STATE_MACHINE_EXIT_FUNCTION_ENABLE` off.

### The NvMemory operation

```c
static NvMemory_OpControl_T FLASH_OP_WRITE =
{
    .START_CMD           = (HAL_NvMemory_StartCmd_T)StartCmdWritePage,
    .FINALIZE_CMD        = NULL,
    .PARSE_CMD_ERROR     = (HAL_NvMemory_MapStatus_T)ParseCmdErrorWrite,
    .UNIT_SIZE           = FLASH_UNIT_WRITE_SIZE,
    .FORCE_ALIGN         = nvmemory_align_down,
};
```

#### An operation is its `const` struct; there is no op id.
`SetWrite` hands `&FLASH_OP_WRITE` to `NvMemory_SetOpControl_Write`, and `NvMemory_SetOpControl` under it keeps the pointer as `p_OpControl`. `NvMemory_ProcOp_Blocking` then runs whatever is set: it calls `START_CMD`, `FINALIZE_CMD` and `PARSE_CMD_ERROR` and steps by `UNIT_SIZE`, with no `switch` over write, erase or verify. `Flash.c` has seven `START_CMD` targets, and an eighth would add a struct and its setter without touching the engine.

#### The direction of alignment is a function too.
`FORCE_ALIGN` holds `nvmemory_align_up` or `nvmemory_align_down`. Its comment names what was passed over: "alternatively as enum".

#### The `START_CMD` targets share one four-parameter type, and here nothing folds.
`StartCmdEraseSector` drops the data and the unit count, `StartCmdEraseAll` the address as well. The engine reaches them through a stored pointer, so the unused slots are real arguments at run time. The form is accepted for being private, not for being free.

## Violations

### The mode enums in `Motor_Traction.c`

| Enum | `switch`ed in | Count |
|---|---|---|
| `Traction_ThrottleMode_T` | `Motor_Traction_StartThrottleMode`, `_Traction_ApplyThrottleValue`, `_Traction_ApplyLeverValue` | 3 |
| `Traction_BrakeMode_T` | `Motor_Traction_StartBrakeMode`, `_Traction_ApplyBrakeValue`, `Motor_Traction_ApplyBrakeHold` | 3 |
| `Traction_ZeroMode_T` | `Motor_Traction_StartDriveZero` | 1 |

#### These are not exceptions; they wait on a unified interface.
The owner named `Motor_Traction_StartThrottleMode` and `_Traction_ApplyThrottleValue` as what not to do: they are this way only because the interface a mode presents is not decided, and mapping a function pointer directly is probably better than switching on the enum. The other rows have the same form.

#### A new mode edits every function in its row.
`_Traction_ApplyThrottleValue(p_motor, mode, userCmdThrottle)` also takes the mode as a parameter that picks the logic, on a header-declared function: the flag row of [ParameterizedFunction.md](../Patterns/ParameterizedFunction.md).

#### The mode enum itself stays, at Config.
`ThrottleMode` is a Config field a host writes through `TRACTION_CONFIG_THROTTLE_MODE`, so its value is fixed from outside. That keeps the id, not the `switch`es: it is resolved once, as `p_ActiveSensor` is. `Traction_InitFrom` carries the direction as two commented lines. What a map holds is the undecided interface.

```c
// p_traction->p_ThrottleDrive = &THROTTLE_MAPS[p_traction->Config.ThrottleMode];
// p_traction->p_BrakeDrive = &BRAKE_MAPS[p_traction->Config.BrakeMode];
```

## Enums that stay

| The enum is | Why it is not an id | Entry |
|---|---|---|
| a quantity's named values | converting is arithmetic, and nothing maps it back | [EnumNamedValues.md](../Patterns/EnumNamedValues.md) |
| a mode or state a poll reads, `DISABLED = 0` | it is the state itself, read in one `switch` | [BooleanState.md](../Conventions/BooleanState.md) |

## Open

- **The Traction interface:** what a throttle or brake map holds, and whether zero mode joins it.
- **One `switch` on an internal id:** whether it counts, or only a repeated one. The published test is repetition (Source).
- **Ids the receiver maps:** `state_input_t` selects a different function in each state's transition table, so a caller cannot hold the pointer. Presumably outside the preference; not ruled.
- **The `Motor_Var` getter tables:** a signature enum stored beside each getter is a type marker, and a generated wrapper per variable avoids it. Not decided.

## Source

- Replace Conditional with Polymorphism, and Replace Type Code with State/Strategy (Fowler, *Refactoring*, 1999). The second edition (2018) renames the smell Repeated Switches: one `switch` is tolerated, the same one in several functions is not.
- Operations structures as the kernel's method dispatch: Brown, "Object-oriented design patterns in the kernel, part 1", LWN, 2011.
- Resolving a fixed id once, in Linux: the IP protocol number indexes `inet_protos[]` once per packet (`net/ipv4/protocol.c`); a cpufreq governor is chosen by name and then held as `policy->governor`.
- Where this differs: the strategy is a bare function or a `const` struct, with no class around it, and the fixed-value exception with its resolve-once reading is this repo's.

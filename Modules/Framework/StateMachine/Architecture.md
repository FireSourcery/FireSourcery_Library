# State Machine Architecture

A hierarchical state machine stored as a parent-pointer tree of const `[State_T]` nodes in ROM. One pointer in RAM, `[StateMachine_Active_T].p_ActiveState`, is the leaf. The active configuration is the path from that leaf up to its root. There is no region array, no history state, and no heap.

Motor control is the reference user: PWM-thread periodic output, main-thread inputs, and substates mounted by other translation units onto a published root.

```mermaid
flowchart TB
    subgraph ROM["ROM — one machine, many instances"]
        M["StateMachine_Machine_T<br/>P_STATE_INITIAL<br/>TRANSITION_TABLE_LENGTH"]
        S["State_T nodes<br/>ENTRY LOOP NEXT<br/>P_TRANSITION_TABLE<br/>P_PARENT P_TOP DEPTH PATH_ID"]
        M --- S
    end

    subgraph RAM["RAM — per instance"]
        A["StateMachine_Active_T<br/>p_ActiveState<br/>SyncInputMask + SyncInputs, p_SyncNextState, InputSignal: allocated, unused today"]
    end

    SM["StateMachine_T<br/>P_CONTEXT · P_ACTIVE · P_MACHINE"]
    CTX["caller context<br/>Motor_T / MotorController_T"]

    SM --> CTX
    SM --> A
    SM --> M
    A -->|leaf pointer| S
```

`[StateMachine_T]` is a const handle. Behavior lives in the state nodes. Mutable machine state is the active pointer plus two input buffers, which no caller fills today (the sync input paths and the signal lock are available, not used). Domain state lives in `P_CONTEXT`, which every handler receives as `void *`.

---

## Layers

```mermaid
flowchart LR
    subgraph public["Public"]
        subgraph base["StateMachine.h"]
            INIT["called: Init"]
            FLATX["available, not used<br/>InputAsync / InputSync / SetInput<br/>ForceTransition / InvokeTransition"]
        end
        subgraph treeh["StateMachine_HSM.h, includes StateMachine.h"]
            API["called: Tree_Input / Tree_InputAsyncTransition<br/>Tree_InvokeTransition"]
            APIX["available, not used<br/>Tree_InputSyncTransition / Tree_SetInput<br/>Tree_InputRootFirst / Tree_InputRootOnly"]
        end
    end

    subgraph proc["Proc compositions"]
        OWN["called: the users' own<br/>Branch_ProcSyncOutput only<br/>AcquireAsyncIsr empty, or not taken"]
        TH["available, not used<br/>StateMachine_Thread.h: Synchronous_Thread<br/>StateMachine_HSM_Thread.h: Synchronous_RootFirst_Thread / Hsm_Thread"]
    end

    subgraph engine["Engine"]
        LOCK["_StateMachine_Lock.h<br/>critical / signal / lock-free"]
        TREE["_StateMachine_Tree.c<br/>walk the active path"]
        FLAT["_StateMachine.c<br/>Reset, called by Init<br/>flat proc and input: available, not used"]
    end

    subgraph node["Node"]
        ST["_State.h<br/>one state's handlers"]
        ND["_State_Node.c<br/>ancestor walk, entry/exit"]
    end

    API --> LOCK --> TREE
    INIT --> FLAT
    OWN --> TREE
    FLATX -.-> LOCK
    APIX -.-> LOCK
    TH -.-> LOCK
    LOCK -.-> FLAT
    TREE --> ND --> ST
    FLAT --> ST
```

| File | Role |
| --- | --- |
| [State.h](State.h) | `[State_T]` and handler types |
| [State_PathId.h](State_PathId.h) | 4-bit × 8 packed path id |
| [_State.h](_State.h) | Call one state's `LOOP` / `NEXT` / table / entry / exit |
| [_State_Node.c](_State_Node.c) | Tree relations and the up/down walk |
| [_StateMachine.c](_StateMachine.c) | Flat machine: the active pointer is the only state consulted. Called today for `_StateMachine_Reset` alone, through `StateMachine_Init` |
| [_StateMachine_Tree.c](_StateMachine_Tree.c) | Hierarchical machine: walk leaf toward root |
| [_StateMachine_Lock.h](_StateMachine_Lock.h) | ISR vs input synchronization, selected at compile time |
| [StateMachine.h](StateMachine.h) | Instance handle, `Init`, `Reset`, the accessors and the locked flat inputs |
| [StateMachine_HSM.h](StateMachine_HSM.h) | The locked hierarchical inputs, `StateMachine_HSM_*`. Includes `StateMachine.h` and `_StateMachine_Tree.h` |
| [StateMachine_Thread.h](StateMachine_Thread.h) | Periodic composition of the flat proc steps. No caller |
| [StateMachine_HSM_Thread.h](StateMachine_HSM_Thread.h) | Periodic compositions of the hierarchical proc steps. No caller; the motor and controller compose their own `_StateMachine_Branch_ProcSyncOutput` call |

A flat caller uses `_StateMachine_*`. A hierarchical caller uses `_StateMachine_Branch_*` or `_StateMachine_RootFirst_*`. The public wrappers pick one and add the lock: the flat ones in [StateMachine.h](StateMachine.h), the hierarchical ones in [StateMachine_HSM.h](StateMachine_HSM.h), which a hierarchical user includes in its place. Every caller today is hierarchical and leaf-first: `StateMachine_HSM_Input`, `StateMachine_HSM_InputAsyncTransition`, `StateMachine_HSM_InvokeTransition`, and `_StateMachine_Branch_*` directly. The flat wrappers, the root-first inputs, `SetInput` and the sync-transition inputs are available, not used.

---

## The state node

```mermaid
classDiagram
    class State_T {
        ID
        PATH_ID
        ENTRY
        EXIT
        LOOP
        NEXT
        P_TRANSITION_TABLE
        TRANSITION_MAPPER
        P_ACTION_TABLE
        P_CMD_TABLE
        P_ACCESSOR_TABLE
        P_PARENT
        P_TOP
        DEPTH
    }

    class StateMachine_Active_T {
        p_ActiveState
        SyncInputMask
        SyncInputs
        p_SyncNextState
        InputSignal
    }
    note for StateMachine_Active_T "Live, p_ActiveState. The other four are allocated and cleared at Init, never written after. SetInput, InputSyncTransition and the signal lock have no caller"

    State_T --> State_T : P_PARENT
    State_T --> State_T : P_TOP
    StateMachine_Active_T --> State_T : leaf
```

Handlers are optional except a top-level `LOOP`, which the flat and root-first paths call without a null check. `EXIT` exists only when `STATE_MACHINE_EXIT_FUNCTION_ENABLE` is defined; otherwise exit is compiled out and entry alone carries transition work. `P_CMD_TABLE`, `P_ACCESSOR_TABLE` and `P_ADAPTER` are experimental: they and the functions that read them exist only when `NDEBUG` is not defined.

| Handler | When it runs | Return |
| --- | --- | --- |
| `ENTRY` | On the way down into a newly entered node | void |
| `EXIT` | On the way up out of a node being left | void |
| `LOOP` | Every proc cycle, if this node is the one selected | void |
| `NEXT` | Immediately after that node's `LOOP` | next `[State_T *]`, or `NULL` to stay |
| `P_TRANSITION_TABLE[id]` | An input whose id is below `STATE_INPUT_MAPPER_START_ID` | same |
| `TRANSITION_MAPPER` | An input id at or above that threshold | a `[State_Input_T]`, or `NULL` if refused |
| `P_ACTION_TABLE` | Explicit action call, no transition | void |
| `P_CMD_TABLE` / `P_ACCESSOR_TABLE` | Value access, no transition, no lock | value |

`NEXT` is a clock-only transition kept off the input table so a child can reuse a parent's `LOOP` and replace only the completion check. A child that defines `NEXT` stops the upward walk: the first non-`NULL` next-state wins.

### What a handler return means

```mermaid
flowchart TD
    H["handler(context, value)"] --> N{"return"}
    N -->|NULL| I["no transition<br/>entry/exit not run<br/>Mealy output is legal here"]
    N -->|this| S["self-transition<br/>exit this, enter this"]
    N -->|other| T["exit up to common ancestor<br/>enter down to other"]
```

Returning `this` is how [MOTOR_STATE_RUN](../../Motor/Motor/Motor_StateMachine.c) re-enters itself when feedback mode changes, so `Run_Entry` re-matches the control loops. Returning `NULL` after mutating context is an internal transition: direction and feedback writes in `DEACTIVATED` do this.

Input acceptance and transition are separate. The walk stops at the first state that *maps* the id, even when that handler returns `NULL`. A child that maps an id and refuses it shadows the parent. A child that leaves the slot `NULL` does not.

```mermaid
flowchart LR
    id["state_input_t"] --> Q{"id < 0x100"}
    Q -->|yes| TAB["P_TRANSITION_TABLE&#91;id&#93;"]
    Q -->|no| MAP["TRANSITION_MAPPER(id)"]
    TAB --> FN["State_Input_T or NULL"]
    MAP --> FN
```

`STATE_INPUT_MAPPER_ID(base, sub)` keeps the low 8 bits as a table index and puts the extension in the high bits. Top states use the table. A subtree that needs its own alphabet uses the mapper, or it passes a `[State_T *]` through an existing table slot — that is how calibration and open-loop commands select a substate without growing the shared input enum.

---

## The tree

A root has `P_PARENT == NULL` and `DEPTH == 0`. A substate sets `P_PARENT`, `P_TOP` (the root of its branch), and `DEPTH`. `P_TOP` is a compile-time cache so root-first dispatch does not walk.

```mermaid
flowchart BT
    Align["OPEN_LOOP_STATE_START_UP_ALIGN<br/>DEPTH 1"] --> OL
    Run["OPEN_LOOP_STATE_RUN<br/>DEPTH 1"] --> OL
    OL["MOTOR_STATE_OPEN_LOOP<br/>DEPTH 0 · P_TOP cached"]

    Homing["STATE_ENCODER_HOMING"] --> Cal
    Adc["analog cal"] --> Cal
    Cal["MOTOR_STATE_CALIBRATION"]

    Init["INIT"]
    Deact["DEACTIVATED"]
    Passive["PASSIVE"]
    MotorRun["RUN"]
    Fault["FAULT"]
```

The motor roots are siblings, not a trunk with everything nested under `INIT`. A transition from `PASSIVE` to `OPEN_LOOP_STATE_START_UP_ALIGN` still runs `OPEN_LOOP.ENTRY` on the way down, because the common ancestor is above both roots (`NULL`). That is why a handler may return a leaf in another branch and the entry order stays root-then-leaf.

Substates are `const` objects in whichever file owns them. [Motor_OpenLoop.c](../../Motor/Motor/StateMachine/Motor_OpenLoop.c), [Motor_Encoder.c](../../Motor/Motor/RotorSensor/Encoder/Motor_Encoder.c), and [MotorController_Analog.c](../../Motor/MotorController/MotorController_Analog.c) each mount onto a published root. The machine definition does not list them.

### Active path

`p_ActiveState` is always the leaf. "Is this state active?" is "is it the leaf, or an ancestor of the leaf?"

```mermaid
flowchart BT
    Leaf["p_ActiveState<br/>START_UP_ALIGN"] --> OL["OPEN_LOOP<br/>ancestor, also active"]
    OL --> Above["NULL<br/>common ancestor of two roots"]

    Passive["PASSIVE"] -.->|not on the path| Above
```

| Query | Meaning |
| --- | --- |
| `State_IsAncestorOrSelf` | test lies on the active path |
| `State_IsDirectLineage` | test is the leaf, an ancestor, or a descendant |
| `State_CommonAncestorOf` | deepest node shared by two paths; self yields the parent |
| `StateMachine_IsActiveBranch` | a compile-time command is legal right now |

`State_CommonAncestorOf` equalizes depth, then walks both pointers until they meet. Self-transition is the special case: the two nodes are already equal, and the parent is returned so entry still runs on the node itself.

### Entry and exit

Exit walks up, including the start, excluding the common ancestor. Entry recurses to the ancestor, then calls `ENTRY` on the way back down. The common ancestor is not exited and not re-entered.

```mermaid
sequenceDiagram
    participant Old as PASSIVE
    participant Root as OPEN_LOOP
    participant Leaf as START_UP_ALIGN
    participant New as RUN

    Note over Old,New: PASSIVE to START_UP_ALIGN, CA is NULL
    Old->>Old: EXIT if enabled
    Root->>Root: ENTRY
    Leaf->>Leaf: ENTRY

    Note over Old,New: START_UP_ALIGN to OPEN_LOOP_STATE_RUN, CA is OPEN_LOOP
    Leaf->>Leaf: EXIT if enabled
    Note over Root: OPEN_LOOP stays, ENTRY not repeated
    New->>New: ENTRY
```

Documented cases in [State_TraverseEntryExit](_State_Node.c):

| From | To | Common ancestor | Effect |
| --- | --- | --- | --- |
| RootX | RootY | `NULL` | exit RootX, enter RootY |
| RootX | LeafY | `NULL` | exit RootX, enter RootY then LeafY |
| LeafX | LeafY, different branches | shared node or `NULL` | exit up to but not including CA, enter down excluding CA |
| RootX | its own LeafX | RootX | no exit, enter the leaf |
| LeafX | its own RootX | RootX | exit the leaf, do not re-enter the root |
| RootX | RootX | parent | enter RootX only |
| LeafX | LeafX | parent | enter LeafX only |

The leaf-to-own-root case does not re-enter the root. That diverges from the UML reading where the destination always runs entry. Callers that need the root entry again return the root as a self-transition target, or return a sibling leaf so the root is the CA and is left alone on purpose. [Motor_Hall.c](../../Motor/Motor/RotorSensor/Hall/Motor_Hall.c) resets feedback in the substate entry because the parent entry will not run again on the way back.

`ExitUp` is a no-op unless `STATE_MACHINE_EXIT_FUNCTION_ENABLE` is set. Transition work in this tree is written in `ENTRY`.

---

## Call paths

The Input path and the periodic output path, function by function; the three proc segments; the flat, leaf-first and root-first walks; flat against tree transition; the input forms by when their handler runs: [CallPaths.md](CallPaths.md).

---

## Inputs

How an input reaches a handler, and the forms that run it on the call or on the next proc: [CallPaths.md](CallPaths.md#input). Two ways to select a substate without growing the shared input enum follow.

### Compile-time commands

`[StateMachine_TransitionCmd_T]` is an input that already names its start state and its handler. No table lookup.

```mermaid
flowchart TD
    Cmd["TransitionCmd<br/>P_START + NEXT"] --> Q{"P_START on the active path?"}
    Q -->|no| Drop["handler not called"]
    Q -->|yes| Run["NEXT(context, value)"]
    Run --> Tr{"non-NULL?"}
    Tr -->|yes| Go["traverse to that state"]
    Tr -->|no| Stay["stay"]
```

Flat `InvokeTransition` requires `P_START ==` the active pointer. Tree `InvokeTransition` requires `P_START` to be the leaf or an ancestor, so one command published on `OPEN_LOOP` is legal from every open-loop substate. That is how [Motor_OpenLoop_SetAngleAlign](../../Motor/Motor/StateMachine/Motor_OpenLoop.c) and [MotorController_Lock_CalibrateAdc](../../Motor/MotorController/MotorController_Analog.c) enter a private substate without a shared input id.

The handler is still an ordinary `[State_Input_T]`. It may return `NULL` and only mutate context (`OpenLoop_Jog`), or return a private `[State_T]` (`OpenLoop_AngleAlign`).

### Branch entry by pointer

A shared input can carry a `[State_T *]` and let the root decide. `PASSIVE` accepts `MOTOR_STATE_INPUT_OPEN_LOOP` with a pointer; if that pointer's `P_TOP` is `OPEN_LOOP` and speed is zero, the handler returns the leaf. Traverse then enters `OPEN_LOOP` and the leaf, in that order. The same shape is `CALIBRATION` accepting a calibration leaf, and `OPEN_LOOP` accepting a new open-loop leaf or `NULL` to leave.

```mermaid
sequenceDiagram
    participant Main as main thread
    participant Passive as PASSIVE
    participant OL as OPEN_LOOP
    participant Leaf as START_UP_ALIGN

    Main->>Passive: INPUT_OPEN_LOOP, &START_UP_ALIGN
    Passive->>Passive: speed == 0 and P_TOP matches
    Passive-->>Main: return &START_UP_ALIGN
    Main->>OL: ENTRY
    Main->>Leaf: ENTRY
```

---

## Threads and the lock

For the motor instance proc runs at higher priority than input (PWM ISR vs main); for the controller instance both run on the main thread and one input comes from the 1 ms ISR. The thing being protected is the active pointer and the entry/exit pair, not the domain math inside a handler.

```mermaid
flowchart LR
    subgraph isr["PWM / proc thread"]
        P["AcquireAsyncIsr, empty under CRITICAL<br/>ProcSyncOutput<br/>ReleaseAsyncIsr"]
    end

    subgraph main["main thread"]
        I["AcquireAsyncInput<br/>handler + traverse<br/>ReleaseAsyncInput"]
    end

    isr --- lock["compile-time lock"]
    main --- lock
```

Selected by one define:

| Define | Proc thread | Input thread | If the other side is in a handler |
| --- | --- | --- | --- |
| `STATE_MACHINE_ASYNC_CRITICAL` | no lock: `_StateMachine_AcquireAsyncIsr` is empty unless `STATE_MACHINE_INPUT_MULTITHREADED`, which nothing defines | `__disable_irq` / `__enable_irq` around the handler + traverse, the raw pair of `Critical.h`; the enable is unconditional | an input on a lower-priority thread masks the proc ISR out, except where a handler sends an input to a second machine: the inner release re-enables IRQ for the rest of the outer handler and its publish (Decision 0011). A proc on the input's own thread is unlocked, so an input from an ISR can land mid-transition (the controller instance, below) |
| `STATE_MACHINE_ASYNC_SIGNAL` | skips the cycle if `InputSignal` is held | skips the input if proc holds it | an input can be missed; proc can be skipped |
| neither (`STATE_MACHINE_ASYNC_LOCK_FREE`) | runs | runs | caller guarantees one thread, or uses `SetInput` only |

`STATE_MACHINE_ASYNC_CRITICAL` is the motor-controller configuration. Signal mode exists so a long input need not mask every IRQ, at the cost of dropped inputs. Lock-free is for a machine whose proc and input are already the same thread.

What the lock covers is the active pointer and the entry/exit pair. Domain values a handler or `LOOP` writes for another thread are stored unguarded; the multi-word ones are listed in Decision 0010. Both decisions are open: the lock is the raw disable/enable pair, not a PRIMASK save and restore, and nothing here is nesting-safe.

The two instances sit differently against it:

| Instance | Proc | Inputs | Window |
| --- | --- | --- | --- |
| Motor | PWM ISR, `_Motor_StateMachine`, no lock | main thread, IRQ masked | closed, except across a nested input's release (0011) |
| Controller | main thread, `MotorController_Main_Thread`, no lock | main thread, IRQ masked; the fault input from the 1 ms ISR (`MotorController_SetFault` in `MotorController_Timer1Ms_Thread`), masking IRQ to no effect against main | the 1 ms fault input can land inside a main-thread proc transition; the periodic re-send covers it |

Two narrower locks sit beside that:

- `AcquireSyncInput` guards only the `SetInput` slot write against `ProcSyncInput`. `LOOP` does not take it, so a buffered input cannot stall the periodic output. Default is lock-free; `STATE_MACHINE_SYNC_INPUT_SIGNAL` enables the flag.
- `AcquireAsyncTransition` is the input lock under another name (`_StateMachine_AcquireAsyncInput`). `ForceTransition` and `InvokeTransition` use it because they change the active pointer without going through the input-accept path.

Inside a critical section the order is entry, then publish:

```mermaid
flowchart LR
    A["mask IRQ"] --> B["EXIT old path"] --> C["ENTRY new path"] --> D["p_ActiveState = leaf"] --> E["unmask"]
```

Publishing after entry means the new state's `LOOP` cannot run before its `ENTRY`. The cost, if this ran unlocked, is the old `LOOP` running after the new `ENTRY`. The lock exists so that window is closed; where it is not, see the instance table above. A handler that itself depends on `p_ActiveState` already matching the node being entered is wrong under this order; handlers receive `P_CONTEXT`, not the active pointer.

---

## Path id

Leaf `ID` is unique only among siblings. Two branches may both use `1`. `[State_PathId_T]` packs the whole path into one `uint32_t`: 4 bits per level, depth 0 in the low nibble, eight levels, 15 ids per level.

```mermaid
flowchart LR
    subgraph word["PATH_ID  0x00000132"]
        direction LR
        D0["nibble0 = 2<br/>root"] --- D1["nibble1 = 3"] --- D2["nibble2 = 1<br/>leaf"] --- Z["higher nibbles 0"]
    end
```

Id `0` at depth ≥ 1 means "no state at this level". That is why depth can be recovered from the value alone, and why a substate id space starts at 1. Root id `0` is legal.

A node that leaves `PATH_ID` at zero reads as root id 0, which is a valid path, so omission is not detectable by inspection. `State_IsPathIdValid` rebuilds the id by walking `P_PARENT` and accepts either an exact match or, for a substate, a match against the parent id. The second form is how an unnumbered substate reports as its root until an id is allocated. `StateMachine_GetPathId` asserts that check.

`MC_STATE_LOCK_CALIBRATE_ADC` is the numbered form: `.PATH_ID = { .Depth0 = MC_STATE_ID_LOCK, .Depth1 = MC_LOCK_SUB_ID_CALIBRATE_ADC }`.

Each parent's id space has one owner: an enum named for the parent, in the header that publishes it. A parent that takes children from a layer it does not know splits its space by a fixed base in that enum: `MC_STATE_MAIN` keeps 1 to 7 and gives an app 8 to 15 (`MC_MAIN_SUB_ID_APP_BASE`), so a state added on either side does not renumber the other's.

---

## What is not in the machine

Orthogonal regions are not implemented. One leaf, one path. A comment in `[StateMachine_Active_T]` marks `pp_OrthogonalStates` as the place a second region would hang; nothing reads it.

History is not stored. Re-entering a root starts at the root unless the handler returns a specific leaf.

`P_LINK_NEXT` / `P_LINK_PREV` are menu links behind `STATE_MACHINE_LINKED_STATES_ENABLE`. They are not the transition graph.

`Extension/_StateMachine_FaultState.c` is a template gated by `STATE_MACHINE_FAULT_STATE_ENABLE`. The motor machine does not use it; fault is an ordinary root whose table slot ORs flag bits and returns `FAULT` or `DEACTIVATED`.

`Extension/StateMachine_Nested.h` is a sketch of a nested branch proc, run from a root's `LOOP` over the branch below it. It declares `_StateMachine_Branch_Proc_Nested`; nothing defines or includes it.

---

## Motor instance, as wired

```mermaid
flowchart TB
    subgraph pwm["PWM thread"]
        Proc["_Motor_StateMachine<br/>AcquireAsyncIsr<br/>Branch_ProcSyncOutput only<br/>ReleaseAsyncIsr"]
    end

    subgraph main["main thread"]
        In["StateMachine_HSM_Input<br/>leaf-first, async traverse"]
        Cmd["StateMachine_HSM_InvokeTransition<br/>P_START is a root, legal from its leaves"]
    end

    Active["Motor context StateMachine_Active_T<br/>leaf pointer"]
    Proc --> Active
    In --> Active
    Cmd --> Active
```

Roots: `INIT`, `DEACTIVATED`, `PASSIVE`, `RUN`, `INTERVENTION`, `OPEN_LOOP`, `CALIBRATION`, `FAULT`. Initial state is `INIT`. Shared input ids are fault, phase output, feedback mode, direction, open loop, calibration.

`INIT.NEXT` waits out a millisecond count, then returns `FAULT` or `DEACTIVATED`. `DEACTIVATED` is the only door into calibration. `PASSIVE` turns phase-PWM plus a live sensor into `RUN`. `RUN` releases to `PASSIVE` or to an intervention leaf. Open-loop and calibration leaves are private `const` nodes whose `P_TOP` is the published root; commands on that root are valid for the whole branch.

The controller machine is a second instance of the same framework, with its own input enum and its own substate id space under `MAIN` and `LOCK`. An application mounts further leaves under `MAIN` the same way a sensor mounts leaves under `CALIBRATION`: a `const State_T` in its own file, `P_PARENT` set to the published root.

---

## Adding a state

A root:

1. Give it an id in the machine's root enum, a `PATH_ID` nibble at depth 0, and a `P_TRANSITION_TABLE` of `TRANSITION_TABLE_LENGTH`.
2. Define `LOOP`. Define `ENTRY` for transition work. Define `NEXT` only for a clock transition.
3. Map every accepted input. Leave refused inputs `NULL` so a child, or a leaf-first walk, can still see a parent — a root has no parent, so `NULL` there means the input is ignored.

A leaf:

1. Set `P_PARENT`, `P_TOP`, and `DEPTH`. Do not reuse a parent input id as if it were globally unique.
2. Append an id to the parent's sub-state enum. Set `ID` to it, and `PATH_ID` to the parent path plus the same id at `DEPTH`.
3. Define `ENTRY` and, if the leaf completes on its own, `NEXT`. Leave `LOOP` as the leaf behavior; a parent `LOOP` runs in the same cycle only if this leaf's `NEXT` returns `NULL` and the walk is leaf-first.
4. Enter it by returning its address from a parent handler, or from a `[StateMachine_TransitionCmd_T]` whose `P_START` is an ancestor. Do not `ForceTransition` to a leaf if the ancestors' entries must run.

A value that must change with the state, but must not run entry, returns `NULL` from the handler. A value that must re-run entry returns the current node.

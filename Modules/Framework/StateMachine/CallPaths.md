# Call paths: Input and LOOP

How a call reaches a state's handlers: an input from its caller's thread, and the periodic output (`LOOP`, then `NEXT`) from the proc thread. Both end in the same transition step. A mode is the function family a caller picks, per call: flat, leaf-first or root-first.

| Mode | `p_ActiveState` is | Periodic output | Immediate input | Nodes asked, in order |
|---|---|---|---|---|
| Flat | the one active state | `_StateMachine_ProcSyncOutput` | `StateMachine_InputAsyncTransition` | that state alone, as a root |
| Leaf-first (`Branch`) | the leaf | `_StateMachine_Branch_ProcSyncOutput` | `StateMachine_HSM_Input` | leaf, parent, up to the root |
| Root-first | the leaf | `_StateMachine_RootFirst_ProcSyncOutput` | `StateMachine_HSM_InputRootFirst` | root, then leaf up to the root's child |
| Root only | the leaf | none | `StateMachine_HSM_InputRootOnly` | root alone |

- **The first node to answer ends the walk:** for output, the first `NEXT` that returns a state; for input, the first node that maps the id.
- **A transition publishes last:** exit, entry, then `p_ActiveState`.
- **Leaf-first is the only mode with a caller today:** `_StateMachine_Branch_ProcSyncOutput`, `StateMachine_HSM_Input`, `StateMachine_HSM_InvokeTransition`, `_StateMachine_Branch_CallInput`.

```mermaid
flowchart TB
    subgraph inp["Input path — the caller's thread"]
        direction TB
        I1["StateMachine_HSM_Input<br/>AcquireAsyncInput"] --> I2["_StateMachine_Branch_CallInput"]
        I2 --> I3["walk the path for the id<br/>State_AcceptInputUp"]
        I3 -->|a node maps it| I4["handler, called once"]
        I3 -->|no node maps it| I0["nothing runs"]
    end

    subgraph outp["Periodic output path — the proc thread"]
        direction TB
        O1["thread function<br/>AcquireAsyncIsr"] --> O2["_StateMachine_Branch_ProcSyncOutput"]
        O2 --> O3["walk the path<br/>LOOP then NEXT per node<br/>State_TransitionOfOutputUp"]
    end

    I4 -->|state or NULL| T["_StateMachine_TraverseTransition"]
    O3 -->|state or NULL| T
    T -->|NULL| S["stay"]
    T -->|state| X["exit up, entry down<br/>State_TraverseEntryExit"] --> P["p_ActiveState = target"]
```

The model these paths run on (the node, the tree, entry and exit, the lock modes) is in [Architecture.md](Architecture.md). The two built instances against the lock: [InputVsLoop.md](../../Motor/Docs/Design/InputVsLoop.md).

## Periodic output

### One cycle, leaf-first

| Step | Function | Does |
|---|---|---|
| 1 | the caller's thread function, or `StateMachine_HSM_Thread` | `_StateMachine_AcquireAsyncIsr`; the cycle is skipped if it is refused |
| 2 | `_StateMachine_Branch_ProcSyncOutput` | passes the leaf to the walk, and the walk's result to the transition |
| 3 | `State_TransitionOfOutputUp` | from the leaf to the root, per node: `LOOP` if defined, then `NEXT` if defined. Stops at the first `NEXT` that returns a state |
| 4 | `_StateMachine_TraverseTransition` | `NULL`: nothing. A state: exit up, entry down, `p_ActiveState = target` |
| 5 | the thread function | `_StateMachine_ReleaseAsyncIsr` |

#### Each node on the active path runs its `LOOP`, leaf first, until a `NEXT` returns a state.
A leaf's `LOOP` and its parent's both run in one cycle when the leaf's `NEXT` is not defined or returns `NULL`. Once a `NEXT` returns a state, the nodes above it are not called that cycle, neither `LOOP` nor `NEXT`. The new state's `LOOP` first runs on the next cycle: this cycle ends with its `ENTRY`.

### The output walk of each mode

| Mode | Node function | Order | Null checks |
|---|---|---|---|
| Flat | `State_TransitionOfOutput_AsTop(p_ActiveState)` | the active state | none: `LOOP` must be defined; asserts `DEPTH == 0` |
| Leaf-first | `State_TransitionOfOutputUp(leaf)` | leaf to root | `LOOP` and `NEXT` are each optional |
| Root-first | `State_TransitionOfOutput_RootFirst(leaf)` | the root as `_AsTop`; if its `NEXT` returns `NULL`, the leaf up to the root's child | none on the root; optional below it |

```mermaid
flowchart TB
    subgraph leafFirst["Branch — leaf first"]
        direction TB
        L1["leaf LOOP + NEXT"] -->|NULL| L2["parent LOOP + NEXT"]
        L2 -->|NULL| L3["root LOOP + NEXT"]
        L1 -->|state| Stop1["stop, traverse"]
        L2 -->|state| Stop1
        L3 -->|state| Stop1
    end

    subgraph rootFirst["Root-first"]
        direction TB
        R1["root LOOP + NEXT<br/>AsTop, no null check"] -->|NULL| R2["leaf up to but not including root"]
        R1 -->|state| Stop2["stop, traverse"]
        R2 -->|state| Stop2
    end
```

#### Leaf-first lets an inner completion win; root-first lets the root preempt.
Leaf-first lets an inner completion (`StartUpAlign_Next` returning `OPEN_LOOP_STATE_RUN`) win over a parent that would also transition. Root-first lets a safety root preempt every child: the root is asked once, and only if it returns `NULL` does the walk continue from the leaf up to, but not through, the root. The order of the `LOOP` calls follows the walk: under root-first the root's `LOOP` runs before the leaf's, and runs once.

## Input

### One immediate input, leaf-first

| Step | Function | Does |
|---|---|---|
| 1 | `StateMachine_HSM_Input`, an alias of `StateMachine_HSM_InputAsyncTransition` | `_StateMachine_AcquireAsyncInput`; under the signal lock the input is dropped if it is refused |
| 2 | `_StateMachine_Branch_CallInput` | passes the leaf to the walk, and the handler's result to the transition |
| 3 | `State_AcceptInputUp` | from the leaf to the root, per node `State_AcceptInput`: an id below `STATE_INPUT_MAPPER_START_ID` (0x100) reads `P_TRANSITION_TABLE[id]`, an id at or above it calls `TRANSITION_MAPPER(id)`. Stops at the first handler found |
| 4 | `_State_CallInput` | `handler(context, value)`, once; it returns a state or `NULL`. No handler found: `NULL` |
| 5 | `_StateMachine_TraverseTransition` | as on the output path |
| 6 | the wrapper | `_StateMachine_ReleaseAsyncInput` |

#### The walk picks one handler before any handler runs.
A node that maps the id ends the walk, whatever its handler then returns. What each return value means, and how a child shadows its parent: [Architecture.md](Architecture.md#what-a-handler-return-means).

### The input walk of each mode

| Mode | Node function | Order | Table read |
|---|---|---|---|
| Flat | `State_TransitionOfInput_AsTop(p_ActiveState)` | the active state | `P_TRANSITION_TABLE[(uint8_t)id]`; the table must be defined; asserts `DEPTH == 0` |
| Leaf-first | `State_TransitionOfInputUp(leaf)` | leaf to root | table or mapper by id, each optional |
| Root-first | `State_TransitionOfInput_RootFirst(leaf)` | the root as `_AsTop`; if its slot is `NULL`, the leaf up to the root's child | the root as flat; table or mapper below it |
| Root only | `State_TransitionOfInput_AsTop(root)` | the root | as flat |

#### Root-first asks the root before the leaf; root-only never asks a child.
Under root-first a child cannot shadow an id its root maps. Root-only is for a top-level fault or mode command that must not be shadowed at all.

#### A root asked as `_AsTop` reads a mapper id as its base id.
`STATE_INPUT_MAPPER_ID(base, sub)` keeps the base in the low 8 bits, and `_AsTop` indexes the table with `(uint8_t)id`. So under flat, root-first and root-only a mapper id lands on the root's table slot for its base, and the root's `TRANSITION_MAPPER` is not called.

### Input forms, by when the handler runs

| Form | Flat API | Tree API | Handler runs | `p_ActiveState` updates | Lock taken |
|---|---|---|---|---|---|
| Immediate | `StateMachine_InputAsyncTransition` | `StateMachine_HSM_Input`, `_InputRootFirst`, `_InputRootOnly` | on the call | on the call | async input |
| Sync transition | `StateMachine_InputSyncTransition` | `StateMachine_HSM_InputSyncTransition` | on the call | next proc, before `LOOP` | none |
| Buffered | `StateMachine_SetInput` | `StateMachine_HSM_SetInput`, the same function | next proc, after `LOOP` | next proc | sync input |
| Command | `StateMachine_InvokeTransition` | `StateMachine_HSM_InvokeTransition` | on the call, if `P_START` is active | on the call | async input |
| Forced | `StateMachine_ForceTransition` | none | no handler | on the call | async input |
| Reset | `StateMachine_Reset` | the same function | no handler; the initial state's `ENTRY` | on the call | async input |

```mermaid
sequenceDiagram
    participant User as input thread
    participant Buf as Active RAM
    participant Proc as proc thread

    Note over User,Proc: Immediate — handler and traverse now
    User->>User: AcquireAsyncInput
    User->>User: accept + handler + TraverseTransition
    User->>User: ReleaseAsyncInput

    Note over User,Proc: Sync transition — handler now, traverse next proc
    User->>User: accept + handler
    User->>Buf: p_SyncNextState = result if non-NULL
    Proc->>Buf: ProcSyncTransition
    Proc->>Proc: TraverseTransition

    Note over User,Proc: Buffered — neither now
    User->>Buf: SyncInputs&#91;id&#93; = value, set bit
    Proc->>Buf: ProcSyncInput walks set bits
    Proc->>Proc: accept + handler + traverse
    Proc->>Buf: clear mask
```

- **Immediate:** two callers resolve in lock order; the last to acquire transitions last.
- **Sync transition:** only a non-`NULL` result is stored (`_StateMachine_SetSyncTransition`), so a refused input does not clear a pending transition, and a later accepted one replaces it. The tree's engine function is `_StateMachine_Branch_ApplyAsyncInput`.
- **Buffered:** one slot per id (`_StateMachine_SetSyncInput`). The last write to an id wins; distinct ids all run, lowest id first.
- **Command:** no table lookup. The flat form requires `P_START` to be the active state, the tree form requires it on the active path (`StateMachine_IsActiveBranch`). Use: [Architecture.md](Architecture.md#compile-time-commands).
- **Forced:** the flat transition to a given state, with no acceptance.

#### Only the immediate and command forms have a caller today.
The sync-transition and buffered forms are available, not used.

#### A buffered input cannot delay `LOOP`.
It writes a slot and a bit. The proc thread evaluates acceptance, so a state change between the set and the proc is handled against the state that is active then.

## Proc segments

| Segment | Flat | Leaf-first | Root-first | Does |
|---|---|---|---|---|
| 1 · sync transition | `_StateMachine_ProcSyncNextState` | `_StateMachine_Branch_ProcSyncTransition` | `_StateMachine_RootFirst_ProcSyncTransition` | applies `p_SyncNextState` if set, then clears it |
| 2 · sync output | `_StateMachine_ProcSyncOutput` | `_StateMachine_Branch_ProcSyncOutput` | `_StateMachine_RootFirst_ProcSyncOutput` | `LOOP` + `NEXT` along the walk; transitions on the first state returned |
| 3 · sync input | `_StateMachine_ProcSyncInput` | `_StateMachine_Branch_ProcSyncInput` | `_StateMachine_RootFirst_ProcSyncInput` | per set bit of `SyncInputMask`, lowest id first: accept, handler, transition; then clears the mask |
| All three, in that order | `_StateMachine_ProcState` | `_StateMachine_Branch_Proc` | `_StateMachine_RootFirst_Proc` | |
| With the proc lock | `StateMachine_Synchronous_Thread` | `StateMachine_HSM_Thread`, segment 2 only | `StateMachine_Synchronous_RootFirst_Thread` | `_StateMachine_AcquireAsyncIsr` around the call |

#### A caller composes the segments its input forms need.
Segment 2 alone is a machine whose inputs are all immediate. That is what both built instances run, each calling `_StateMachine_Branch_ProcSyncOutput` from its own thread function. Segment 1 serves the sync-transition form only, segment 3 the buffered form only.

#### The order fixes what a cycle sees.
A pending sync transition is applied before `LOOP`, so an input posted last cycle is visible to this cycle's output. Inputs posted during this cycle wait until the next proc. Output is taken before the buffered inputs, so a buffered input's transition is one cycle behind `LOOP`. Each buffered input transitions on its own, so a later one in the same pass is accepted against the state the earlier one left.

## Transition

| | Flat: `_StateMachine_TransitionTo` | Tree: `_StateMachine_TraverseTransitionTo` |
|---|---|---|
| Exit | the active state's `EXIT` | `EXIT` from the leaf up to, not including, the common ancestor |
| Entry | the target's `ENTRY` | `ENTRY` from below the common ancestor down to the target |
| Publish | `p_ActiveState = target`, last | the same |
| A `NULL` target | no call (`_StateMachine_Transition`) | no call (`_StateMachine_TraverseTransition`) |

```mermaid
flowchart LR
    subgraph flat["Flat _StateMachine_TransitionTo"]
        FE["EXIT active"] --> FF["ENTRY next"] --> FG["p_ActiveState = next"]
    end

    subgraph tree["Tree _StateMachine_TraverseTransitionTo"]
        TE["State_TraverseEntryExit<br/>exit up, enter down"] --> TG["p_ActiveState = leaf"]
    end
```

- `EXIT` is compiled out unless `STATE_MACHINE_EXIT_FUNCTION_ENABLE` is defined.
- `P_CMD_TABLE`, `P_ACCESSOR_TABLE` and `P_ADAPTER` are compiled out when `NDEBUG` is defined.
- Which entries and exits run for each pair of states: [Architecture.md](Architecture.md#entry-and-exit).
- Why the publish is last, and what an unlocked reader sees meanwhile: [Architecture.md](Architecture.md#threads-and-the-lock).

#### A flat transition into a leaf does not run the ancestors' entries.
Flat exit and entry are one node each. Hierarchical callers must use the traverse functions. `StateMachine_ForceTransition` is the flat unconditional set: it is for a known top-level target such as a fault root, not for entering a leaf under another root.

#### Leaf-first, root-first and root-only share the one tree transition.
They differ in the walk alone. A root-only input may return a leaf in another branch, and the entries still run root, then leaf.

## Flat and hierarchical

| | Flat | Leaf-first | Root-first, root only |
|---|---|---|---|
| Engine | `_StateMachine.c`, `_StateMachine_*` | `_StateMachine_Tree.c`, `_StateMachine_Branch_*` | `_StateMachine_Tree.c`, `_StateMachine_RootFirst_*`, `_StateMachine_RootOnly_*` |
| Public inputs | `StateMachine.h` | `StateMachine_HSM.h` | `StateMachine_HSM.h` |
| Proc compositions | `StateMachine_Thread.h` | `StateMachine_HSM_Thread.h` | `StateMachine_HSM_Thread.h`, root-first only |
| Node fields read | none of the tree's; asserts `DEPTH == 0` | `P_PARENT`; `DEPTH` in the transition | `P_TOP`, `P_PARENT`; `DEPTH` in the transition |
| Required on a state | `LOOP` and `P_TRANSITION_TABLE` | nothing | `LOOP` and `P_TRANSITION_TABLE` on each root |
| Input ids at or above 0x100 | table, by the low 8 bits | mapper | table on the root, mapper below it |
| Precedence | one state | a child over its parents | the root, then a child over the parents below the root |
| Transition | one exit, one entry | traverse | traverse |

#### A mode is not a property of the machine.
`StateMachine_Machine_T` holds the initial state and the table length; nothing in it selects a walk. Each call names its family, so one instance can run leaf-first output beside a root-only input.

#### The flat functions assume `p_ActiveState` is a root.
Their output and input calls assert `DEPTH == 0`, and `StateMachine_InvokeTransition` compares `P_START` with the active pointer itself. On a tree machine they are correct only while the leaf is a root.

#### A tree whose states are all roots runs leaf-first much as the flat machine does.
The walk is one node long and the common ancestor is always `NULL`. What differs is the null checks, and that an id at or above 0x100 goes to the mapper.

## Lock placement

| Path | Acquires |
|---|---|
| A thread composition, `StateMachine_*_Thread` | `_StateMachine_AcquireAsyncIsr` |
| A proc segment called directly | nothing: the caller's |
| Immediate, command, forced, reset, through the public wrappers | `_StateMachine_AcquireAsyncInput`; `_StateMachine_AcquireAsyncTransition` is the same function |
| `_StateMachine_*_CallInput` called directly | nothing: the caller's |
| Sync transition | nothing |
| Buffered, `StateMachine_SetInput` | `_StateMachine_AcquireSyncInput` |
| Action, `Cmd`, `Get`, `Set` | nothing |

What each acquire does under the critical, signal and lock-free builds: [Architecture.md](Architecture.md#threads-and-the-lock).

## Calls without a walk

| Call | Reaches | Transition |
|---|---|---|
| `_StateMachine_ActionInput` | `P_ACTION_TABLE[id]` of the leaf, if the table is defined | none |
| `_StateMachine_ActionInputRootState` | `P_ACTION_TABLE[id]` of the root | none |
| `StateMachine_Cmd` | `P_CMD_TABLE[id]` of the leaf | none |
| `StateMachine_Get`, `StateMachine_Set` | `P_ACCESSOR_TABLE[id]` of the leaf | none |

These read the active pointer once and call one function. `Cmd`, `Get` and `Set` index their table without a null check on it, and are experimental: compiled only when `NDEBUG` is not defined.

## Not built

- The flat proc and input functions, the root-first and root-only functions, the sync-transition and buffered input forms, and the three `StateMachine_*_Thread` compositions have no caller.
- `_StateMachine_RootFirst_Transition`, in `_StateMachine_Tree.h`, and `_StateMachine_Branch_Proc_Nested`, in `Extension/StateMachine_Nested.h`, are declared and not defined.

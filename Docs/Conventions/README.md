# Conventions

Rules followed every time: naming, notation, parameter order, API scoping, fixed point, units.
A convention keeps a change the size of its reason. Record one once the owner rules it, or once a
third instance follows it.

Each convention is backed by one of two things, and names which:

| Backed by | The rule's authority | A violation costs | Instance |
|---|---|---|---|
| Coordination | that there is one: an alternative followed everywhere would serve as well | a surprise to a reader who expected the shared way | [LeadingDot.md](LeadingDot.md) |
| A principle | the principle, stated in this repo's terms: its convention-side view | something in itself, even to a reader who expected it | [ApiScoping.md](ApiScoping.md), of [InterfaceSegregation.md](../Principles/InterfaceSegregation.md) |

A principle-backed convention links its principle's file. One whose principle has no file yet marks
a principle to write. The coordination sense is Lewis's (*Convention*, 1969): a regularity that
solves a coordination problem, where another would have served had everyone adopted it.

---

## Entry shape

One file per rule or per rule family, named for what it is (`AddingLogic.md`).

A single rule:

```markdown
---
type: convention
---

# <Rule>

The rule, in a sentence, under no heading; the index quotes it.

## Backed by
The principle it applies, by link, or coordination.

## Instead of
What it replaces.

## Instance
A real instance in code, by path.

## From
The ruling or the published source, dated.

## <Detail>
Cases, limits, the reasoning: each under a heading that names it (`## Cases`, `## Why`).

## Exception
Optional. When the rule does not apply.

## Check
Optional. How a violation is found: a compiler flag, a `grep`, a script, review.

## Not yet
Optional. Code known not to conform, and what happens to it.

## Open
Optional. What is not decided.
```

| Optional field | Follows |
|---|---|
| Exception | Exception (MISRA C:2012; the C++ Core Guidelines) |
| Check | Enforcement (the C++ Core Guidelines), Analysis (MISRA C:2012) |
| Not yet | a deviation record (MISRA Compliance) |
| Open | Unresolved questions (the Rust RFC template); the older entries' "Not decided" |

The entry contract, with the front matter keys, is in [../README.md](../README.md#entry-contract).

A rule family — several rules on one subject — is a sheet: one table, each row a rule with what it
replaces and what backs it, as [HardwareBinding.md](HardwareBinding.md) does. An entry written
before this shape converts when next touched.

---

## Written

| File | Rule in one line |
|---|---|
| [AddingLogic.md](AddingLogic.md) | Adding logic to a working function is a decision; what the logic is decides where it goes — in place, an `assert`, or a wrapping function |
| [AddingState.md](AddingState.md) | A struct gains a field only when no data it already has can carry the fact: a condition is derived from a value already held, a flag the capture already consumes, or the state machine's structure |
| [ApiScoping.md](ApiScoping.md) | A parameter is the narrowest struct containing every field the function reads or writes; scope-named where scopes share a namespace |
| [BooleanState.md](BooleanState.md) | An on/off is the 0 of a value that already bounds the logic, else a value of a mode enum the poll `switch`es on; never a `bool` beside either |
| [Comments.md](Comments.md) | A comment is a Doxygen doc block on a declaration, written as one-line properties: what a caller needs to use it, and why in a sentence or two; anything longer lives in a doc the block links. |
| [ConditionalCompilation.md](ConditionalCompilation.md) | Variants are named functions compiled in every build; one `#if` selection point only dispatches |
| [ConfigStateRef.md](ConfigStateRef.md) | `Config_T` is declarative persisted data with one writable copy, in the form the device runs on; anything derived is written only by an Init/Reinit |
| [ConfigValidity.md](ConfigValidity.md) | Validity is a config invariant checked once at the config layer; conversions and derives carry no guards |
| [FixedPoint.md](FixedPoint.md) | A stored integer stands for q = n·u/2^k: the type names the representation, the suffix names the unit |
| [HardwareBinding.md](HardwareBinding.md) | The rules for binding a peripheral to the application — HAL, board setup, binding header — each naming what it replaces |
| [InitMacros.md](InitMacros.md) | An `*_INIT` macro earns its place only doing what a designated initializer cannot: cast, size, or derive |
| [LeadingDot.md](LeadingDot.md) | A leading `.` marks a folder or file outside the library proper; tools and reviews skip it |
| [Naming.md](Naming.md) | A name says what the thing is, and a qualifier only refines it. An underscore separates scope segments, case separates the words inside one: `Motor_FOC_ProcAngleV` reads Motor › FOC › ProcAngleV |
| [UnitOfInclusion.md](UnitOfInclusion.md) | A file is the unit of inclusion: a group of functions a user takes or leaves together is a file of its own, and including that file is the selection |
| [UnitTests.md](UnitTests.md) | A module's host unit test sits beside it as `<Module>.test.c`, on Unity, with its build line at the head of the file |

---
type: convention
---

# Unit of Inclusion

A file is the unit of inclusion: a group of functions a user takes or leaves together is a file of its own, and including that file is the selection.

## Backed by

[InterfaceSegregation.md](../Principles/InterfaceSegregation.md): a client is not made to depend on what it does not use; at this scale, on what it does not include.

## Instead of

One header that carries several groups, so that a user of one includes, compiles and reads the others; and an `#if` around a group to leave it out.

## Instance

The state machine engine, `Modules/Framework/StateMachine/`: `_StateMachine.c` is the flat machine and `_StateMachine_Tree.c` the hierarchical one, and `StateMachine_Thread.h` holds the proc compositions apart from `StateMachine.h`.

## From

The owner's ruling, 2026-12-19: "a file is a unit of inclusion", the form [ConditionalCompilation.md](ConditionalCompilation.md) and [GuardedCall.md](../Patterns/GuardedCall.md) take for sets of functions.

## The rule at each scale

| What varies | Its unit | What selects it | Entry |
|---|---|---|---|
| One function's implementation | a named function per variant | one `#if` that only dispatches | [ConditionalCompilation.md](ConditionalCompilation.md) |
| One optional function | its definition, compiled in every build | a guard on the one call or table row | [GuardedCall.md](../Patterns/GuardedCall.md) |
| A group of functions | a file | the user's `#include` | this entry |
| A variant's facts, such as one board's | a file per variant | one include point | [HardwareBinding.md](HardwareBinding.md), rule 11 |

## Cases

The owner's ruling is the rule above; these cases are its reading, not yet the owner's.

- **A group is what a user takes or leaves together:** a mode of a module (flat, hierarchical), an extension, one kind of a thing among several.
- **The optional file includes the base; the base never includes it.** A user of the base alone then sees none of the group.
- **No `#if` around the group.** The file compiles in every build that lists it, and an unreferenced definition is dropped as [GuardedCall.md](../Patterns/GuardedCall.md) describes, so leaving a group out needs no guard.
- **A user's include list states which groups it depends on.**
- **Functions that are always used together stay in one file.** The rule does not ask for a file per function.

#### The include line is a selection a reader and the compiler both see.
An `#if` around a group hides it from the builds that leave it out: it goes unchecked there, and the header reads as two modules at once. With a file per group, every group compiles in every build, a reader opens only the file for the group in use, and a change to one group rebuilds only the files that include it.

## Not yet

| File | Holds | To do |
|---|---|---|
| `Modules/Framework/StateMachine/StateMachine.h` | the flat wrappers and the `StateMachine_Tree_*` wrappers; it includes `_StateMachine_Tree.h` for every user | move the hierarchical wrappers to a header of their own |

## Related, published

- **Linux kernel, Kbuild and the coding style's "Conditional Compilation":** a feature is a file the build lists (`obj-$(CONFIG_FOO) += foo.o`), and conditionals stay out of `.c` files. It differs in the selector: there the build system picks the file from a config symbol and a header supplies stubs; here the user's `#include` picks it, every file compiles, and there are no stubs.
- **Lakos, *Large-Scale C++ Software Design* (1996), the component:** a header and its source are the smallest unit of physical design. The unit is the same; his rules are about which unit may depend on which, not about optional groups.

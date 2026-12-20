---
type: pattern
level: architectural
---

# Descriptor

What is fixed for the image goes in a `typedef const struct`, defined once with a designated initializer, which the compiler folds into each inlined call: C's stand-in for a template argument.

## Force

Every hardware binding and every generic primitive takes this form.

An instance has parts fixed for the build (which peripheral, what element size, which
time base) and parts that change at runtime. The fixed parts should cost what a literal costs: no
RAM and no copy at init. C has no template parameter, and `CLAUDE.md` bans token pasting, so no code
is generated per instance. A `const` object the optimizer can see is the compile-time argument
that is left.

## Shape

```c
typedef const struct Name
{
    /* fixed for the image: bindings, constants */
    Name_State_T * P_STATE;     /* the mutable portion, in RAM */
}
Name_T;

static const Name_T NAME_0 = { /* ... */ .P_STATE = &(Name_State_T){0}, };
```

- `typedef const struct` makes every `Name_T *` a pointer to const, and lets the object live in
  FLASH.
- Members are `UPPER_SNAKE_CASE`, pointers prefixed `P_` ([Naming.md](../Conventions/Naming.md)
  § Types).
- State is allocated at the initializer as a compound literal, `.P_STATE = &(Name_State_T){0}`,
  or by `RING_STATE_ALLOC` where a flexible array member needs sizing
  ([InitMacros.md](../Conventions/InitMacros.md)). A state whose first member is a struct takes
  `{}`: `{0}` fails `-Werror=missing-braces`.
- Descriptors nest by value, and the board's top-level descriptors compose them: `Hall_T` holds
  three `Pin_T`. A nested part with state of its own follows
  [DescriptorComposition.md](DescriptorComposition.md).
- Only for hardware bindings and static polymorphism (`CLAUDE.md`). A struct that could be
  mutable-only is state, not a descriptor.
- It takes three forms, Module, Template and Composition, compared in
  [Design/Descriptor.md](../Design/Descriptor.md).

### Folding

A descriptor is visible when it is `const`, defined at file scope in the caller's translation unit,
and the call is inlined.

| Member | Visible | Behind a pointer |
|---|---|---|
| Integer constant: size, length, channel | an immediate; a stride becomes a shift, a length a mask | a load, then the arithmetic: `muls` for a stride |
| Pointer: state, register base, time source | a literal-pool word | a load from the descriptor |
| The descriptor itself | not emitted, if nothing else takes its address | in `.rodata` |

- One source, two specializations: `RingT_PushBack` on a `uint32_t` × 16 ring compiles to `lsls #2`,
  `cmp #16` and a mask of 15; on a `uint8_t` × 64 ring, a `strb` and a mask of 63. Behind a pointer
  it loads `TYPE_SIZE` and `LENGTH` and multiplies.
- The gain is in the integer members. `TimerT_IsElapsed` has only pointer members and compiles to
  the same instruction count either way.
- A pointer member folds when it is the address of a named object or of a plain compound literal
  (`&(Timer_State_T){0}`). `RING_STATE_ALLOC`'s `&(union { … }){ }.State` does not: the descriptor
  stays in `.rodata` and each call loads `P_STATE`.
- Out-of-line module code (`UART.c`, the `Motor` `.c` files) receives its descriptor by pointer and
  pays the right-hand column. The fold is for inline call sites in the unit that defines the
  descriptor. HAL register bases: [Modules/Peripheral/README.md](../../Modules/Peripheral/README.md).
- Checked with `arm-none-eabi-gcc` 15.2.1, `-mcpu=cortex-m0plus -mthumb`, `-O2` and `-Os`,
  2026-10-31. Not measured: Cortex-M4, LTO.

## In code

Every instance takes one of the three forms, and each form's entry lists its own:
[DescriptorModule.md](DescriptorModule.md), [DescriptorTemplate.md](DescriptorTemplate.md),
[DescriptorComposition.md](DescriptorComposition.md).

## Rejected

- **Constants copied into RAM state at init**, the commented-out `Ring_InitFrom` in
  `Framework/Ring/Ring.c`. RAM per instance, writable, and nothing folds.
- **Code generated per instance** by token-pasting macros. Banned by `CLAUDE.md`, and each instance
  duplicates the body anyway.
- **A function-pointer table per instance.** The dispatch costs more than a register op. A table
  goes where a second implementation enters the image (Peripheral/README.md).
- **File-scope singletons the functions reach directly.** Hidden state, one instance per image, not
  reentrant.

## Source

Partial evaluation, specializing a program on its static inputs (Jones, Gomard and
Sestoft, *Partial Evaluation and Automatic Program Generation*, 1993). Here the optimizer's constant
propagation through an inlined call does it. `CLAUDE.md` calls the pattern static polymorphism.

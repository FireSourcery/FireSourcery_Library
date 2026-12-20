---
type: design
---

# Descriptors

Every descriptor pattern splits an instance into a const portion in FLASH and a RAM portion, and each pattern is one answer to how code reaches the RAM portion from the const one.

## Quick reference

### The descriptor patterns

| Pattern | Level | Use when | Const portion | RAM portion | Reached through |
|---|---|---|---|---|---|
| [Descriptor](../Patterns/Descriptor.md) | Architectural | something is fixed for the image | the descriptor | its state | `P_STATE`, in the descriptor |
| [Descriptor Module](../Patterns/DescriptorModule.md) | Architectural | a module binds hardware | `Module_T`: bindings, constants | `Module_State_T`; `Module_Config_T` in NVM | `P_STATE`, `P_NVM_CONFIG`; functions take the descriptor alone |
| [Descriptor Template](../Patterns/DescriptorTemplate.md) | Idiom | one body runs over many shapes | the shape: `Timer_Base_T`, `Ring_Type_T` | `Timer_State_T`, `Ring_State_T` | a parameter beside the descriptor; a pairing handle, `TimerT_T`, holds both |
| [Descriptor Composition](../Patterns/DescriptorComposition.md) | Design | a descriptor holds a part with both portions | the part's descriptor, nested by value | the part's state, a member of the composite's | the composite's `P_STATE`; the part's protected `_Part_*` functions take both |

## Stacking

### One composite, three patterns

```mermaid
flowchart LR
    subgraph FLASH["FLASH: Blinky_T, a Descriptor Module"]
        PIN["PIN : Pin_T<br/>a Descriptor Module, binding only"]
        BASE["TIMER_BASE : Timer_Base_T<br/>a Descriptor Template's shape"]
        PS["P_STATE"]
    end
    subgraph RAM["RAM: Blinky_State_T"]
        TS["TimerState : Timer_State_T<br/>the template's state"]
        OWN["IsOn, OnTime, OffTime, PatternFunction"]
    end
    PS --> RAM
    BASE -. "_TimerT_*(base, state): Descriptor Composition" .-> TS
```

#### A composite uses each pattern at a different depth.

`Blinky_T` is a module descriptor. It nests `Pin_T`, a module descriptor with no state, by value.
It holds the timer's shape, `Timer_Base_T`, and keeps the timer's state inside its own: that pairing
is the composition, and the calls that join the two are the template's primitive layer.

#### The patterns differ only in where the RAM portion is reached from.

A module reaches its state from its own descriptor. A template primitive is handed its state as a
parameter. A composite reaches its part's state through its own `P_STATE`, because the part's state
is a member of the composite's.

## Choosing

### Which pattern applies

| The thing | Pattern |
|---|---|
| binds hardware, with runtime state and persisted config | Descriptor Module |
| runs one body over shapes fixed per instance | Descriptor Template |
| is held inside another descriptor and has state, and offers a protected layer | Descriptor Composition |
| is held inside another descriptor and has state, but offers no protected layer | its own handle with its own state, Descriptor Composition § Related |
| is held inside another descriptor and has no state: `Pin_T`, `PWM_T` | nested by value, with nothing to join |
| could be mutable-only | not a descriptor: state ([Descriptor.md](../Patterns/Descriptor.md)) |

## Shared rules

### Where a rule every pattern follows is written

| Rule | Written in |
|---|---|
| What folds at an inlined call, and what does not | [Descriptor.md § Folding](../Patterns/Descriptor.md#folding) |
| State allocated at the initializer; `{}` for a state whose first member is a struct | [Descriptor.md § Shape](../Patterns/Descriptor.md#shape) |
| A config writes designated initializers; an init macro only where it derives or checks | [InitMacros.md](../Conventions/InitMacros.md) |
| A protected function: the public name with a leading `_`, taking descriptor and state apart | [ApiScoping.md](../Conventions/ApiScoping.md) |
| A descriptor passed by value or by pointer, by its weight | [DescriptorTemplate.md § Passing form](../Patterns/DescriptorTemplate.md#passing-form), proposed |

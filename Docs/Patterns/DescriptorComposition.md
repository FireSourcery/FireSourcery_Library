---
type: pattern
level: design
---

# Descriptor Composition

A descriptor that holds a part with its own const and RAM portions holds the part's descriptor, keeps the part's state inside its own, and calls the part's protected `_Part_*` functions with both.

## Force

Every [Descriptor](Descriptor.md) splits into a const portion in FLASH and a RAM portion behind its
`P_STATE`. A composite whose part has the same split owns two RAM portions, and holding the part's
whole descriptor brings the part's own `P_STATE` with it: a second pointer, in FLASH, to RAM the
composite allocates. Pointed into the composite's state, it is a derived pointer only an init macro
can keep right; allocated apart, the composite's state is split across objects. What stays still is
the composite's one `P_STATE`, and designated initializers at the config site.

## Shape

```c
/* Blinky.h */
typedef struct Blinky_State
{
    Timer_State_T TimerState;   /* the part's state, inside the composite's */
    bool IsOn;
    uint32_t OnTime;
    uint32_t OffTime;
    void (*PatternFunction)(const struct Blinky * p_this);
}
Blinky_State_T;

typedef const struct Blinky
{
    Pin_T PIN;
    Timer_Base_T TIMER_BASE;    /* the part's descriptor */
    Blinky_State_T * P_STATE;
}
Blinky_T;

/* Blinky.c */
void Blinky_Blink_OnOff(Blinky_T * p_blinky, uint32_t duration)
{
    Blinky_On(p_blinky);
    _TimerT_StartOneShot(&p_blinky->TIMER_BASE, &p_blinky->P_STATE->TimerState, duration);
}

/* KMC_Main.c, Kelly_KMC */
.BUZZER =
{
    .PIN = { .P_HAL_PIN = BOARD_BUZZER_PIN_HAL, .ID = PIN_ID_INIT(BOARD_BUZZER_PIN_ID), .IS_INVERT = false, },
    .TIMER_BASE = { .P_TIME = &SysTime_Millis, .FREQ = MILLIS_TIMER_FREQ, },
    .P_STATE = &(Blinky_State_T){},
},
```

- **Each state has one pointer**, the composite's `P_STATE`, so no member holds a second address
  that must agree with it. Every field lands unchanged, so the config site writes designated
  initializers and needs no init macro ([InitMacros.md](../Conventions/InitMacros.md)).
- **The composite pairs descriptor and state at each call.** Both come from the same `p_blinky`, so
  the pairing a handle enforces ([DescriptorTemplate.md](DescriptorTemplate.md)) holds by
  construction.

### What the part offers its composites

| The part's layer | Takes | Who calls it | Timer |
|---|---|---|---|
| Public | its handle or descriptor | anyone | `TimerT_Poll(TimerT_T * p_timer)` |
| Protected | its descriptor and its state, apart | its own module, and a composite that holds both | `_TimerT_Poll(const Timer_Base_T * p_base, Timer_State_T * p_state)` |
| Internal | whatever it needs | its own module only | `_StateMachine_ReleaseAsyncInput(p_active)` |

- **A protected function is named as its public counterpart with a leading `_`**: C has no access
  keyword, and the shared name is what marks the counterpart. The rule is in
  [ApiScoping.md](../Conventions/ApiScoping.md).
- **A composite includes the part's public header**, never its `_` file: `Timer.h` brings
  `_TimerT.h` through `TimerT.h`.

## In code

- `Blinky_T` — `Transducer/Blinky/Blinky.h`: `TIMER_BASE` with `Blinky_State_T.TimerState`, run by
  `_TimerT_*` in `Blinky.c`.

## Consequences

- **The part must offer a protected layer**, taking its descriptor and its state apart. Hall,
  PulseTimer and UserDIn do not yet.
- **Each call names both portions**, `&p->TIMER_BASE, &p->P_STATE->TimerState`, where a handle call
  names one.
- **One pointer less per part in FLASH**, and no init macro at the config site.

## Rejected

- **The part's handle pointed into the composite's state**: the handle's `P_STATE` holds
  `&composite_state->Part`, which an init macro must derive (Blinky's `BLINKY_INIT_FROM`, before
  2026-12-20). Dropped by the owner with the rule that a config writes designated initializers
  wherever they serve. The macro also wrote its state argument twice, so a compound literal there
  became two objects, each a separate state.

## Related

### In its place: the part's own handle, with its own state

```c
typedef const struct Blinky { Pin_T PIN; Blinky_State_T * P_STATE; TimerT_T TIMER; } Blinky_T;   /* Blinky_State_T without TimerState */

.TIMER = { .BASE = { .P_TIME = &SysTime_Millis, .FREQ = MILLIS_TIMER_FREQ, }, .P_STATE = &(Timer_State_T){0}, },
```

- **Use it** where the part has no protected layer, or where a composite only starts and stops the
  part and never runs it. Motor's timers, `Hall_RotorSensor_T`'s parts and `Shifter_T`'s `UserDIn_T` pins take this form
  today.
- **It costs** one more pointer per part in FLASH and one more state object, and the composite's
  state is no longer whole.

### Used with it

- [DescriptorTemplate.md](DescriptorTemplate.md): a template primitive is a protected layer
  already, as `_TimerT_*` is.
- [DescriptorModule.md](DescriptorModule.md): the composite is usually a module descriptor.

## Open

### Composites not yet in this form

| Composite | Part | Today | Protected layer |
|---|---|---|---|
| `Motor_T.STATE_MACHINE`, `MotorController_T.STATE_MACHINE` | StateMachine | the part's handle pointed into the composite's state, `P_ACTIVE` = `&state.StateMachine` through `MOTOR_STATE_MACHINE_INIT` | `_StateMachine_*(p_active, p_context, ...)` |
| `Motor_T.CONTROL_TIMER`, `SPEED_TIMER`; `MotorController_T.MILLIS_TIMER` | Timer | the part's handle, with its own state | `_TimerT_*` |
| `Hall_RotorSensor_T.HALL`, `.TIMER` | Hall, PulseTimer | the parts' descriptors, each with its own state | none |
| `Shifter_T.FORWARD_DIN`, `REVERSE_DIN`, `NEUTRAL_DIN` | UserDIn | the parts' descriptors, each with its own state (2026-12-20, replacing `SHIFTER_INIT_FROM`) | none |

- **A state machine's composite would hold no `StateMachine_T`.** The machine is a global `const`
  (`MSM_MACHINE`), the context is the composite itself, and the active state is already a member of
  the composite's state. Whether `StateMachine_T` stays for standalone machines, and what
  `Framework/StateMachine/Architecture.md` then says of `P_CONTEXT`, is open.
- **Hall, PulseTimer and UserDIn need a protected layer first**: each splits its descriptor's fixed
  part from its `P_STATE` and offers `_Hall_*`, `_PulseTimer_*`, `_UserDIn_*` taking both.
- **Layer names**: DescriptorTemplate.md's Open item on `_TimerT_` and `_RingT_` naming their layers
  differently.

## Source

- The owner's ruling, 2026-12-20: this form for every composition of descriptors, the part's own
  handle kept in its place, and a leading `_` read as protected.
- **Protected access**, C++ `protected` (Stroustrup, *The C++ Programming Language* 4e §20.5): a
  member open to derived classes and closed to other code. Here the composite takes the derived
  class's place.
- **Linux's double-underscore variants**: `__skb_queue_tail` beside `skb_queue_tail`, the form that
  leaves a precondition, the lock, to its caller. The `_` counterpart here leaves the pairing to its
  caller.
- **Linux's embedded timers**: a driver holds `struct timer_list` inside its own struct and passes
  `&dev->timer` to `mod_timer()`, as Blinky holds `TimerState`. Linux has no descriptor parameter,
  because its clock, `jiffies`, is global.

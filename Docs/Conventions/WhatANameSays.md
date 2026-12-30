---
type: convention
---

# What a Name Says

A name says what the thing is, not how it relates to something else; a wrapper over functions named that way may take its use as its name.

A qualifier names a relation: the rate a value is measured against, a direction, where the thing is used. It may come after the name to refine it, but never takes the name's place. Names then sort by concept, the way an object's methods sit under the object.

## Backed by

A principle that has no file yet ([README.md](README.md)).

## Instead of

| A name for | Says what it is | Instead of |
|---|---|---|
| A quantity's unit or base | `_pu_turn`, `_pu_rad`: the angle per Ts at ω_pu = 1.0, in turns or in radians | `_pu_nyquist`, a qualifier; `_pu_tick`, which names time for an angle base |
| Each of two asymmetric operations | what triggers it, whether it answers a request, what goes in and what comes out | a direction pair: Tx/Rx, Producer/Consumer |
| A function | its group before the verb, its variant after ([Naming.md § Functions](Naming.md#functions)) | `StateMachine_CallInput_Branch` |
| A compound | the noun first, then its qualifiers ([Naming.md § Word order](Naming.md#word-order)) | a qualifier first: MinOutput |

#### Asymmetric operations get asymmetric names.
For the CAN handlers, the Rx handler takes a peer's frame as a request and may answer it. The Tx builder turns node state into a frame on the node's own clock, unsolicited. A direction pair would name them as mirror images, and they are not. Look in the library's vocabulary first (`Protocol_Req_T`, `Protocol_ProcReqResp_T`). Then try standard terms: J1939-21 Request, Command and Broadcast-Response, or OSI confirmed and unconfirmed services.

## The Wrapper Named by Its Use

[ConditionalCompilation.md](ConditionalCompilation.md) splits a choice the build makes into two layers, and each layer takes its own kind of name.

| Layer | Holds | Its name says |
|---|---|---|
| Wrapper | the one `#if`, which only dispatches | what the callers use it for |
| Variants | one implementation each, compiled in every build | what the thing is: its law, its method, its source |

### Selection Points in the Code

| Wrapper | Its use | Variants | Each says | Option |
|---|---|---|---|---|
| `Motor_FOC_ResolveISupplyLimits`, `Motor/Motor/Motor_FOC.c` | set the supply window that the motor's current limits resolve within | `Motor_VBusILimits_PowerBalance`, `_PhaseBound`, `_VDerate` | the law | `VBUS_I_LIMIT_POWER_BALANCE`, `_PHASE_BOUND`, `_V_DERATE` |
| `Motor_FOC_MatchVFreewheel`, `Motor/Motor/Motor_FOC.c` | match the loop to the motor's voltage, from Freewheel to Run | `FOC_MatchIVSensor`, `FOC_MatchIVSpeed` | the source of the voltage | `MOTOR_V_MATCH_SENSOR`, `_SPEED` |
| `Phase_WriteSvpwm`, `Motor/Motor/Phase/Phase_Svpwm.h` | write the phase voltages out as duty | `svpwm_midclamp`, `svpwm_midclamp_ceiling`, `svpwm_clamp` | the zero-sequence placement | `PHASE_SVPWM_MIDCLAMP`, `_MIDCLAMP_CEILING`, `_CLAMP` |

#### The variants' names free the wrapper's.
A use is kept out of a name because it would displace what the thing is. Over named variants, what the thing is stays stated one layer down, so the wrapper loses nothing by naming the use. The caller reads why the call is there, and the wrapper's body reads what runs.

#### The use is what holds in every build.
Which variant runs is the build's choice, so a wrapper named for one variant would be wrong in the builds that select another. The option takes the variant's word instead: `VBUS_I_LIMIT_POWER_BALANCE` selects `_PowerBalance`.

#### A variant keeps its own name because it is also read without the wrapper.
It compiles in every build and is callable directly, so a test, the link map or a second caller meets it alone. `FOC_MatchIVSpeed` is what `Motor_FOC_MatchVFreewheel` runs under `MOTOR_V_MATCH_SPEED`, and also the fallback inside `FOC_MatchIVSensor` while the sensor capture is incomplete. Named for the freewheel, it would be wrong at the second call.

### Which Name the Function Takes

The owner's ruling is that the wrapper may be named by its use. These cases are its reading, not yet the owner's.

| Case | Name | Example |
|---|---|---|
| The wrapper puts the result to a use: stores it, writes it out, runs at one point in the program | the use | the three above |
| The wrapper only dispatches, and is the same operation as its variants | the operation; each variant adds its suffix ([Naming.md § Units and variants](Naming.md#units-and-variants)) | `FOC_ProcIFeedback` over `_Base` and `_Decouple` |
| The caller makes the choice, not the build | no wrapper: the caller calls the function by what it is | `Motor_Config_IsValid`, which checks, and `Motor_Config_Validate`, which repairs |
| Nothing is selected, and the wrapper adds nothing of its own | no wrapper: a second name alone is a pass-through ([WrapperSurface.md](../Patterns/WrapperSurface.md)) | |

## From

- The unit or base, 2026-10-15; asymmetric operations, 2026-09-27; the wrapper named by its use, the owner, 2026-12-29.
- **The wrapper, published:** Beck, *Smalltalk Best Practice Patterns* (1997), Intention Revealing Message and Intention Revealing Selector, pp. 48–51. `highlight:` only calls `reverse:`, so the callers say what they want done, not how it is done. It differs in two ways:
  - Beck names every method for what it accomplishes, since each class can hold its own implementation under the one name. C has no such dispatch, so here each implementation needs a name of its own, and that name says what it is.
  - Beck keeps a wrapper that only renames. Here a wrapper also selects, or adds work of its own.

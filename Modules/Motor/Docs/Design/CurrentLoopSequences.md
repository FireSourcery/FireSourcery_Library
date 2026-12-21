---
type: design
---

# Current Loop Sequences

The current loop's sequence built is **before**, a trigger that converts the phase-current set ahead of the control cycle's top: its take never waits or misses, and its 62 µs from sample to load holds from 0.82 to 1.5 times the estimated ISR durations, where each faster form misses on faster code, loses its load point on slower code, or carries a hazard ([CurrentSampling.md](CurrentSampling.md) has it as built).

## Forms

At the estimated ISR durations (k 1), and over the factor k on every duration. A board's measurements of the form it builds are in the board repo.

| Form | Sequence | Sample → load, k 1 | Over k | Park angle − sample | CPU per 50 µs | Status |
|---|---|---|---|---|---|---|
| **before** | The trigger converts the set 16.5 µs before the control cycle's top; the between ISR marks and arms the next | 62.0 µs | 37.0 below 0.82, where the write makes the bottom; 62.0 to 1.5 | +12.0 µs | 32 / 13 µs | **Built, since 2026-11-03** |
| after | The same, the set started 5.6 µs after the top, the latest the take finds it | 39.9 | 139.9 below 0.99, a miss; 39.9 to 1.31; then 64.9 | −10.1 | 39 / 5 | Never built: faster code misses |
| before+V, after+V | before or after, and the off cycle's LOOP writes the held V at its own angle | 62.0, 39.9 | before's; after+V 64.9 or 89.9 below 0.99 | +12.0, −10.1 | 32 / 28, 39 / 21 | before+V built 2026-10-25 to 11-02, not adopted |
| bottom | The requests on the off cycle, so the taking cycle writes before the bottom | 35.5 | 35.5 to 1.01, then 60.5 | +10.5 | 29 / 29 | Built 2026-11-02 to 11-04. On hardware the write missed the bottom |
| every | One set per PWM period | 22.2, at half the durations | 72.2 below 0.95, a miss; 22.2 to 1.30 | | 20 / 20 | S32's form |
| 1a, software start, the take finds the set | The PWM ISR starts the set at its top; the ADC ISR, above it, captures before the take | 43.5 | 69.6 below 0.62, a miss; 44.1 to 1.25; then 67.9 | −6.5 | 41 / 21 | An outcome of the software start, not a design. The fallback |
| 1b, software start, the take misses | The set lands after the take; the next control cycle's LOOP takes it | 93.5 | 69.6 to 0.81, then 93.8 | +43.5, the next cycle's angle | 30 / 32 | 1a's build on slower code, or with the ADC ISR at the PWM ISR's priority. KE06 ran it until 2026-10-25 |
| 1c, software start, the take waits | The LOOP spins at its take until the capture | 43.5 | 19.6 to 0.62, 44.1 to 1.25, then 67.9 | −6.5 | 41 / 21 | Never built: the trigger removes the wait too |
| 2a, PI at the completion | The ADC ISR runs the PI through ON_PHASE after the PWM ISR returns | 43.5 | 19.6 to 0.60, 44.2 to 1.21, then 68.0 | −6.5 | 41 / 21 | Built, off (`MOTOR_I_FEEDBACK_ON_PHASE`). Coherent only with the software start |
| 2b, PI at the completion, preempting | The ADC ISR, above the PWM ISR, preempts the LOOP | 43.5 | 19.6 to 0.63, 44.1 to 1.6 | −56.5, the previous cycle's angle | 41 / 21 | A priority setting with three hazards. Never built |

- **Park angle − sample:** the Park's angle against IB's sample instant.
- **CPU per 50 µs:** the set's PWM cycle / the next.
- **Delay to actuation** is sample → load + 146 µs in the example chain: the reading's age through the sense filter, 96 µs at hold τ 10 µs and 300 Hz, plus 50 µs, half the 2-period hold.

![Sample → load by k, every form](../Simulation/ISample/PwmSampleSequenceSummary.png)

## Terms

- **Top, bottom, load point.** The PWM ISR runs at the counter's top; the bottom is half a period later, 25 µs at 20 kHz. A duty written before the bottom loads there, else at the next top: [PwmConvention.md](../Refsheets/PwmConvention.md).
- **Control cycle.** The PWM ISR that runs the LOOP: every top at 50 µs, every 2nd top at 100 µs, where the other PWM ISR is the **between ISR**.
- **The set.** One ADC FIFO per control cycle: VSOURCE, IA, IB, IC, then any main-thread channels behind them.
- **The take.** Where the LOOP reads the captured set, Parks it at its angle and runs the PI. The capture's flags are the token.
- **Sample → load.** From IB's sample to the load of the duties the PI computed from it. It moves in 25 µs steps with the durations.
- **k.** A factor on every estimated ISR duration; k 1 is the estimate.
- **Taking cycle, off cycle.** With the I loop on every 2nd PWM ISR, the one that takes the set and the one between.
- **The triggered forms' names** say where the set starts and what the PWM ISR between control cycles does: **before**, **after**, **+V**, **bottom**, **every**. **wait** adds 1c's spin at the take.
- **Old ids.** The simulation's figures keep 1a to 1c, 2a, 2b. Until 2026-11-04 the triggered forms were 3A (bottom, the alternating form: its I Sample Cycle armed, its I Feedback Cycle took), 3A-r (before+V, after+V), 3A-rw (after+V, wait), 3A-v (bottom, VBus off), 3A-n (every marked channel on one trigger) and 3B (every); before had none.

## The Model

[pwm_sample_sequences.py](../Simulation/ISample/pwm_sample_sequences.py) runs the PWM and ADC ISRs on a preemptive two-level scheduler; the forms are in `isample_sequences.py`, the model in `isample_model.py`.

### Assumptions

- TOF every 50 µs, the set started every 2nd. The set lands 8.5 µs after its start; both load points are enabled.
- Equal priorities don't preempt. A tie between pending IRQs goes to the ADC (15) over FTM2 (19).
- Durations are estimates from a linked KE06 image's instruction counts, about 32 ns each: PI 9.6 µs, output 5.1, requests 7.2, the ADC ISR's capture 7.5 with VSOURCE's divide. A KE06 build measured about 1.2 times them for the code, 1.4 for the ADC ISR.
- The software start and the PI at the completion run the alternating form's cycles, the requests every cycle.
- One sample runs the PI once, and its flags are the token. Triggered is the software start's take with the miss timed out: the set lands before the PWM ISR starts.

### Park Angle Lag at 300 Hz, τ 10 µs

How far the Park's angle trails the current it is applied to; the regulated current leads the command by that angle. At the estimate:

| Form | Park angle lag | True Id off, at 100 A |
|---|---|---|
| 1b, Parked in the LOOP | 142 µs, 15.4° | 26 A |
| 1b, Parked at the completion (`MOTOR_I_CAPTURE_ON_PHASE`, removed 2026-11-01) | 96 µs, 10.4° | 18 A |
| 2a | 96 µs | |
| before, before+V | 108 µs, 11.7°: the next top's angle, 12 µs after the sample | 20 A |
| bottom | 106.5 µs, 11.5°: the next top's angle, 10.5 µs after the sample | 20 A |

`FOC_I_SAMPLE_DELAY` leaves sample → load unchanged and cuts the lag to the delay value's error.

## Triggered

The sample's place in the period doesn't change its age through the sense filter, so the conversion can move ahead of the top. The trigger starts the set; it lands, and the ADC ISR captures it, in idle time before the PWM ISR, so the take finds it. Like AN12235's Figure 12, a trigger starts the conversion and the FOC follows the completion; here the PWM ISR runs the FOC, at a fixed time after the landing, instead of the completion ISR.

### The Load Point Sets the Start

Each variant runs at the latest start whose write makes its load point at k 1; an earlier start buys margin.

| Load point | What sets the latest start | Its risk |
|---|---|---|
| The bottom, 25 µs after the top: bottom | The write: nothing before the take but the angle, so it lands 23.2 µs after the top once the ADC ISR is done, which may run past the top by the 1.8 µs left | Slower code: past the cliff the write loads at the next top |
| The next top, 50 µs after: before and after, with or without +V | The take: the requests run before it, so the write lands past the bottom whatever the start (30.4 µs in at before's start, 37.9 at the latest), and the start can be as late as the take still finds the set, 5.6 µs after the top | Faster code: the take misses, and the next control cycle takes the set, or the off cycle's LOOP where it runs one (+V) |

- **Margin runs opposite ways.** A start set by the bottom fails on slower code; a start set by the take fails on faster code. Both take margin by starting earlier: bottom at 16.5 µs before the top, after at 2.6 µs after it. before, at 16.5 µs before, has the take's whole lead. The wait buys it at the take instead, and doesn't move bottom's start.
- **The delay's reach.** KE06's `SIM_SOPT0[DELAY]`, 8 bits, counts from the bottom. At the bus clock it reaches 14.8 µs before the top; later starts need the `SIM_SOPT0[BUSREF]` divider: ÷2 reaches 4.6 µs before the top, ÷4 15.8 µs after.

Sample → load by k. * marks a miss: a later cycle takes the set. Holds: the k over which the variant keeps its load point. every runs at half KE's durations, a stand-in for S32's, its start S32's PDB1 delay. The bottom rows carry each cycle's arm and the throttle and brake on the off cycle's trigger; before's between ISR carries the marks and the arm; the +V rows are without the arm.

| Variant, start | The delay's clock | k 0.8 | 0.9 | 1.0 | 1.1 | 1.2 | Holds, k | Write at k 1 | CPU per 50 µs |
|---|---|---|---|---|---|---|---|---|---|
| **Loads at the bottom** | | | | | | | | | |
| bottom, 14.4 µs before the top, the latest | ÷2 | 34.9 µs | 34.9 | 34.9 | 59.9 | 59.9 | to 1.00 | 24.8 µs | 30 / 28 µs |
| bottom, 15 µs before the top, built | bus | 35.5 | 35.5 | 35.5 | 60.5 | 60.5 | to 1.01 | 24.2 | 29 / 29 |
| bottom, the same, all 7 main-thread channels on the off cycle's trigger | bus | 35.5 | 35.5 | 35.5 | 60.5 | 60.5 | to 1.01 | 24.2 | 28 / 31 |
| bottom, until 11-03, a cycle that walks the throttle and brake | bus | 35.5 | 35.5 | 60.5 | 60.5 | 60.5 | | 26.2 | 28 / 27 |
| bottom, 16.5 µs before the top, the ADC ISR before the top | bus | 37.0 | 37.0 | 37.0 | 62.0 | 62.0 | to 1.06 | 23.2 | 28 / 30 |
| bottom, VBus off, 11.4 µs before the top, the latest | ÷2 | 31.9 | 31.9 | 31.9 | 56.9 | 56.9 | to 1.00 | 24.8 | 30 / 28 |
| bottom, VBus off, 15 µs before the top | bus | 35.5 | 35.5 | 35.5 | 60.5 | 60.5 | to 1.06 | 23.2 | 28 / 30 |
| every, 1.7 µs before the top, the latest | S32 | 72.2* | 72.2* | 22.2 | 22.2 | 22.2 | 0.95 to 1.30 | 19.0 | 20 / 20 |
| every, wait, the same start | S32 | 22.2 | 22.2 | 22.2 | 22.2 | 22.2 | to 1.30 | 19.0 | 20 / 20 |
| every, wait, 4.6 µs after the top, the latest | S32 | 15.9 | 15.9 | 15.9 | 40.9 | 40.9 | to 1.00 | 25.0 | 26 / 26 |
| **Loads at the next top** | | | | | | | | | |
| **before, 16.5 µs before the top, built** | bus | 37.0 | 62.0 | 62.0 | 62.0 | 62.0 | 0.82 to 1.5, the sweep's end | 30.4 | 32 / 13 |
| after, 5.6 µs after the top, the latest | ÷4 | 139.9* | 139.9* | 39.9 | 39.9 | 39.9 | 0.99 to 1.31 | 37.9 | 39 / 5 |
| after, 2.6 µs after the top, the latest at k 0.8 | ÷4 | 42.9 | 42.9 | 42.9 | 42.9 | 42.9 | 0.78 to 1.31 | 37.9 | 39 / 5 |
| before+V, 16.5 µs before the top, built until 11-02 | bus | 37.0 | 62.0 | 62.0 | 62.0 | 62.0 | 0.82 to 1.5 | 30.4 | 32 / 28 |
| before+V, 14.8 µs before the top, the bus clock's reach | bus | 35.3 | 60.3 | 60.3 | 60.3 | 60.3 | 0.82 to 1.47 | 31.6 | 33 / 27 |
| after+V, 5.6 µs after the top, the latest | ÷4 | 64.9* | 89.9* | 39.9 | 39.9 | 39.9 | 0.99 to 1.31 | 37.9 | 39 / 21 |
| after+V, wait, the same start | ÷4 | 39.9 | 39.9 | 39.9 | 39.9 | 39.9 | to 1.31 | 37.9 | 39 / 21 |
| after+V, 2.6 µs after the top, the latest at k 0.8 | ÷4 | 42.9 | 42.9 | 42.9 | 42.9 | 42.9 | 0.78 to 1.31 | 37.9 | 39 / 21 |
| after+V, wait, 17.6 µs after the top, the latest | ÷8 | 27.9 | 27.9 | 27.9 | 52.9 | 52.9 | to 1.00 | 49.8 | 50 / 22 |

- **bottom at 15 µs was the built case.** The latest start, 14.4 µs before the top, is 0.4 µs past the bus clock's reach; 15 µs, 250 ticks, is the nearest, the ADC ISR ending 1 µs past the top. Started at 16.5 µs, the ADC ISR ends before the top: to k 1.06.
- **after+V, wait at 17.6 µs** is a bound, not a case: the taking cycle spins to fill 50 of 50 µs, with no room for SysTick, and needs ÷8.
- **every** loads at the bottom with time to spare: its write lands 19.0 µs in, so the take, not the write, sets its start.

![Triggered, loads at the bottom](../Simulation/ISample/PwmSampleSequence_LoadBottomPanels.png)

![Triggered, loads at the next top](../Simulation/ISample/PwmSampleSequence_LoadTopPanels.png)

![Triggered: the start against each variant's load point](../Simulation/ISample/PwmSampleSequence_StartCalibration.png)

![before at the estimate](../Simulation/ISample/PwmSampleSequence_LoadTop.png)

![every at S32's half durations](../Simulation/ISample/PwmSampleSequence_EveryCycle.png)

## Alternatives

### Software Start: 1a, 1b, 1c

The ADC ISR captures the I set, which sets the token. The LOOP takes it in `Motor_FOC_AngleControl` after `FOC_SetTheta`, Parks it at its own angle, and runs the PI. One thread runs the state machine, the PI and the duty write.

#### Whether the take finds the set depends on the time from the start to the landing, against the time from the top to the take.

- **1a, the take finds it.** The ADC ISR preempts the LOOP before the take. The take Parks the set at θk and the PI runs in this cycle: 43.5 µs to load.
- **1b, the take misses.** The set lands after the take. The next cycle's LOOP takes it, Parked at θk+1, 43.5 µs after the sample: 93.5 µs to load, or 69.6 where that LOOP's write makes the bottom (k below 0.82).

What decides it:
- **The ADC ISR's priority.** At the PWM ISR's priority the capture waits for the PWM ISR to return, so the take always misses. Above it, the capture preempts wherever the LOOP is: on the KE06 build, 1 above the PWM ISR's 2.
- **What the LOOP runs before the take.** With the requests first, the take is about 16 µs after the top at the estimate, and the set lands at 10.5 µs. Code faster than k 0.62 reaches the take first. FOC first, which ran nothing before the take, missed at the estimate: [The LOOP's Order](#the-loops-order-foc-first).
- **Main-thread channels in the set's FIFO.** The walk fills each FIFO with the lowest marked channels, and COCO waits for the whole FIFO: about 2.1 µs per channel, up to 8.5. At the estimate, 3 or more make the take miss. The simulation assumes a 4-channel FIFO.
- **The take needs no mask.** Each cycle converts one set: the ISR either finishes before the take's check, or lands after a check that found no token.

#### 1c waits at the take, so it never misses.

- At the estimate the set is in before the take, so 1c is 1a: 43.5 µs. Faster than k 0.62 it waits instead of missing, and makes the same period's bottom: 19.6 µs.
- Spin on the token the capture sets, or on the I set's ADC marks, which it clears; not on `ADACT`, which clears a few cycles before the ISR is entered. Bound the wait, so a set that never lands falls back to 1b.
- Waiting on the ADC ISR's capture keeps the capture in one place. Polling the ADC from the PWM ISR instead consumes the completion the ADC IRQ was pended for, so the ADC ISR has to check COCO.

#### Work moved ahead of the take delays the write by its length.

Whatever the PI reads but the sample doesn't change can run before the take: the requests, the I limits (`Motor_FOC_ResolveISupplyLimitsOnSpeed`, `Motor_ResolveILimits`), VBus's reciprocal. None of it makes the write earlier: it delays the write by its length, less the time the take would otherwise wait. In 1a it delays the take past the landing, which is what makes 1a find the set.

#### Parking at the completion takes the angle the LOOP last set.

A state's ON_PHASE action can Park at the capture with `Motor_FOC_CaptureI`, at the angle `FOC_T` holds, and its LOOP take the set with `Motor_FOC_TakeCapturedI`. On 1b that is θk, −6.5 µs from the sample. On 1a the ISR preempts before the LOOP's `FOC_SetTheta`, so it Parks at the previous cycle's angle: 2b's hazard. On the trigger it Parks at the previous control cycle's angle, 100 µs old.

![1a](../Simulation/ISample/PwmSampleSequence_1a_TakeHit.png)

![1b](../Simulation/ISample/PwmSampleSequence_1b_TakeMiss.png)

![1c](../Simulation/ISample/PwmSampleSequence_1c_TakeWait.png)

### PI at the Completion: 2a, 2b

The ADC ISR captures the set, Parks it, and runs the PI and the duty write, through `_StateMachine_ActionInput` with ON_PHASE. The completion is the synchronization: the PI runs after the capture, on the same thread, so it never misses.

- **AN12235's Figure 12** has this structure: the ADC conversion-complete ISR runs the FOC on the currents sampled mid-period, and the duties take effect in the next PWM cycle. AN12235 has no PWM-cycle ISR: its one periodic ISR also runs the state machine and the slow loop. Here the PWM ISR keeps the LOOP, the angle and the requests, so two threads touch the torque path's state.
- **One duty writer per cycle.** The simulation's PWM ISR skips its inverse Park and write on the sampling cycle. The code doesn't: its LOOP writes every cycle.
- **2a, at the PWM ISR's priority.** The PI waits for the whole PWM ISR, then runs in the same period: one load point earlier than 1b. The sampling cycle carries both ISRs, 41 of 50 µs at the estimate, full from k 1.21. The 1 ms SysTick thread shares the priority, and as an exception it runs first when pending, which delays the PI further.
- **2b, above the PWM ISR.** The PI no longer waits, so it holds the next top out to k 1.6. Three hazards, each needing a change: the Park takes the angle the LOOP last set, the previous cycle's when it preempts before `FOC_SetTheta` (set the angle before the ADC starts); ON_PHASE can dispatch to a state whose entry the PWM ISR is in the middle of (mask the ADC IRQ around transitions); the LOOP's own later write can overwrite the completion's duty (the LOOP doesn't write in sampling cycles in the states that take ON_PHASE).
- **Under the trigger** the completion comes before the control cycle's top, so it would Park at the previous control cycle's angle every cycle, unless the ADC ISR also read the sensor. That is the whole control cycle in the completion ISR, AN12235's structure, not a variant of this one.

![2a](../Simulation/ISample/PwmSampleSequence_2a_AdcCallback.png)

![2b](../Simulation/ISample/PwmSampleSequence_2b_Preempt.png)

### `MOTOR_I_FEEDBACK_ON_PHASE` as Built

- **The handler,** `Motor_FOC_ProcTorqueFeedback` in `Motor/Motor/Motor_FOC.c`: the take, which Parks at the angle the LOOP last set; `FOC_ProcIFeedback`; the inverse Park; `Motor_FOC_WriteDuty`. Not `Motor_FOC_ProcAngleControl`, the LOOP's whole torque step, which at the completion would step the requests a second time, request `UserCmd` instead of the ramp's held output, set θ again, and not write the duty.
- **No request image.** The torque path holds its own requests: i_q is `TorqueRamp`'s output, i_d the field-weakening integrator's (`FOC_IdFw`), or 0 without field weakening. The state entries already match them (`Motor_FOC_MatchTorqueIState`, `FOC_MatchIdFieldWeakening`), so a completion between an entry and its first LOOP is bumpless.
- **The states.** The handler is in the action tables of `MOTOR_STATE_RUN`, `INTERVENTION_STATE_TORQUE_ZERO` and `INTERVENTION_STATE_SPEED_ZERO`, whose table `INTERVENTION_STATE_SAFE_STOP` shares. Action inputs reach only the active leaf state (`State_ActionInput`), so a state holding V0 or floating never writes duty from the completion.
- **Duty.** The LOOP still writes every cycle. If the ADC ISR ends within 25 µs of the top, its duties load at the bottom; otherwise at the next top, and the next LOOP's write follows at the bottom.
- **Current mode only.** Run's voltage mode (`Motor_FOC_ProcAngleV`) is commented out. Reinstating it needs Run's ON_PHASE entry to follow `FeedbackMode.Current`.
- **Gate.** Measure the ADC ISR's end against the top on the sampling cycle before choosing it. At the estimate it ends 46 µs after the top as built, 41 with the LOOP's duplicate write skipped, and its duties load at the next top.
- **Cost.** 480 B on a KE06 build (2026-11-01); `_Motor_FOC_ProcTorqueReq` then calls `Motor_FOC_AngleControl` instead of inlining it.
- **Boards.** A board's completion must call `Motor_ADC_OnIabc_Thread`; one whose completion dispatches no ON_PHASE fails the option with `#error`.

### Loads at the Bottom: bottom

The I loop on every 2nd PWM ISR (`MOTOR_I_LOOP_DIVIDER` 2). The I Sample Cycle armed the set, stepped the requests and wrote at its own angle without a PI; the I Feedback Cycle took the set, ran the PI and wrote, with nothing before its take but the angle. Built 2026-11-02 to 11-04.

- **Its claim** was the bottom load point: the I Feedback Cycle's write 24.2 µs after the top at the estimate, 0.8 µs before the bottom's cliff. 35.5 µs, to k 1.01.
- **On a KE06 build** the ISRs ran about 1.2 times the estimate. The write came about 29 µs past the top and loaded at the next top: 64.0 µs, against before's 62.0, for an extra LOOP every 50 µs (the angle, the inverse Park and the write, about 33 µs of CPU per 100 µs) and 472 B more flash. Dropped 2026-11-04.
- **What it had over before:** each write applied for one PWM period, the off cycle's at its own angle, 5.4° against 10.8° between writes at 300 Hz electrical. That needs the write within half a PWM period, 25 µs after the top.
- **The requests' rate.** Field weakening and `TorqueRamp` stepped on the I Sample Cycle only, so the ramp's slope and the field-weakening gain were per I loop cycle, and the config's units converted at `MOTOR_I_LOOP_FREQ`. Removed with the divider: the requests step every control cycle. The rate stays, `MOTOR_I_LOOP_FREQ` equal to `MOTOR_CONTROL_FREQ`, for a board that can't fit the requests and the PI in every control cycle: `Motor_Clock.h` lists what the divided path needs back.
- **VBus.** VSOURCE on the I Feedback Cycle's own trigger took its conversion and capture out of the I set: the set landed 2.5 µs sooner and its ADC ISR lost about 3.5 µs, at the cost of pairing the set with the VBus sampled 50 µs before it. Moving only the reciprocal's divide (`fract16_div`, 3.0 µs) into the off cycle, **bottom, VBus off**, would move the latest start for the bottom from 14.4 to 11.4 µs before the top, 31.9 µs, with `VBusInv_Pu` 100 µs older than the `VBus_Pu` beside it. Never built; moot without an off cycle. Earlier, VBus on the main thread (`VBUS_CAPTURE_ON_MAIN`, removed 2026-11-02) read a `VBus_Pu` up to 1 ms old, its two stores split across a PWM ISR.

![bottom at the estimate](../Simulation/ISample/PwmSampleSequence_LoadBottom.png)

![bottom, VBus off](../Simulation/ISample/PwmSampleSequence_LoadBottomVBusOffCycle.png)

### The Off Cycle's Write: +V

before is before+V's taking cycle without the off cycle's LOOP. That LOOP, `Motor_FOC_AngleControl` with no fresh set, ran `FOC_SetTheta` at the off cycle's angle and `FOC_ProcInvClarkePark` on the held Vd, Vq, then the duty write. The PI and the magnitude run at 10 kHz either way, so the current loop's delay and the 100 µs hold on Vd, Vq are the same: the extra write refreshes the applied vector's angle, and nothing else.

| | The applied angle's error, at load → at the end of the hold | Mean lag | At 300 Hz electrical | At 416 Hz |
|---|---|---|---|---|
| before: one write per 100 µs | 50 → 150 µs | 100 µs | ±5.4° about 10.8° | ±7.5° about 15° |
| +V: the off cycle re-rotates | 50 → 100 µs | 75 µs | ±2.7° about 8.1° | ±3.7° about 11° |

- The mean is absorbed by the PI's integrators: Vd, Vq converge pre-rotated. The inverse Park has no output-side advance; `FOC_I_SAMPLE_DELAY` offsets the I Park only.
- The sawtooth costs cos(±5.4°), 0.15 % of torque, and a d-axis sawtooth of ±9 % of |V| at 10 kHz, filtered by L/R.
- Its price: the off cycle's LOOP, 21 µs at the estimate, against the between ISR's 5; the I loop divider through the library, +508 B and the step-or-hold in four LOOPs. On the credit side, the off cycle's LOOP catches a late set: 64.9 µs against 139.9 for after.
- **Not adopted 2026-11-04.** If it comes back it needn't bring the divider: a re-rotation at a predicted angle, θ + ω·50 µs, in the between ISR costs an inverse Park, a Clarke and a write, no capture and no requests. What would reopen it: torque ripple or the vector's angle at the top of the speed envelope, or a motor with far more pole pairs.

![before+V at the estimate](../Simulation/ISample/PwmSampleSequence_LoadTopSplit.png)

### The LOOP's Order: FOC First

`MOTOR_I_FEEDBACK_FIRST`, built 2026-10-25, removed 2026-11-01. The torque LOOPs ran FOC first: `Motor_FOC_ProcTorqueHeld` (the angle, the take, the PI on the held `TorqueRamp` output and `FOC_IdFw`, the inverse Park), `Motor_FOC_WriteDuty`, then `Motor_FOC_StepTorqueReq`. The PI took the requests one tick old, and ON_SPEED ran after the write.

#### The order matters only where the take doesn't wait.

The take, the PI and the write run in the same order either way; FOC first only moves the requests (7.2 µs at the estimate) and ON_SPEED from before the take to after the write.

| | k 0.6 | 0.8 | 1.0 | 1.2 | 1.4 | The write at k 1 |
|---|---|---|---|---|---|---|
| before, the requests first: the built order | 37.0 µs | 37.0 | 62.0 | 62.0 | 62.0 | 30.4 µs |
| bottom, the requests on the off cycle, 15 µs | 35.5 | 35.5 | 35.5 | 60.5 | 60.5 | 24.2 |
| before, FOC first | 37.0 | 37.0 | 37.0 | 62.0 | 62.0 | 23.2 |
| 1c, the requests first | 19.2 | 43.8 | 43.5 | 43.0 | 67.6 | 39.5 |
| 1c, FOC first | 19.2 | 43.8 | 43.5 | 43.0 | 42.6 | 34.2 |
| 1a, the requests first | 69.2 | 43.8 | 43.5 | 43.0 | 67.6 | 39.5 |
| 1a, FOC first | 69.2 | 68.8 | 68.5 | 93.0 | 42.6 | 73.2 |
| before+V, VBus's divide in the off cycle | 37.0 | 37.0 | 62.0 | 62.0 | 62.0 | 30.4 |
| before+V, the same, the set 3.0 µs later | 34.0 | 34.0 | 59.0 | 59.0 | 59.0 | 30.4 |

- **before.** The set is in at the top, so the take never waits. The requests before it push the write from 23.2 to 30.4 µs, past the bottom at 25: FOC first gave 37 µs to k 1.06. bottom got the same write without an order, the requests on the off cycle.
- **1c.** The take waits for the capture until about 18 µs, and the requests run inside that wait, overrunning it only from about k 1.3. FOC first is never worse there.
- **Not 1a.** Without a wait an early take misses: FOC first puts the take at about 9 µs, before the set lands at 10.5.
- **Its cost:** the PI on requests one tick old, +508 B on KE06, ON_SPEED after the write, and two orders in each of the four LOOPs. The convention it set: a timing gap is tuning, not an option ([ConditionalCompilation.md](../../../../Docs/Conventions/ConditionalCompilation.md)).

### The Main-Thread Channels

The throttle, brake, and the heat and V monitors share the one ADC on KE06, marked by the main thread every 15 ms or every second.

| Way | Effect | Status |
|---|---|---|
| Walked after the set by software starts, one FIFO at a time | The walk's completion, about 2 µs of ADC ISR, landed inside the taking cycle before its write: one PI output in 150 loaded at the next top, 60.5 µs | Until 2026-11-03 |
| Every marked channel on the one trigger | Up to 4 of them ahead of the set, padded with VSOURCE to a fixed 8, the start moved to 24.2 µs before the top: 36.7 µs | 2026-11-02 to 11-03 |
| Alternating sets: VSOURCE and the others on the off cycle's trigger | Their completion landed at the taking cycle's top, where nothing waited; a channel marked between arms waited at most 100 µs | 2026-11-03 to 11-04 |
| **One FIFO:** up to 4 behind the set | The set's completion waits for them: 10.4 µs alone, 13.0 with them on KE06. The rest wait a control cycle | **Built** |

![The main-thread channels, walked and alternating](../Simulation/ISample/PwmSampleSequence_OtherChannels.png)

## Source

- NXP AN12235 Rev. 1, §4.1.3, Figure 12, p. 14: the FOC in the ADC conversion-complete ISR, on currents a PDB-timed trigger samples mid-period ([AN12235](../Literature/AN12235.pdf)).

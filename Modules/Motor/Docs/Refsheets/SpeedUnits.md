---
type: refsheet
---

# Speed Units

The motor holds an electrical speed in two units: **speed pu**, a fraction of the speed base, which the back-EMF sets, and **angle dt**, the electrical angle per control period.
Both derive from one frequency in `angle_freq_t`.
Why there are two bases: [motor_electrical_math.md § Two complementary bases](../Design/motor_electrical_math.md#two-complementary-bases).

## The Two Units

| | Speed pu | Angle dt |
|---|---|---|
| Type | Q15 in `accum32_t` | `angle_dt_t`, int16; `Angle_T.Delta` holds it shifted left 16 |
| Unit | $\omega / \omega_{base}$, $\omega_{base}$ the speed base | angle16 per control period $T_s = 1/F_s$, `MOTOR_CONTROL_FREQ` |
| Full scale, 32768 | the speed base: phase-peak back-EMF $V_{base}/2$ | $\pi$ per $T_s$: $F_s/2$ electrical |
| Set by | the motor's Kv and the board's $V_{base}$ (`Motor_Board_VMaxVolts`) | $F_s$ only |
| Past full scale | saturates at ±1.0 | wraps at ±π |
| Held in | `RotorSensor_State_T.Speed_Pu`; `SpeedRamp`, `PidSpeed`; `Config.SpeedLimitForward_Pu`, `SpeedLimitReverse_Pu`, `OpenLoopRampSpeedFinal_Pu` | `RotorSensor_State_T.AngleSpeed.Delta`; `OpenLoopAngle.Delta` |
| Read by | the speed loop, ramps and limits; the user command; the state machine's speed tests (`Motor_IsSpeedZero`, `Motor_IsSpeedFreewheelLimitRange`); the back-EMF estimate `Motor_GetVSpeed_Pu` | angle integration, $\theta \mathrel{+}= \Delta\theta$; FOC decoupling and back-EMF (`Motor_GetDecouplingOmega` → `FOC_CaptureSpeed`); the observers |

- **Angle dt is speed pu at the turn base,** $\omega_{base} = \pi F_s$: the base the electrical model runs on, free of the motor.
- **Each sensor publishes both.** It measures one and converts the other ([Conversion](#conversion)): `_RotorSensor_SetDelta` writes angle dt, `_RotorSensor_SetSpeedPu` speed pu, each through a two-sample average.

## Speed pu and Voltage

The speed base puts $\omega_{pu} = 1.0$ where the phase-peak back-EMF reaches $V_{base}/2$ (`MOTOR_SPEED_BASE_V_PU`), so a speed in pu is twice its back-EMF in V pu.

| Quantity, $V$ in pu of $V_{base}$ | Speed pu | Code |
|---|---|---|
| Phase-peak back-EMF $v$ | $2v$ | `Motor_SpeedOfVPhase_Pu`; back, $v = \omega_{pu}/2$: `_Motor_GetVSpeed_Pu` |
| Line-to-line back-EMF | $2v_{LL}/\sqrt{3}$ | |
| Speed base | 1.0, at $v = 0.5$ | `MOTOR_SPEED_BASE_V_PU`, `Motor_SpeedBase_AngleFreq` |
| Rated speed | $V_{nominal}$ | `Motor_SpeedRated_Pu` |
| The current loop's circle, radius $r$ per bus | $2 r V_{bus}$ | `Motor_FOC_SpeedVCircleOf_Pu`, `Motor_FOC_SpeedVLimit_Pu`; $r$ = `FOC_V_CIRCLE_PER_V_BUS` |
| Freewheel limit, where a floated bridge starts to charge the bus | $2 V_{ref} m/\sqrt{3}$ | `Motor_GetSpeedFreewheelLimit_Pu`; $V_{ref}$ and $m$: [Motor_StateMachine.md](../../Motor/Motor_StateMachine.md), Freewheel limit |

- **The map holds at the configured ψ.** Kv sets the speed base, so a motor whose real ψ differs has another back-EMF at the same speed pu. `VSpeedAdjustment` scales the estimate in `Motor_GetVSpeed_Pu`; nothing else applies it. Kv's convention: [motor_electrical_math.md § Kv convention](../Design/motor_electrical_math.md#kv-convention).
- **Angle dt reaches voltage through the motor's ψ at the turn base,** $v = \Delta\theta \cdot \psi_{turn}$: `FOC_CaptureSpeed` writes it to `OmegaPsi`. At $\Delta\theta_{base}$ it is 0.5, as at speed pu 1.0.

## Conversion

| Direction | Equation | Code | Called from |
|---|---|---|---|
| Speed pu → angle dt | $\Delta\theta = \omega_{pu} \, \Delta\theta_{base} / 2^{15}$ | `Angle_CaptureSpeed_Pu`, `Angle_IntegrateSpeed_Pu` | the encoder's capture; the open loop |
| Angle dt → speed pu | $\omega_{pu} = (\Delta\theta \cdot \mathrm{Inv}) \gg 16$, $\mathrm{Inv} = \mathtt{INT32\_MAX} / \Delta\theta_{base}$ | `Angle_ResolveSpeed_Pu` | the sensorless and sin/cos sensors |
| The base | $\Delta\theta_{base} = F_{base} / F_s = \omega_{base} \cdot 2^{15} / (\pi F_s)$ | `Motor_SpeedBase_AngleDt` | |

- **`Angle_ResolveSpeed_Pu` clamps $|\Delta\theta|$ to $\Delta\theta_{base}$,** so the speed pu it resolves saturates at ±1.0 while angle dt runs on to ±π.
- **The reference is an `Angle_SpeedPuRef_T`:** `AngleDtBase` is $\Delta\theta_{base}$, `InvAngleDtBase_Fract32` is Inv. Each sensor holds one in `RotorSensor_State_T.UnitRef.SpeedPuRef`. `RotorSensor_InitUnitsFrom` sets it, from `Motor_InitUnits` in `Motor_Reset`: `PollingFreq` = `MOTOR_CONTROL_FREQ`, `AngleFreqBase` = `Motor_SpeedBase_AngleFreq`.
- **A change of Kv, pole pairs or $V_{base}$ moves the speed base.** Every value stored in speed pu, such as `SpeedLimitForward_Pu`, then means another rpm. A value stored in angle dt moves only with $F_s$.

## The Shared Root and Other Encodings

The canonical speed is electrical, in angle16 per second (`angle_freq_t`, Hz in Q16). Both units derive from it; rpm and rad/s are views at the boundary. Mechanical = electrical / pole pairs. An angle16 is 65536 per turn, so 32768 is π rad and `ANGLE16_PER_RADIAN` = $2^{15}/\pi$ = 10430.

| Encoding | Type | Unit | At the speed base | From $\omega$ [rad/s] |
|---|---|---|---|---|
| Frequency | `angle_freq_t` | angle16/s | `Motor_SpeedBase_AngleFreq`, $F_{base}$ | $F = \omega \cdot 2^{15}/\pi = f \cdot 65536 = \mathrm{erpm} \cdot 65536 / 60$ |
| Angle dt | `angle_dt_t` | angle16/$T_s$ | `Motor_SpeedBase_AngleDt`, $\Delta\theta_{base}$ | $\Delta\theta = F / F_s$ |
| Speed pu | Q15 | $\omega_{base}$ | 32768 | $\omega_{pu} = \Delta\theta \cdot 2^{15} / \Delta\theta_{base}$ |
| Mechanical rpm | | rpm | `Motor_SpeedBase_Rpm` | $\mathrm{rpm} = F \cdot 60 / (65536 \cdot P)$ |

| Unit | To `angle_freq_t` | From `angle_freq_t` |
|---|---|---|
| Hz | `ANGLE_FREQ`, `angle_freq` | `angle_freq_to_hz` |
| erpm | `ANGLE_FREQ_OF_RPM`, `angle_freq_of_rpm` | `rpm_of_angle_freq` |
| rad/s, scaled | `ANGLE_FREQ_OF_RADS`, `angle16_of_arc(rads, scale)` | `angle16_arc_length(rate, scale)` |
| angle16/$T_s$ | `angle_freq_of_angle_dt` | `ANGLE_DT_OF_FREQ`, `angle_dt_of_angle_freq` |
| Mechanical rpm | | `mech_rpm_of_el_angle_freq` |
| Speed pu as rpm | `Motor_Speed_PuOfRpm` | `Motor_Speed_RpmOfPu` |
| Turn base | `ANGLE_FREQ_NYQUIST`, `angle_freq_nyquist` = $F_s \cdot 2^{15}$ | |
| Rad base | `ANGLE_FREQ_OF_RADS(Fs)` = $F_s \cdot 2^{15}/\pi$ | |

## Example

Kv 150 (rpm per bus volt), 4 pole pairs, $V_{base}$ 94 V, $F_s$ 20 kHz.

| Quantity | Value |
|---|---|
| Speed constant `PsiInv`, 1/ψ | 1,310,720 angle16/s per V |
| $F_{base}$ | 61,603,840 angle16/s: 940 Hz electrical, 14,100 rpm |
| $\Delta\theta_{base}$ | 3080 |
| Inv | 697,234 |
| Speed pu 1.0 | 14,100 rpm; back-EMF 47 V phase peak, 81.4 V line-to-line |
| Speed pu, 1 LSB | 0.43 rpm |
| Angle dt full scale | 10 kHz electrical, 150,000 rpm |
| Angle dt, 1 LSB | 20,000 angle16/s: 0.305 Hz electrical, 4.58 rpm; 10.6 LSB of speed pu |

# Design

Features of the motor stack and the reasoning behind them: how each works, its decisions and their
alternatives, analysis. A note is filed here, not in the library's
[Docs/Design/](../../../../Docs/Design/README.md), when it stays inside the motor stack. Sheets that
belong to no one feature are in [Refsheets/](../Refsheets/README.md); what stays true whatever the
code is in [Theory/](../Theory/README.md).

---

## Entry shape

The library's, in [Docs/Design/README.md](../../../../Docs/Design/README.md#entry-shape): one topic
per file, and a feature with several notes gets a subfolder (`Sensorless/`). A note's plots and the
scripts behind them are in [Simulation/](../Simulation/README.md). The notes here were written
before that shape and take its front matter and fields when next touched.

---

## Documents

| Document | About |
|---|---|
| [CurrentLoopSequences.md](CurrentLoopSequences.md) | The current loop's sequence built is **before**, a trigger that converts the phase-current set ahead of the control cycle's top: its take never waits or misses, and its 62 µs from sample to load holds from 0.82 to 1.5 times the estimated ISR durations, where each faster form misses on faster code, loses its load point on slower code, or carries a hazard ([CurrentSampling.md](CurrentSampling.md) has it as built). |
| [CurrentSampling.md](CurrentSampling.md) | Where the phase-current sample sits in the PWM period, how its conversion starts, and where the current loop takes it. |
| [FolderLayout.md](FolderLayout.md) | Where a folder under `Modules/Motor/` goes: nested in the module it is a part of, or beside it. |
| [ILimitsRouting.md](ILimitsRouting.md) | The I limit sources and their routing, as one diagram. It has no title or claim line yet. |
| [InputVsLoop.md](InputVsLoop.md) | Where the periodic `LOOP` and the asynchronous inputs of the two built machine instances meet the one word they share, `StateMachine_Active_T.p_ActiveState`, and the context their handlers write. |
| [LimitChain.md](LimitChain.md) | The whole chain in one picture: the V side (the modulation circle, the d band, the q budget, the VLimit half-plane, the PidIq band, the field-weakening target and `IdFw`) and the I side (motoring and generating by Direction, the supply window by the sign of v_q, the torque ramp's limits), meeting at the current PI. |
| [LimitPhysics.md](LimitPhysics.md) | Which bound binds where, and why each frame needs its key. |
| [ModulationLimit.md](ModulationLimit.md) | The current loop's modulation limit is its v_dq circle radius, `FOC_V_CIRCLE_PER_V_BUS`. |
| [StateMachineOverview.exp.md](StateMachineOverview.exp.md) | The design behind [StateMachineOverview.md](StateMachineOverview.md): the engine conventions both machines rely on, and the decisions, with the options rejected. |
| [StateMachineOverview.md](StateMachineOverview.md) | Motor control runs two hierarchical state machines on one engine, [Framework/StateMachine](../../../Framework/StateMachine/Architecture.md): an `MSM_MACHINE` per motor, and one `MCSM_MACHINE` for the controller, which holds the system states and, under `MC_STATE_MAIN`, the app's sub-states. |
| [VLimitPolicy.md](VLimitPolicy.md) | The q-axis voltage band of the current loop: where [FOC_T] `VLimit` lets v_q go each cycle, and what that does to current control. |

### MotorElectrical/

| Document | About |
|---|---|
| [MotorElectrical/Motor_Electrical.md](MotorElectrical/Motor_Electrical.md) | ω_base comes from the board's V_MAX: SpeedBase [rpm] = Kv * V_MAX. The notes behind [Motor_Electrical.h](../../Motor/Components/Motor_Electrical.h) and `Motor_UnitBasis_T`. |
| [MotorElectrical/TwoBases.md](MotorElectrical/TwoBases.md) | ψ_pu and L_pu are per-unit at a speed base: the turn base and the speed base. |
| [MotorElectrical/SpeedBase.md](MotorElectrical/SpeedBase.md) | The stored speed constant, a BEMF speed per volt, and the speed base derived from it. |
| [MotorElectrical/KvConvention.md](MotorElectrical/KvConvention.md) | Kv, Ke, ψ and Kt, per bus volt and line-to-line. |
| [MotorElectrical/InductanceRate.md](MotorElectrical/InductanceRate.md) | L takes the shape of ψ: the rate is the speed at which the reactance X = ω · L reaches 1 Ω. |
| [MotorElectrical/BaseConversion.md](MotorElectrical/BaseConversion.md) | How the conversions route through one core, and the open round-trip rounding. |
| [MotorElectrical/ElectricalStorage.md](MotorElectrical/ElectricalStorage.md) | FOC and the sensorless observer hold no unit bases and no model config: what is stored, and the view each gets. |
| [MotorElectrical/PerUnitQuantities.md](MotorElectrical/PerUnitQuantities.md) | The bases, the per-unit quantities and the voltage terms, as tables. |
| [MotorElectrical/TurnBase.md](MotorElectrical/TurnBase.md) | The turn base at Fs = 20 kHz, and the bases by k. |
| [MotorElectrical/InductanceEncodings.md](MotorElectrical/InductanceEncodings.md) | Worked example: ω · L · I_base / V_base at three encodings. |

### Sensorless/

| Document | About |
|---|---|
| [Sensorless/Sensorless.exp.md](Sensorless/Sensorless.exp.md) | The detail behind [Sensorless.md](Sensorless/Sensorless.md): why the observer has its shape, what the float-plant runs found, the options evaluated and not built, and what is open. |
| [Sensorless/Sensorless.md](Sensorless/Sensorless.md) | The rotor angle from the stator's EMF: the extended-EMF sliding-mode observer (`EmfObserver_T`, `Stator/EmfObserver.h`) behind the `RotorSensor_T` interface (`Sensorless_Sensor_T`, `RotorSensor/Sensorless/Sensorless_Sensor.h`), and its start-up chain (`RotorSensor/Sensorless/Motor_Sensorless.c`). |
| [Sensorless/SensorlessMath.md](Sensorless/SensorlessMath.md) | The math under `EmfObserver_T` and `AnglePll_T`, drawn as shapes. |
| [Sensorless/SensorlessStructure.md](Sensorless/SensorlessStructure.md) | The types and files behind the sensorless rotor sensor: what holds what, and where each is declared. |

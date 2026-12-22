# Sensorless Structure

The types and files behind the sensorless rotor sensor: what holds what, and where each is declared. How it runs each cycle, its states and what is not wired: [Sensorless.md](Sensorless.md).

## Types

```mermaid
classDiagram
    direction LR
    class Motor_T {
        RotorSensor_Table_T SENSOR_TABLE
        P_MOTOR
    }
    class Motor_Context_T {
        p_ActiveSensor
        RotorSensor_State_T SensorState
        Motor_Config_T Config
        FOC_T Foc
        Phase_Input_T PhaseInput
    }
    class Sensorless_Sensor_T {
        RotorSensor_T BASE
        P_OBSERVER
        P_FOC
        P_ELECTRICAL
        P_NVM_CONFIG
    }
    class RotorSensor_T {
        P_VTABLE
        P_STATE
    }
    class SENSORLESS_SENSOR_VTABLE {
        INIT
        INIT_UNITS
        CAPTURE_ANGLE
        CAPTURE_STATOR
        CAPTURE_SPEED
        IS_FEEDBACK_AVAILABLE
        ZERO_INITIAL
        VERIFY_CALIBRATION
    }
    class RotorSensor_State_T {
        Angle_T AngleSpeed
        UnitRef
        Speed_Pu
    }
    class EmfObserver_T {
        Stator_Winding_T Winding
        EmfObserver_Axis_T Alpha, Beta
        EmfObserver_Axis_T D, Q
        AnglePll_T Pll
        fract16_t VOutAlpha, VOutBeta
        EmfObserver_Config_T Config
    }
    class EmfObserver_Axis_T {
        Stator_Axis_T Stator
        fract16_t Z
        fract16_t Emf
    }
    class Stator_Axis_T {
        fract16_t I
        fract16_t IPrev
        fract16_t V
    }
    class Stator_Winding_T {
        accum32_t R
        accum32_t L
        accum32_t G
    }
    class AnglePll_T {
        Angle_T Base
        PID_T LoopFilter
        fract16_t PhaseError
        AnglePll_FilterTuning_T FilterTuning
        ufract16_t Magnitude
        uint16_t LockCount
        uint16_t LossCount
    }
    class EmfObserver_Config_T {
        fract16_t K_smo
        fract16_t SmoSat
        fract16_t LpfCoef
        AnglePll_FilterTuning_T PllFilterTuning
        PID_Tuning_T Pll
    }
    class Motor_Electrical_T {
        Rs
        LqInv
    }

    Motor_T --> Motor_Context_T : P_MOTOR
    Motor_T *-- Sensorless_Sensor_T : SENSOR_TABLE.SENSORLESS
    Sensorless_Sensor_T *-- RotorSensor_T : BASE
    RotorSensor_T --> SENSORLESS_SENSOR_VTABLE : P_VTABLE
    RotorSensor_T --> RotorSensor_State_T : P_STATE
    Motor_Context_T *-- RotorSensor_State_T : SensorState
    Motor_Context_T --> RotorSensor_T : p_ActiveSensor
    Motor_Context_T *-- Motor_Electrical_T : Config.Electrical
    Sensorless_Sensor_T --> EmfObserver_T : P_OBSERVER, static
    Sensorless_Sensor_T --> Motor_Electrical_T : P_ELECTRICAL
    Sensorless_Sensor_T --> EmfObserver_Config_T : P_NVM_CONFIG, in NVM
    EmfObserver_T *-- Stator_Winding_T : Winding
    EmfObserver_T *-- EmfObserver_Axis_T : D, Q wired
    EmfObserver_T *-- AnglePll_T : Pll
    EmfObserver_T *-- EmfObserver_Config_T : Config, the RAM copy
    EmfObserver_Axis_T *-- Stator_Axis_T : Stator, the model
```

| Type | Declared in | Holds |
|---|---|---|
| `Motor_T` | [Motor.h](../../../Motor/Motor.h) | The motor's const instance: the sensor table, with the sensorless entry, and the pointer to its context |
| `Motor_Context_T` | [Motor.h](../../../Motor/Motor.h) | The motor's state: the active sensor, the sensor state every sensor shares, the config with its electrical model, the FOC |
| `Sensorless_Sensor_T` | [Sensorless_Sensor.h](../../../Motor/RotorSensor/Sensorless/Sensorless_Sensor.h) | The adapter, const: the `RotorSensor_T` base, and pointers to the observer, the FOC, the electrical model and the tuning in NVM |
| `RotorSensor_T` | [RotorSensor.h](../../../Motor/RotorSensor/RotorSensor.h) | The base entry every sensor starts with: its vtable and the shared state |
| `SENSORLESS_SENSOR_VTABLE` | [Sensorless_Sensor.c](../../../Motor/RotorSensor/Sensorless/Sensorless_Sensor.c) | The adapter's `RotorSensor_VTable_T`: its eight operations |
| `RotorSensor_State_T` | [RotorSensor.h](../../../Motor/RotorSensor/RotorSensor.h) | What a sensor publishes: angle and speed, the unit reference, the speed in per unit |
| `EmfObserver_T` | [EmfObserver.h](../../../Motor/Stator/EmfObserver.h) | The observer's state: the winding, the αβ and dq axes, the PLL, the held command, the config's RAM copy |
| `EmfObserver_Axis_T` | [EmfObserver.h](../../../Motor/Stator/EmfObserver.h) | One axis: the stator model, the correction `Z`, the estimate ê |
| `Stator_Axis_T` | [Stator.h](../../../Motor/Stator/Stator.h) | One axis of the stator equation: I at the period's end and start, V across it |
| `Stator_Winding_T` | [Stator.h](../../../Motor/Stator/Stator.h) | R, L and G = 1/L at the rad base |
| `AnglePll_T` | [AnglePll.h](../../../../Math/Angle/AnglePll.h) | θ̂ and ω̂ (`Base`), the loop filter, the detected magnitude, the lock and loss counts |
| `EmfObserver_Config_T` | [EmfObserver.h](../../../Motor/Stator/EmfObserver.h) | The tuning: `K_smo`, `SmoSat`, `LpfCoef`, the PLL's filter tuning and PI |
| `Motor_Electrical_T` | [Motor_Electrical.h](../../../Motor/Components/Motor_Electrical.h) | The motor's model, the winding's source: Rs, and 1/ψ, 1/Ld, 1/Lq as angle frequencies |

- The observer is allocated by the table entry (`SENSORLESS_SENSOR_INIT`), so `Motor_Context_T` carries none of it.
- `RotorSensor_State_T` is shared by every sensor of the motor.

## Files

```mermaid
flowchart TB
    subgraph App["Application"]
        PWM["BOARD_PWM_ISR"]
        ADC["ADC completion ISR"]
    end
    subgraph MotorLayer["Motor"]
        Thread["Motor_Thread.h<br/>Motor_PWM_Thread"]
        SM["Motor_StateMachine.c<br/>PASSIVE entry, feedback lost"]
        Chain["Motor_Sensorless.c<br/>start-up chain"]
        FOCm["Motor_FOC.c<br/>Motor_FOC_AngleControl, Motor_FOC_WriteDuty marks the tick"]
        Analog["ADC/Motor_ADC.h<br/>PhaseInput"]
    end
    subgraph SensorLayer["Sensor"]
        RS["RotorSensor.h<br/>the vtable, RotorSensor_State_T"]
        Adapter["Sensorless_Sensor.h, .c<br/>vtable methods, CAPTURE_STATOR"]
    end
    subgraph ModelLayer["Model"]
        Obs["EmfObserver.h"]
        Stator["Stator.h"]
    end
    subgraph MathLayer["Math"]
        Pll["Math/Angle/AnglePll.h"]
        SMath["stator_math.h, foc_math.h"]
        Base["Angle.h, PID.h"]
    end

    PWM --> Thread
    ADC --> Analog
    Thread --> RS
    Thread --> SM
    SM --> Chain
    SM --> FOCm
    RS -. P_VTABLE .-> Adapter
    Chain --> FOCm
    FOCm --> Analog
    Adapter --> Obs
    Obs --> Stator
    Obs --> Pll
    Obs --> SMath
    Pll --> Base
```

| Layer | File | Does |
|---|---|---|
| Motor | [Motor_Thread.h](../../../Motor/Motor_Thread.h) | `Motor_PWM_Thread`: each control cycle `RotorSensor_CaptureAngle`, the state machine, then `Motor_CaptureStator` |
| Motor | [Motor_StateMachine.c](../../../Motor/Motor_StateMachine.c) | `PASSIVE`, which goes to `RUN` once `RotorSensor_IsFeedbackAvailable`; the exit when feedback is lost |
| Motor | [Motor_Sensorless.c](../../../Motor/RotorSensor/Sensorless/Motor_Sensorless.c) | The start-up chain's states |
| Motor | [Motor_FOC.c](../../../Motor/Motor_FOC.c) | `Motor_FOC_AngleControl`; `Motor_FOC_WriteDuty` marks the cycle the FOC wrote |
| Motor | [Motor_ADC.h](../../../Motor/ADC/Motor_ADC.h) | The phase captures into `PhaseInput` |
| Sensor | [RotorSensor.h](../../../Motor/RotorSensor/RotorSensor.h) | The vtable type and `RotorSensor_State_T` |
| Sensor | [Sensorless_Sensor.h](../../../Motor/RotorSensor/Sensorless/Sensorless_Sensor.h) | The adapter's type and its table entry, `SENSORLESS_SENSOR_INIT` |
| Sensor | [Sensorless_Sensor.c](../../../Motor/RotorSensor/Sensorless/Sensorless_Sensor.c) | The vtable's methods, `CAPTURE_STATOR` among them |
| Model | [EmfObserver.h](../../../Motor/Stator/EmfObserver.h) | The observer: `EmfObserver_Eemf_Proc`, `EmfObserver_HoldV`, its config |
| Model | [Stator.h](../../../Motor/Stator/Stator.h) | The stator axis and winding: `Stator_Axis_Integrate`, `Stator_Winding_INext` |
| Math | [AnglePll.h](../../../../Math/Angle/AnglePll.h) | The tracker: `AnglePll_Predict`, `AnglePll_Correct`, the lock |
| Math | [stator_math.h](../../../Motor/Math/stator_math.h) | The stator equation's terms and the SMO's steps: `stator_i_next`, `smo_z`, `lpf_step` |
| Math | [foc_math.h](../../../Motor/Math/foc_math.h) | The frame transforms, `foc_alphabeta` and `foc_dq` |
| Math | [Angle.h](../../../../Math/Angle/Angle.h) | `Angle_T`: an angle and its delta per cycle |
| Math | [PID.h](../../../../Math/PID/PID.h) | `PID_T`, the PLL's loop filter |

- An arrow runs from the caller, or from the file that includes. The dotted one is the vtable: callers reach the adapter only through `P_VTABLE`.
- `BOARD_PWM_ISR` and the ADC completion ISR are the board project's.

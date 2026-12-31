# Motor_OpenLoop

The commands on the OPEN_LOOP branch, and its sub-states. [Motor_OpenLoop.h](Motor_OpenLoop.h) is the API; [Motor_StateMachine.md § OPEN_LOOP](../Motor_StateMachine.md#open_loop) is the state.

## Shelved

### Output Activation in Jog

Sat in `Motor_OpenLoop.c`, `OpenLoop_Jog()`, first line. Superseded by `Phase_ActivateOutput()` in `PhaseAlign_Entry()`.

```c
if (Phase_IsFloat(&p_motor->PHASE) == 0) Phase_ActivateV0(&p_motor->PHASE);
```

### Sub-State Ids

Sat in `Motor_OpenLoop.h`, after the extern block. The OPEN_LOOP sub-states have no path ids yet. Allocating them, with the encoder's and sensorless's, is pull request #9.

```c
/*
    Open Loop SubState
*/
typedef enum Motor_OpenLoop_StateId
{
    MOTOR_OPEN_LOOP_STATE_ENTER,
    MOTOR_OPEN_LOOP_STATE_PASSIVE,
    // MOTOR_OPEN_LOOP_STATE_CMD,
    MOTOR_OPEN_LOOP_STATE_ALIGN,
    MOTOR_OPEN_LOOP_STATE_RUN,
    // MOTOR_OPEN_LOOP_STATE_VALIDATE_ALIGN,
    MOTOR_OPEN_LOOP_STATE_START_UP_ALIGN,
    MOTOR_OPEN_LOOP_STATE_START_UP_RUN,
}
Motor_OpenLoop_StateId_T;

static inline Motor_OpenLoop_StateId_T Motor_OpenLoop_GetStateId(const Motor_Context_T * p_motor) { return StateMachine_GetActiveSubStateId(&p_motor->StateMachine, &MOTOR_STATE_OPEN_LOOP); }
```

### Command Ids in the State Module

Sat next. The wire fixes these values, so the id is `Motor_Var_OpenLoopCmd_T` in [Motor_Var.h](../Motor_Var.h). This is a copy of it.

```c
/*
    Access by Id - directly correspond to VarId
*/
typedef enum Motor_OpenLoop_Cmd
{
    MOTOR_OPEN_LOOP_CMD_ENTER,
    MOTOR_OPEN_LOOP_CMD_PHASE_OUTPUT,
    MOTOR_OPEN_LOOP_CMD_PHASE_ALIGN,
    MOTOR_OPEN_LOOP_CMD_ANGLE_ALIGN,
    MOTOR_OPEN_LOOP_CMD_JOG,
    MOTOR_OPEN_LOOP_CMD_STARTUP,
}
Motor_OpenLoop_Cmd_T;
```

### Command Id Packed with the State Input

Sat next. Each command is a typed function now, so no command id goes through the state input.

```c
typedef enum Motor_OpenLoop_Cmd
{
    MOTOR_OPEN_LOOP_CMD_PHASE_OUTPUT = (1 << 8) | MOTOR_STATE_INPUT_OPEN_LOOP,
}
Motor_OpenLoop_Cmd_T;
static void Motor_OpenLoop_Input(Motor_T * p_motor, State_T * p_subState) { StateMachine_Tree_Input(&p_motor->STATE_MACHINE, MOTOR_STATE_INPUT_OPEN_LOOP, { Motor_OpenLoop_Cmd_T , value}; }
```

### Command Dispatch

Sat at the end of `Motor_OpenLoop.h`. A copy of `_Motor_Var_OpenLoopCmd_Call()` in [Motor_Var.c](../Motor_Var.c).

```c
/******************************************************************************/
/*
    Vard Id
*/
/******************************************************************************/
void _Motor_OpenLoop_VarCmd(Motor_T * p_motor, Motor_OpenLoop_Cmd_T varId, int32_t varValue)
{
    switch (varId)
    {
        case MOTOR_VAR_OPEN_LOOP_ENTER:         Motor_OpenLoop_Enter(p_motor);                                      break;
        case MOTOR_VAR_OPEN_LOOP_PHASE_OUTPUT:  Motor_OpenLoop_SetPhaseOutput(p_motor, (Phase_VOutMode_T)varValue);   break;
        case MOTOR_VAR_OPEN_LOOP_PHASE_ALIGN:   Motor_OpenLoop_SetPhaseAlign(p_motor, (Phase_Id_T)varValue);        break;
        case MOTOR_VAR_OPEN_LOOP_ANGLE_ALIGN:   Motor_OpenLoop_SetAngleAlign(p_motor, varValue);                    break;
        case MOTOR_VAR_OPEN_LOOP_JOG:           Motor_OpenLoop_SetJog(p_motor, varValue);                           break;
        case MOTOR_VAR_OPEN_LOOP_RUN:           Motor_OpenLoop_StartRunChain(p_motor);                              break;
        // case MOTOR_VAR_OPEN_LOOP_HOMING:     break;
    }
}
```

### Start-Up Align in Steps

Sat in `Motor_OpenLoop.c`, `StartUpAlign_Next()`, after its return. It stepped A, INV_C, B before RUN. The start-up align now holds one current vector at phase A, `Motor_FOC_StartStartUpAlign()`.

```c
if (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true)
{
    _StateMachine_TransitionTo(&p_motor->P_MOTOR->StateMachine, (void *)p_motor, &OPEN_LOOP_STATE_RUN);
    // switch (_Phase_ReadDutyAlign(&p_motor->PHASE).Bits)
    // {
    //     case PHASE_ID_A: p_motor->P_MOTOR->OpenLoopAngle.Angle = Phase_AngleOf(PHASE_ID_INV_C); break;
    //     case PHASE_ID_INV_C: p_motor->P_MOTOR->OpenLoopAngle.Angle = Phase_AngleOf(PHASE_ID_B); break;
    //     case PHASE_ID_B: _StateMachine_TransitionTo(&p_motor->P_MOTOR->StateMachine, (void *)p_motor, &OPEN_LOOP_STATE_RUN); break;
    //     default: _StateMachine_TransitionTo(&p_motor->P_MOTOR->StateMachine, (void *)p_motor, &MOTOR_STATE_FAULT); break;

    //     // case PHASE_ID_A: p_motor->P_MOTOR->OpenLoopAngle.Angle = Phase_AngleOf(PHASE_ID_B); break;
    //     // case PHASE_ID_INV_A: p_motor->P_MOTOR->OpenLoopAngle.Angle = Phase_AngleOf(PHASE_ID_B); break;
    //     // case PHASE_ID_C: p_motor->P_MOTOR->OpenLoopAngle.Angle = Phase_AngleOf(PHASE_ID_INV_B); break;
    //     // case PHASE_ID_INV_B: p_motor->P_MOTOR->OpenLoopAngle.Angle = Phase_AngleOf(PHASE_ID_INV_C); break;
    // }
}
```

### Phase Align with I Feedback

Sat at the end of `Motor_OpenLoop.c`. The sub-state is restored in V mode only. The I-mode align at a phase is `Motor_OpenLoop_SetAngleAlign_Phase()`.

```c
/******************************************************************************/
/*
    Phase Align. With or without I Feedback. V mode apply ramp only.
*/
/******************************************************************************/
static void PhaseAlign_Entry(Motor_T * p_motor)
{
    Phase_ActivateV0(&p_motor->PHASE);
    Motor_FOC_StartAlignCmd(p_motor->P_MOTOR);

    // TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles);
    // Phase_ActivateV0(&p_motor->PHASE);
    // PID_Reset(&p_motor->P_MOTOR->Foc.PidId);
    Ramp_SetOutputState(&p_motor->P_MOTOR->TorqueRamp, 0);
    // Ramp_SetLimits(&p_motor->P_MOTOR->TorqueRamp, 0, _Motor_GetIAlign(p_motor->P_MOTOR));
    // Motor_SetFeedbackMode(p_motor, MOTOR_FEEDBACK_MODE_CURRENT);
    // p_motor->P_MOTOR->CalibrationStateIndex = 0U;
}

/*
    Voltage-mode align: open-loop fixed duty (one-shot per call is sufficient).
*/
static void Calibration_Align_V(Motor_T * p_motor, Phase_Id_T id)
{
    Phase_Align(&p_motor->PHASE, id, _Motor_GetVAlign_Duty(p_motor->P_MOTOR));
}

static void Calibration_Align_I(Motor_T * p_motor, Phase_Id_T id)
{
    _Motor_FOC_ProcAngleAlign(p_motor->P_MOTOR, Phase_AngleOf(id), _Motor_GetIAlign(p_motor->P_MOTOR));
    //Motor_FOC_WriteDuty(p_motor);
}

static void PhaseAlign_Loop(Motor_T * p_motor)
{
    Motor_Context_T * const p_values = p_motor->P_MOTOR;
    Phase_Id_T alignPhase = Phase_ReadAlign(&p_motor->PHASE);

    Motor_ProcTorqueRampOpenLoop(p_values);
    if (p_values->FeedbackMode.Current == 1U)
    {
        // if (CaptureIabc)
        // PID_ProcPI(&p_motor->P_MOTOR->PidId, PhaseInput_IAligned_Fract16(&p_motor, alignPhase), Ramp_GetOutput(&p_motor->P_MOTOR->TorqueRamp));
        Phase_Align(&p_motor->PHASE, alignPhase, PID_GetOutput(&p_values->PidId)); /* Id or Iphase */
    }
    else
    {
        // Phase_Align(&p_motor->PHASE, alignPhase, _Motor_GetVAlign_Duty(p_motor->P_MOTOR));
        Phase_Align(&p_motor->PHASE, alignPhase, Ramp_GetOutput(&p_values->TorqueRamp));
    }
}

static const State_T OPEN_LOOP_STATE_PHASE_ALIGN =
{
    // .ID = MOTOR_STATE_ID_OPEN_LOOP,
    .P_TOP = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH = 1U,
    .ENTRY = (State_Action_T)PhaseAlign_Entry,
    .LOOP = (State_Action_T)PhaseAlign_Loop,
    .NEXT = NULL,
};

static State_T * OpenLoop_PhaseAlign(Motor_T * p_motor, state_value_t phaseAlign)
{
    return &OPEN_LOOP_STATE_PHASE_ALIGN;
}

void Motor_OpenLoop_SetPhaseAlign(Motor_T * p_motor, Phase_Id_T align)
{
    static const StateMachine_TransitionCmd_T OPEN_LOOP_CMD_V_ALIGN = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)OpenLoop_PhaseAlign, };
    StateMachine_Tree_InvokeTransition(&p_motor->STATE_MACHINE, &OPEN_LOOP_CMD_V_ALIGN, align);
}
```

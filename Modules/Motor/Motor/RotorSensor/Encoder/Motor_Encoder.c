/******************************************************************************/
/*!
    @section LICENSE

    Copyright (C) 2025 FireSourcery

    This file is part of FireSourcery_Library (https://github.com/FireSourcery/FireSourcery_Library).

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/
/******************************************************************************/
/******************************************************************************/
/*!
    @file   Motor_Encoder.c
    @author FireSourcery
    @brief  [Brief description of the file]
*/
/******************************************************************************/
#include "Motor_Encoder.h"
#include "Encoder_Sensor.h"

#include "../../Motor_StateMachine.h"
#include "../../Motor.h"
#include "../../Motor_Var.h"
#include "../../Motor_FOC.h"
#include "../RotorSensor.h"

#ifdef MOTOR_SENSOR_ENCODER_ENABLE
static inline Encoder_T * GetEncoder(Motor_T * p_motor) { return &p_motor->SENSOR_TABLE.ENCODER.ENCODER; }
static inline Encoder_State_T * GetEncoderState(Motor_T * p_motor) { return GetEncoder(p_motor)->P_STATE; }

typedef struct CalibrationBuffer
{
    uint8_t Step;               /* Direction calibration */
    uint16_t ValidateAngle;     /* Encoder_GetAngle at validate entry */
}
CalibrationBuffer_T;

static_assert(sizeof(CalibrationBuffer_T) <= MOTOR_CALIBRATION_BUFFER_SIZE);

static CalibrationBuffer_T * GetBuffer(Motor_T * p_motor) { return (CalibrationBuffer_T *)p_motor->P_MOTOR->CalibrationBuffer; }

/******************************************************************************/
/*
    Homing States
*/
/******************************************************************************/
/*
    Hold the align vector until the shaft stops moving, then let the caller capture.
    Restarts the settle window on any measured motion.
*/
static bool PollAlignSettled(Motor_T * p_motor)
{
    bool isSettled = TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER);

    if ((isSettled == false) && (Encoder_MT_GetSpeed_Pu(GetEncoderState(p_motor)) != 0))
    {
        TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles);
    }

    return isSettled;
}

static void StartHoming(Motor_T * p_motor)
{
    TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles);
    Phase_ActivateT0(&p_motor->PHASE);
    Encoder_StartHoming(GetEncoderState(p_motor));
    Angle_ZeroCaptureState(&p_motor->P_MOTOR->OpenLoopAngle);
}

static void ProcHoming(Motor_T * p_motor)
{
    Motor_Context_T * p_state = p_motor->P_MOTOR;

    /* alternatively openloop speed/angle ramp */
    if (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true)
    {
        angle16_t angle = Encoder_GetHomingDelta(GetEncoderState(p_motor)) * p_state->Config.Electrical.PolePairs;
        Angle_Integrate(&p_state->OpenLoopAngle, angle);
        Motor_FOC_ProcAngleFeedforwardV(p_state, Angle_Value(&p_state->OpenLoopAngle), _Motor_GetVAlign(p_state), 0);
        Motor_FOC_WriteDuty(p_motor);
        Encoder_ProcHoming(GetEncoderState(p_motor)); /* spend one step of the search travel budget */
    }
}

/*
    A spent travel budget is a missing index channel, not a completed home.
*/
static State_T * HomingTransition(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;

    switch (Encoder_GetHomingStatus(GetEncoderState(p_motor)))
    {
        case ENCODER_HOMING_FOUND:
            Phase_Deactivate(&p_motor->PHASE);
            p_nextState = &MOTOR_STATE_CALIBRATION;
            break;

        case ENCODER_HOMING_TIMEOUT:
            Phase_Deactivate(&p_motor->PHASE);
            p_motor->P_MOTOR->FaultFlags.PositionSensor = 1U;
            p_nextState = &MOTOR_STATE_FAULT;
            break;

        case ENCODER_HOMING_SEARCHING: break;
    }

    return p_nextState;
}

static const State_T STATE_ENCODER_HOMING =
{
    .ID         = MOTOR_CALIBRATION_SUB_ID_ENCODER_HOMING,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_CALIBRATION, .Depth1 = MOTOR_CALIBRATION_SUB_ID_ENCODER_HOMING },
    .P_TOP      = &MOTOR_STATE_CALIBRATION,
    .P_PARENT   = &MOTOR_STATE_CALIBRATION,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)StartHoming,
    .LOOP       = (State_Action_T)ProcHoming,
    .NEXT       = (State_Input0_T)HomingTransition,
};

/*
    Align must precede the sweep. Encoder_CalibrateIndexAngleOffset commits the captured angle as
    the d-axis to Z offset, so the sweep has to start from an established d-axis zero - otherwise
    the captured value is measured in no frame at all and the calibration is meaningless.
*/
static void HomingAlignEntry(Motor_T * p_motor)
{
    TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles);
    Motor_FOC_StartStartUpAlign(p_motor->P_MOTOR);
}

static void HomingAlignLoop(Motor_T * p_motor)
{
    Motor_FOC_ProcStartUpAlign(p_motor);
    Motor_FOC_WriteDuty(p_motor);
}

static State_T * HomingAlignTransition(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;

    if (PollAlignSettled(p_motor) == true)
    {
        Angle_ZeroCaptureState(&p_motor->P_MOTOR->OpenLoopAngle);
        Encoder_CaptureAlignZero(GetEncoderState(p_motor));
        p_nextState = (State_T *)&STATE_ENCODER_HOMING;
    }

    return p_nextState;
}

static const State_T STATE_ENCODER_HOMING_ALIGN =
{
    .ID         = MOTOR_CALIBRATION_SUB_ID_ENCODER_HOMING_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_CALIBRATION, .Depth1 = MOTOR_CALIBRATION_SUB_ID_ENCODER_HOMING_ALIGN },

    .P_TOP      = &MOTOR_STATE_CALIBRATION,
    .P_PARENT   = &MOTOR_STATE_CALIBRATION,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)HomingAlignEntry,
    .LOOP       = (State_Action_T)HomingAlignLoop,
    .NEXT       = (State_Input0_T)HomingAlignTransition,
};


void Motor_Encoder_StartHoming(Motor_T * p_motor)
{
    StateMachine_HSM_Input(&p_motor->STATE_MACHINE, MOTOR_STATE_INPUT_CALIBRATION, (uintptr_t)&STATE_ENCODER_HOMING_ALIGN);
}

/* Commit the measured index position. Valid only after a homing pass started from a fresh align. */
void Motor_Encoder_CalibrateIndexAngleOffset(Motor_T * p_motor)
{
    Encoder_CalibrateIndexAngleOffset(GetEncoderState(p_motor));
}

void Motor_Encoder_Cmd(Motor_T * p_motor, int varId, int varValue)
{
    (void)varValue;
    if (!RotorSensor_Validate(&p_motor->SENSOR_TABLE, p_motor->P_MOTOR->p_ActiveSensor, ROTOR_SENSOR_ID_ENCODER)) return;
    if (p_motor->P_MOTOR->Config.SensorMode != ROTOR_SENSOR_ID_ENCODER) return;

    switch ((Motor_Encoder_Cmd_T)varId)
    {
        case MOTOR_ENCODER_CMD_HOMING:                  Motor_Encoder_StartHoming(p_motor);                 break;
        case MOTOR_ENCODER_CMD_CALIBRATE_INDEX_OFFSET:  Motor_Encoder_CalibrateIndexAngleOffset(p_motor);   break;
        default: break;
    }
}

/*
    Virtual home is a read frame, not a datum - Config.VirtualHomeOffset shifts the reported zero
    and needs no acquisition of its own. Moving to it is a position command once homed,
    and waits on closed loop position control (FeedbackMode.Position).
*/

/******************************************************************************/
/*
    Open Loop - Align States
*/
/******************************************************************************/
static const State_T VALIDATE_ALIGN;
static const State_T VALIDATE_CLOSED_LOOP;

static void AlignEntry(Motor_T * p_motor)
{
    TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles);
    Motor_FOC_StartStartUpAlign(p_motor->P_MOTOR);
}

static void AlignLoop(Motor_T * p_motor)
{
    Motor_FOC_ProcStartUpAlign(p_motor);
    Motor_FOC_WriteDuty(p_motor);
}

static State_T * AlignZeroNext(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;

    if (PollAlignSettled(p_motor) == true)
    {
        Angle_ZeroCaptureState(&p_motor->P_MOTOR->OpenLoopAngle);
        Encoder_CaptureAlignZero(GetEncoderState(p_motor));
        p_nextState = &VALIDATE_ALIGN;
    }

    return p_nextState;
}

static const State_T ALIGN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_ALIGN },

    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)AlignEntry,
    .LOOP       = (State_Action_T)AlignLoop,
    .NEXT       = (State_Input0_T)AlignZeroNext,
};


/*
    Validate Align - Run open loop, check encoder tracks
*/
static void ValidateAlign(Motor_T * p_motor)
{
    Motor_Context_T * p_state = p_motor->P_MOTOR;
    TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_state->Config.AlignTime_Cycles * 2U);
    Encoder_MT_SetInitial(GetEncoder(p_motor));
    Motor_FOC_StartOpenLoop(p_state);
    GetBuffer(p_motor)->ValidateAngle = Encoder_GetAngle(GetEncoder(p_motor));
}

static void ProcOpenLoop(Motor_T * p_motor)
{
    Motor_FOC_ProcOpenLoop(p_motor);
    Motor_FOC_WriteDuty(p_motor);
}

static State_T * ValidateAlignNext(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;

    if (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true)
    {
        if (Encoder_GetAngle(GetEncoder(p_motor)) == GetBuffer(p_motor)->ValidateAngle) /* static under open loop drive: encoder not tracking */
        {
            p_motor->P_MOTOR->FaultFlags.PositionSensor = 1U;
            p_nextState = &MOTOR_STATE_FAULT;
        }
        else
        {
            p_nextState = &VALIDATE_CLOSED_LOOP;
        }
    }

    return p_nextState;
}

static const State_T VALIDATE_ALIGN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_VALIDATE_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_VALIDATE_ALIGN },

    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)ValidateAlign,
    .LOOP       = (State_Action_T)ProcOpenLoop,
    .NEXT       = (State_Input0_T)ValidateAlignNext,
};


/*
    Validate Closed Loop - Run closed loop, check speed/voltage polarity
*/
static void ValidateClosedLoopEntry(Motor_T * p_motor)
{
    TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles * 2U);
    Motor_FOC_ResolveISupplyLimitsOnEntry(p_motor);
    Motor_ResolveILimits(p_motor->P_MOTOR); /* Runs the current loop, held from entry */
    Motor_FOC_MatchTorqueIState(p_motor->P_MOTOR);
    Motor_FOC_MatchVOutput(p_motor->P_MOTOR);
}

static void ProcAngleControl(Motor_T * p_motor)
{
    Motor_FOC_ProcAngleControl(p_motor);
    Motor_FOC_WriteDuty(p_motor);
}

static State_T * ValidateClosedLoopTransition(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;
    Motor_Context_T * p_state = p_motor->P_MOTOR;

    if (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true)
    {
        p_state->FeedbackMode.OpenLoop = 0U;
        Encoder_CompleteAlignValidate(GetEncoder(p_motor));
        p_nextState = &MOTOR_STATE_OPEN_LOOP; /* return to parent */
    }
    else
    {
        /* Check speed/voltage polarity match */
        if ((Motor_GetSpeedFeedback(p_state) ^ math_sign(FOC_Vq(&p_state->Foc))) < 0)
        {
            p_state->FaultFlags.PositionSensor = 1U;
            p_nextState = &MOTOR_STATE_FAULT;
        }
    }

    return p_nextState;
}

static const State_T VALIDATE_CLOSED_LOOP =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_VALIDATE_CLOSED_LOOP,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_VALIDATE_CLOSED_LOOP },

    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)ValidateClosedLoopEntry,
    .LOOP       = (State_Action_T)ProcAngleControl,
    .NEXT       = (State_Input0_T)ValidateClosedLoopTransition,
};


static State_T * Cmd_Align(Motor_T * p_motor, state_value_t null)
{
    (void)p_motor; (void)null;
    return &ALIGN;
}

/* individual state test */
void Motor_Encoder_StartAlignZero(Motor_T * p_motor)
{
    static const StateMachine_TransitionCmd_T CMD = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)Cmd_Align, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &CMD, 0);
}

static State_T * Cmd_ValidateAlign(Motor_T * p_motor, state_value_t null)
{
    (void)p_motor; (void)null;
    return &VALIDATE_ALIGN;
}

void Motor_Encoder_StartValidateAlign(Motor_T * p_motor)
{
    static const StateMachine_TransitionCmd_T CMD = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)Cmd_ValidateAlign, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &CMD, 0);
}

static State_T * Cmd_ValidateClosedLoop(Motor_T * p_motor, state_value_t null)
{
    (void)p_motor; (void)null;
    return &VALIDATE_CLOSED_LOOP;
}

void Motor_Encoder_StartValidateClosedLoop(Motor_T * p_motor)
{
    static const StateMachine_TransitionCmd_T CMD = { .P_START = &MOTOR_STATE_OPEN_LOOP, .NEXT = (State_Input_T)Cmd_ValidateClosedLoop, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &CMD, 0);
}


/******************************************************************************/
/*
    Start Up Chain
*/
/******************************************************************************/
static State_T * StartUpTransition(Motor_T * p_motor);
static State_T * StartUpAlignTransition(Motor_T * p_motor);
static State_T * StartUpValidateAlignTransition(Motor_T * p_motor);
static State_T * StartUpValidateClosedLoopTransition(Motor_T * p_motor);

static const State_T START_UP =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP },

    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .NEXT       = (State_Input0_T)StartUpTransition,
};

static const State_T START_UP_ALIGN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP_ALIGN },

    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)AlignEntry,
    .LOOP       = (State_Action_T)AlignLoop,
    .NEXT       = (State_Input0_T)StartUpAlignTransition,
};

static const State_T START_UP_VALIDATE_ALIGN =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP_VALIDATE_ALIGN,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP_VALIDATE_ALIGN },

    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)ValidateAlign,
    .LOOP       = (State_Action_T)ProcOpenLoop,
    .NEXT       = (State_Input0_T)StartUpValidateAlignTransition,
};

static const State_T START_UP_VALIDATE_CLOSED_LOOP =
{
    .ID         = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP_VALIDATE_CLOSED_LOOP,
    .PATH_ID    = { .Depth0 = MOTOR_STATE_ID_OPEN_LOOP, .Depth1 = MOTOR_OPEN_LOOP_SUB_ID_ENCODER_START_UP_VALIDATE_CLOSED_LOOP },

    .P_TOP      = &MOTOR_STATE_OPEN_LOOP,
    .P_PARENT   = &MOTOR_STATE_OPEN_LOOP,
    .DEPTH      = 1U,
    .ENTRY      = (State_Action_T)ValidateClosedLoopEntry,
    .LOOP       = (State_Action_T)ProcAngleControl,
    .NEXT       = (State_Input0_T)StartUpValidateClosedLoopTransition,
};

static State_T * StartUpTransition(Motor_T * p_motor)
{
    return &START_UP_ALIGN;
}

static State_T * StartUpAlignTransition(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;

    if (PollAlignSettled(p_motor) == true)
    {
        Angle_ZeroCaptureState(&p_motor->P_MOTOR->OpenLoopAngle);
        Encoder_CaptureAlignZero(GetEncoderState(p_motor));
        p_nextState = &START_UP_VALIDATE_ALIGN;
    }

    return p_nextState;
}

static State_T * StartUpValidateAlignTransition(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;

    if (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true)
    {
        if (Encoder_GetAngle(GetEncoder(p_motor)) == GetBuffer(p_motor)->ValidateAngle) /* static under open loop drive: encoder not tracking */
        {
            p_motor->P_MOTOR->FaultFlags.PositionSensor = 1U;
            p_nextState = &MOTOR_STATE_FAULT;
        }
        else
        {
            p_nextState = &START_UP_VALIDATE_CLOSED_LOOP;
        }
    }

    return p_nextState;
}

static State_T * StartUpValidateClosedLoopTransition(Motor_T * p_motor)
{
    State_T * p_nextState = NULL;
    Motor_Context_T * p_state = p_motor->P_MOTOR;

    if (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true)
    {
        p_state->FeedbackMode.OpenLoop = 0U;
        Encoder_CompleteAlignValidate(GetEncoder(p_motor));
        p_nextState = &MOTOR_STATE_RUN;
    }
    else
    {
        if ((Motor_GetSpeedFeedback(p_state) ^ math_sign(FOC_Vq(&p_state->Foc))) < 0)
        {
            p_state->FaultFlags.PositionSensor = 1U;
            p_nextState = &MOTOR_STATE_FAULT;
        }
    }

    return p_nextState;
}

State_T * Motor_Encoder_GetStartUpState(Motor_T * p_motor)
{
    (void)p_motor;
    return &START_UP;
}

static State_T * StartUpChain(Motor_T * p_motor, state_value_t null)
{
    (void)null;
    if (Motor_GetSpeedFeedback(p_motor->P_MOTOR) == 0) return &START_UP;
    else return NULL;
}

void Motor_Encoder_StartUpChain(Motor_T * p_motor)
{
    static const StateMachine_TransitionCmd_T START_UP_CHAIN = { .P_START = &MOTOR_STATE_PASSIVE, .NEXT = (State_Input_T)StartUpChain, };
    StateMachine_HSM_InvokeTransition(&p_motor->STATE_MACHINE, &START_UP_CHAIN, 0);
}


/******************************************************************************/
/*
    Direction Calibration
*/
/******************************************************************************/
static inline void StartDirection(Motor_T * p_motor)
{
    TimerT_Periodic_Init(&p_motor->CONTROL_TIMER, p_motor->P_MOTOR->Config.AlignTime_Cycles);
    GetBuffer(p_motor)->Step = 0U;
    Phase_Align_V(&p_motor->PHASE, PHASE_ID_A, VBus_Inv_Pu(p_motor->P_VBUS), _Motor_GetVAlign(p_motor->P_MOTOR));
}

static inline bool ProcDirection(Motor_T * p_motor)
{
    bool isComplete = false;

    if (TimerT_Periodic_Poll(&p_motor->CONTROL_TIMER) == true)
    {
        switch (GetBuffer(p_motor)->Step)
        {
            case 0U:
                Encoder_CaptureQuadratureReference(GetEncoder(p_motor));
                Phase_Align_V(&p_motor->PHASE, PHASE_ID_B, VBus_Inv_Pu(p_motor->P_VBUS), _Motor_GetVAlign(p_motor->P_MOTOR));
                GetBuffer(p_motor)->Step = 1U;
                break;

            case 1U:
                Encoder_CalibrateQuadraturePositive(GetEncoder(p_motor));
                Phase_Deactivate(&p_motor->PHASE);
                isComplete = true;
                break;
            default: break;
        }
    }

    return isComplete;
}

#endif
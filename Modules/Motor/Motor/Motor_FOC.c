/******************************************************************************/
/*!
    @section LICENSE

    Copyright (C) 2023 FireSourcery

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
    @file   Motor_FOC.c
    @author FireSourcery
    @brief
*/
/******************************************************************************/
#include "Motor_FOC.h"
#include "Motor_Config.h"
#include "ADC/Motor_ADC.h"
#include "FOC/FOC.h"


/******************************************************************************/
/*!
    Init. The state machine's INIT calls these after the base Motor config [Motor_Init, Init_Next]
*/
/******************************************************************************/
/*
    FOC params, derived. FOC and the observer hold no config: views of [Motor_Electrical_T] at the turn base, and the field weakening limit within the board FW rating.
    Re-resolve on a change of the model, the tuning, or the board base. An invalid model keeps the prior view.
*/
void Motor_FOC_InitParams(Motor_Context_T * p_context)
{
    const Motor_Electrical_T * p_electrical = &p_context->Config.Electrical;

    if (Motor_Electrical_IsValid(p_electrical))
    {
        FOC_InitElectrical(&p_context->Foc, &(FOC_Electrical_T)
        {
            .Ld     = Motor_Ld_PuTurn(p_electrical),
            .Lq     = Motor_Lq_PuTurn(p_electrical),
            .Rs     = p_electrical->Rs,
            .Psi    = Motor_Psi_PuTurn(p_electrical),
        });
    }
    p_context->Foc.FieldWeakening = (FOC_FieldWeakeningTuning_T) { .IdLimit = Motor_FieldWeakening_IdLimit(&p_context->Config.FieldWeakening), .IdGain = p_context->Config.FieldWeakening.IfwGain, };
}

/*!
    @brief  FOC run state from Config: the current PIDs, the anti-plugging limit cleared. The FOC half of [Motor_Reset].
    @note   Called by the state machine's INIT after the config is validated, with [Motor_FOC_InitParams] [Init_Next].
    @remark Apart from [Motor_FOC_InitParams], which -O3 would otherwise inline here beside its out-of-line copy: 0.25 KB on KE06.
*/
void Motor_FOC_Reset(Motor_Context_T * p_context)
{
    Motor_FOC_ResetIPid(p_context);
    FOC_SetVAntiPlugging(&p_context->Foc, SIGN_ZERO, 0U);
}

/*
    Speed limit ceiling, at validate. The same rule as [_Motor_SpeedLimitCeiling] at the configured bus in place of the board rating.
    Without field weakening (sensorless included: IfwLimit held 0 [Motor_Config_ValidateFwSensorMode]), the voltage circle at the nominal bus [Motor_FOC_SpeedVCircleOf_Pu].
        Static: the runtime derate [VBus_GetSpeedDerate] scales it with the live bus, so between the floor and nominal the limit follows the circle.
        alternatively:
            the circle at the live bus, resolved each speed tick: replaces the derate's bus term, moves the limit with every sag
            Motor_SpeedRated_Pu (VNominal, the prior form): the circle only at FOC_V_CIRCLE_PER_V_BUS 1/2, short of it at 0.54
    With field weakening, [Motor_Config_SpeedFwLimit_Pu]: the board's back-EMF limit, or the speed base where V0 holds at any speed.
        One reference at both sites: the limit is the board's rating, not the bus.
*/
static uint16_t Motor_FOC_SpeedLimitCeiling_Pu(Motor_T * p_motor)
{
#if defined(MOTOR_FOC_FIELD_WEAKENING_ENABLE)
    if (Motor_FieldWeakening_IsEnabled(&p_motor->P_MOTOR->Config.FieldWeakening) == true) { return Motor_Config_SpeedFwLimit_Pu(&p_motor->P_MOTOR->Config); }
#endif
    return Motor_FOC_SpeedVCircleOf_Pu(VBus_VNominal_Pu(p_motor->P_VBUS));
}

/*!
    @brief  The commutation's config checks, beside the base Motor config's [Motor_IsConfigValid]: the speed limits within the ceiling.
*/
bool Motor_FOC_IsConfigValid(Motor_T * p_motor)
{
    return _Motor_Config_IsValidSpeed(&p_motor->P_MOTOR->Config, Motor_FOC_SpeedLimitCeiling_Pu(p_motor));
}

/*
    The speed limits, the full scale of [Motor_SetSpeedCmd_Norm], within the ceiling: the circle when IfwLimit is 0, by the user or the sensor mode [Motor_Config_ValidateFwSensorMode].
    Every build: a build without field weakening clipped nothing, though [Motor_FOC_IsConfigValid] checks the same ceiling.
*/
void Motor_FOC_ValidateConfig(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
#if defined(MOTOR_FOC_FIELD_WEAKENING_ENABLE)
    Motor_Config_ValidateFw(&p_context->Config);
    // optionally add runtime current limit
#endif
    Motor_Config_ValidateSpeed(&p_context->Config, Motor_FOC_SpeedLimitCeiling_Pu(p_motor));
}

/******************************************************************************/
/*!
    Current PID tuning
*/
/******************************************************************************/
void Motor_FOC_ResetIPid(Motor_Context_T * p_context)
{
    PID_InitFrom(&p_context->Foc.PidIq, &p_context->Config.PidI);
    PID_InitFrom(&p_context->Foc.PidId, &p_context->Config.PidI);
}

/* load from nvm to maintain consistency for save. The speed PID: [_Motor_ResetTuning] */
void _Motor_FOC_ResetTuning(Motor_T * p_motor)
{
    p_motor->P_MOTOR->Config.PidI = p_motor->P_NVM_CONFIG->PidI;
    Motor_FOC_ResetIPid(p_motor->P_MOTOR);
}

/* Both copies through the bounded config setter. The write is not guarded: Decision 0010 */
void _Motor_FOC_Tuning_SetIKp(Motor_Context_T * p_state, uint32_t value)
{
    _PID_SetKp_Fixed32(&p_state->Config.PidI, value);
    PID_SetKp_Fixed32(&p_state->Foc.PidIq, value);
    PID_SetKp_Fixed32(&p_state->Foc.PidId, value);
}

void _Motor_FOC_Tuning_SetIKi(Motor_Context_T * p_state, uint32_t value)
{
    _PID_SetKi_Fixed32(&p_state->Config.PidI, value);
    PID_SetKi_Fixed32(&p_state->Foc.PidIq, value);
    PID_SetKi_Fixed32(&p_state->Foc.PidId, value);
}

void _Motor_FOC_Tuning_SetIKp_Fixed16(Motor_Context_T * p_state, uint32_t value)
{
    _PID_SetKp_Fixed16(&p_state->Config.PidI, value);
    PID_SetKp_Fixed16(&p_state->Foc.PidIq, value);
    PID_SetKp_Fixed16(&p_state->Foc.PidId, value);
}

void _Motor_FOC_Tuning_SetIKi_Fixed16(Motor_Context_T * p_state, uint32_t value)
{
    _PID_SetKi_Fixed16(&p_state->Config.PidI, value);
    PID_SetKi_Fixed16(&p_state->Foc.PidIq, value);
    PID_SetKi_Fixed16(&p_state->Foc.PidId, value);
}

/*
    Out of line: one copy for every state that drives output.
*/
void Motor_FOC_WriteDuty(Motor_T * p_motor)
{
    Phase_WriteSvpwm(&p_motor->PHASE, VBus_Inv_Pu(p_motor->P_VBUS), FOC_Va(&p_motor->P_MOTOR->Foc), FOC_Vb(&p_motor->P_MOTOR->Foc), FOC_Vc(&p_motor->P_MOTOR->Foc));
}


/******************************************************************************/
/*!
    functions mapping to StateMachine handlers
*/
/******************************************************************************/
/*
    The take: θ, then the I set Clarke-Parked at it. Writes Sine/Cosine, Ialpha/Ibeta, Id/Iq.
    The set read after the angle, not as arguments to [FOC_CaptureI]: read before SetTheta's out-of-line sin/cos, the 3 values would be held across the call.
*/
static inline void Motor_FOC_CaptureI(Motor_Context_T * p_motor, angle16_t theta)
{
    FOC_SetTheta(&p_motor->Foc, theta);
    FOC_ProcClarkePark(&p_motor->Foc, p_motor->PhaseInput.I.A, p_motor->PhaseInput.I.B, p_motor->PhaseInput.I.C); /* The set as it stands, no freshness check: on the trigger it landed before this cycle's top */
}

/* The loop on the take: PI to Vd/Vq, then Valpha/Vbeta, Va..Vc. Valpha/Vbeta hold the last write until then */
static inline void Motor_FOC_ProcIControl(Motor_Context_T * p_motor, ufract16_t vBus, fract16_t dReq, fract16_t qReq)
{
    FOC_ProcIControl(&p_motor->Foc, vBus, dReq, qReq);
}

/*
    Current-mode angle control. Req Id/Iq to Vabc.
    Out of line: one copy for every current-mode proc. -O3 otherwise inlines it into each align proc, 364 B each on KE.
*/
__attribute__((noinline)) void Motor_FOC_AngleControl(Motor_Context_T * p_motor, ufract16_t vBus, angle16_t theta, fract16_t dReq, fract16_t qReq)
{
    Motor_FOC_CaptureI(p_motor, theta);
    Motor_FOC_ProcIControl(p_motor, vBus, dReq, qReq);
}

// #if (MOTOR_CONTROL_FREQ != MOTOR_I_LOOP_FREQ)
/* The divided I loop's take, not built [MOTOR_I_LOOP_FREQ]: the PI only on the set's token, the angle every cycle for the write */
__attribute__((noinline)) void Motor_FOC_AngleControl_Alt(Motor_Context_T * p_motor, ufract16_t vBus, angle16_t theta, fract16_t dReq, fract16_t qReq)
{
    FOC_SetTheta(&p_motor->Foc, theta);  /* update angle only for voutput */
    if (FOC_CaptureIData(&p_motor->Foc, &p_motor->PhaseInput.I)) { FOC_ProcIFeedback(&p_motor->Foc, vBus, dReq, qReq); }
    FOC_ProcInvClarkePark(&p_motor->Foc);
}
// #endif

/*
    Common state machine call for torque
*/
/*
    FW integrator advances on the V held from the previous cycle, then supplies th
    is
    cycle's idReq — one cycle of V→idReq latency, same as advancing it after AngleControl.

    The first tick after resume reads the VBemf capture rather than an applied V. That is
    only a one-tick perturbation because FOC_MatchIdFieldWeakening has already seeded IdFw
    from that same capture; without the seed this ordering ramps from 0 over the settling
    cycles instead.

    The requests step every control cycle, the I loop's rate as built [MOTOR_I_LOOP_FREQ], which their slope and gain are scaled to.
*/
void _Motor_FOC_ProcTorqueReq(Motor_Context_T * p_context, ufract16_t vbus, fract16_t req)
{
    fract16_t id = _Motor_FOC_ProcIdReq(p_context, vbus);
    fract16_t iq = Ramp_ProcNextOf(&p_context->TorqueRamp, req);

    Motor_FOC_AngleControl(p_context, vbus, Angle_Value(&p_context->SensorState.AngleSpeed), id, iq);
}

void Motor_FOC_ProcTorqueReq(Motor_T * p_motor, fract16_t req)
{
    _Motor_FOC_ProcTorqueReq(p_motor->P_MOTOR, VBus_Pu(p_motor->P_VBUS), req);
}

/*
    Common state machine call for align
*/
/* id limits update with FOC_DECOUPLE_ENABLE. id limits set at direction only when FOC_DECOUPLE disabled */
/* idReq input is userReq or preset IAlign. */
/* TorqueRamp steps every control cycle, as in the torque path, whose slope it shares */
void _Motor_FOC_ProcAngleAlign(Motor_Context_T * p_motor, ufract16_t vBus, angle16_t angle, fract16_t idReq)
{
    fract16_t id = _Ramp_ProcNextOf(&p_motor->TorqueRamp, math_clamp(idReq, 0, _Motor_GetIAlign(p_motor)));

    Motor_FOC_AngleControl(p_motor, vBus, angle, id, 0);
}

void Motor_FOC_ProcAngleAlign(Motor_T * p_motor, angle16_t angle, fract16_t idReq)
{
    _Motor_FOC_ProcAngleAlign(p_motor->P_MOTOR, VBus_Pu(p_motor->P_VBUS), angle, idReq);
}


/******************************************************************************/
/*!
    Run State
    Per-PWM-tick FOC pipelines.
    StateMachine picks one based on FeedbackMode.Current; no inner-loop dispatch.
*/
/******************************************************************************/
/*
    Current-mode pipeline. Sensor theta, TorqueRamp on Iq, Id from field weakening.
*/
// void Motor_FOC_ProcAngleControl(Motor_T * p_motor)
// {
//     Motor_FOC_ProcTorqueReq(p_motor, p_motor->P_MOTOR->UserCmd);
// }

/* on feedback mode update */
void Motor_FOC_MatchVOutput(Motor_Context_T * p_context)
{
    FOC_MatchIVState(&p_context->Foc);
}

/*
    Match Feedback State/Output to Output Voltage
    On FeedbackMode update and Freewheel to Run
    StateMachine blocks feedback proc
*/
/* From open terminals, (I≈0, ≤ base speed) */
/* Id, Iq cleared on freewheel entry */
/* vq == 0 from passive before bemf sample completes */
/* Vabc is either 0 from clear on entry to PASSIVE or set by CaptureAngleVBemf */
void Motor_FOC_MatchVFreewheel(Motor_Context_T * p_context, ufract16_t vbus)
{
    Motor_FOC_CaptureVSpeed(p_context);
#if defined(MOTOR_V_MATCH_SENSOR)
    FOC_MatchIVSensor(&p_context->Foc);
#elif defined(MOTOR_V_MATCH_SPEED)
    FOC_MatchIVSpeed(&p_context->Foc);
#endif
#if defined(MOTOR_FOC_FIELD_WEAKENING_ENABLE)
    FOC_MatchIdFieldWeakening(&p_context->Foc, vbus); /* pre-load from the matched V, before the integrator takes over on applied V */
#else
    (void)vbus;
#endif
}


void Motor_FOC_MatchTorqueIState(Motor_Context_T * p_context)
{
    Ramp_SetOutputState(&p_context->TorqueRamp, FOC_Iq(&p_context->Foc)); /* transitioning without release into freewheel, math iq */
}


/*
    Feed forward voltage angle
    set once, no feedback
    SetVAngle
*/
void Motor_FOC_ProcAngleFeedforwardV(Motor_Context_T * p_motor, angle16_t theta, fract16_t vd, fract16_t vq)
{
    FOC_CaptureIData(&p_motor->Foc, &p_motor->PhaseInput.I); /* Update for measurements */
    FOC_SetAngleV(&p_motor->Foc, theta, vd, vq);
}

/*
    Voltage-mode on a separate path [Motor_FeedbackMode_IsVoltage]. req is V: UserCmd, or the speed loop's output.
*/
void Motor_FOC_ProcAngleV(Motor_T * p_motor, fract16_t req)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    fract16_t vReq = _Ramp_ProcNextOf(&p_context->TorqueRamp, req); /* inner loop clips with VLimit. Every control cycle, as the torque path */
    FOC_SetTheta(&p_context->Foc, Angle_Value(&p_context->SensorState.AngleSpeed));
    _FOC_CaptureIabc(&p_context->Foc, &p_context->PhaseInput.I.Values); /* Still capture I for overcurrent */
    FOC_ProcVControl(&p_context->Foc, fract16_mul(VBus_Pu(p_motor->P_VBUS), FRACT16_1_DIV_SQRT3), 0, vReq);
    FOC_ProcInvClarkePark(&p_context->Foc);
}


void Motor_FOC_MatchTorqueVState(Motor_Context_T * p_context)
{
    Ramp_SetOutputState(&p_context->TorqueRamp, FOC_Vq(&p_context->Foc)); /* TorqueRamp in V, [Motor_ResolveVLimits] */
}


/******************************************************************************/
/*!
    Clear Feedback State
*/
/******************************************************************************/
/*
    also clears user view during vbemf, Ifeedback not updated
*/
void Motor_FOC_ClearFeedbackState(Motor_Context_T * p_motor)
{
    FOC_ClearCaptureState(&p_motor->Foc); /* Clear for view, updated again on enter control */
    FOC_ClearOutputState(&p_motor->Foc); /* Emergency stop, capture bemf subsitute */
    FOC_ResetFeedbackState(&p_motor->Foc);
    PID_Reset(&p_motor->PidSpeed);
    Phase_Input_ClearI(&p_motor->PhaseInput);
    Phase_Input_ClearV(&p_motor->PhaseInput);
    Ramp_SetOutputState(&p_motor->SpeedRamp, 0);
    Ramp_SetOutputState(&p_motor->TorqueRamp, 0);
    p_motor->UserCmd = 0;
}

/* Map to StateMachine  */
static inline void _Motor_FOC_ProcOnInput(Motor_Context_T * p_motor)
{
    FOC_CaptureI(&p_motor->Foc, Angle_Value(&p_motor->SensorState.AngleSpeed), p_motor->PhaseInput.I.A, p_motor->PhaseInput.I.B, p_motor->PhaseInput.I.C);
}

/*
    The current loop at the I set's completion [MOTOR_I_FEEDBACK_ON_PHASE], on the requests the torque path holds.
    The LOOP steps them [_Motor_FOC_ProcTorqueReq] every control cycle, the I loop's rate as built, which their slopes and gains are scaled to, and the state entries match them.
    The take Parks at the angle the LOOP last set, the sample's tick.
    ON_PHASE of the states whose LOOP runs the torque path. Without it, the LOOP takes the sample.
*/
void Motor_FOC_ProcIFeedback(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    //  FOC_SetTheta(&p_context->Foc, Angle_Value(&p_context->SensorState.AngleSpeed));
    _FOC_CaptureIabc(&p_context->Foc, &p_context->PhaseInput.I.Values);
    FOC_ProcIFeedback(&p_context->Foc, VBus_Pu(p_motor->P_VBUS), FOC_IdFw(&p_context->Foc), Ramp_GetOutput(&p_context->TorqueRamp));
    FOC_ProcInvClarkePark(&p_context->Foc);
    // Motor_FOC_WriteDuty(p_motor);
}

/******************************************************************************/
/*
    Passive State
    ProcAngleObserve
    Angle Observe VBemf FreeWheel and Stop State
    The stator as it stands, at the sensor's angle: the set the analog thread marked by the phase state [Motor_ADC_MarkPhases], when fresh.
        floating    V: the terminal EMF into Valpha/Vbeta, Vd/Vq; I cleared, none flows
        shorted     I: the current the EMF drives into Ialpha/Ibeta, Id/Iq; V cleared, the terminals at 0
    The set that lands decides, not the phase state: a set marked before a change of state lands once in the other's half, and the next set clears it.
*/
/******************************************************************************/
void Motor_FOC_ProcCaptureAngleVBemf(Motor_Context_T * p_motor)
{
    FOC_SetTheta(&p_motor->Foc, Angle_Value(&p_motor->SensorState.AngleSpeed));
    if (FOC_CaptureVBemfData(&p_motor->Foc, &p_motor->PhaseInput.V) == true) { FOC_ClearCaptureState(&p_motor->Foc); }
    else if (FOC_CaptureIData(&p_motor->Foc, &p_motor->PhaseInput.I) == true) { FOC_ClearOutputState(&p_motor->Foc); }
}

/******************************************************************************/
/*!

*/
/******************************************************************************/
/*!
    @brief  The applied direction [Motor_SetDirection], and the FOC voltage limit's half-plane under it.
    @note   The state machine's DIRECTION handlers call this, not the core [Motor_SetDirection].
*/
void Motor_FOC_SetDirection(Motor_T * p_dev, Motor_Direction_T direction)
{
    FOC_SetVLimits(&p_dev->P_MOTOR->Foc, (sign_t)direction, VBus_GetVPhaseRefSvpwm(p_dev->P_VBUS));
    Motor_SetDirection(p_dev, direction);
}

/*
    Supply current limits at this motor's operating point, [Cw:Ccw]. One law per [VBUS_I_LIMIT_*].
*/
static inline interval_t Motor_VBusILimits_PowerBalance(Motor_T * p_motor) { return VBus_FOC_IqLimits(p_motor->P_VBUS, FOC_Vd(&p_motor->P_MOTOR->Foc), FOC_Id(&p_motor->P_MOTOR->Foc), FOC_Vq(&p_motor->P_MOTOR->Foc)); }

static inline interval_t Motor_VBusILimits_PhaseBound(Motor_T * p_motor) { return VBus_FOC_IqPhaseLimits(p_motor->P_VBUS, math_sign(Motor_GetSpeedFeedback(p_motor->P_MOTOR)), FOC_Id(&p_motor->P_MOTOR->Foc)); }

/* [Motor_SetDirection] holds v_q to the Direction half-plane. Motoring draws, Generating returns */
static inline interval_t Motor_VBusILimits_VDerate(Motor_T * p_motor) { return VBus_FOC_IqDerateLimits(p_motor->P_VBUS, (sign_t)Motor_Direction(p_motor->P_MOTOR), p_motor->P_MOTOR->Config.ILimitMotoring_Pu, p_motor->P_MOTOR->Config.ILimitGenerating_Pu); }

/*
    Out of line: one copy for every entry, speed tick and periodic thread.
    Two words the PWM thread's speed tick reads; the store from the main or 1 ms thread is not guarded: Decision 0010.
*/
void Motor_FOC_ResolveISupplyLimits(Motor_T * p_motor)
{
#if defined(VBUS_I_LIMIT_POWER_BALANCE)
    p_motor->P_MOTOR->ISupplyLimits = Motor_VBusILimits_PowerBalance(p_motor);
#elif defined(VBUS_I_LIMIT_PHASE_BOUND)
    p_motor->P_MOTOR->ISupplyLimits = Motor_VBusILimits_PhaseBound(p_motor);
#elif defined(VBUS_I_LIMIT_V_DERATE)
    p_motor->P_MOTOR->ISupplyLimits = Motor_VBusILimits_VDerate(p_motor);
#endif
}

/******************************************************************************/
/*!
    Open Loop
    StateMachine mapping
*/
/******************************************************************************/
/*
    Align using TorqueRamp.Target
*/
/* ElectricalAngle set by caller. Does not Angle_ZeroCaptureState */
void Motor_FOC_SetAlignCmdAngle(Motor_Context_T * p_motor, angle16_t angle)
{
    Angle_SetAngle(&p_motor->OpenLoopAngle, angle);
}

void Motor_FOC_StartAlignCmd(Motor_Context_T * p_motor)
{
    Motor_FOC_ClearFeedbackState(p_motor); /* reset TorqueRamp i/v to start at 0 */
}

void Motor_FOC_ProcAlignCmd(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    _Motor_FOC_ProcAngleAlign(p_context, VBus_Pu(p_motor->P_VBUS), Angle_Value(&p_context->OpenLoopAngle), p_context->UserCmd);
}


/******************************************************************************/
/*  */
/******************************************************************************/
/*
    Ramp towards Preset IAlign
    Caller sets time
*/
void Motor_FOC_StartStartUpAlign(Motor_Context_T * p_motor)
{
    Motor_FOC_ClearFeedbackState(p_motor); /* Resets Ramp */
    Angle_ZeroCaptureState(&p_motor->OpenLoopAngle); /* always align A */
}

void Motor_FOC_ProcStartUpAlign(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    _Motor_FOC_ProcAngleAlign(p_context, VBus_Pu(p_motor->P_VBUS), Angle_Value(&p_context->OpenLoopAngle), _Motor_GetIAlign(p_context));
}


/******************************************************************************/
/*  */
/******************************************************************************/
/*
    OpenLoop Spin - Feed forward input angle, enable/disable current feedback
    ElectricalAngle => integrate speed to angle
*/
void Motor_FOC_StartOpenLoop(Motor_Context_T * p_motor)
{
    // Ramp_SetOutputState(&p_motor->OpenLoopIRamp, _Motor_GetIAlign(p_motor) * p_motor->Direction);  /* continue from align current */
    Ramp_SetOutputState(&p_motor->OpenLoopIRamp, 0);
    Ramp_SetOutputState(&p_motor->OpenLoopSpeedRamp, 0);
    /* continue from OpenLoopAngle */
}

/*
    ElectricalAngle += (RPM * PolePairs * ANGLE16_PER_REV) / (60 * CONTROL_FREQ)
*/
void Motor_FOC_ProcOpenLoop(Motor_T * p_motor)
{
    Motor_Context_T * p_context = p_motor->P_MOTOR;
    fract16_t speed = Ramp_ProcNextOf(&p_context->OpenLoopSpeedRamp, (int32_t)p_context->Config.OpenLoopRampSpeedFinal_Pu * Motor_Direction(p_context));
    angle16_t angle = Angle_IntegrateSpeed_Pu(&p_context->OpenLoopAngle, &p_context->SensorState.UnitRef.SpeedPuRef, speed); //todo change to delta
    fract16_t iq = Ramp_ProcNextOf(&p_context->OpenLoopIRamp, math_min(p_context->Config.OpenLoopRampIFinal_Pu, Motor_ILimitMotoring(p_context)) * Motor_Direction(p_context));
    Motor_FOC_AngleControl(p_context, VBus_Pu(p_motor->P_VBUS), angle, 0, iq);
}


// static inline void ProcClarkePark(Motor_Context_T * p_motor)
// {
// #if     defined(MOTOR_I_SENSORS_AB)
//     FOC_ProcClarkePark_AB(&p_motor->Foc);
// #elif   defined(MOTOR_I_SENSORS_ABC)
//     FOC_ProcClarkePark(&p_motor->Foc);
// #endif
// }




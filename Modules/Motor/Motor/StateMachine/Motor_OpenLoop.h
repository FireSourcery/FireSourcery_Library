/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   Motor_OpenLoop.h
    @brief  OPEN_LOOP commands: enter and exit the branch, and select its sub-states.
    @remark Each command is a typed function. The wire id that selects one is Motor_Var_OpenLoopCmd_T, resolved once by _Motor_Var_OpenLoopCmd_Call().
    @see    [Motor_StateMachine.md § OPEN_LOOP](../Motor_StateMachine.md#open_loop)
*/
/******************************************************************************/
#include "../Motor_StateMachine.h"


/*! @brief  The bare OPEN_LOOP, from PASSIVE at zero speed. */
static inline void Motor_OpenLoop_Enter(Motor_T * p_motor) { StateMachine_Tree_Input(&p_motor->STATE_MACHINE, MOTOR_STATE_INPUT_OPEN_LOOP, (uintptr_t)&MOTOR_STATE_OPEN_LOOP); }

/*! @brief  PASSIVE, from any OPEN_LOOP state. */
static inline void Motor_OpenLoop_Exit(Motor_T * p_motor) { StateMachine_Tree_Input(&p_motor->STATE_MACHINE, MOTOR_STATE_INPUT_OPEN_LOOP, (uintptr_t)NULL); }

/*! @brief  An OPEN_LOOP sub-state directly, from PASSIVE at zero speed, for a command that begins at one. */
static inline void Motor_OpenLoop_EnterBranch(Motor_T * p_motor, State_T * p_subState) { StateMachine_Tree_Input(&p_motor->STATE_MACHINE, MOTOR_STATE_INPUT_OPEN_LOOP, (uintptr_t)p_subState); }


/*!
    @brief  The phase output, and the feedback state cleared.
    @note   Stays in the active sub-state, whose LOOP may write the duty again.
*/
extern void Motor_OpenLoop_SetPhaseOutput(Motor_T * p_motor, Phase_VOutMode_T mode);

/*!
    @brief  Config.VAlign_Pu on the vector of align, held; OpenLoopAngle set to it.
    @note   Refused while the speed feedback is not zero. The duty is resolved against VBus once, at the command, as the V-mode calibration aligns are.
*/
extern void Motor_OpenLoop_SetPhaseAlign(Motor_T * p_motor, Phase_Id_T align);

/*!
    @brief      Motor_OpenLoop_SetPhaseAlign() on the vector 60 degrees from the align held, or on A from none.
    @param[in]  direction - negative: Phase_PrevOf(), CW; zero or positive: Phase_NextOf(), CCW
    @note       The vector held is read back from the duties (Phase_ReadAlign()): a write over them, such as a V0 phase output, starts the next jog at A.
*/
extern void Motor_OpenLoop_SetJog(Motor_T * p_motor, int8_t direction);

/*! @brief  The d-axis current at angle, through the current loop. */
extern void Motor_OpenLoop_SetAngleAlign(Motor_T * p_motor, angle16_t angle);

/*! @brief  Motor_OpenLoop_SetAngleAlign() at the angle of align. */
extern void Motor_OpenLoop_SetAngleAlign_Phase(Motor_T * p_motor, Phase_Id_T align);

/*!
    @brief  The align current at phase A for Config.AlignTime_Cycles, then the open-loop ramps.
    @pre    A direction is set.
    @note   No effect without MOTOR_OPEN_LOOP_RUN_ENABLE, outside a debug build.
*/
extern void Motor_OpenLoop_StartRunChain(Motor_T * p_motor);

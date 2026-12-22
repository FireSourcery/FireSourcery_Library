/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2026 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   StateMachine_Nested.h
    @brief  Nested branch proc over the hierarchical engine [_StateMachine_Tree.h]. A sketch: declared, not defined.
*/
/******************************************************************************/
#include "../_StateMachine_Tree.h"

extern void _StateMachine_Branch_Proc_Nested(StateMachine_Active_T * p_active, void * p_context);

/*
    NestedBranch
    Place in [p_ActiveState->LOOP] selectively.
    Proc traverse up excluding Top State.
    States with ProcBranch_Nested need [p_ActiveSubState] to be cleared accordingly

    Within _StateMachine_ProcState ->
    _StateMachine_ProcSyncOutput
        _StateMachine_Branch_Proc_Nested

    _StateMachine_ProcState consumes buffer values or use 2nd buffers

    handles SubState returns from SubStates only
        i.e State DEPTH > 0, are processed with Traverse, and can return SubState

*/
// State_OutputUpUntil(State_T * p_start, State_T * p_end, void * p_context)
// void _StateMachine_NestedBranch_Proc(StateMachine_Active_T * p_active, void * p_context)
// {
//     _StateMachine_Branch_ProcSyncOutput(p_active, StateMachine_GetRootState(p_active), p_context);
// }

// void _StateMachine_NestedBranch_Proc(StateMachine_Active_T * p_active, void * p_context)
// {
//     _StateMachine_Branch_ProcSyncOutput(p_active, StateMachine_GetRootState(p_active), p_context);
// }

// top state select passthrough
// void _StateMachine_NestedBranch_CallInput(StateMachine_Active_T * p_active, void * p_context, state_input_t id, state_value_t value)
// {
//     _StateMachine_TraverseTransition(p_active, p_context, OfInput(p_active, p_context, id, value));
//      p_next = State_TransitionOfInputUntil(StateMachine_GetLeafState(p_active), StateMachine_GetRootState(p_active), p_context, id, value); }
// }

/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2026 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   StateMachine_Tree_Thread.h
    @brief  Periodic compositions of the hierarchical proc steps, under the proc lock.
    @see    [CallPaths.md § Proc segments](CallPaths.md#proc-segments)
*/
/******************************************************************************/
#include "StateMachine_Tree.h"


/*
    HSM
*/
static inline void _StateMachine_Synchronous_RootFirst(StateMachine_Active_T * p_active, void * p_context)
{
    if (_StateMachine_AcquireAsyncIsr(p_active) == true)
    {
        _StateMachine_RootFirst_Proc(p_active, p_context);
        _StateMachine_ReleaseAsyncIsr(p_active);
    }
}

static inline void StateMachine_Synchronous_RootFirst_Thread(StateMachine_T * p_stateMachine)
{
    _StateMachine_Synchronous_RootFirst(p_stateMachine->P_ACTIVE, p_stateMachine->P_CONTEXT);
}



static inline void StateMachine_Hsm_Thread(StateMachine_T * p_stateMachine)
{
    if (_StateMachine_AcquireAsyncIsr(p_stateMachine->P_ACTIVE) == true)
    {
        // _StateMachine_Branch_Proc(p_stateMachine->P_ACTIVE, p_stateMachine->P_CONTEXT);
        _StateMachine_Branch_ProcSyncOutput(p_stateMachine->P_ACTIVE, p_stateMachine->P_CONTEXT); // async inptus only
        _StateMachine_ReleaseAsyncIsr(p_stateMachine->P_ACTIVE);
    }
}

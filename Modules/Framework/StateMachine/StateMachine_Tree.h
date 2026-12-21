/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2026 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once

/******************************************************************************/
/*!
    @file   StateMachine_Tree.h
    @brief  Hierarchical inputs: the [StateMachine_T] wrappers over the tree engine [_StateMachine_Tree.h].
    @see    [CallPaths.md § Flat and hierarchical](CallPaths.md#flat-and-hierarchical)
*/
/******************************************************************************/
#include "StateMachine.h"
#include "_StateMachine_Tree.h"


/******************************************************************************/
/*
    [Hierarchical State Machine]
    [p_ActiveState][p_ActiveSubState]
*/
/******************************************************************************/
/******************************************************************************/
/*
    Branch Process - Traversal from Leaf up
*/
/******************************************************************************/
static void StateMachine_Tree_InputAsyncTransition(StateMachine_T * p_this, state_input_t id, state_value_t value)
{
    if (_StateMachine_AcquireAsyncInput(p_this->P_ACTIVE) == true)
    {
        _StateMachine_Branch_CallInput(p_this->P_ACTIVE, p_this->P_CONTEXT, id, value);
        _StateMachine_ReleaseAsyncInput(p_this->P_ACTIVE);
    }
}

static void StateMachine_Tree_InputSyncTransition(StateMachine_T * p_this, state_input_t id, state_value_t value)
{
    _StateMachine_Branch_ApplyAsyncInput(p_this->P_ACTIVE, p_this->P_CONTEXT, id, value);
}

static inline void StateMachine_Tree_SetInput(StateMachine_T * p_this, state_input_t id, state_value_t value)
{
    StateMachine_SetInput(p_this, id, value); /* common */
}

/* Default select */
static inline void StateMachine_Tree_Input(StateMachine_T * p_this, state_input_t id, state_value_t value)
{
    StateMachine_Tree_InputAsyncTransition(p_this, id, value);
}

/*
    ActiveState is an Descendant of the selected State.
    Traverse

    result the input handle is any of P_START is in the active branch
    Transitions to the State of p_transition->NEXT, defined to be valid at compile time
*/
static void StateMachine_Tree_InvokeTransition(StateMachine_T * p_this, StateMachine_TransitionCmd_T * p_transition, state_value_t value)
{
    if (_StateMachine_AcquireAsyncTransition(p_this->P_ACTIVE) == true)
    {
        _StateMachine_InvokeTraverseTransition(p_this->P_ACTIVE, p_this->P_CONTEXT, p_transition->P_START, p_transition->NEXT, value);
        _StateMachine_ReleaseAsyncTransition(p_this->P_ACTIVE);
    }
}

/*

*/
static void StateMachine_Tree_InputRootFirst(StateMachine_T * p_this, state_input_t id, state_value_t value)
{
    if (_StateMachine_AcquireAsyncInput(p_this->P_ACTIVE) == true)
    {
        _StateMachine_RootFirst_CallInput(p_this->P_ACTIVE, p_this->P_CONTEXT, id, value);
        _StateMachine_ReleaseAsyncInput(p_this->P_ACTIVE);
    }
}

static void StateMachine_Tree_InputRootOnly(StateMachine_T * p_this, state_input_t id, state_value_t value)
{
    if (_StateMachine_AcquireAsyncInput(p_this->P_ACTIVE) == true)
    {
        _StateMachine_RootOnly_CallInput(p_this->P_ACTIVE, p_this->P_CONTEXT, id, value);
        _StateMachine_ReleaseAsyncInput(p_this->P_ACTIVE);
    }
}

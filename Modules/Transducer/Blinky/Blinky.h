/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2023 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */

/******************************************************************************/
/*!
    @file   Blinky.h
    @brief  Pin indicator: on, off, a timed blink, N blinks, and a repeating pattern, run by polling.
    @see    [Blinky.md](Blinky.md)
*/
/******************************************************************************/
#ifndef BLINKY_H
#define BLINKY_H

#include "Peripheral/Pin/Pin.h"
#include "Framework/Timer/Timer.h"

#include <stdint.h>
#include <stdbool.h>

struct Blinky;

/*!
    @brief  Runtime state of one indicator.
*/
typedef struct Blinky_State
{
    Timer_State_T TimerState;   /*!< The timer's state, run by the _TimerT_ functions with TIMER_BASE */
    bool IsOn;                  /*!< The pin's level, on or off; every write to the pin keeps it */
    uint32_t OnTime;            /*!< On time of the N blinks or the pattern, timer ticks */
    uint32_t OffTime;           /*!< Off time of the N blinks or the pattern, timer ticks */
    void (*PatternFunction)(const struct Blinky * p_this); /*!< Called each period of the pattern; NULL for none */
}
Blinky_State_T;

/*!
    @brief  One indicator: its pin, the clock its timer reads, and its state.
    @see    [DescriptorComposition.md](../../../Docs/Patterns/DescriptorComposition.md)
*/
typedef const struct Blinky
{
    Pin_T PIN;
    Timer_Base_T TIMER_BASE;    /*!< The free-running counter and its tick rate */
    Blinky_State_T * P_STATE;
}
Blinky_T;

/*!
    @brief  Blinky_Proc() does nothing until Blinky_Enable().
*/
static inline void Blinky_Disable(Blinky_T * p_blinky) { _TimerT_Disable(&p_blinky->P_STATE->TimerState); }

/*!
    @brief  Undoes Blinky_Disable(), with no blink running.
*/
static inline void Blinky_Enable(Blinky_T * p_blinky) { _TimerT_Enable(&p_blinky->P_STATE->TimerState); }

/*!
    @brief  Sets the pin as an output, off, with no pattern.
*/
extern void Blinky_Init(Blinky_T * p_blinky);

/*!
    @brief  Polls the timer, and at each expiry moves the blink or the pattern on.
    @note   Call it from a periodic thread: a blink ends at the first call after its time is up.
    @see    [Blinky.md § Timer modes](Blinky.md#timer-modes)
*/
extern void Blinky_Proc(Blinky_T * p_blinky);

/*!
    @brief  Pin on.
*/
extern void Blinky_On(Blinky_T * p_blinky);

/*!
    @brief  Pin off.
*/
extern void Blinky_Off(Blinky_T * p_blinky);

/*!
    @brief  Pin to the opposite of IsOn.
*/
extern void Blinky_Toggle(Blinky_T * p_blinky);

/*!
    @brief  Stops the timer and the pattern, and turns the pin off.
*/
extern void Blinky_Stop(Blinky_T * p_blinky);

/*!
    @brief      On now, off after duration.
    @param[in]  duration - timer ticks
    @see        [Blinky.md § Blinks over a pattern](Blinky.md#blinks-over-a-pattern)
*/
extern void Blinky_Blink_OnOff(Blinky_T * p_blinky, uint32_t duration);

/*!
    @brief      Toggles the pin now, off after duration.
    @param[in]  duration - timer ticks
    @see        [Blinky.md § Blinks over a pattern](Blinky.md#blinks-over-a-pattern)
*/
extern void Blinky_Blink_Toggle(Blinky_T * p_blinky, uint32_t duration);

/*!
    @brief      Blinky_Blink_OnOff().
    @param[in]  onTime - timer ticks
*/
extern void Blinky_Blink(Blinky_T * p_blinky, uint32_t onTime);

/*!
    @brief      nRepeat blinks, then off.
    @param[in]  onTime, offTime - timer ticks
    @param[in]  nRepeat - number of blinks, [1:255]
    @pre        nRepeat ≥ 1: 0 wraps the shot count, and it blinks without end.
    @see        [Blinky.md § Blinks over a pattern](Blinky.md#blinks-over-a-pattern)
*/
extern void Blinky_BlinkN(Blinky_T * p_blinky, uint32_t onTime, uint32_t offTime, uint8_t nRepeat);

/*!
    @brief      Repeats on for onTime, off for offTime, until Blinky_Stop().
    @param[in]  onTime, offTime - timer ticks
    @note       The pin keeps its level for the first offTime.
*/
extern void Blinky_StartPeriodic(Blinky_T * p_blinky, uint32_t onTime, uint32_t offTime);

#endif

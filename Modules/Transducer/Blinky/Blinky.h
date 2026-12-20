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
    Timer_State_T TimerState;   /*!< The timer's state, when built by BLINKY_INIT_FROM */
    bool IsOn;                  /*!< The level last set by Blinky_On() or Blinky_Off() */
    uint32_t OnTime;            /*!< On time of the N blinks or the pattern, timer ticks */
    uint32_t OffTime;           /*!< Off time of the N blinks or the pattern, timer ticks */
    void (*PatternFunction)(const struct Blinky * p_this); /*!< Called each period of the pattern; NULL for none */
}
Blinky_State_T;

/*!
    @brief  One indicator: its pin, its state, and its timer.
*/
typedef const struct Blinky
{
    Pin_T PIN;
    Blinky_State_T * P_STATE;   /*!< Runtime state */
    TimerT_T TIMER;
}
Blinky_T;

/*!
    @brief  Indicator from a built pin and timer.
    @param  Pin - Pin_T
    @param  p_State - Blinky_State_T *
    @param  Timer - TimerT_T
*/
#define BLINKY_INIT(Pin, p_State, Timer) (Blinky_T){ .PIN = Pin, .P_STATE = p_State, .TIMER = Timer, }

/*!
    @brief  Indicator from a pin HAL and a timer base, with the timer's state kept in p_State.
    @param  p_PinHal, PinId - the pin
    @param  p_State - Blinky_State_T *
    @param  p_TimerBase - the free-running counter the timer reads
    @param  TimerBaseFreq - its tick rate, Hz
*/
#define BLINKY_INIT_FROM(p_PinHal, PinId, p_State, p_TimerBase, TimerBaseFreq) BLINKY_INIT(PIN_INIT(p_PinHal, PinId), p_State, TIMER_T_INIT(p_TimerBase, TimerBaseFreq, &((p_State)->TimerState)))



/*!
    @brief  Blinky_Proc() does nothing until Blinky_Enable().
*/
static inline void Blinky_Disable(Blinky_T * p_blinky) { p_blinky->TIMER.P_STATE->Mode = TIMER_MODE_DISABLED; }

/*!
    @brief  Undoes Blinky_Disable(), with no blink running.
*/
static inline void Blinky_Enable(Blinky_T * p_blinky) { p_blinky->TIMER.P_STATE->Mode = TIMER_MODE_STOPPED; }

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

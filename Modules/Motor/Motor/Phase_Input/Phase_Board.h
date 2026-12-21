#pragma once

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
    @file   Phase_Board.h
    @author FireSourcery
    @brief  The board's phase sense circuit. Global "Static" Const, for all Motor instances
*/
/******************************************************************************/
#include <stdint.h>

/*
    optionally store as base ref
*/
typedef const struct Phase_Board
{
    volatile uint32_t V_PHASE_R1;
    volatile uint32_t V_PHASE_R2;
    volatile uint16_t I_PHASE_R_BASE;
    volatile uint16_t I_PHASE_R_MOSFETS;
    volatile uint16_t I_PHASE_R_SHUNT;      /* uOhm */
    volatile uint16_t I_PHASE_GAIN;         /* x10 */
}
Phase_Board_T;

/* Define in Main App */
extern const Phase_Board_T PHASE_BOARD;

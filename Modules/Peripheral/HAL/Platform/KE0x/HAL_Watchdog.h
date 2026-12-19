#pragma once

/******************************************************************************/
/*!
    @section LICENSE

    Copyright (C) 2026 FireSourcery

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
    @file   HAL_Watchdog.h
    @author FireSourcery
    @brief  [Brief description of the file]
*/
/******************************************************************************/
#include "KE0x.h"
#include <stdint.h>
#include <stdbool.h>

typedef WDOG_Type HAL_Watchdog_T;

// static inline void HAL_Watchdog_Feed(HAL_Watchdog_T * p_hal)
// {
//     p_hal->CNT = WDOG_UPDATE_KEY1;
//     p_hal->CNT = WDOG_UPDATE_KEY2;
// }

// static inline void HAL_Watchdog_Disable(HAL_Watchdog_T * p_hal)
// {
//     p_hal->CNT = WDOG_UPDATE_KEY1;
//     p_hal->CNT = WDOG_UPDATE_KEY2;
//     p_hal->TOVAL = 0xFFFFU;
//     p_hal->CS1 = (uint8_t) ((p_hal->CS1) & ~WDOG_CS1_EN_MASK) | WDOG_CS1_UPDATE_MASK;
//     p_hal->CS2 |= 0U;
// }

// static inline void HAL_Watchdog_Init(HAL_Watchdog_T * p_hal, uint16_t timeout)
// {

// }
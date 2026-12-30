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
    @file   VBus.c
    @author FireSourcery
    @brief  VBus lifecycle — monitor init, linear scaler init, state reset.
*/
/******************************************************************************/
#include "VBus.h"

#include "Transducer/Monitor/Base/Monitor_Config.h"

/*
    Monitor last, its mode resolves once the derate slopes are consistent.
    Out of line: inlined at its four call sites it cost 0.6 KB on KE06.
*/
void VBus_Reinit(VBus_T * p_vbus)
{
    p_vbus->MonitorState.Config.Nominal = Motor_Board_V_PuOfVolts(p_vbus->Config.VSupplyNominal_V);
    VBus_MonitorConfig_LimitToBoard(&p_vbus->MonitorState.Config);
    VBus_InitDerateSlopes(p_vbus);
    RangeMonitor_InitFrom(&p_vbus->MonitorState, NULL);
}

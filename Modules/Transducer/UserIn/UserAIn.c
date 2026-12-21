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
    @file   UserAIn.c
    @author FireSourcery
    @brief  User Analog Input handling functions
*/
/******************************************************************************/
#include "UserAIn.h"
#include "Math/Filter/mov_avg_math.h"
#include "Math/Hysteresis/hysteresis_math.h"


/******************************************************************************/
/*
    Reading to Value: filter, zero hysteresis, map
*/
/******************************************************************************/
/*!
    @brief  (reading − AdcZero) / (AdcMax − AdcZero), saturated to the mode's scale.
    @see    [UserAIn.md § The chain](UserAIn.md#the-chain)
*/
static int32_t MapValue(const UserAIn_State_T * p_state, uint16_t reading_adcu)
{
    switch (p_state->Config.Mode)
    {
        case USER_AIN_MODE_UNIPOLAR:    return Linear_Percent16_Sat(&p_state->Units, reading_adcu);
        case USER_AIN_MODE_BIPOLAR:     return Linear_Fract16_Sat(&p_state->Units, reading_adcu);
        default:                        return 0;
    }
}

/*!
    @brief  Zero hysteresis on |reading − AdcZero|: on at or above OnThreshold_Adcu, off at or below OffThreshold_Adcu, held between, on the side Value holds.
*/
static inline bool IsReadingOn(const UserAIn_State_T * p_state, uint16_t reading_adcu)
{
    return hysteresis_sign(p_state->Config.OnThreshold_Adcu, p_state->Config.OffThreshold_Adcu, math_sign(p_state->Value), (int32_t)reading_adcu - p_state->Config.AdcZero) != SIGN_ZERO;
}

static inline void CaptureValue(UserAIn_State_T * p_state, uint8_t filterShift, uint16_t value_adcu)
{
    p_state->Reading_Adcu = mov_avgn(1U << filterShift, p_state->Reading_Adcu, value_adcu);
    p_state->ValuePrev = p_state->Value;
    p_state->Value = IsReadingOn(p_state, p_state->Reading_Adcu) ? MapValue(p_state, p_state->Reading_Adcu) : 0;
}

void UserAIn_CaptureValue(UserAIn_T * p_dev, uint16_t value_adcu)
{
    if (p_dev->P_EDGE_PIN != NULL) { UserDIn_Modal_PollEdgeValue(p_dev->P_EDGE_PIN); }

    /*
        Analog capture stops when pin gate selects disable. filterted value persists.
        Note: When edge pin blocks, analog value persists (not cleared to 0)
        This preserves the last valid reading for when pin is re-enabled
        Gating is handled in the getter functions instead
    */
    if (_UserAIn_IsEdgePinPassthrough(p_dev->P_EDGE_PIN) == true) { CaptureValue(p_dev->P_STATE, p_dev->FILTER_SHIFT, value_adcu); }
}

/******************************************************************************/
/*
    Polling Functions
*/
/******************************************************************************/
bool UserAIn_PollEdge(UserAIn_T * p_dev, uint16_t value_adcu)
{
    UserAIn_CaptureValue(p_dev, value_adcu);
    return _UserAIn_IsEdgePinEnabled(p_dev->P_EDGE_PIN) ? UserDIn_PollEdge(p_dev->P_EDGE_PIN) : _UserAIn_IsEdge(p_dev->P_STATE);
}

bool UserAIn_PollRisingEdge(UserAIn_T * p_dev, uint16_t value_adcu)
{
    UserAIn_CaptureValue(p_dev, value_adcu);
    return _UserAIn_IsEdgePinEnabled(p_dev->P_EDGE_PIN) ? UserDIn_PollRisingEdge(p_dev->P_EDGE_PIN) : _UserAIn_IsRisingEdge(p_dev->P_STATE);
}

/* get value needs to check pin on getter */
bool UserAIn_PollFallingEdge(UserAIn_T * p_dev, uint16_t value_adcu)
{
    UserAIn_CaptureValue(p_dev, value_adcu);
    return _UserAIn_IsEdgePinEnabled(p_dev->P_EDGE_PIN) ? UserDIn_PollFallingEdge(p_dev->P_EDGE_PIN) : _UserAIn_IsFallingEdge(p_dev->P_STATE);
}


/******************************************************************************/
/*
    Config
*/
/******************************************************************************/
/*!
    @brief  The Units of the Mode. Without a scale, [_UserAIn_Config_HasScale], the Units are 0 and every reading maps to 0.
    @remark Reading 0 is the one repair safe in every mode, and leaves Config as written, so correcting AdcZero or AdcMax in
            either order restores the input. A repaired interval would saturate a BIPOLAR input at −32768.
    @see    [UserAIn.md § Modes](UserAIn.md#modes)
*/
void UserAIn_ReinitScale(UserAIn_T * p_dev)
{
    p_dev->P_STATE->Units = (Linear_T){0};
    if (_UserAIn_Config_HasScale(&p_dev->P_STATE->Config) == true)
    {
        switch (p_dev->P_STATE->Config.Mode)
        {
            case USER_AIN_MODE_UNIPOLAR:    Linear_Percent16_Init(&p_dev->P_STATE->Units, p_dev->P_STATE->Config.AdcZero, p_dev->P_STATE->Config.AdcMax);  break;
            case USER_AIN_MODE_BIPOLAR:     Linear_Fract16_Init(&p_dev->P_STATE->Units, p_dev->P_STATE->Config.AdcZero, p_dev->P_STATE->Config.AdcMax);    break;
            default: break;
        }
    }
}

/* Calibration commit. The rest point is AdcZero in every mode */
void UserAIn_SetAdcZero(UserAIn_T * p_dev, uint16_t zero_adcu)
{
    p_dev->P_STATE->Config.AdcZero = zero_adcu;
    UserAIn_Config_Validate(&p_dev->P_STATE->Config);
    UserAIn_ApplyConfig(p_dev);
}

/*
    Resolve Config onto runtime state.
    UseEdgePin is the AIn's enable for its gate pin — the gate pin carries no config of its own. DISABLED turns it off.
*/
void UserAIn_ApplyConfig(UserAIn_T * p_dev)
{
    UserAIn_ReinitScale(p_dev);
    if (p_dev->P_EDGE_PIN != NULL)
    {
        if (p_dev->P_STATE->Config.UseEdgePin && (p_dev->P_STATE->Config.Mode != USER_AIN_MODE_DISABLED)) { UserDIn_Modal_Enable(p_dev->P_EDGE_PIN); }
        else { UserDIn_Modal_Disable(p_dev->P_EDGE_PIN); }
    }
}


void UserAIn_InitFrom(UserAIn_T * p_dev, const UserAIn_Config_T * p_config)
{
    assert(p_dev->FILTER_SHIFT < 16U);

    if (p_config != NULL) { p_dev->P_STATE->Config = *p_config; }
    UserAIn_Config_Validate(&p_dev->P_STATE->Config);
    if (p_dev->P_EDGE_PIN != NULL) { UserDIn_Init(p_dev->P_EDGE_PIN); }

    /* Linear conversion and edge pin gate follow Config */
    UserAIn_ApplyConfig(p_dev);

    /* Initialize state */
    p_dev->P_STATE->Reading_Adcu = p_dev->P_STATE->Config.AdcZero;
    p_dev->P_STATE->Value = 0;
    p_dev->P_STATE->ValuePrev = 0;
}

void UserAIn_Init(UserAIn_T * p_dev) { UserAIn_InitFrom(p_dev, p_dev->P_NVM_CONFIG); }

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
    @file   UserAIn.h
    @author FireSourcery
    @brief  Analog input with optional digital enable pin and edge detection
            Potentiometer polling and edge detection
    @see    [UserAIn.md](UserAIn.md)
*/
/******************************************************************************/
#include "UserDIn.h"
#include "Math/Linear/Linear.h"

#include <stdint.h>
#include <stdbool.h>

/*!
    @brief  What a reading maps to.
    @see    [UserAIn.md § Modes](UserAIn.md#modes)
*/
typedef enum UserAIn_Mode
{
    USER_AIN_MODE_DISABLED,     /*!< Value 0; the edge pin is off */
    USER_AIN_MODE_UNIPOLAR,     /*!< [AdcZero:AdcMax] to [0:65535], 0 below AdcZero */
    USER_AIN_MODE_BIPOLAR,      /*!< [AdcZero:AdcMax] to [0:32767], mirrored below AdcZero to [-32768:0] */
}
UserAIn_Mode_T;

/*!
    @brief  Configuration for UserAIn module
*/
typedef struct UserAIn_Config
{
    /* Determine Linear_T Units at runtime */
    uint16_t AdcZero;                   /* ADC value for 0, the rest point */
    uint16_t AdcMax;                    /* ADC value for full scale */
    bool UseEdgePin;            /* User option. */
    UserAIn_Mode_T Mode;
    uint16_t OnThreshold_Adcu;          /*!< |reading − AdcZero| at or above turns the input on. Both 0: on at any reading off AdcZero */
    uint16_t OffThreshold_Adcu;         /*!< |reading − AdcZero| at or below turns it off */
}
UserAIn_Config_T;

/******************************************************************************/
/*
    Runtime State
*/
/******************************************************************************/
typedef struct UserAIn_State
{
    int32_t Value;                      /*!< In the mode's scale: UNIPOLAR [0:65535], BIPOLAR [-32768:32767] */
    int32_t ValuePrev;                  /* Previous value for edge detection */
    uint16_t Reading_Adcu;              /*!< The ADC reading, filtered: the filter's state */
    Linear_T Units;                     /* ADC to Value conversion */
    UserAIn_Config_T Config;            /* Hold for runtime updates */
}
UserAIn_State_T;

/******************************************************************************/
/*
    Context as compile time constant
*/
/******************************************************************************/
typedef const struct UserAIn
{
    UserDIn_T * P_EDGE_PIN;                 /* Optional digital pin acts as enable gate for analog capture, and edge source for edge detection. */
    UserAIn_State_T * P_STATE;
    const UserAIn_Config_T * P_NVM_CONFIG;  /* Configuration for ADC to percentage conversion */
    uint8_t FILTER_SHIFT;                   /*!< Reading filter, [0:15]: y += (x − y) / 2^FILTER_SHIFT; 0 is no filter */
    // const volatile uint16_t * P_ADC_VALUE; /* optionally Pointer to ADC register/value */
}
UserAIn_T;


/* Handle P_EDGE_PIN->P_HAL_PIN == NULL as empty opject */

/******************************************************************************/
/*
    Private Helper Functions
*/
/******************************************************************************/
static inline bool _UserAIn_IsEdgePinPassthrough(const UserDIn_T * p_pin) { return (p_pin == NULL) || UserDIn_Modal_IsDisable(p_pin) || UserDIn_GetState(p_pin); }
static inline bool _UserAIn_IsEdgePinEnabled(const UserDIn_T * p_pin) { return (p_pin != NULL) && !UserDIn_Modal_IsDisable(p_pin); }
static inline bool _UserAIn_IsEdgePinOn(const UserDIn_T * p_pin) { return (p_pin != NULL) && UserDIn_GetState(p_pin); } /* for diagnostics */

// skip null check with modal mode UserDIn_T EDGE_PIN config as empty object
// static inline bool _UserAIn_IsEdgePinPassthrough(const UserDIn_T * p_pin) { return UserDIn_Modal_IsDisable(p_pin) || UserDIn_GetState(p_pin); }
// static inline bool _UserAIn_IsEdgePinEnabled(const UserDIn_T * p_pin) { return !UserDIn_Modal_IsDisable(p_pin); }


/******************************************************************************/
/*
    State Query Functions
*/
/******************************************************************************/
/*
*/
static inline bool _UserAIn_IsOn(const UserAIn_State_T * p_state) { return (p_state->Value != 0); }
static inline int32_t _UserAIn_GetValue(const UserAIn_State_T * p_state) { return p_state->Value; }

/* Edge as threshold */
static inline bool UserAIn_IsOn(UserAIn_T * p_dev) { return _UserAIn_IsEdgePinPassthrough(p_dev->P_EDGE_PIN) ? _UserAIn_IsOn(p_dev->P_STATE) : false; }

/*!
    @return UNIPOLAR [0:65535], BIPOLAR [-32768:32767], DISABLED 0
    @note   0 while the edge pin is off; Value keeps the last capture.
*/
static inline int32_t UserAIn_GetValue(UserAIn_T * p_dev) { return _UserAIn_IsEdgePinPassthrough(p_dev->P_EDGE_PIN) ? _UserAIn_GetValue(p_dev->P_STATE) : 0; }

/*
    Analog value only substate without EdgePin
    Valid for full state capture, or handle EdgePin in getter functions
*/
static inline bool _UserAIn_IsRisingEdge(const UserAIn_State_T * p_state) { return (p_state->ValuePrev == 0) && (p_state->Value != 0); }
static inline bool _UserAIn_IsFallingEdge(const UserAIn_State_T * p_state) { return (p_state->ValuePrev != 0) && (p_state->Value == 0); }
static inline bool _UserAIn_IsEdge(const UserAIn_State_T * p_state) { return (_UserAIn_IsRisingEdge(p_state) || _UserAIn_IsFallingEdge(p_state)); }

/*!
    Edge detection - considers EdgePin status
    @brief Check for edge without polling (query current state only)
    @note Uses digital pin edge if present, otherwise analog threshold edge
*/
static inline bool UserAIn_IsRisingEdge(UserAIn_T * p_dev) { return _UserAIn_IsEdgePinEnabled(p_dev->P_EDGE_PIN) ? UserDIn_IsRisingEdge(p_dev->P_EDGE_PIN) : _UserAIn_IsRisingEdge(p_dev->P_STATE); }
static inline bool UserAIn_IsFallingEdge(UserAIn_T * p_dev) { return _UserAIn_IsEdgePinEnabled(p_dev->P_EDGE_PIN) ? UserDIn_IsFallingEdge(p_dev->P_EDGE_PIN) : _UserAIn_IsFallingEdge(p_dev->P_STATE); }
static inline bool UserAIn_IsEdge(UserAIn_T * p_dev) { return _UserAIn_IsEdgePinEnabled(p_dev->P_EDGE_PIN) ? UserDIn_IsEdge(p_dev->P_EDGE_PIN) : _UserAIn_IsEdge(p_dev->P_STATE); }

/*!
    @brief  An unknown Mode repairs to DISABLED.
    @note   An interval AdcMax − AdcZero < 2 is not repaired here: UserAIn_ReinitScale() reads it as 0, and Config stays as written.
    @see    [UserAIn.md § Modes](UserAIn.md#modes)
*/
static inline void UserAIn_Config_Validate(UserAIn_Config_T * p_config)
{
    if (p_config->Mode > USER_AIN_MODE_BIPOLAR) { p_config->Mode = USER_AIN_MODE_DISABLED; }
}

/*!
    @brief  AdcMax − AdcZero ≥ 2: Linear_Fixed_Init() needs an interval of 2 for percent16.
*/
static inline bool _UserAIn_Config_HasScale(const UserAIn_Config_T * p_config) { return (p_config->AdcMax >= p_config->AdcZero + 2U); }

/*!
    @brief      A BIPOLAR value's deflection along a direction, in the UNIPOLAR scale: clamp(direction · value · 2, 0, 65535).
    @param[in]  direction - SIGN_POSITIVE, SIGN_NEGATIVE; SIGN_ZERO reads 0
    @param[in]  value - [-32768:32767]
    @return     [0:65535]
    @remark     Pure, so a value that arrives as a number, such as the protocol lever, splits the same way.
    @see        [UserAIn.md § Bipolar split](UserAIn.md#bipolar-split)
*/
static inline uint16_t UserAIn_BipolarAlong(sign_t direction, int16_t value) { return math_clamp((int32_t)direction * value * 2, 0, UINT16_MAX); }

/******************************************************************************/
/*
    Public Functions
*/
/******************************************************************************/
extern void UserAIn_InitFrom(UserAIn_T * p_dev, const UserAIn_Config_T * p_config);
extern void UserAIn_Init(UserAIn_T * p_dev);

extern void UserAIn_ReinitScale(UserAIn_T * p_dev);
extern void UserAIn_ApplyConfig(UserAIn_T * p_dev);
extern void UserAIn_SetAdcZero(UserAIn_T * p_dev, uint16_t zero_adcu);

/* Polling functions */
extern void UserAIn_CaptureValue(UserAIn_T * p_dev, uint16_t value_adcu);
extern bool UserAIn_PollEdge(UserAIn_T * p_dev, uint16_t value_adcu);
extern bool UserAIn_PollRisingEdge(UserAIn_T * p_dev, uint16_t value_adcu);
extern bool UserAIn_PollFallingEdge(UserAIn_T * p_dev, uint16_t value_adcu);





/******************************************************************************/
/*
    Id Interface
*/
/******************************************************************************/
// static inline int _UserAIn_Var_Get(UserAIn_T * p_dev, int id)
// {
//     int32_t value = 0;
//     switch (id)
//     {
//         case USER_AIN_VALUE:           value = UserAIn_GetValue(p_dev);                            break;
//         case USER_AIN_IS_ON:          value = UserAIn_IsOn(p_dev);                                   break;
//         case USER_AIN_GATE:        value = _UserAIn_IsEdgePinOn(p_dev->P_EDGE_PIN);                                   break;
//         default: break;
//     }
//     return value;
// }


typedef enum UserAIn_ConfigId
{
    USER_AIN_ZERO_ADCU,
    USER_AIN_MAX_ADCU,
    USER_AIN_EDGE_PIN_IS_ENABLE,
    USER_AIN_MODE,                  /* UserAIn_Mode_T */
    USER_AIN_ON_THRESHOLD_ADCU,
    USER_AIN_OFF_THRESHOLD_ADCU,
}
UserAIn_ConfigId_T;

static inline int _UserAIn_Config_Get(const UserAIn_Config_T * p_config, UserAIn_ConfigId_T configId)
{
    switch (configId)
    {
        case USER_AIN_ZERO_ADCU:            return p_config->AdcZero;
        case USER_AIN_MAX_ADCU:             return p_config->AdcMax;
        case USER_AIN_EDGE_PIN_IS_ENABLE:   return p_config->UseEdgePin;
        case USER_AIN_MODE:                 return p_config->Mode;
        case USER_AIN_ON_THRESHOLD_ADCU:    return p_config->OnThreshold_Adcu;
        case USER_AIN_OFF_THRESHOLD_ADCU:   return p_config->OffThreshold_Adcu;
        default: return 0;
    }
}

static inline void _UserAIn_Config_Set(UserAIn_Config_T * p_config, UserAIn_ConfigId_T configId, int value)
{
    switch (configId)
    {
        case USER_AIN_ZERO_ADCU:            p_config->AdcZero = (uint16_t)value;            break;
        case USER_AIN_MAX_ADCU:             p_config->AdcMax = (uint16_t)value;             break;
        case USER_AIN_EDGE_PIN_IS_ENABLE:   p_config->UseEdgePin = (bool)value;             break;
        case USER_AIN_MODE:                 p_config->Mode = (UserAIn_Mode_T)value;         break;
        case USER_AIN_ON_THRESHOLD_ADCU:    p_config->OnThreshold_Adcu = (uint16_t)value;   break;
        case USER_AIN_OFF_THRESHOLD_ADCU:   p_config->OffThreshold_Adcu = (uint16_t)value;  break;
        default: break;
    }
}


/*
    Config is owned by the device, loaded from P_NVM_CONFIG on init.
    Set propagates: Mode and the ADC bounds rescale the linear units, UseEdgePin and Mode re-gate the edge pin.
*/
static inline int UserAIn_Config_Get(UserAIn_T * p_dev, UserAIn_ConfigId_T configId) { return _UserAIn_Config_Get(&p_dev->P_STATE->Config, configId); }

static inline void UserAIn_Config_Set(UserAIn_T * p_dev, UserAIn_ConfigId_T configId, int value)
{
    _UserAIn_Config_Set(&p_dev->P_STATE->Config, configId, value);
    UserAIn_Config_Validate(&p_dev->P_STATE->Config);
    UserAIn_ApplyConfig(p_dev);
}

static inline int UserAIn_Config_GetInstance(UserAIn_T * p_array, uint8_t length, uint8_t instance, UserAIn_ConfigId_T configId)
{
    if (instance >= length) { return 0; }
    return UserAIn_Config_Get(&p_array[instance], configId);
}

static inline void UserAIn_Config_SetInstance(UserAIn_T * p_array, uint8_t length, uint8_t instance, UserAIn_ConfigId_T configId, int value)
{
    if (instance >= length) { return; }
    UserAIn_Config_Set(&p_array[instance], configId, value);
}

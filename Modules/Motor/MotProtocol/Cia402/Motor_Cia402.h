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
    @file   Motor_Cia402.h
    @author FireSourcery
    @brief  Adapter mapping CiA 402 Controlword/Statusword onto the Motor SM.

    Mapping summary, as the code stands:
      Controlword                 → Motor_User function      [Motor_Cia402_ProcControl], which nothing calls yet.
                                                             [Motor_Cia402_WriteControl], the PDO and OD path, stores the word only.
        DISABLE_VOLTAGE           → Motor_Disable            (PASSIVE at zero speed → DEACTIVATED)
        SHUTDOWN                  → Motor_ReleaseVZ          (full coast / phases off)
        SWITCH_ON                 → Motor_ReleaseV0          (V0 hold, armed)
        DISABLE_OPERATION         → nothing                  (not in the switch)
        ENABLE_OPERATION          → Motor_ActivateControl    (PWM on)
        QUICK_STOP                → nothing                  (Motor_Disable commented out; a controlled stop would be Motor_ApplySafeStop)
        FAULT_RESET (rising edge) → nothing                  (Motor_StateMachine_TryClearFaultAll commented out)

      Motor State                 → Statusword               [Motor_Cia402_ReadStatus]
        INIT                      → NOT_READY_TO_SWITCH_ON
        DEACTIVATED               → SWITCH_ON_DISABLED
        PASSIVE  (Phase=Z)        → READY_TO_SWITCH_ON
        PASSIVE  (Phase=V0)       → SWITCHED_ON
        RUN                       → OPERATION_ENABLED
        INTERVENTION              → OPERATION_ENABLED        (QUICK_STOP_ACTIVE was the intent; not implemented)
        OPEN_LOOP                 → OPERATION_ENABLED + Manufacturer0 (manufacturer-specific marker)
        CALIBRATION  (Phase=Z)    → SWITCH_ON_DISABLED
        CALIBRATION  (Phase≠Z)    → SWITCHED_ON              (the Manufacturer0 marker follows a break and is never set)
        FAULT                     → FAULT
*/
/******************************************************************************/
#include "Cia402.h"
#include "Framework/Protocol/CANopen/SDO.h"
#include "Motor/Motor/Motor_User.h"


/******************************************************************************/
/*
    Inner handlers map Cia402_Adapter_T * p_adapter
    Outer handler match handler signature
*/
/******************************************************************************/

/******************************************************************************/
/*
    Inner handlers map Cia402_Adapter_T * p_adapter
    Outer handler match handler signature
*/
/******************************************************************************/
static inline void Motor_Cia402_ProcControl(Motor_T * p_motor, Cia402_Control_T control)
{
    switch (Cia402_DecodeControlCmd(control))
    {
        case CIA402_CMD_DISABLE_VOLTAGE:        Motor_Disable(p_motor);             break;
        case CIA402_CMD_SHUTDOWN:               Motor_ReleaseVZ(p_motor);           break;
        case CIA402_CMD_SWITCH_ON:              Motor_ReleaseV0(p_motor);           break;
        case CIA402_CMD_ENABLE_OPERATION:       Motor_ActivateControl(p_motor);     break;
        case CIA402_CMD_QUICK_STOP:             /* Motor_Disable(p_motor);  */      break;
        case CIA402_CMD_FAULT_RESET:
            // if (Cia402_IsFaultResetEdge(p_adapter->Input.Control, control) == true) { Motor_StateMachine_TryClearFaultAll(p_motor); }
            break;
        default:
            break;
    }
}

static inline void Motor_Cia402_WriteControl(Motor_T * p_motor, Cia402_Adapter_T * p_adapter, Cia402_Control_T control)
{
    p_adapter->Input.Control = control;
}

/******************************************************************************/
/*
    Object Dictionary access — by (index, subindex)

    Subindex 0 only for the mandatory CiA 402 entries supported here.
    Returns OD_OK on success, otherwise a CiA 301 SDO abort code.
*/
/******************************************************************************/
extern OD_Status_T Motor_Cia402_Od_Get(Motor_T * p_motor, const Cia402_Adapter_T * p_adapter, uint16_t index, uint8_t subindex, int32_t * p_value);
extern OD_Status_T Motor_Cia402_Od_Set(Motor_T * p_motor, Cia402_Adapter_T * p_adapter, uint16_t index, uint8_t subindex, int32_t value);

/******************************************************************************/
/*
    SDO server — process one inbound expedited request, fill the response.
    Returns true if the response should be transmitted; false on inbound abort
    (no response is sent for abort requests).
*/
/******************************************************************************/
extern bool Motor_Cia402_HandleSdo(Motor_T * p_motor, Cia402_Adapter_T * p_adapter, const SDO_T * p_req, SDO_T * p_resp);


/******************************************************************************/
/*
    RxPDO consumers — apply pre-mapped process data.
    Caller dispatches by COB-ID per the configured PDO mapping.
*/
/******************************************************************************/
extern void Motor_Cia402_HandleRxPdo_Cw(Motor_T * p_motor, Cia402_Adapter_T * p_adapter, const Cia402_RxPdo_Control_T * p_pdo);
extern void Motor_Cia402_HandleRxPdo_CwTorque(Motor_T * p_motor, Cia402_Adapter_T * p_adapter, const Cia402_RxPdo_ControlTorque_T * p_pdo);
extern void Motor_Cia402_HandleRxPdo_CwVelocity(Motor_T * p_motor, Cia402_Adapter_T * p_adapter, const Cia402_RxPdo_ControlVelocity_T * p_pdo);
extern void Motor_Cia402_HandleRxPdo_CwPosition(Motor_T * p_motor, Cia402_Adapter_T * p_adapter, const Cia402_RxPdo_ControlPosition_T * p_pdo);


/******************************************************************************/
/*
    TxPDO producers — fill pre-mapped process data.
    Caller dispatches by COB-ID per the configured PDO mapping.
*/
/******************************************************************************/
extern void Motor_Cia402_BuildTxPdo_Sw(Motor_T * p_motor, Cia402_TxPdo_Status_T * p_pdo);
extern void Motor_Cia402_BuildTxPdo_SwTorque(Motor_T * p_motor, Cia402_TxPdo_StatusTorque_T * p_pdo);
extern void Motor_Cia402_BuildTxPdo_SwVelocity(Motor_T * p_motor, Cia402_TxPdo_StatusVelocity_T * p_pdo);
extern void Motor_Cia402_BuildTxPdo_SwPosition(Motor_T * p_motor, Cia402_TxPdo_StatusPosition_T * p_pdo);





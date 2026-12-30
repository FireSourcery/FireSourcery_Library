---
type: design
---

# Storage and the FOC view

FOC and the sensorless observer hold no unit bases and no model config. Motor_Electrical owns the speed base, derived from its PsiInv, and mediates the board base, V_base and I_base [Motor_Board_T], and Fs, the turn base. It returns per-unit values in its own terms (`Motor_Ld_PuTurn`, `Motor_Lq_PuTurn`, `Motor_Psi_PuTurn`) and names no algorithm type. `Motor_FOC_InitParams`, which holds both sides, assembles each algorithm's view, and each algorithm derives its own coefficients: the observer's winding, L = Lq_turn / π at the rad base and G = 1 / L, in `EmfObserver_InitWinding`.

```mermaid
flowchart LR
    Board["Motor_Board_T: V_base, I_base, FW rating"] --> ME["Motor_Electrical: per-unit values"]
    Fs["MOTOR_CONTROL_FREQ: Fs"] --> ME
    Model["Motor_Config_T.Electrical"] --> ME
    Tuning["Motor_Config_T.FieldWeakening"] --> Resolve
    ME --> Resolve["Motor_FOC_InitParams"]
    Resolve --> View["FOC_T: Electrical, FieldWeakening"]
    Resolve -->|"EmfObserver_InitWinding"| Obs["EmfObserver_T: Winding"]
```

| Struct | Holds | Base | Persisted |
|---|---|---|---|
| `Motor_Config_T.Electrical` [Motor_Electrical_T] | PolePairs, PsiInv, LdInv, LqInv | none | yes |
| | Rs | V_base / I_base | |
| `Motor_Config_T.FieldWeakening` [Motor_FieldWeakeningTuning_T] | IfwLimit, IfwGain | I_base | yes |
| `FOC_T.Electrical` [FOC_Electrical_T] | Ld, Lq, Rs, ψ | turn | no, derived |
| `FOC_T.FieldWeakening` [FOC_FieldWeakeningTuning_T] | IdLimit, IdGain | I_base | no, derived: IfwLimit within the board FW rating |
| `EmfObserver_T.Winding` [Stator_Winding_T] | R, L = Lq, G = 1 / L | rad | no, derived: one plant for every front end |

`Motor_FOC_InitParams` derives them in the state machine's `INIT` (`Init_Next`), after the calibration commit, and after every electrical var write. An invalid model keeps the prior view. The FOC view is at the turn base, so the decoupling input is Δθ (`Motor_GetDecouplingOmega`), and the products ω·L, ω·ψ are base-invariant. ψ_turn derives from PsiInv, the one copy of the motor constant. The FW limit stays as written; `Motor_Config_ValidateFw` bounds ILimitMotoring_Pu to the rated vector left beside it.

`MOTOR_VAR_TYPE_FOC_CONFIG` carries [Motor_Var_ConfigElectrical_T], the fields as stored: the rates, Rs, and the field weakening tuning. Motor_Config owns the accessors, `_Motor_Var_ConfigElectrical_Get/Set`, and the SI form, `_Motor_Var_ConfigElectricalSi_Get/Set`: ψ [µWb], Ld, Lq [µH], Rs [mΩ]. The Motor_Var layer wraps the set to re-resolve the FOC params, `Motor_Var_ConfigElectrical_Set`. A ψ write re-resolves the FOC view at once. The speed base it also moves applies with the sensor units on `Motor_Reinit`, as Kv does.

The motor builds [RotorSensor_UnitRef_T] once: PolePairs, the exact `AngleFreqBase`, and [Angle_SpeedPuRef_T] at the control Fs. The sensor base holds it in [RotorSensor_State_T], and open loop integrates through the same `SpeedPuRef`. Pulse counters scale against `AngleFreqBase` in their own revolution, not against `AngleDtBase`, which truncates. The Hall and encoder counters are mechanical: AngleFreqBase / PolePairs. Sensors reporting a mechanical angle map it with `_RotorSensor_ElectricalAngleOf`, θ_e = PolePairs · θ_m.

`Angle_SpeedPuRef_T` holds AngleDtBase and its inverse. `Angle_ResolveSpeed_Pu` clamps |Δθ| ≤ AngleDtBase to keep Inv · Δθ within int32, so the resolved speed saturates at ±1.0 pu.

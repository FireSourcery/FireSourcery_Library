---
type: design
---

# Speed base

[Motor_Electrical_T] stores the speed constant, a BEMF speed per volt: `PsiInv` [angle16/s / V, electrical, phase peak], 1 / ψ. It holds no rpm, rad/s, or board base. The speed base is derived, a multiply:

    F_base = PsiInv · V_base · MOTOR_SPEED_BASE_V_PU / 2^15        Motor_SpeedBase_AngleFreq

`MOTOR_SPEED_BASE_V_PU` is the speed-scaling choice, not motor data: ω_pu = 1.0 where the BEMF reaches that fraction of V_base, and ψ_pu at the speed base equals it. It is 0.5, so these hold with shifts only, and a static_assert holds them to it: VSpeed = ω_pu / 2, rated = VNominal_pu. The other speeds a voltage sets: [SpeedUnits.md § Speed pu and Voltage](../../Refsheets/SpeedUnits.md#speed-pu-and-voltage).

Kv and rpm are views at the user boundary (`Motor_Config_GetKv` / `SetKv`, the rpm conversions). Each entry form converts to the rate F / V, V phase peak:

| Entry | Compile time | Runtime | View |
|---|---|---|---|
| Kv, M = 2 | `MOTOR_ANGLE_FREQ_OF_KV(Kv, P)` | `angle_freq_of_kv(Kv, P)` | `kv_of_angle_freq(rate, P)`, rounds |
| ψ | `MOTOR_PSI_INV(ψ)` | `angle16_of_arc(scale, ψ)` | `angle16_arc_radius(rate, scale)` |

Example: Kv 150 with 4 pole pairs is 20 Hz/V = 1,310,720 angle16/s / V, so 940 Hz electrical, 14100 rpm at V_base 94 V. The compile-time Kv macro computes in double and equals the runtime adapter for every integer Kv (30,000 of 30,000, Kv 1–1000, P 1–30), and keeps a fractional Kv: 8.4 at 23 pp gives 422,051 (exact 422,051.8).

The rate is electrical. `Motor_Config_SetPolePairs` sets the pole pairs only, so it holds ψ and moves the Kv view. Kv written after the pole pairs, in var id order, holds Kv.

One base, three encodings: `Motor_SpeedBase_AngleFreq` [angle16/s], `Motor_SpeedBase_AngleDt` = AngleFreq / Fs [angle16/Ts], `Motor_SpeedBase_Rpm` [mechanical].

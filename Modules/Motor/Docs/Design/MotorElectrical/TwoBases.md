---
type: design
---

# Per-unit speed bases

ψ_pu and L_pu are per-unit at a speed base. The base is a frequency in angle16/s (`angle_freq_t`, Hz Q16), so one equation covers every base:

    x_pu = x · ω_base / Z_base,    ω_base = F_base · π / 2^15 [rad/s]

    ψ_pu = ψ · F_base · π / V_base              psi_pu_of_wb
    L_pu = L · I_base · F_base · π / V_base     l_pu_of_h

Units cancel: ψ [V·s/rad] · F [angle16/s] · π [rad per 2^15 angle16] / V_base [V] is dimensionless. The remaining 2^15 is the Q15 scale. `FRACT16_PI` (π · 2^15) carries both, which is why it appears in every integer form. The macros (`MOTOR_PSI_PU`, `MOTOR_L_PU`) keep the unscaled x · ω_base / Z_base, ω_base from `RADS_OF_ANGLE_FREQ`, and the destination applies the Q15 scale (`ACCUM32`).

## Two complementary bases

| Base | F_base | ω_pu | Holds |
|---|---|---|---|
| Turn | `angle_freq_nyquist(Fs)` = Fs · 2^15, ω_base = π · Fs | Δθ [angle16/Ts], 32768 = π rad/Ts | Identification, the observer gain, FOC decoupling. Measurements are in samples, and Nyquist is the largest usable base, so every other base is a scale-down |
| Speed base | `Motor_SpeedBase_AngleFreq` = PsiInv · V_base · `MOTOR_SPEED_BASE_V_PU` | `Speed_Pu` | Speed loop, limits, UI. ψ_pu = `MOTOR_SPEED_BASE_V_PU` by definition |

```mermaid
flowchart LR
    Entry["Kv · ψ · V at Hz"] --> Rate["Motor_Electrical_T: PolePairs, PsiInv"]
    SI["L · datasheet"] --> RateL["Motor_Electrical_T: LdInv, LqInv"]
    ID["Identification in samples"] -->|"turn → rate"| RateL
    Rate -->|"F_nyq / (rate · V_base)"| Turn["FOC_Electrical_T at turn base"]
    RateL -->|"F_nyq / (rate · V_base / I_base)"| Turn
    Turn -->|"· Δθ"| FOC["FOC decoupling"]
    Rate -->|"· V_base · V_PU"| AFB["AngleFreqBase [angle16/s]"]
    AFB -->|"/ Fs"| ADB["AngleDtBase [angle16/Ts]"]
    ADB --> Ref["Angle_SpeedPuRef_T: ω_pu ↔ Δθ"]
```

ψ_turn is v_pu per [angle16/Ts]. A named base gives the angle per Ts at ω_pu = 1.0: `_pu_turn` a half turn, the Q15 full scale of Δθ; `_pu_rad` 1 rad, where the time-derivative term needs no factor, v = L_rad · Δi (`stator_v_drop`). x_turn = π · x_rad.

---
type: design
---

# Worked example

ω · L · I_base / V_base at three encodings.

L = 80 µH, V_base = 94 V, I_base = 600 A, Fs = 20 kHz, 4 pole pairs. Speed base 5000 rpm = 20000 erpm = 2094.4 rad/s: F_base = 21,845,333, Δθ_base = 1092, k = 30.

## L at each encoding

Every form is L / R_base · ω_base, R_base = V_base / I_base. The base sets ω_base and the angle unit the speed operand counts in.

| Encoding | Base | Value | Product | Dimensional analysis |
|---|---|---|---|---|
| Direct | turn, ω_base = π · Fs | L_int = 32, 32.084 truncated | Δθ · L_int | L / R_base [s/rad] · π · Fs [rad/s] = [1]. Δθ counts 2^15 per half turn, so the product is Q15 with no shift |
| Direct | turn, k = 1/2, ω_base = 2π · Fs | L_int = 64, 64.169 truncated | (Δθ · L_int) >> 1 | L / R_base [s/rad] · 2π · Fs [rad/s] = [1]. Δθ counts 2^16 per turn, Q16, so >> 1 to Q15 |
| Q15, FOC view | turn, ω_base = π · Fs | L_turn = 1,051,340 = 32.084 · 2^15, `ACCUM32(MOTOR_L_PU_TURN)`, `Motor_Ld_PuTurn` | Δθ · L_turn >> 15 | L / R_base [s/rad] · π · Fs [rad/s] = [1] |
| Q15 | speed base, ω_base = 2094.4 rad/s | L_pu = 35,044 = 1.0695 · 2^15, `l_pu_of_h`, `pu_tau_rebase(L_turn)` | ω_pu · L_pu >> 15 | L / R_base [s/rad] · ω_base [rad/s] = [1] |
| Q15 | speed base in Hz, f_base = 333.3 Hz | L_pu / 2π = 5,577 = 0.1702 · 2^15 | (ω_pu · L_pu / 2π >> 15) · 2π | L / R_base [s/rad] · f_base [turn/s] = [turn/rad], so 2π [rad/turn] is left for the boundary |
| Q15 | rad, ω_base = Fs | L_rad = 334,651 = 10.213 · 2^15, `l_pu_rad_of_h` | (Δθ · L_rad >> 15) · π | L / R_base [s/rad] · Fs [rad/s] = [1], 1 rad per Ts. Δθ counts half turns, so π [rad / half turn] at the boundary. L_rad · Δi needs no factor |

## Product across speed

Exact = ω_e · L · I_base / V_base · 2^15. Speeds rounded to nearest, products truncated. ω_pu ≥ 32768 is ≥ 1.0 pu, in accum32 range.

| rpm | ω_e [rad/s] | Δθ | ω_pu | Direct, Δθ · L_int | Turn, Δθ · L_turn >> 15 | Speed base, ω_pu · L_pu >> 15 | Exact |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 100 | 42 | 22 | 655 | 704 (+0.44%) | 705 (+0.59%) | 700 (−0.13%) | 701 |
| 500 | 209 | 109 | 3277 | 3488 (−0.47%) | 3497 (−0.21%) | 3504 (−0.01%) | 3504 |
| 1000 | 419 | 218 | 6554 | 6976 (−0.47%) | 6994 (−0.21%) | 7009 (0.00%) | 7009 |
| 2000 | 838 | 437 | 13107 | 13984 (−0.24%) | 14020 (+0.02%) | 14017 (−0.01%) | 14018 |
| 5000 | 2094 | 1092 | 32768 | 34944 (−0.29%) | 35036 (−0.02%) | 35044 (0.00%) | 35045 |
| 7500 | 3142 | 1638 | 49152 | 52416 (−0.29%) | 52554 (−0.02%) | 52566 (0.00%) | 52567 |
| 10000 | 4189 | 2185 | 65536 | 69920 (−0.24%) | 70104 (+0.02%) | 70088 (0.00%) | 70089 |

- Direct multiply needs no Q15 shift and no 64-bit intermediate. Only the composite V terms, ω_pu · L_pu · i_pu, store above 1.0 pu. L_int drops the fraction, −0.26% on its own, and Δθ adds its quantization.
- Turn Q15 removes the L truncation. Δθ quantization remains, up to 0.6% at 100 rpm.
- At the speed base ω_pu resolves 30× finer than Δθ and stays within 0.13% across the range. This is the runtime form.

---
type: design
---

# Reference

## Bases

V_base, I_base, and ω_base are the anchors. A per-unit value exceeds 1.0 when the quantity exceeds its base.

| Base | Definition | Turn base, ω_base = π · Fs | Relation |
|---|---|---|---|
| V_base [V] | `Motor_Board_VMaxVolts` | | |
| I_base [A] | `Motor_Board_IMaxAmps` | | |
| ω_base [rad/s, electrical] | F_base · π / 2^15 | π · Fs | |
| R_base [Ω] | V_base / I_base | | v = R · i |
| ψ_base [Wb] | V_base / ω_base | V_base / (π · Fs) | v = ω · ψ |
| L_base [H] | ψ_base / I_base = V_base / (ω_base · I_base) | V_base / (π · Fs · I_base) | v = ω · L · i |
| τ_base [s] | 1 / ω_base = L_base / R_base | Ts / π | τ = L / R |
| T_base [N·m] | (3/2) · P · ψ_base · I_base | | |
| P_base [W] | (3/2) · V_base · I_base | | |

## Per-unit quantities

All Q15, 32768 = 1.0. ψ_pu, L_pu, and Rs_pu are accum32 and may exceed 1.0.

| Quantity | Per-unit | From a measurement | Code |
|---|---|---|---|
| ω | ω / ω_base | | `Speed_Pu` |
| Rs | Rs · I_base / V_base | v_pu / i_pu | `MOTOR_R_PU`, `rs_pu_of_ohm`, `rs_pu_of_vi` |
| ψ | ψ · ω_base / V_base | v_emf_pu / ω_pu | `MOTOR_PSI_PU`, `psi_pu_of_wb`, `psi_pu_of_emf`, `psi_pu_of_angle_freq` |
| L | L · ω_base · I_base / V_base | v_L_pu / (ω_pu · i_pu) | `MOTOR_L_PU`, `l_pu_of_h`, `l_pu_turn_of_*`, `l_pu_of_angle_freq` |

ψ_pu and L_pu scale with ω_base, Rs_pu does not. Between bases: x_b = x_a · ω_b / ω_a (`pu_tau_rebase`), e.g. x_turn = x_pu · π · Fs / ω_base.

- ψ_pu = 1.0: the BEMF reaches V_base at ω_base. At the speed base, ψ_pu = `MOTOR_SPEED_BASE_V_PU`.
- L_pu < 1.0: L < L_base.

## Voltage terms

| Term | Per-unit | SI / V_base |
|---|---|---|
| Resistive | Rs_pu · i_pu | Rs · i |
| BEMF | ω_pu · ψ_pu | ω · ψ |
| Inductive coefficient | ω_pu · L_pu | ω · L · I_base |
| Cross-coupling | ω_pu · L_pu · i_pu | ω · L · i |

## Speed encodings

The speed units, angle dt and speed pu, with their conversions, the integrator step and the other encodings: [SpeedUnits.md](../../Refsheets/SpeedUnits.md).

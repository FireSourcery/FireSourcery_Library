---
type: design
---

# Inductance as a rate

L takes the shape of ψ. The rate is the speed at which the reactance X = ω · L reaches 1 Ω:

    1 / L               [A / (V·s)]
    · 2^16 / 2π         [angle16 / rad], L per radian of ω
    LInv                [angle16/s · A/V]

[Motor_Electrical_T] holds one per axis, `LdInv` = 1 / Ld and `LqInv` = 1 / Lq. The rate is free of Fs, the board base, and the speed base. Every pu form is one division from it, and the forms of ψ and L are the same expression with Z_base = V_base for ψ and V_base / I_base for L:

    x_pu   = F_base / (rate · Z_base)               [angle16/s] / ([angle16/s · A/V] · [V/A]) = [1]
    x_turn = Fs · 2^30 / (rate · Z_base)            F_base = angle_freq_nyquist(Fs), π-free

ψ per volt and L per ohm are both [s/rad], the reciprocal of [rad/s], so one pair converts either from SI.

| Entry | Compile time | Runtime | View |
|---|---|---|---|
| L [H] | `MOTOR_L_INV(L)` | `angle16_of_arc(scale, L)` | `angle16_arc_radius(rate, scale)` |
| L_pu at a base | | `angle_freq_of_l_pu(F_base, V_base, I_base, L_pu)` | `l_pu_of_angle_freq(F_base, V_base, I_base, rate)` |
| ψ_pu at a base | | | `psi_pu_of_angle_freq(F_base, V_base, rate)` |

- int32 holds L ≥ 4.86 µH: 31 bits at 5 µH, 27 at 80 µH, 16.7 at 100 mH. µH reads back exactly (80 → 130,379,729 → 80).
- Identification stays in samples, at the turn base. `Motor_SetLd_PuTurn` and `Motor_SetLq_PuTurn` convert on commit. The observer reads `Motor_Lq_PuTurn`: Lq on both αβ axes, the active-flux EMF.
- The ratio of the two rates is a current: LdInv / PsiInv = ψ / Ld [A], the short-circuit current. 122,710,328 / 1,310,720 = 93.6 A on the debug motor (Kv 150, 4 pole pairs, Ld 85 µH).
- Ldelta = Lq − Ld has no rate form, since its reciprocal diverges at Ld = Lq. Each axis is stored on its own.

## Base dependence

A stored pu value follows its base. Changing V_base or I_base (board), or F_base (Kv, V_base), rescales everything stored against it. A value relative by intent stays pu, as a limit is a fraction of capability. A value describing the motor is stored free of the motor-derived base: in [Motor_Electrical_T], the motor constant as `PsiInv` [angle16/s / V], Ld and Lq as `LdInv`, `LqInv` [angle16/s · A/V], free of Fs and the board, and Rs, which is time-free.

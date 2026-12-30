---
type: design
---

# Routing

Speed units enter only through `angle_freq_of_rpm`, `angle16_of_arc(rads, scale)` and `ANGLE_FREQ(Hz)`. Callers compose the base and call the core; the rpm and rad/s variants are commented out. The turn forms (`*_pu_turn_of_*`) are written directly against Fs. They equal the core at `angle_freq_nyquist(Fs)`, where F / 2^15 = Fs exactly. Against the previous direct forms (V_base 24–150 V, base 16–990 Hz, ψ 0.4–120 mWb, L 5–5000 µH, values ≤ 4 pu), rpm and rad/s bases through the core are within 1 LSB in ≤ 0.2% of cases, where F_base / 2^15 is not whole.

The core divides by a Q15 constant first and by the variable divisor last, so one truncation is in effect:

    ψ_pu = ψ · F / 2^15 · FRACT16_PI / (V_base · scale)     F / 2^15 is exact at the turn base and whole-Hz bases
    ψ    = ψ_pu · V_base · scale / FRACT16_PI · 2^15 / F
    L_pu = L · I_base · F / 2^15 · FRACT16_PI / (V_base · scale)
    L    = L_pu · V_base · scale / FRACT16_PI · 2^15 / (I_base · F)

A single division overflows 64 bits for L at the turn base (L · I_base · F · `FRACT16_PI` exceeds 2^64 above ~440 µH at 625 A). Dividing by `scale` first is off by 1 LSB in 3–11% of cases. The L forms are the ψ forms with ψ = L · I_base, written out so L · I_base is a 64-bit product (as a 32-bit ψ argument it wraps above 4.29e9, e.g. 10 mH in nH at 625 A).

`pu_tau_rebase(x, from, to) = x · to / from` moves ψ_pu or L_pu between bases. It applies only to quantities with time on top (ψ in V·s, L · I_base in V·s); a speed in pu of the base scales inversely, and Rs, V, I do not change. Turn to speed base is a scale-down, so no bits are lost beyond the output's.

## Open: round-trip rounding

Every conversion truncates, so a value that goes up and back down loses 1 LSB:

- Speed base → turn → speed base through `pu_tau_rebase` (and the commented `l_pu_turn_of_pu*` / `l_pu_of_pu_turn` wrappers) returns x − 1 unless the base ratio is whole. 200 Hz at Fs 20 kHz is exactly 50 and round-trips; across five other bases only 396 of 1,880 values came back unchanged. Scaling up to the midpoint of the interval x stands for, `(2x + 1) · to / (2 · from)`, returned all 1,880.
- SI → pu → SI reads 80 µH back as 79, at turn and at rpm bases, for the same reason.

L is stored as a rate ([Inductance as a rate](InductanceRate.md)), and the var interface carries it as stored, so a write there is lossless. A write through a pu view, such as the calibration commit, is a reciprocal pair, `angle_freq_of_l_pu` then `l_pu_of_angle_freq`, one truncation each. It returns every value x written while K ≥ x · (x + 1), K = F_base · 2^15 · I_base / V_base, that is while the rate has more bits than L_pu: at the speed base, below 2.85 mH on the 94 V, 625 A board at Kv 150. Above it, the rate has fewer bits than L_pu and a write moves by a few LSB of a value over 21 bits. A base change re-derives from the rate, so a Kv change and back does not drift L.

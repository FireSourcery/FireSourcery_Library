# Phase Inductance

Ld, Lq and Ls are each phase A's inductance in a different circuit: Ls is phase A alone, terminal to neutral with B and C open; Ld and Lq are phase A with B and C returning its current, the rotor's d or q axis on A.

| | Circuit | Value | SPM (L_B = 0) | Stored | Measured |
|---|---|---|---|---|---|
| **Ld** | A carries i, B and C return i/2 each; d on A (θ = 0) | L_ls + 3/2 · (L_A − L_B) | L_ls + 3/2 · L_A | `AngleFreqPerOhmD` | `LD_INJECT`: a Vd step at angle 0, Ld = Rs·τ |
| **Lq** | the same, q on A (θ = 90°) | L_ls + 3/2 · (L_A + L_B) | = Ld | `AngleFreqPerOhmQ` | `LQ_HFI`: a Vq sine with d on A, current from B to C, none in A |
| **Ls** | A alone, terminal to neutral, B and C open | L_aa = L_ls + L_A − L_B · cos 2θ | L_ls + L_A = Ld − L_A / 2 | none | none: it takes the neutral |

θ is the electrical angle of the rotor's d axis from phase A. L_ls is the leakage, L_A the mean magnetizing term, L_B its 2θ term (L_B > 0 where Lq > Ld). The definition of Ls is the owner's, 2026-12-18.

- **At the same rotor angle, B and C returning add (L_A − L_B · cos 2θ) / 2 over Ls**, half the magnetizing term. It is positive at every angle on every motor; with d on A, Ld − Ls = (L_A − L_B) / 2.
- **Ls swings with 2θ on a salient motor**, between L_ls + L_A − L_B (d on A) and L_ls + L_A + L_B (q on A). Its rotor mean, L_ls + L_A = (Ld + Lq + L0) / 3, is MATLAB Simscape's Ls, "the average self-inductance of each of the stator windings". The mean sits above Ld once Lq > 2·Ld − L_ls.
- **Ld and Lq do not fix Ls.** It also takes L0, the zero-sequence inductance, equal to L_ls in this model, measured with the three phases together against the neutral.
- **A three-leg inverter cannot drive the Ls circuit.** With the neutral floating, i_a + i_b + i_c = 0, so B and C open forces i_a = 0. The PWM's zero sequence (midclamp, a phase clamped at 0, B and C at 50 %) moves only the neutral, so the calibration reads Ld under any placement ([MidClampBlend.md](../Docs/Simulation/Svpwm/MidClampBlend.md)).
- **A meter across two terminals reads the Ld family, not Ls.** A to B with C open is L_aa + L_bb − 2·L_ab, 2·Ld on an SPM. A to B and C tied, d on A, reads 3/2 · Ld.
- **`Motor_Electrical_T` stores no Ls, and no getter returns one.** Ls gets its own stored rate when a reader needs it; (Ld + Lq) / 2 is the rotor mean of the Ld–Lq phase inductance, not Ls.

---

## Mechanism

![Ls and Ld circuits, with the MMF each makes along phase A](PhaseInductance.svg)

#### The return currents in B and C push along A too.

The three winding axes sit 120° apart. In the Ld circuit B and C each carry −i/2, and each one's MMF projects −½ of itself onto A, so together they add i/2 along A. The magnetizing flux linking A is then 3/2 of what A makes alone. Leakage flux stays in A's own slots and end turns, so it is the same in both circuits. That is the whole difference: Ls = L_ls + L_m and Ld = L_ls + 3/2 · L_m, with L_m the magnetizing term along A, L_A − L_B at θ = 0.

#### The Ls circuit returns through the neutral, which the inverter never reaches.

A meter on A and N with B and C open drives A alone. A delta winding has no N, and most wye motors do not bring it out. The inverter's circuit at angle 0 is A against B and C, the Ld circuit, whatever the duties' common level.

## Model

The abc inductance matrix, θ the d axis from A:

```
L_aa = L_ls + L_A − L_B·cos 2θ
L_ab = −L_A / 2 − L_B·cos(2θ − 2π/3)
L_ac = −L_A / 2 − L_B·cos(2θ + 2π/3)
```

| Circuit | Currents | ψ_a / i_a |
|---|---|---|
| A alone | i_b = i_c = 0 | L_aa = L_ls + L_A − L_B·cos 2θ |
| B and C returning | i_b = i_c = −i_a / 2 | L_aa − (L_ab + L_ac) / 2 = L_ls + 3/2 · (L_A − L_B·cos 2θ): Ld at θ = 0, Lq at θ = 90° |

MATLAB's [PMSM block](https://www.mathworks.com/help/sps/ref/pmsm.html) names the same terms Ls = L_ls + L_A, Ms = L_A / 2, Lm = −L_B, with Ld = Ls + Ms + 3/2 · Lm and L0 = Ls − 2·Ms.

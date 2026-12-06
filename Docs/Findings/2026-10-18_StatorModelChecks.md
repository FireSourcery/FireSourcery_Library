# Stator Model Checks

The stator model layer, built standalone before any integration, matched a float plant to within its quantization once the caller filters i and v alike, and the observer's two SMO step orders emit the same correction.

**Question** — Does the stator layer (`Motor/Motor/Model/Stator.h`, `Motor/Motor/Math/stator_math.h`)
reproduce a float plant? Does its R term hold with the capture filter the boards then used? Are the
observer's compare-then-advance and advance-then-compare steps the same transition? What does
rotating Id/Iq back to αβ through the sin/cos table cost? What does an axis update cost in code?

**Method** — A host harness against a float plant of the KMC SPM at 200 Hz and −400 Hz electrical,
0.3–0.5 pu. Observer traces old against new over 20k ticks on both front ends. Step orders compared
over 20k axis-ticks, and `smo_axis_step` against the old primitives over 2e6 ticks. Per-target
compiles of every KE06 and S32 translation unit, with object disassembly diffs. Axis-step codegen on
arm-gcc 15 at -O3, two axes (2026-10-19). The harness and replay scripts lived in session scratchpads
and are not kept. Names are those of 2026-10-18; commit ce03cf6 then reduced `stator_math.h` (R on
the end sample, `accum32_t` R) and dropped the finer-grained terms.

**Result** —

Against the float plant:

| Quantity | Error | Source |
|---|---|---|
| EMF | 17–33 LSB | L × ΔI quantization |
| Power identity: loss + stored-energy rate + air gap = v·ī | closes to 4 LSB | |
| Deadbeat v from the true e | 2.2 LSB | |
| Deadbeat v from the image's one-tick-old ē | 16 LSB | stale ē |
| I and V in dq, exact trig | 3 LSB | |
| I and V in dq, 1024-step table | 58–127 LSB | table step |
| EMF in dq at a settled operating point | 4–8 LSB at 200 Hz, 23 at 400 Hz | X = L·Δθ against 2L·sin(Δθ/2) |
| Reactance | 1 LSB | |

Capture filter against the R term (simulation at 200 and 400 Hz, 0.3 pu, voltage-model angle):

| Capture | Result |
|---|---|
| Raw samples | Period-mean R right: −0.05°, against −0.47° for R on the end sample |
| λ = ½ IIR on I only, the boards' capture then | Both forms fail: magnitude ×0.82 / ×0.65, angle +1.6° to +7°; mean R 0.4° worse than end R |
| The same IIR on V as well | Mean R right again (−0.02°); ê = IIR(ē), a fixed one-tick delay |

Step order: compare-then-advance fed v[k] and advance-then-compare fed v[k−1] emit the same z[k],
0 mismatches over 20k axis-ticks; `smo_axis_step` matches the advance-then-compare order on the old
primitives over 2e6 ticks. Compare-then-advance fed v[k−1], as then wired, lags about one tick:
−14.57° against −10.58° at 200 Hz. Forcing |σ| > 1 made the old `smo_z` wrap and pin î at −1.0 for
24 ticks.

Rotate-back: Id/Iq rotated back to αβ is off by 98–130 LSB (about 1 %) at 0.3–0.5 pu, because the
`fract16_sin`/`fract16_cos` pair is one table step skewed (sin kΔ, cos (k+1)Δ). The voltage model
moves by at most 0.003°; the SMO angle by 0.6–1.0°. A half-step table, sin((k+½)Δ), gives 3–4 LSB.
`foc_inv_park(Vd, Vq, Sine, Cosine)` is bit-exact to InvClarkePark's αβ.

Builds: with the layer added and nothing calling it, KE06 80/80 and S32 95/95 objects are identical;
KE06 `m_text` 50,352 B. A stationary image in `FOC_T` cost +120 B (96 B the RL derivation's 64-bit
`Lq/π` multiply, 24 B the clears); capturing inside the inlined ClarkePark cost +320 B more, in
every build.

Axis-step codegen, two axes: Cortex-M0+ in-place update 22 B; returned record through a pointer
(`Stator_Axis_OfI`) 40 B (push/pop, Thumb-1 `ldrsh` register offsets, a `VOut` self-store);
by-value next-state 36 B. Cortex-M4: by-value equals in-place, 32 B.

**Conclusion** — The R term is not the problem; a filter on i without the same filter on v is. The
caller filters i and v alike or neither, and the model couples to no filter: the capture IIR was
removed on 2026-10-18 and `stator_math.h` states the precondition. The two step orders are one
transition, so the order follows the state mapping. A half-step sin table would remove the
rotate-back skew; not adopted. In-place axis updates beat returned records on Cortex-M0+. The image
went into the sensorless observer only, not `FOC_T`: `Motor/Motor/Sensor/Sensorless/Sensorless.exp.md`.
Related: [2026-10-20_AlignasPerDeclarator.md](2026-10-20_AlignasPerDeclarator.md).

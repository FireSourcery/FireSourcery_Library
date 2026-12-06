# Alignas Per Declarator

`alignas(4) T a, b;` aligns every declarator in the list, not the pair, so each `fract16_t` declared that way takes 4 bytes.

**Question** — Does `alignas(4) fract16_t A, B;` place the pair in one 4-byte word, or align each field?

**Method** — `static_assert` on `sizeof` and `offsetof` for the three declarations below, compiled with
`-std=c23 -fsyntax-only`. First run on arm-gcc 15 and host clang (2026-10-20), while laying out the
stator image; rerun with arm-none-eabi-gcc 15.2.1 for `-mcpu=cortex-m0plus` and `-mcpu=cortex-m4`
(2026-12-03).

**Result** —

| Declaration | `sizeof` | `offsetof(B)` |
|---|---|---|
| `struct { alignas(4) fract16_t A, B; }` | 8 | 4 |
| `struct { alignas(4) fract16_t A; fract16_t B; }` | 4 | 2 |
| The 13 `fract16_t` fields `FOC_T` declares in the first form | 52 | |

**Conclusion** — The first form pads instead of packing. `FOC_T` (`Motor/Motor/Math/FOC.h`) declares
`Sine, Cosine`, `Id, Iq`, `Vd, Vq`, `Va, Vb, Vc`, `Valpha, Vbeta` and `Ialpha, Ibeta` this way: about
26 B of padding per instance, and no pair packed into one word. A stator view declared the same way
cost 16 B instead of 8. The packed pair is `alignas(4) fract16_t A; fract16_t B;`. Reported, not
changed.

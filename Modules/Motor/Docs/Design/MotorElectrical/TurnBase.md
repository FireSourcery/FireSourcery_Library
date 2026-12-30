---
type: design
---

# Turn base at Fs = 20 kHz

Fixed by Fs, independent of the motor.

| | Formula | Fs = 20 kHz |
|---|---|---|
| ω_base | π · Fs | 62832 rad/s, 10 kHz, 600000 erpm |
| Δθ_base | 2^15, π rad per Ts | 32768 |
| 1 LSB | π · Fs / 2^15 rad/s | 1.92 rad/s, 0.305 Hz, 18.3 erpm |
| ψ_base | V_base / (π · Fs) | 1.50 mWb at 94 V |
| L_base | V_base / (π · Fs · I_base) | 2.49 µH at 94 V, 600 A |

- Δθ is int16 and wraps at ±π, so the turn base is Nyquist by construction.
- Running speeds use ~2–25% of the range, [0:8192]. 1000 rpm at 4 pole pairs is 419 rad/s, 218 LSB. A speed base resolves k = π · Fs / ω_base times finer, so the turn base holds storage and identification, and the speed loop runs at the speed base.
- ω_base = π · Fs / k with k a power of two gains log2(k) bits and bounds Δθ to π / k per Ts.

## Bases by k

ω_base = π · Fs / k. The turn base is k = 1.

### Speed, Fs = 20 kHz

| k | Δθ_base | ω_base [Hz] | erpm | rpm, 4 pp | rpm, 8 pp |
|---:|---:|---:|---:|---:|---:|
| 1 | 32768 | 10000 | 600000 | 150000 | 75000 |
| 2 | 16384 | 5000 | 300000 | 75000 | 37500 |
| 4 | 8192 | 2500 | 150000 | 37500 | 18750 |
| 8 | 4096 | 1250 | 75000 | 18750 | 9375 |
| 16 | 2048 | 625 | 37500 | 9375 | 4688 |
| 32 | 1024 | 312.5 | 18750 | 4688 | 2344 |
| 64 | 512 | 156.3 | 9375 | 2344 | 1172 |
| 128 | 256 | 78.1 | 4688 | 1172 | 586 |

### Board, V_base = 94 V, I_base = 600 A

L_base = V_base / (ω_base · I_base), ψ_base = V_base / ω_base.

| k | L_base [µH] | ψ_base [mWb] |
|---:|---:|---:|
| 1 | 2.49 | 1.50 |
| 2 | 4.99 | 2.99 |
| 4 | 9.97 | 5.98 |
| 8 | 19.9 | 12.0 |
| 16 | 39.9 | 23.9 |
| 32 | 79.8 | 47.9 |
| 64 | 159.6 | 95.7 |
| 128 | 319.2 | 191.5 |

A power-of-two k is a shift, so ψ and L could be stored as (factor, shift): x_pu = x_q15 · 2^n, n = log2(k), x_q15 = x · π · Fs / (Z_base · k) · 2^15, Z_base = V_base for ψ and V_base / I_base for L. Turn storage keeps the Q15 scale in 32 bits instead.

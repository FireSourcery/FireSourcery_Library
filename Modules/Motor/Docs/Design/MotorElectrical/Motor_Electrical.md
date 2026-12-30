---
type: design
---

# Motor_Electrical

ω_base comes from the board's V_MAX: SpeedBase [rpm] = Kv * V_MAX, `Motor_SpeedBase_AngleFreq` = `PsiInv` · `Motor_Board_VMaxVolts` · `MOTOR_SPEED_BASE_V_PU`.

The stored constant and its entry forms: [SpeedBase.md](SpeedBase.md). The speed each voltage sets: [SpeedUnits.md § Speed pu and Voltage](../../Refsheets/SpeedUnits.md#speed-pu-and-voltage).

## Speed Base

ω_base: PID and Speed input.

```text
Set ψ_pu == v_pu/speed_pu = .5, where V_MAX is inverter max with margin
SpeedRated_pu = VNominal_pu, SpeedBase ~ ψ_pu
Speed_pu = V_phase_pu * 2
SpeedBase [rpm] = Kv * V_MAX
SpeedRated [rpm] = Kv * VNominal
SpeedLimitDefault [rpm] = Kv * V_Rated
fw_max => V_MAX, saturate fw at V_MAX
```

`MOTOR_SPEED_BASE_V_PU` is VPhaseMax_Pu. Equals ψ_pu at the speed base.

```text
ψ_pu fixed to 0.5
OmegaPsi = 0.5, when ω_pu = 1.0 pu
```

### Encodings

Speed Pu base scaled to V_pu, bounds PID input. optionally User interface use angle dt.
One base, three encodings: AngleFreq [angle16/s], AngleDt = AngleFreq / Fs [angle16/Ts], Rpm [mechanical]
Motor_Board_VMaxVolts is configurable VBus Max.

### Back-EMF at the Speed Base

When PWM is off (fault or freewheel), the body diodes rectify the line-to-line peak BEMF into the bus.

```text
V_MAX as MOSFETs rating -> k = 2
V_MAX as line-to-line max -> k = √3

V_MAX / 2 => ω_pu = 1.0, v_emf_pu = 0.5 (capped):
V_emf_ll = V_MAX / 2 · √3 = 0.866 · V_MAX
e.g. v_emf_pk = 94 V / 2 = 47 V => V_emf_ll = 81.4 V
V_Rated / √3, e.g. 72 V / √3 ≈ 41.6 V => ω_pu = .885,
```

k = √3 makes speed_pu the line-to-line BEMF / V_MAX.
SpeedVLimit = VBus and SpeedRated = VNominal hold exactly for SVPWM.

### Other Bases

```text
ψ_pu = 1.0
SpeedRated_pu = VNominal_Pu / √3
SpeedBase [rpm] = Kv * V_MAX * √3
fw_max => V_MAX * 1.73
```

alternatively materialize the base speed via VBus and store as an additional parameter

```text
when SpeedBase = SpeedRated * 2 = Kv * V_Nominal * 2
Ke = VNominal * 2
ψ_pu = V_Nominal / V_MAX = V_Nominal_pu
fw_max => 2 * V_Nominal
```

## Unit Bases

The control algorithm holds none: per-unit values derive here, the composite assembles each algorithm's view

| | Base | From |
|---|---|---|
| Owns | speed base | `Motor_SpeedBase_AngleFreq`, from PsiInv |
| Mediates | V_base, I_base | [Motor_Board_T] |
| | Fs, turn base | `MOTOR_CONTROL_FREQ` [Motor_Clock] |

## Unit Basis

`Motor_UnitBasis_T`: 1.0 pu = V, I, F. The others derive, as in the host app's MotUnitBases:

```text
R = V / I    ψ = V / ω    L = ψ / I    P = V · I    ω = F [rad/s]
```

P is the dq product, the 3/2 belongs to the quantity [foc_active_power].

One basis per meaning of 1.0:

| Basis | V, I, ω | Is |
|---|---|---|
| Calib | V_MAX, I_MAX, speed base | what the loops, ramps and limits hold |
| Turn | V_MAX, I_MAX, ω = π · Fs | ψ and L as the FOC holds them |
| Rated | VNominal, I rated peak, speed at VNominal | 100% to the user |

F is [angle16/s] electrical, or F_Hz.

## Model

`Motor_Electrical_T`: Motor model. Canonical storage.
Stores ψ and L as reciprocal, s in the denominator, radians scaled to angle16.
Independent of Fs, V_base, I_base.

```text
F(V) = PsiInv · V  [angle16/s], V phase peak. 1 / ψ
F(X) = LInv · X    [angle16/s], X = ω · L. 1 / Ld, 1 / Lq
The rates are free of rpm, rad/s, Fs, and the board base.
Rs [V_base / I_base].
```

Kv, rpm, and µH are views at the user boundary.

stay as a generic model to unify origin for derived values.

## Turn Base

```text
Non inverted [V/(rad/s)] form, independent of ω_base
Turn base [V_base · Ts / π]/[<I_base>], identification in samples.
```

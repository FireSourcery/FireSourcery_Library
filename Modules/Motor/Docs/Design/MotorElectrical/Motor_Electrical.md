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

## Shelved

From [Motor_Electrical.h](../../../Motor/Components/Motor_Electrical.h).

### Circle Radius in the Tuning

Sat in `Motor_FieldWeakeningTuning_T`, first member. The radius is the board's rating, `Motor_Board_IRatedPeak_Pu()`, which `Motor_FieldWeakening_IsMax()` returns.

```c
fract16_t IsMax;     /* Current circle radius */
```

### Rad Base

Sat after `_Motor_Electrical_RateOfSi()`. The model gives ψ and L at the turn base only. The one reader of a rad base, `Stator_Winding_Init()`, converts from it.

```c
#define MOTOR_ANGLE_FREQ_RAD     ANGLE_FREQ_OF_RADS(MOTOR_CONTROL_FREQ)  /* 1 rad per Ts. ω_base = Fs [rad/s] */
/* L_rad = L / (R_base · Ts) = Fs · 2^30 · I_base / (π · LInv · V_base) */
static inline uint32_t Motor_Ld_PuRad(const Motor_Electrical_T * p_electrical)  { return l_pu_of_angle_freq(MOTOR_ANGLE_FREQ_RAD, Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), p_electrical->LdInv); }
static inline uint32_t Motor_Psi_PuRad(const Motor_Electrical_T * p_electrical) { return psi_pu_of_angle_freq(MOTOR_ANGLE_FREQ_RAD, Motor_Board_VMaxVolts(), p_electrical->PsiInv); }
```

### Non-Inverted Model

Sat after the rad base. It would be a second model of the same motor, tied to Fs and the board base, which the reciprocals in `Motor_Electrical_T` are free of. `Motor_Electrical_PuOfSi()` also names members `Motor_Stator_T` does not have.

```c
/*
    Non-inverted form
    Fs, V_pu, I_pu rad base. Still independent of ω_base

    same shape for SI and PU
*/
typedef struct
{
    uint8_t PolePairs;
    uint32_t Psi;    /* [V_base · Ts] */
    uint32_t Ld;     /* [V_base / I_base · Ts] */
    uint32_t Lq;
    uint32_t Rs;
}
Motor_Stator_T;

/*
    SI -> PU on the board base [Motor_Board_T].
*/
static inline uint32_t Motor_Electrical_RsPu(const Motor_Stator_T * p_si) { return rs_pu_of_ohm(Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), p_si->Rs, 1000000UL); }

static inline Motor_Stator_T Motor_Electrical_PuOfSi(const Motor_Stator_T * p_si)
{
    return (Motor_Stator_T)
    {
        .PolePairs          = p_si->PolePairs,
        .PsiInv             = p_si->PsiInv, /* or SI use Hz or rad/s */
        .LdInv              = p_si->LdInv,
        .LqInv              = p_si->LqInv,
        .Rs                 = rs_pu_of_ohm(Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), p_si->Rs, 1000000UL),
    };
}
```

### Speed by Rated Type

Sat after `Motor_Speed_RpmOfPu()`. `Motor_Rated_T` does not exist. `el_angle_dt_of_mech_rpm()` and `mech_rpm_of_el_angle_dt()` take the pole pairs directly.

```c
static inline int16_t Motor_Rated_AngleOfRpm(const Motor_Rated_T * p_rated, accum32_t speed_rpm) { return el_angle_dt_of_mech_rpm(MOTOR_CONTROL_FREQ, p_rated->PolePairs, speed_rpm); }
static inline int16_t Motor_Rated_RpmOfAngle(const Motor_Rated_T * p_rated, accum32_t speed_angle16) { return mech_rpm_of_el_angle_dt(MOTOR_CONTROL_FREQ, p_rated->PolePairs, speed_angle16); }
```

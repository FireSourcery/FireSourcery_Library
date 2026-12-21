# UserAIn

An analog user input, such as a throttle, a brake or a lever, read from one ADC channel: filtered, held at zero by a
hysteresis band, and mapped by its mode. [UserAIn.h](UserAIn.h) is the API; this note covers how a reading becomes
`Value`.

| Config field | Unit | Sets | Default for today's behavior |
|---|---|---|---|
| `AdcZero` | ADC counts | The rest point: `Value` 0 | — |
| `AdcMax` | ADC counts | Full scale: 65535 `UNIPOLAR`, 32767 `BIPOLAR` | — |
| `Mode` | `UserAIn_Mode_T` | The map: [Modes](#modes) | `UNIPOLAR` |
| `OnThreshold_Adcu` | ADC counts from `AdcZero` | Turns the input on: [Zero hysteresis](#zero-hysteresis) | 0 |
| `OffThreshold_Adcu` | ADC counts from `AdcZero` | Turns it off | 0 |
| `UseEdgePin` | bool | Gates the input with its digital pin | — |
| `FILTER_SHIFT` (descriptor) | [0:15] | The reading filter, `y += (x − y) / 2^FILTER_SHIFT`; 0 is none | — |

## The chain

| # | Stage | Computes | State |
|---|---|---|---|
| 1 | Filter | `Reading_Adcu = mov_avgn(2^FILTER_SHIFT, Reading_Adcu, adcu)` | `Reading_Adcu` |
| 2 | Zero hysteresis | on or off, from \|`Reading_Adcu` − `AdcZero`\| against the thresholds | the sign of `Value` |
| 3 | Map | (`Reading_Adcu` − `AdcZero`) / (`AdcMax` − `AdcZero`), saturated to the mode's scale; 0 when off | `Value` |

- **The edge pin gates the chain.** While its switch is open, capture pauses and `UserAIn_GetValue()` reads 0; `Value`
  keeps the last capture.
- **Edges are `Value` leaving and reaching 0,** unless the edge pin is enabled, which then gives them.
- **The filter truncates.** A rising reading settles up to 2^`FILTER_SHIFT` − 1 counts below the input; a falling one
  reaches it. An `OffThreshold_Adcu` of at least that much covers the shortfall at rest.

#### The filter runs on the reading, before the map saturates it.
A rest reading calibrated as `AdcZero` is noise around it. Saturating first turns every sample below `AdcZero` into 0
and keeps the ones above, so the average sits above 0 and the input never quite releases. Filtering the counts first
keeps the average on `AdcZero`.

#### The hysteresis state is `Value` itself.
`Value` is computed from the same filtered sample the band reads, so it lags nothing: off while `Value` is 0, on, on its
side, otherwise. No flag is stored.

## Modes

| Mode | `Value` | `AdcZero` | `AdcMax` | Below `AdcZero` | Edge pin |
|---|---|---|---|---|---|
| `DISABLED` | 0 | — | — | — | off |
| `UNIPOLAR` | [0:65535] | 0 | 65535 | 0 | `UseEdgePin` |
| `BIPOLAR` | [-32768:32767] | 0 | 32767 | mirrored: 2·`AdcZero` − `AdcMax` reads −32768 | `UseEdgePin` |

#### `AdcZero` is the rest point in every mode.
A lever's rest is its center, so calibration at rest, `UserAIn_SetAdcZero()`, sets a `BIPOLAR` input's zero unchanged,
and no `AdcCenter` field is needed. The span is symmetric about the rest point: a lever whose travel is shorter on one
side reaches full scale on that side only.

#### An interval under 2 reads 0, and keeps the mode.
`AdcMax` − `AdcZero` < 2 has no percent16 scale, so `UserAIn_ReinitScale()` zeroes the map and every reading is 0.
Config stays as written: calibration that writes `AdcZero` and `AdcMax` in either order passes through this state and
comes out of it at the second write. Reading 0 is safe in every mode, where an interval repaired above the ADC range
would saturate a `BIPOLAR` input at −32768. An unknown `Mode` repairs to `DISABLED`.

## Zero hysteresis

| \|`Reading_Adcu` − `AdcZero`\| | Turns the input |
|---|---|
| at or above `OnThreshold_Adcu` | on |
| between the two | as it was, on the side `Value` holds |
| at or below `OffThreshold_Adcu` | off |

- **0 and 0 is the behavior from before the band:** on at any reading off `AdcZero`.
- **Set `OffThreshold_Adcu` above the filtered rest noise,** so the input releases at rest, and `OnThreshold_Adcu`
  above it, so noise at rest never engages it. The step from 0 to `Value` at engage is the band's width, which the
  drive's ramps take.
- **On a `BIPOLAR` input the band is on each side of `AdcZero`.** Crossing to the other side inside the band reads 0.
- **`OffThreshold_Adcu` above `OnThreshold_Adcu`** leaves a single threshold at `OnThreshold_Adcu`.
- **The thresholds are in ADC counts,** the units of `AdcZero` and `AdcMax` and of the noise, so they hold in every
  mode and through a change of `AdcMax`. Linux's `input_absinfo` sets its `flat` dead zone and `fuzz` the same way, in
  the device's units.

> [!caution]
> The band does not cover the edge pin's step. With `UseEdgePin`, a throttle whose rest reading sits above `AdcZero`
> steps from 0 to its rest reading when the switch closes.

## Bipolar split

`UserAIn_BipolarAlong(direction, value)` = clamp(direction · value · 2, 0, 65535): a `BIPOLAR` value's deflection along a
direction, in the `UNIPOLAR` scale.

| `direction` | `value` | Result |
|---|---|---|
| `SIGN_POSITIVE` | 16384 | 32768 |
| `SIGN_NEGATIVE` | 16384 | 0 |
| `SIGN_NEGATIVE` | −32768 | 65535 |
| `SIGN_ZERO` | any | 0 |

- **It is pure,** so a value that arrives as a number splits the same way as one read here: Traction's protocol lever,
  `Traction_Input_ResolveLever()`, takes along its reference as throttle and against it as brake.

## Not Measured

- **Threshold values.** No bench reading of the rest noise yet, so the boards' defaults stay 0.
- **An analog lever into Traction.** `BIPOLAR` reads and splits; no board routes a `BIPOLAR` input to
  `MotorController_Traction_SetLever()` yet.

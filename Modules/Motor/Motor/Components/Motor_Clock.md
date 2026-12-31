# Motor_Clock

The control, current loop and speed loop frequencies, and the time conversions on them. [Motor_Clock.h](Motor_Clock.h) is the API.

## Shelved

### Ramp Coefficients

Sat after `MOTOR_SPEED_TIME_MS()`. [Motor_Config.c](../Motor_Config.c) sets the ramp slopes at run time from ticks, ms, rpm/s or A/s, so nothing needs a compile-time one. `RAMP_COEF_OF_RATE()` does not exist, and the torque ramp now steps at `MOTOR_I_LOOP_FREQ`.

```c
/* preserve invariance */
#define MOTOR_SPEED_RAMP_COEF_OF_MS(RangeFract16, DurationMs)   RAMP_COEF_OF_MS(MOTOR_SPEED_LOOP_FREQ, RangeFract16, DurationMs)
#define MOTOR_TORQUE_RAMP_COEF_OF_MS(RangeFract16, DurationMs)  RAMP_COEF_OF_MS(MOTOR_CONTROL_FREQ, RangeFract16, DurationMs)
#define MOTOR_SPEED_RAMP_COEF_OF_RPM(SpeedMax_Rpm, RpmPerS)     RAMP_COEF_OF_RATE(MOTOR_SPEED_LOOP_FREQ, SpeedMax_Rpm, RpmPerS)
#define MOTOR_TORQUE_RAMP_COEF_OF_AMP(IMax_Amps, AmpsPerS)      RAMP_COEF_OF_RATE(MOTOR_CONTROL_FREQ, IMax_Amps, AmpsPerS)
```

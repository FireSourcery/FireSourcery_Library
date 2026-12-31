# Motor_Limits

The I limit envelope. [Motor_Limits.h](Motor_Limits.h) is the API.

## Shelved

### Resolve by Motoring and Generating Only

Sat at the end of the file. The live `Motor_ILimit_Resolve()` replaced it, and intersects Forward and Reverse as well.

```c
static inline interval_t Motor_ILimit_Resolve(struct Motor_ILimit * p_ilimit, sign_t directionCalibration, sign_t direction)
{
    return interval_of_sign(direction, p_ilimit->Motoring, p_ilimit->Generating);
}
```

### Resolve with the Supply Window

Sat at the end of the file, after the one above. `_Motor_ResolveILimits()` in [Motor.h](../Motor.h) does this without the Forward and Reverse interval, which nothing sets below full scale.

```c
return interval_intersect(interval_intersect(
    interval_of_sign((sign_t)Motor_Direction(p_motor), Motor_ILimitMotoring(p_motor), Motor_ILimitGenerating(p_motor)),
    interval_of_sign((sign_t)p_motor->Config.DirectionForward, p_motor->ILimit.Forward, p_motor->ILimit.Reverse)),
    p_motor->ISupplyLimits);
```

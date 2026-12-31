# Motor_Types

The unit basis and the quadrant id. [Motor_Types.h](Motor_Types.h) is the API.

## Shelved

### Quadrant as Three Signs

Sat at the end of the file. `Motor_Quadrant_Motion()`, `Motor_Quadrant_Torque()` and `Motor_Quadrant_Electrical()` derive all three from `Motor_QuadrantId_T`. Fields would be second copies.

```c
typedef struct Motor_Quadrant { sign_t Motion; sign_t Torque; sign_t Power; } Motor_Quadrant_T;
```

### Quadrant from Torque and Vq

Sat in `Motor_QuadrantId()`, after the return. Without the motion's sign it reads plugging as motoring in the other direction.

```c
if (torque == 0 && vq == 0) { return MOTOR_QUADRANT_IDLE; }
if (torque > 0)  { return (vq >= 0) ? MOTOR_QUADRANT_FORWARD_MOTORING : MOTOR_QUADRANT_REVERSE_REGEN; }
else                { return (vq <= 0) ? MOTOR_QUADRANT_REVERSE_MOTORING : MOTOR_QUADRANT_FORWARD_REGEN; }
```

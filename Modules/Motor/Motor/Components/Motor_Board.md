# Motor_Board

The board's unit bases and ratings, one set for all motors. [Motor_Board.h](Motor_Board.h) is the API.

## Shelved

### SI Ratings

Sat in `Motor_Board_T`, over `V_RATED_PU`. `Motor_Board_VRated_Volts()` and `Motor_Board_IRatedPeak_Amps()` compute the SI values from the per-unit ones. Fields would be second copies.

```c
/* Optionally include si units, alternate base */
```

### Control Frequency Field

Sat in `Motor_Board_T`, last member. The control frequency is the compile-time `MOTOR_CONTROL_FREQ` in [Motor_Clock.h](Motor_Clock.h), which the clock macros derive from. A field would be a second copy.

```c
volatile uint16_t F_MOD_HZ; /* Der */
```

### Interface to the Bases

Sat after `Motor_Board_T`. `Motor_Board_VMaxVolts()` and `Motor_Board_IMaxAmps()` already give the bases without the struct's layout.

```c
/* separately interface to base */
```

### Resistance by `rs_pu_of_ohm()`

Sat in `Motor_Board_R_PuOfMilliOhms()`, last line. The scale is for micro-ohms, so milliohms read 1000 times low. `rs_pu_of_mohm()` has the right one.

```c
return rs_pu_of_ohm(Motor_Board_VMaxVolts(), Motor_Board_IMaxAmps(), milliOhms , 1000000UL);
```

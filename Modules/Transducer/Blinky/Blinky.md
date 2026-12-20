# Blinky

A pin indicator driven by one polled timer. [Blinky.h](Blinky.h) is the API; this note covers how the timer drives it.

## Timer modes

| Started by | Timer mode | At each expiry, Blinky_Proc() | When it ends |
|---|---|---|---|
| Blinky_Blink_OnOff(), Blinky_Blink_Toggle(), Blinky_Blink() | One-shot | — | Pin off, and the periodic timer restarts at OffTime |
| Blinky_BlinkN() | One-shot counter, 2N − 1 shots | Toggles the pin; the next period is OnTime or OffTime | Pin off, and the periodic timer restarts at OffTime |
| Blinky_StartPeriodic() | Periodic | Calls PatternFunction | Runs until Blinky_Stop() |
| Blinky_Disable() | Disabled | Nothing | Waits for Blinky_Enable() |

One timer serves every mode, so starting one replaces whatever ran before.

## Blinks over a pattern

#### A blink interrupts the pattern, and the pattern resumes when the blink ends.

When a one-shot or N blinks end, Blinky_Proc() turns the pin off and restarts the periodic timer at OffTime. A pattern
set by Blinky_StartPeriodic() carries on from off. With no pattern set, the periodic timer runs with nothing to call.

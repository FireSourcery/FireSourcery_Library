---
type: convention
---

# Unit tests

A module's host unit test sits beside the module as `<Module>.test.c`, on Unity, with its build line at the head of the file.

## Backed by

Coordination.

## Instead of

The git-ignored `.Test/` folder at the library root, one folder and Makefile per test.

## Instance

[Modules/Math/PID/PID.test.c](../../Modules/Math/PID/PID.test.c).

## From

The owner, 2026-12-15, "for now".

## Locations

| What | Where |
|---|---|
| A module's test | `<Module>.test.c` beside the module: `Math/PID/PID.test.c`, `Framework/Ring/RingT.test.c`, `Peripheral/ADC/ADC_Batch.test.c` |
| Unity | `<unity>`, a checkout of [ThrowTheSwitch/Unity](https://github.com/ThrowTheSwitch/Unity) outside this repo, at release tag `v2.7.0` |
| A HAL's host double | `Peripheral/HAL/Platform/Test/`, selected with `-DHAL_PERIPHERAL_PATH_PLATFORM=Test` |
| Build output | `Build/Test/`, git-ignored |
| A worked example, not a test | `Docs/Design/`, once complete |
| A motor simulation | not a unit test: `Motor/Docs/Simulation/<topic>/` |

## Build

```sh
# from the library root; <unity> is the Unity checkout
clang -std=c23 -O1 -fgnuc-version=4.2.1 -IModules -I<unity>/src \
    Modules/Math/PID/PID.test.c Modules/Math/PID/PID.c Modules/Math/Fixed/fixed.c <unity>/src/unity.c -o Build/Test/PID.test.exe
```

- **Firmware never links a test.** Firmware builds list their sources (Kelly_KMC `CMake/CMakeLists.txt`), so a
  `.test.c` beside its module stays out of them.
- **`-fgnuc-version=4.2.1` is needed with host clang.** Without it `Math/Fixed/fixed.c` takes the C23 `<stdbit.h>`
  path, which the host's library lacks.
## Not yet

- **Moved, not yet reworked (2026-12-15).** `Math/Fixed/fract16.test.c` (its old Makefile beside it as
  `fract16.test.mk`) and `Framework/Ring/RingT.test.c` still carry their old build lines. Each is brought up to date
  when next touched.
- **Built and passing, not yet on Unity (2026-12-19).** `Peripheral/ADC/ADC_Batch.test.c` and `ADC_Sequence.test.c`
  carry the build line above and their own `CHECK` macro.

## Open

- Whether graph and analysis tools skip `*.test.c`. [LeadingDot.md](LeadingDot.md)'s ignore lines cover dot paths and
  `_*.md` only.

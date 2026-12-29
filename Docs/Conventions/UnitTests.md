---
type: convention
---

# Unit tests

A module's host unit test sits beside the module as `<Module>.test.c`, on Unity, and is listed in `CMake/CMakeLists.txt`.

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
| The build | `CMake/`: `CMakeLists.txt` lists each test with its sources, on CTest |
| Unity | [ThrowTheSwitch/Unity](https://github.com/ThrowTheSwitch/Unity) at the release `CMake/CMakeLists.txt` names, downloaded by `FetchContent` or built from a local checkout |
| A HAL's host double | `Peripheral/HAL/Platform/Test/`, selected with `HAL_PERIPHERAL_PATH_PLATFORM=Test`, which `library_test` defines |
| Build output | `Build/Test/`, git-ignored |
| A worked example, not a test | `Docs/Design/`, once complete |
| A motor simulation | not a unit test: `Motor/Docs/Simulation/<topic>/` |

## Build

```sh
# from CMake/: configure, build and run every test
cmake --workflow --preset Test
```

| To | Do |
|---|---|
| Set up a machine | Have CMake 3.25 or later, `make`, and LLVM's `bin` on the `PATH` |
| Keep the paths off the `PATH`, or build a local Unity checkout | Copy `CMakeUserPresets.example.json` to `CMakeUserPresets.json` (git-ignored), set its two paths, and use preset `TestLocal` |
| Add a test | One `library_test(<module> [<source>...])` in `CMake/CMakeLists.txt`, naming the sources it exercises |
| Run one test again | `ctest --preset Test -R <name>`, after `cmake --build --preset Test` |
| Move to a new Unity release | Change `GIT_TAG` in `CMake/CMakeLists.txt`, and check the same tag out in a local checkout |

- **Firmware never links a test.** Firmware builds list their sources (Kelly_KMC `CMake/CMakeLists.txt`), so a `.test.c` beside its module stays out of them.
- **A local checkout is built at whatever version it has checked out.** `GIT_TAG` applies only to the copy CMake downloads.

## Not yet

- **`Framework/Ring/RingT.test.c` does not compile (2026-12-28).** It calls `RingT_PushBackOverwriteArray`, which `RingT.h` does not have. It is not in `CMake/CMakeLists.txt`.
- **`Math/Fixed/fract16.test.c` is moved, not yet reworked (2026-12-15).** It includes `../unity/unity.h`, a path that no longer exists, and its old Makefile is beside it as `fract16.test.mk`. It is not in `CMake/CMakeLists.txt`.
- **`Peripheral/ADC/ADC_Batch.test.c` and `ADC_Sequence.test.c` are not yet on Unity (2026-12-19).** They run with the others, on their own `CHECK` macro.

## Open

- Whether graph and analysis tools skip `*.test.c`. [LeadingDot.md](LeadingDot.md)'s ignore lines cover dot paths and
  `_*.md` only.

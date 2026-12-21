# Folder Layout

Where a folder under `Modules/Motor/` goes: nested in the module it is a part of, or beside it. Three layouts are compared and **B is the leaning**. Nothing is decided or moved: the layout as it is now is the Directory Map in [ARCHITECTURE.md](../../../../ARCHITECTURE.md#directory-map).

**From** — the owner's rule and leaning, 2026-12-19, and the owner's placement of the sensor interface and registry, 2026-12-20. The include test, the reading of the precedents and the cost notes are this document's.

## Quick reference

### The three layouts

| | A. The core owns its registry | B. Every bound module is a sibling | C. Tiers under `Modules/` |
|---|---|---|---|
| **Sensors** | nested in `Motor/`, the registry moved into the core | sibling group `RotorSensor/` with its interface; the registry in the core | as A or B |
| **Controller apps** | sibling group `MotionControl/` | the same | the same |
| **`Motor/`, `MotorController/`** | under `Modules/Motor/` | the same | directly under `Modules/` |
| **Logic change** | none | none; the pointer table is a separate step | none of its own |
| **Status** | B's second step, and where B stops if the lift is not taken | **the leaning** | not taken |

### The placement rule

| A folder that | Goes | Examples today |
|---|---|---|
| does not know its parent: a pure part | nested | `Phase/`, `FOC/`, `Stator/`, `Math/`, `VBus/`, `MotNvm/`, `Shifter/` |
| holds the parent's own files | nested | `Components/` (the inner parts: `Motor.h` includes them and none takes `Motor_T`), `StateMachine/`, `ADC/`, `Extension/` |
| has a portion that depends on the module it serves | beside that module, in a group | `RotorSensor/Hall/`, `Traction/`; already so: `Cia402/`, `MotCan/` |

### Where an interface and its registry go

| Piece | Goes | Sensors | Controller apps |
|---|---|---|---|
| The interface | where its prefix says | `RotorSensor.h`, at the root of `RotorSensor/` | `MotorController_App.h`, in `MotorController/` |
| The registry: whatever names every implementation | with whoever selects | `Motor_Sensor.c/.h` and the table, in `Motor/` | the board project's `P_APP` |

- **What the core takes from a group:** its interface, and its bindings through the registry file only.
- **Holds today:** `Cia402/` and `MotCan/`, and the controller apps once `MotorController_Var` moves.
- **Sensors:** `Motor.h` also takes every `*_Sensor.h` while the table is by value.

## Layout B

### The tree

```text
Modules/Motor/
├── Motor/                  ## one motor: the core
│   ├── Motor_Sensor.c/.h   ## the registry: the one file that names every sensor's binding
│   ├── RotorSensor_Table.c/.h   ## the id space and the table Motor_T embeds
│   └── FOC/ Stator/ Math/ Components/ Phase/ Phase_Input/ VBus/ StateMachine/ ADC/ Extension/
├── RotorSensor/            ## the sensor family, each folder whole
│   ├── RotorSensor.c/.h    ## the interface: includes Math only
│   ├── Hall/               ## Hall, Hall_Sensor, Motor_Hall
│   └── Encoder/ SinCos/ Sensorless/
├── MotorController/        ## the system: the core
│   └── MotNvm/ MotBuzzer/ Shifter/ MotAnalogUser/
├── MotionControl/          ## what the controller is used for
│   ├── Traction/
│   └── MotorController_AppTable.c/.h
├── MotProtocol/            ## MotVarId/ gains MotorController_Var; Cia402/ MotCan/
└── Docs/  Version.h
```

### Who includes whom

```mermaid
graph BT
    Motor["<b>Motor/</b><br/>one motor · the sensor registry"]
    Sensors["<b>RotorSensor/</b><br/>RotorSensor.h · Hall · Encoder · SinCos · Sensorless"]
    MC["<b>MotorController/</b><br/>the system · MotorController_App.h"]
    Motion["<b>MotionControl/</b><br/>Traction · app table"]
    Proto["<b>MotProtocol/</b><br/>MotVarId · Cia402 · MotCan"]
    Board(["board project<br/>fills the sensor table · picks the app"])
    Motor --> Sensors
    Sensors --> Motor
    MC --> Motor
    Motion --> MC
    Proto --> Motion
    Board --> Proto
```

An arrow reads "includes"; an include that a longer path already implies is left out. `Motor/` and `RotorSensor/` are the one pair that includes both ways.

### `Motor/` and `RotorSensor/` by file

| Layer, low to high | Folder | Files | Includes |
|---|---|---|---|
| 1 | `RotorSensor/` | `RotorSensor.h`, each `*_Sensor.h` | `Math`, `Transducer` |
| 2 | `Motor/` | `Motor.h` and the core | layer 1, through the table |
| 3 | `RotorSensor/` | each `Motor_*` binding | `Motor.h` |
| 4 | `Motor/` | `Motor_Sensor.c/.h` | layer 3 |

#### By file there is no loop; by folder the two include each other.
The owner's rule keeps a sensor's folder whole, so the group has a half below the core and a half above it, and the core's registry sits on top of both. `Traction/` has the same two halves. The cost is that the group cannot be drawn as one box above or below the core.

#### `Sensorless_Sensor.h` is the exception in layer 1.
It includes `FOC/FOC.h`, `Stator/EmfObserver.h` and `Motor_Electrical.h` from the core. `Motor.h` reaches it through the table, and it reaches back into the core's lower files.

### What B takes, in order

| Step | Kind | Logic change |
|---|---|---|
| 1. `MotionControl/` group, and `MotorController_Var` into `MotVarId/` | move | no |
| 2. The registry into the core: `Motor_Sensor.c/.h`, `RotorSensor_Table.c/.h` | move, 4 files | no |
| 3. `Motor/Motor/RotorSensor/` lifts to `Modules/Motor/RotorSensor/`, `RotorSensor.c/.h` with it | move, 24 source files | no |
| 4. Separate, at any time: the sensor table becomes base pointers | code | yes |

Steps 1 to 3 change include lines and the board project's source list only, so each verifies as identical machine code in that build.

#### No step of the layout waits on a code change.
A move does not change which file includes which. The files build nested today, so they build lifted. B's first form put the interface in the core and needed the pointer table before the folder could move; see Alternatives.

#### Step 2 is layout A's sensor move.
A is B stopped after step 2. Step 1 is the same in both.

#### Each sensor folder moves whole.
The owner's rule is that hardware dependencies stay together: `Hall.h` with `Motor_Hall.h`. A sensor folder therefore has a generic half written against the interface and a bound half that includes `Motor.h`, and the folder is not split along that line.

## Sensor table

### What each piece becomes with a table of pointers

| Today | With pointers |
|---|---|
| `RotorSensor_Table_T`: a struct with one slot per sensor type, by value in `Motor_T` | an array of `RotorSensor_T *`, indexed by `RotorSensor_Id_T` |
| `RotorSensor_Of`: a `switch` from the id to the slot | an index; the function goes |
| `RotorSensor_Validate` | a pointer compare against the row |
| The sensor instances, inside the table | `const` objects the board project defines |
| `&p_motor->SENSOR_TABLE.HALL.HALL` in the bindings, 25 sites | a downcast from the row's base pointer, in one accessor per sensor |
| `ROTOR_SENSOR_ENABLED`, built from `#if` | read from which rows are filled |
| `MOTOR_SENSOR_*_ENABLE` around the slots, in eight library files | the board's rows are the one guard |
| `Motor_Context_T.p_ActiveSensor` | unchanged |

### The sketch

```c
/* Today, in RotorSensor_Table.h: the core's header includes every sensor */
typedef const struct RotorSensor_Table
{
    const RotorSensor_T EMPTY;
    const Hall_RotorSensor_T HALL;
    const Encoder_RotorSensor_T ENCODER;        /* each under its MOTOR_SENSOR_*_ENABLE */
    const Sensorless_Sensor_T SENSORLESS;
}
RotorSensor_Table_T;

/* With pointers, in Motor_T: the core includes RotorSensor.h only */
RotorSensor_T * SENSOR_TABLE[ROTOR_SENSOR_ID_COUNT];

/* With pointers, in the board project: it owns the instances and lists the ones it has */
.SENSOR_TABLE = { [ROTOR_SENSOR_ID_HALL] = &HALL_SENSOR.BASE, [ROTOR_SENSOR_ID_ENCODER] = &ENCODER_SENSOR.BASE, },
```

Names and the field's exact form are not settled.

#### The layout does not need this change; it narrows what the core takes from the group.
With the table by value, `Motor.h` includes every `*_Sensor.h`. With pointers it includes `RotorSensor.h` only, and a board builds without a sensor it does not list.

#### The differing slot sizes are what forced the struct and the `switch`.
`Hall_RotorSensor_T`, `Encoder_RotorSensor_T` and the rest each embed `RotorSensor_T` as `BASE` and differ in size, so they cannot share an array by value. Pointers to `BASE` can, and then the id is the index. `Config.SensorMode` is an id fixed from outside, resolved once at `Motor` init and held as `p_ActiveSensor`: the case [EnumIds.md](../../../../Docs/Design/EnumIds.md) describes, with the map now a table. Its row naming `RotorSensor_Of` changes with this.

#### The control loop does not change.
It already runs on `p_ActiveSensor`. The table is read at init, by calibration, by variable access, and by the Hall and encoder ISRs in `Motor_HallEncoder.h`. Each of those reads gains one load. The cost in flash and ISR time is not measured; check it on the smallest target in the board project.

#### The downcast relies on a contract `RotorSensor.h` already states.
[RotorSensor.h](../../Motor/RotorSensor/RotorSensor.h) says of `RotorSensor_T`: base class, no backpointer, first member in its container. The vtable rows depend on that today. Each binding already reaches its sensor through one accessor (`GetHall`, `GetEncoder`, `GetSensorless`), so the cast lands there. `Motor_HallEncoder.h` (9 sites) and [Motor_MotVar.c](../../MotProtocol/MotVarId/Motor_MotVar.c) (8 sites) name the slot directly and would take the accessor.

#### The board's rows replace the library's `#if`.
A sensor the board does not list is not referenced, and the linker drops it. This is the convention already in force: definitions compile in every build and only the table row is guarded ([ConditionalCompilation.md](../../../../Docs/Conventions/ConditionalCompilation.md), [GuardedCall.md](../../../../Docs/Patterns/GuardedCall.md)).

#### A compile-time default is a pointer, not a `RotorSensor_T` by value.
The owner's note is that `Motor_T` can still carry a single `SENSOR` for a build with one fixed sensor. Because `RotorSensor_T` is a base, a copy by value would drop its container, so the field is a pointer to the instance's `BASE`, or a table with one row. This is this document's reading.

### What the core takes from the sensors

| Edge today | With the registry in the core | With the pointer table as well |
|---|---|---|
| [Motor.h](../../Motor/Motor.h) includes [RotorSensor_Table.h](../../Motor/RotorSensor/RotorSensor_Table.h), which includes every `*_Sensor.h` | the same, across the folder line | `Motor.h` includes `RotorSensor.h` only |
| `Motor.c` calls `RotorSensor_Of` | the same | an index |
| `RotorSensor_Id_T` is defined in the table header | in the core, with the table | in the core: `Config.SensorMode` stores it |
| `Motor_Var.c` reads `ROTOR_SENSOR_ENABLED` | the same | read from the rows |
| `Motor_Include.h` includes `RotorSensor/Motor_Sensor.h` | inside the core | the same |
| `Motor_StateMachine.c` calls `Motor_Sensor_StartUpState` and `Motor_Sensor_FallbackState` | inside the core | the same |

Not edges: `Motor_Config.c` compares against `ROTOR_SENSOR_ID_SENSORLESS`, which is the id space the core keeps. `Motor_Thread.h` guards `Motor_CaptureStator`, a call through the vtable.

#### Start-up and fallback stay in the core, with the registry.
[Motor_Sensor.c](../../Motor/RotorSensor/Motor_Sensor.c) maps `Config.SensorMode` to `Motor_Sensorless_StartUpState` and `Motor_Sensorless_FallbackState` with a `switch`, under the sensor's enable macro. In the core that is the registry doing its job, so the earlier question of how the dispatch leaves the core is gone. The `switch` on the id stays, against EnumIds.md. A per-sensor motor-side descriptor, resolved with `p_ActiveSensor`, would remove it as a separate change.

## Controller apps

### What moves

| Item | From | To |
|---|---|---|
| `Traction/`, 7 files | `MotorController/Traction/` | `MotionControl/Traction/` |
| `MotorController_AppTable.c/.h` | `MotorController/AppTable/` | `MotionControl/` |
| `MotorController_Var.c/.h` | `MotorController/` | `MotProtocol/MotVarId/` |

#### The controller already takes its app by pointer.
`MotorController_T` holds `MotorController_App_T * P_APP`, and the board project sets it. The interface, [MotorController_App.h](../../MotorController/MotorController_App.h), stays in the core. The move changes no logic.

#### `MotorController_Var.c` is a registry of variables, not core.
[MotorController_Var.c](../../MotorController/MotorController_Var.c) calls four `MotorController_Traction_*` accessors and the app mode check, and it is the controller's only file that names an app. Only the protocol bindings include its header. `MotVarId/` already holds its motor-side twin, `Motor_MotVar.c`. Moving it there also takes the `MotVarId/` include out of `MotorController/`.

#### `AppTable` is not a table yet.
[MotorController_AppTable.c](../../MotorController/AppTable/MotorController_AppTable.c) holds the mode enum and the default command app; the table itself is commented out, and that app's state, `MC_STATE_MAIN_MOTOR_CMD`, is in the controller's state machine. While the board picks one app, the board is the registry. A table in the library is needed only for selection at run time by `Config.InitMode`, and it links every app into every board.

### The group's name

| Name | Reading | Status |
|---|---|---|
| `MotorDrive/` | the part of the controller that bridges to driving the motors: how input becomes motor commands | **the leaning** |
| `MotionControl/` | what the controller is used for; fits a servo app exactly, `Traction` loosely | set aside |
| `MotionDrive/` | "drive" as a device, with no established meaning of its own | not taken |
| `MotionDriver/` | hardware-level code, the opposite end of the stack | not taken |
| `MotApp/` | matches `MotorController_App_T`, but says nothing about what the apps do | not taken |

#### "Drive" is the verb: how the controller drives its motors.
The owner's framing is that the group is a part of `MotorController` and bridges how the controller handles driving the motor. Read that way the name covers `Traction`, a future servo app and the default command app alike, where `MotionControl` fits the servo best. It is also the word already in `MotorController_App.h` ("Motor_Drive Context"), it keeps the `Motor`, `MotorController`, `MotorDrive`, `MotProtocol` family, and nobody will look in it for the speed and position loops, which are in `Motor/`.

#### Two other readings of "drive" do not fit, so the folder's `README.md` says which is meant.
In IEC 61800 and CiA 402 a drive is the controller with its motor, which is `MotorController/` itself. "Drive" can also mean the power stage or gate drive, which is `Phase/`. A reader with a drives background will ask how `MotorDrive/` differs from `MotorController/`; the first line of the README answers it.


## Placement rule

#### Position says whom a folder belongs to.
Inside `Motor/` is part of one motor, inside `MotorController/` is part of the system. Lifting every nested folder one layer loses that: it is no longer clear whether a folder is essential to `Motor` or a peripheral of `MotorController`. A group named for what it serves keeps the meaning in its name.

#### Folders give the hard grouping, not lexical order.
The module's tiers stay under `Modules/Motor/`, which is the package in the sense of [Modules/README.md](../../../README.md). File prefixes sort neighbours together but do not bound them.

#### An interface goes where its prefix says, and the registry goes with whoever selects.
`RotorSensor.h` includes only `Math` and takes no `Motor_T`; every sensor embeds its type as a base. It is the family's base type, so it sits at the group's root, where the folder's name matches it. `MotorController_App.h` is written in the controller's terms and stays in the controller. The registry is whatever names every implementation: for the sensors the core's `Motor_Sensor.c/.h`, because `Config.SensorMode` selects among them at run time, and for the apps the board project's choice of `P_APP`. The placement is the owner's, 2026-12-20, and it replaces "the core owns the interface" for the sensors; the reading by prefix is this document's.

#### The core takes two things from a sibling group: its interface, and its bindings through the registry file.
Anything more widens the line between them. The table by value does: it makes `Motor.h` include every `*_Sensor.h`. `Cia402/` and `MotCan/` give the controller nothing but a forward-declared pointer. This test is this document's. Its earlier form, that the core compiles with the sibling absent, cannot hold for the sensors now that the group owns the interface.

## Precedents

| How the core learns its implementations | Where they live | Examples |
|---|---|---|
| A static table in the core names them, under a config `#ifdef` | in the core's own directory | Linux `block/partitions/` (`core.c` holds the table, one file per parser), `kernel/sched/` |
| They register by pointer, or the board lists them | their own directories beside the core | Linux `net/core` with `net/ipv4`, `drivers/mmc/core` with `host`, `drivers/iio/` with `accel/` and `adc/`; Zephyr `subsys/bluetooth/host` with `mesh`, `audio`, `services`; Zephyr drivers instantiated from the devicetree |
| One is picked per build | the core declares, the chosen directory defines | Linux `arch/`, Zephyr `soc/` |

The first column is this document's reading of those trees, not a rule either project states.

- **Sensors today are the first row,** which is why A keeps them with the core.
- **B keeps the first row's table and puts the implementations in the second row's place.** Neither tree is cited for that mix; the pointer table would finish the move to the second row.
- **A driver class's interface belongs to the class, and its users include it:** Linux `include/linux/iio/`, Zephyr `include/zephyr/drivers/sensor.h`. Both keep it in a shared include tree; the group's root is the nearest place here.
- **Controller apps are the second row already.**
- **Both projects keep a domain's tiers under one folder** (`net/`, `sound/`, `subsys/bluetooth/`), which is the case against C.

## Alternatives

### A. The core owns its registry

```text
Modules/Motor/
├── Motor/
│   ├── Motor_Sensor.c/.h       ## from RotorSensor/
│   ├── RotorSensor_Table.c/.h  ## from RotorSensor/
│   └── RotorSensor/            ## RotorSensor.h, Hall/ Encoder/ SinCos/ Sensorless/
├── MotorController/
├── MotionControl/
└── MotProtocol/
```

- **What it is:** B's step 2 alone. The table and the dispatch move one layer out of `RotorSensor/` into the core, which already embeds one and calls the other. Sensors stay nested.
- **Why B goes on:** nothing in the tree shows that the sensor folders bind onto the core, and `RotorSensor.h`, which takes no `Motor_T`, stays inside it.
- **What would stop B here:** the two-way includes between `Motor/` and `RotorSensor/` reading worse than one nested folder.

### The core owns the sensor interface

```text
Modules/Motor/
├── Motor/          ## RotorSensor.h and the sensor id space
└── RotorSensor/    ## Hall/ Encoder/ SinCos/ Sensorless/, Motor_Sensor.c/.h
```

- **What it was:** B's first form. The interface in the core, the dispatch in the group, and the table by pointer, so that `Motor/` compiles with no sensor folder present and includes run one way only.
- **Why not taken:** the owner's placement, 2026-12-20. It also needed two code changes before any folder could move (the pointer table, and a way for start-up and fallback to leave the core), and its group would not hold the header it is named for.
- **What would reopen it:** `Motor/` having to build with the sensor group absent.

### C. The tiers directly under `Modules/`

```text
Modules/
├── Framework/ Math/ Peripheral/ System/ Transducer/
└── Motor/ MotorController/ MotionControl/ MotProtocol/
```

- **What it was:** each tier a package of its own, so includes lose the repeat (`"Motor/Motor.h"`).
- **Why not taken:** four domain folders would sit among five neutral ones with only lexical order holding them together, and `Docs/` and `Version.h` would lose their home.
- **What would reopen it:** the tiers being versioned or published separately.

### Also considered

| Option | Why not taken |
|---|---|
| Lift every nested folder one layer (`Phase/`, `MotNvm/`) | loses what position says; a folder moves up only when it binds onto the module it serves |
| Move only the registry files out, leave the implementations nested | works, but optional code stays inside the core with nothing marking it optional |

## Open

- **Whether the pointer table is taken:** the layout no longer needs it.
- **With the pointer table, an unfilled row:** `RotorSensor_Of` returns `EMPTY` today, and the vtable contract is "no null check". Either the lookup falls back to the empty sensor, or the board fills every row.
- **`RotorSensor_Table.c/.h` in the core carries the group's prefix.** A `Motor_` name, or folded into `Motor_Sensor.h`; with the pointer table only the id enum is left of it.
- **`RotorSensor.h` holds `Motor_Var_Rotor_T`,** a `Motor_`-prefixed variable enum, which would leave the core with it.
- **`Sensorless_Sensor.h` includes three of the core's headers,** so the group's generic half is not wholly below the core.
- **`RotorSensorInterface.md`:** with `RotorSensor.h`, or under `Docs/Design/`.
- **`MotAnalogUser/`:** the controller embeds it and its binding includes the controller, the shape the sensors have today. Not assessed.
- **`MotorController/` still includes `MotProtocol/`** through `MotorController_Include.h` and the serial binding `MotorController_MotProtocol.c/.h`.
- **Two `Transducer/Encoder` includes in `Motor.h`:** recheck whether the core needs them once the table is pointers.
- **Not measured:** flash and ISR time of the pointer table.
- **The ADC count scaling in `Phase_ADC.h`** (`Phase_ADC_VPuOf`, `Phase_ADC_IPuOf`) is the board's base in counts, and `VBus.h` uses it for the bus. It stayed under `Phase_` when the board references moved to `Components/Motor_Board.h` (2026-12-20).
- **When built:** the Directory Map and the motor stack diagram in ARCHITECTURE.md, and the `Config.SensorMode` row in EnumIds.md.

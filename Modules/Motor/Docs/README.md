# Motor Docs

The motor stack's documents, filed by kind. Each folder's `README.md` says what belongs in it, gives its entry shape and lists what it holds. The library-wide notes (principles, conventions, patterns, design) and the entry contract every entry follows are in [Docs/](../../../Docs/README.md).

## Placement

| Document | Home |
|---|---|
| **Refsheet:** a sheet a reader looks things up on: a convention, values, a map | [Refsheets/](Refsheets/README.md) (`PwmConvention.md`); a library-wide one would go in `Docs/Refsheets/`, none yet |
| **Design:** a feature, how it works and the reasoning behind it: its decisions and their alternatives, analysis | [Design/](Design/README.md) when it stays inside the motor stack, else the library's [Docs/Design/](../../../Docs/Design/README.md); a feature with several notes gets a subfolder (`Design/Sensorless/`) |
| **Across modules:** a note that spans several | a Docs folder either way, not beside one module's source: a lookup sheet in `Refsheets/` (`ThreadOwnership.md`), the rest in the Design folders (`Design/StateMachineOverview.md`) |
| **Theory:** facts that remain true regardless of implementation, the physics and math the code rests on | [Theory/](Theory/README.md) (`PhaseInductance.md`) |
| **Beside the source:** what one source file or folder does | an `.md` next to it (`Modules/Motor/Motor/Motor_StateMachine.md` next to `Motor_StateMachine.c`); a folder's overview is its `README.md` ([Modules/Peripheral/README.md](../../Peripheral/README.md)), also its GitHub landing page |
| Simulations | [Simulation/](Simulation/README.md), one `<topic>/` folder each |
| External publications | [Literature/](Literature/README.md); the library-wide ones in [Docs/Literature/](../../../Docs/Literature/README.md) |
| Principles, conventions, patterns | [Docs/](../../../Docs/README.md), in their folders |

On trial since 2026-12-19; each line below is the owner's unless it says otherwise.

- **Each folder's `README.md` holds that folder's rule:** what belongs in it, the test that decides, and its entry shape. This table only routes.
- **A note that spans modules goes to a Docs folder too,** since no one source folder is its place.
- **A note beside the source lets a reader understand quickly what that code does.** It states what is the case and carries no history. Code taken out of the source goes in its last section, `## Shelved`: [Comments.md](../../../Docs/Conventions/Comments.md) rule 8. Where a module's note ends and a feature's begins is not settled: Sensorless's notes went to `Design/Sensorless/` as the example.
- **A note beside the source can be keyed by concept,** one section per equation or idea its functions share, which their doc blocks link (2026-12-21). Source names kept in one place, such as a summary table or an implementation section, leave the rest readable as theory. If that rest is pure theory, it moves to `Modules/Motor/Docs/`. The first: [svpwm_math.md](../Motor/Math/svpwm_math.md) beside `svpwm_math.h`, an example and not a template; each note takes the structure its material needs.
- **The owner picks which existing notes move.** Moving every note into Design folders was tried on 2026-12-18 and undone the next day. A central `Docs/Modules/` folder, mirroring the source paths, is rejected for now.
- **Move a note with [Scripts/move_docs.py](../../../Scripts/README.md),** which rewrites the links to it and the links in it.
- A sheet's detail and record, `Topic.exp.md`, stays with its `Topic.md` until the form is dropped.
- The kinds match Diátaxis's reference (a refsheet, a note beside source) and explanation (design, theory): diataxis.fr.
- A leading `.` on a folder or file marks it outside the library proper: a sketch, retired code, tool data. A draft note is `_*.md`. Both stay beside their topic, and tools and reviews skip them: [LeadingDot.md](../../../Docs/Conventions/LeadingDot.md).

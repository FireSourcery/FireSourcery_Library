# Docs

Architecture notes for the library, in one place. [ARCHITECTURE.md](../ARCHITECTURE.md)
is the map of the code; this folder holds the reasoning behind it.

| Folder | Holds | Entry |
|---|---|---|
| [Principles/](Principles/README.md) | Why: claims that hold whatever the notation, the reasons the conventions, patterns and decisions derive from | `PrincipleName.md` |
| [Conventions/](Conventions/README.md) | Rules followed every time, each backed by a principle or by coordination: naming, notation, parameter order, API scoping, fixed point, units | `RuleName.md` |
| [Patterns/](Patterns/README.md) | Solutions applied when their force is present: architectural, design, idiom | `PatternName.md` |
| [Design/](Design/README.md) | A feature and the reasoning behind it: how it works, its decisions and their alternatives, analysis; and the notes that span modules | `TopicName.md`, or `Feature/TopicName.md` |
| [Literature/](Literature/README.md) | External publications, kept as published: MCU reference manuals, standards drafts | as published |

Decisions (what we chose and why, `NNNN_Title.md`) and Findings (what we measured, dated, `YYYY-MM-DD_Title.md`) are
kept outside the repo until design docs replace them. Cite one by name, Decision 0014 or Finding 2026-10-18, never by path.

Deferred blocks wait outside `Docs/`, one brief each, in the project's local proposals folder that `CLAUDE.local.md`
names (the `/proposal` skill), until they land as a Decision.

**Entry contract** — every entry, in every category:

- The H1 is the name. The first paragraph under it is one sentence that stands alone, and the
  category index quotes it verbatim, so entry and index cannot drift. Where the shape's first
  field is itself the claim in a sentence — a principle's **Statement**, a convention's **Rule** —
  that field is the summary.
- Fields are bold labels, `**Label** — text`, set once in the category README and named by the
  category's published source. A new category derives its fields from the general form — the
  claim, its grounds, where it lands in code, its provenance — and names its source, or says none.
- Grounded: an instance in code by path, or the evidence a decision rests on.
- Provenance: the published source, or the owner's ruling with its date.

An entry written before this contract gains its summary line when next touched. Entries follow
this repo's code style, `PascalCase.md`. No YAML
frontmatter: the folder is the type, the filename the date or number, the first bold line the
status — frontmatter would restate all three. Revisit if these docs gain a machine consumer (an
Obsidian overlay, generated indexes); the summary line is the `description` property, positionally.

**Placement**

| Document | Home |
|---|---|
| Principles, conventions, patterns | here, in their folders, tracked with the code they describe |
| **Refsheet:** a sheet a reader looks things up on: a convention, values, a map | `Modules/Motor/Docs/Refsheets/` (`PwmConvention.md`); `Refsheets/` here for a library-wide one, none yet |
| **Design:** a feature, how it works and the reasoning behind it: its decisions and their alternatives, analysis | [Design/](Design/README.md), or `Modules/Motor/Docs/Design/` when it stays inside the motor stack; a feature with several notes gets a subfolder (`Modules/Motor/Docs/Design/Sensorless/`) |
| **Across modules:** a note that spans several | `Docs/` either way: a lookup sheet in `Refsheets/` (`Modules/Motor/Docs/Refsheets/ThreadOwnership.md`), the rest in the Design folders (`Modules/Motor/Docs/Design/StateMachineOverview.md`) |
| **Theory:** the physics and math the code rests on | `Modules/Motor/Docs/Theory/` (`PhaseInductance.md`) |
| **Beside the source:** what one source file or folder does | an `.md` next to it (`Modules/Motor/Motor/Motor_StateMachine.md` next to `Motor_StateMachine.c`); a folder's overview is its `README.md` ([Modules/Peripheral/README.md](../Modules/Peripheral/README.md)), also its GitHub landing page |
| Simulations | `Modules/Motor/Docs/Simulation/<topic>/` |
| External publications | [Literature/](Literature/README.md), and `Modules/Motor/Docs/Literature/` for the motor stack |

On trial since 2026-12-19; each line below is the owner's unless it says otherwise.

- **`Refsheets/` is named for the format and the content:** a sheet, dense, for looking up. The board project's sheet folder has the same name.
- **A feature's own sheet stays with the feature,** in its Design folder beside the notes that explain it (`Design/Sensorless/Sensorless.md`); `Refsheets/` holds the sheets that belong to no one feature. This tie-break is not the owner's; it follows where the owner put Sensorless.
- **`Design/` is filed by feature, with the reasoning behind it.** Subfolders as needed, and files stay granular: one topic per file, split when a second grows in it.
- **A note that spans modules goes to `Docs/` too,** since no one source folder is its place.
- **`Theory/` is reserved for what is more theory than design.** The test is not the owner's: a note that would stay true if the code changed, such as a motor model or a derivation.
- **A note beside the source lets a reader understand quickly what that code does.** It states what is the case and carries no history. Where a module's note ends and a feature's begins is not settled: Sensorless's three notes went to `Design/Sensorless/` as the example.
- **The owner picks which existing notes move.** Moving every note into Design folders was tried on 2026-12-18 and undone the next day. A central `Docs/Modules/` folder, mirroring the source paths, is rejected for now.
- **Move a note with [Scripts/move_docs.py](../Scripts/README.md),** which rewrites the links to it and the links in it.
- A sheet's detail and record, `Topic.exp.md`, stays with its `Topic.md` until the form is dropped.
- The kinds match Diátaxis's reference (a refsheet, a note beside source) and explanation (design, theory): diataxis.fr.
- A leading `.` on a folder or file marks it outside the library proper: a sketch, retired code, tool data. A draft note is `_*.md`. Both stay beside their topic, and tools and reviews skip them: [Conventions/LeadingDot.md](Conventions/LeadingDot.md).



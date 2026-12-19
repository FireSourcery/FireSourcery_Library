# Docs

Architecture notes for the library, in one place. [ARCHITECTURE.md](../ARCHITECTURE.md)
is the map of the code; this folder holds the reasoning behind it.

| Folder | Holds | Entry |
|---|---|---|
| [Principles/](Principles/README.md) | Why: claims that hold whatever the notation, the reasons the conventions, patterns and decisions derive from | `PrincipleName.md` |
| [Conventions/](Conventions/README.md) | Rules followed every time, each backed by a principle or by coordination: naming, notation, parameter order, API scoping, fixed point, units | `RuleName.md` |
| [Patterns/](Patterns/README.md) | Solutions applied when their force is present: architectural, design, idiom | `PatternName.md` |
| [Design/](Design/README.md) | How a part of the library works and why it has that shape, the alternatives included: one document per topic that spans modules | `TopicName.md` |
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
| A module's notes | the module's folder, beside the source they describe (`Motor/Motor/Motor_StateMachine.md` next to `Motor_StateMachine.c`); a stack-wide note at the stack's root (`Motor/StateMachineOverview.md`) |
| A folder's own notes: what it holds, its layers, why it is built that way | that folder's `README.md` ([Peripheral/README.md](../Peripheral/README.md)), which is also its GitHub landing page |
| A design document whose topic spans modules | [Design/](Design/README.md), or under `Motor/Docs/` when it stays inside the motor stack; the owner picks which notes move there |
| Simulations | `Motor/Docs/Simulation/<topic>/` |
| External publications | [Literature/](Literature/README.md), and `Motor/Docs/Literature/` for the motor stack |

- **Notes beside the source are a trial, since 2026-11-14.** Its purpose is to take long comments about one source file out of the code; whether that holds is decided with the comments rule ([Conventions/Comments.md](Conventions/Comments.md)). A central `Docs/Modules/` folder, mirroring the source paths, is rejected for now.
- **Moving every note into Design folders was tried on 2026-12-18 and undone the next day.** A note stays with its module; only one that spans modules moves to `Docs/`, picked by the owner.
- **Move a note with [Scripts/move_docs.py](../Scripts/README.md),** which rewrites the links to it and the links in it.
- A sheet's detail and record, `Topic.exp.md`, stays next to its `Topic.md`, wherever that is, until the form is dropped.
- A leading `.` on a folder or file marks it outside the library proper: a sketch, retired code, tool data. A draft note is `_*.md`. Both stay beside their topic, and tools and reviews skip them: [Conventions/LeadingDot.md](Conventions/LeadingDot.md).



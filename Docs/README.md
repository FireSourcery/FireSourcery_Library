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

Where every other kind of note goes (a refsheet, a feature's design inside the motor stack, theory, a note beside
its source, a simulation) is the Placement table in [Modules/Motor/Docs/README.md](../Modules/Motor/Docs/README.md#placement).

## Entry contract

Every entry, in every category. Fields as headings, front matter and the optional fields are the owner's ruling, 2026-12-20.

| Part | Rule |
|---|---|
| Front matter | `type`, and a key the category adds. A value from a fixed set, never prose or a link |
| Title | The H1 is the name |
| Claim | The first paragraph: one sentence that stands alone, under no heading. The category index quotes it verbatim, so entry and index cannot drift |
| Fields | Each a `##` heading, named and ordered in the category README after the category's published source. A part of a field is a `###` heading |
| Required | The general form: the claim, its grounds, where it lands in code by path, and its provenance (the published source, or the owner's ruling with its date) |
| Optional | Every other field, written only when it has content. An empty field is left out, not filled with "none" |

A new category derives its fields from the general form and names its source, or says none. Entries follow this repo's code style, `PascalCase.md`.

### Front matter keys

| Key | Values | On |
|---|---|---|
| `type` | `pattern`, `principle`, `convention`, `design`, `refsheet`, `theory` | every entry |
| `level` | `architectural`, `design`, `idiom` | a pattern |
| `status` | `open`: its decision is not made. Absent: settled | an entry it applies to |

```markdown
---
type: pattern
level: idiom
---

# Guarded Call

An optional feature: compile its definitions in every build, guard the one reference, and the linker drops them.

## Force
```

#### The title and the claim are not repeated as `title` and `description`.
A site builder (MkDocs, Zensical) reads both keys, but the H1 and the first paragraph already hold them, and a second copy drifts. A build step sets them from the body if the site needs them. `tags` are not used yet.

#### A key is added to the table when an entry first needs it.
A value that takes reasoning or a link is a field, not a key: front matter is not shown on a built page, and a link in it is not live. The key names stand for now (the owner, 2026-12-20) and are revisited as a site tool, MkDocs or Zensical, is taken up.

#### Entries in their category's shape were converted on 2026-12-20.
The conventions written before the single-rule shape, and the two design notes, gained front matter only; each takes the heading fields when next touched.

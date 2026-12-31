---
type: convention
---

# Comments

A comment is a Doxygen doc block on a declaration, written as one-line properties: what a caller needs to use it, and why in a sentence or two; anything longer lives in a doc the block links.

| # | Rule | Replaces | Backed by |
|---|---|---|---|
| 1 | Say it in code first: a name, a `static_assert`, an `#error` | a comment that restates a declaration, a constant, a bit layout or a range | Expression through code, `CLAUDE.md` Core Principles; a principle to write |
| 2 | A comment is a doc block on a declaration; nothing inside a function body | rationale, orientation and warnings anywhere in the file | coordination: what Doxygen reads |
| 3 | A doc block is a property list: one key per line, in a fixed order, values aligned | prose doc comments | coordination: Doxygen's commands |
| 4 | A caveat for the caller is `@note`; a why is `@remark`; each one or two sentences | paragraphs of rationale in the header | |
| 5 | Anything longer lives in a doc, keyed by concept; the block links it with `@see` | case tables, derivations and theory in headers, and one concept explained again in every function that uses it | [InformationExpert.md](../Principles/InformationExpert.md) |
| 6 | Parallel clauses are rows | a table written as a sentence | |
| 7 | The license is an SPDX tag and a copyright line that links the license | the full GPL notice in each file | the GPL's "How to Apply These Terms"; SPDX |
| 8 | Commented-out code leaves the file, for the `## Shelved` section of the note beside it | code parked as `//` lines in a live file | [LeadingDot.md](LeadingDot.md) rule 4, for a whole retired file |

---

## 1. Say It in Code First

A comment that restates a declaration, a constant, a bit layout or a range is duplicated code: two sources of truth that drift.
Before writing one, ask what in it is not already in the code; if nothing, delete it.

- **Move a fact into the code**: a name, a derived macro, a `static_assert`.
  - `static_assert(CIA402_OD_PROFILE_LAST == 0x9FFFU)` replaces "eight pages fill the device profile area".
  - A bitfield declaration replaces a bit diagram: `{Offset:12, Area:4}` already says which bits.
  - A `switch` over named enum values carries a range map better than a table in a comment.
  - A field-list block above a struct whose fields carry `/*!< Index : 0x605A */` is the copy that goes stale.
- **Express is not compute.**
  A mask literal is the declarative statement of a bit extent: `(0x07FFU)` reads at a glance, `((1U << CIA402_OD_OBJECT_BITS) - 1U)` has to be evaluated.
  Derive a constant only when it states a relationship that must hold (`PROFILE_LAST = BASE + COUNT * AXIS_OFFSET`); write the primitive fact as a literal and tie it to its relationship with `static_assert`.
- **The domain formula over the bit trick.**
  `(index.Index - CIA402_OD_PROFILE_BASE) / CIA402_OD_AXIS_OFFSET` states the addressing rule; `index.Page - CIA402_OD_PROFILE_PAGE` makes the reader know that a page is an axis step.
  GCC folds the first into the second, so check the codegen rather than hand-optimizing.
- **Odd-looking code the build enforces needs no comment.**
  `Motor.h` includes the private `_StateMachine.h` to hold `StateMachine_Active_T` by value; removing the include fails to compile.

## 2. A Comment Is a Doc Block on a Declaration

A comment sits in a `/*!` block above a declaration, or a `/*!<` after a member, where the editor's hover and Doxygen read it.
Nothing goes inside a function body: a warning there becomes the function's `@note` or `@remark`.

- **A caller's contract is on its declaration.**
  The app reads `Motor_FaultFlags_T`'s fields by bit position, so the type's `@note` says to add a flag after the last.
  C cannot `static_assert` a bit-field position, and whoever reorders the struct has the declaration open.
- **A block changes with its signature.**
  It sits in the same diff hunk; a parallel md file does not.

## 3. A Doc Block Is a Property List

### Keys, in Order

| Key | Holds | Length |
|---|---|---|
| `@file` | The file name; the file block only | 1 line |
| `@brief` | What it is; its equation, if one line holds it | 1 line |
| `@param[in]`, `@param[out]` | Name - unit, range | 1 line each |
| `@return` | Unit, range | 1 line |
| `@pre` | What the caller must hold | 1 line |
| `@note` | A caveat for the caller | 1 or 2 sentences |
| `@remark` | Why it is so | 1 or 2 sentences |
| `@see` | The doc section that explains it, or a related symbol | 1 line |

- **A key with nothing to say is left out.**
- **No `@details`.**
  An equation with cases, or a table of values, goes to the doc (rule 5).
- **A function named in a property is written `name()`,** which Doxygen links.
  A bare `name` or `[name]` stays plain text in the generated page.
- **Math is Unicode with code names,** `vZero = k·(vMax − 1) + (1 − k)·vMin`: the editor's hover does not render LaTeX.
- **Values align in one column,** as frontmatter properties do.
  The file block keeps its `/****/` rules above and below.

### A Block from `svpwm_math.h`

```c
/*!
    @brief      svpwm_clamp() with k solved per vector for the highest duty at dutyCeiling, k = (dutyCeiling − spread) / (1 − spread), held to [0, 1/2].
    @param[in]  vA, vB, vC - normalized to VBus as 1.0F, [-1/sqrt3:1/sqrt3]
    @param[in]  dutyCeiling - [0:32767]
    @return     [0:32767]
    @remark     vZero is linear in k, so clamping vZero holds k, without the division.
    @see        [svpwm_math.md § Ceiling](svpwm_math.md#ceiling)
*/
```

The equation in `@brief` is the one the body computes, so the body reads as that equation (`CLAUDE.md`, Declarative functions).

## 4. A Caveat Is `@note`, a Why Is `@remark`

Both are one or two sentences: enough to stop a wrong edit or explain an odd line.

| Key | Answers | From `svpwm_math.h` |
|---|---|---|
| `@note` | What must a caller watch for? | The fract16 return wraps at \|vPhase\| ≥ VBus … VBus fault detection should trip first. |
| `@remark` | Why is it so? | vZero is linear in k, so clamping vZero holds k, without the division. |

## 5. Anything Longer Lives in a Doc, Keyed by Concept

A concept is explained once, in its doc section, and every block that uses it links that section.
[svpwm_math.md](../../Modules/Motor/Motor/Math/svpwm_math.md) holds the zero sequence, the ceiling and the highest duty; each block in `svpwm_math.h` links the one it computes.

- **The link is a Markdown link,** `[Doc § Section](relative/path.md#anchor)`, relative to the source file, with GitHub's heading anchor.
  GitHub and the editor, through the local [comment-reference](../../.vscode/comment-reference/README.md) extension, open it at the heading.
- **A `@see` targets a concept heading,** a noun kept stable: a rename updates every block that links it.
  The statements under it can be reworded freely.
- **Doxygen reads only `.c` and `.h`.**
  Docs are Markdown, read in the editor and on GitHub, so a doc's math is LaTeX whether or not Doxygen renders it (owner, 2026-12-21).
- **A doc keyed by concept can be a note beside the source,** as [Blinky.md](../../Modules/Transducer/Blinky/Blinky.md) is for how a blink and the pattern share the timer.
- **How docs are laid out is not this rule's question.**
  Each fits its material, and the layout is unified later (owner, 2026-12-21).
  Where each kind goes: the Placement table in [Modules/Motor/Docs/README.md](../../Modules/Motor/Docs/README.md#placement).

## 6. Parallel Clauses Are Rows

Parallel clauses are a table written as a sentence.
Where clauses share a form (the cases of one parameter, a value and its complement, one quantity per phase), set them as rows, one case per row, the shared parts aligned in columns.
The symmetry then reads down a column, and a break in it stands out.
Apply it unsparingly: two parallel clauses are enough.
Prose stays for what has no parallel.

The general clamp, before:

```text
General clamp. The zero sequence vZero = k·(vMax − 1) + (1 − k)·vMin places k of the null time at O111, all phases high,
and 1 − k at O000, all phases low.
k = 0, the bottom clamp, vZero = vMin. k = 1/2, midclamp [svpwm_midclamp], to rounding. k = 1, the top clamp, vZero = vMax − 1.
```

After:

```text
General clamp. [vZero = k·(vMax − 1) + (1 − k)·vMin] The zero sequence places
    k of the null time  at O111,    all phases high
    1 − k               at O000,    all phases low

k = 0,      the bottom clamp, vZero = vMin.
k = 1/2,    midclamp [svpwm_midclamp], to rounding.
k = 1,      the top clamp, vZero = vMax − 1.
```

The complements k and 1 − k, O111 and O000, high and low each share a column.
Under rule 5 these rows now sit in svpwm_math.md, as a table.

- **In a C comment**, align with spaces, not tabs, and indent the rows under the line that introduces them.
- **In Markdown**, use a table, with equations in LaTeX.

## 7. The License Is an SPDX Tag and a Linked Copyright Line

```c
/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2025 FireSourcery. License: https://github.com/FireSourcery/FireSourcery_Library/blob/main/LICENSE */
#pragma once
```

- **The link is the pointer the GPL asks for.**
  Its "How to Apply These Terms" asks each file for at least the copyright line and a pointer to where the full notice is found ([GPLv3](https://www.gnu.org/licenses/gpl-3.0.html)).
- **The tag is for license scanners.**
  It is the standard short form ([spdx.org/licenses](https://spdx.org/licenses/), as Linux's [license-rules](https://docs.kernel.org/process/license-rules.html) and [REUSE](https://reuse.software) use it), and stays on a line of its own.
- **Plain `/* */`, not `/*!`,** so Doxygen does not print the license on every file page.
- Each file keeps its own copyright year.

## 8. Commented-Out Code Leaves the File

Code set aside, or rejected for now, moves to a `## Shelved` section, the last in the note beside its source and named for it: `Motor_Board.h`'s is in `Motor_Board.md`.
A source whose file block already links its note elsewhere uses that one, as `Motor_Electrical.h` does; a source without a note gets one.

| Each piece gives | |
|---|---|
| The code or note | In its original words, in a `c` block under its own `###` heading, even when it is one line |
| Where it sat | The declaration it was in or after |
| Why not now | The reason, in a sentence or two |

- **"Shelved", not "parked":** in the motor docs, Parked is the Park transform.
- **A sketch with no source file stays in the local backlog** that `CLAUDE.local.md` names.

A whole retired file follows [LeadingDot.md](LeadingDot.md) rule 4 instead: a dot folder beside its topic, or deleted.

---

## Instance

- [svpwm_math.h](../../Modules/Motor/Motor/Math/svpwm_math.h): the license lines, the file block, and every function and macro block, linking [svpwm_math.md](../../Modules/Motor/Motor/Math/svpwm_math.md) beside it.
- [Blinky.h](../../Modules/Transducer/Blinky/Blinky.h), with [Blinky.md](../../Modules/Transducer/Blinky/Blinky.md) beside it.
- The headers in [Components/](../../Modules/Motor/Motor/Components/), whose longer notes are in [Motor_Electrical.md](../../Modules/Motor/Docs/Design/MotorElectrical/Motor_Electrical.md).
- For rule 8, short pieces in [Motor_Board.md § Shelved](../../Modules/Motor/Motor/Components/Motor_Board.md#shelved), longer ones in [Motor_OpenLoop.md § Shelved](../../Modules/Motor/Motor/StateMachine/Motor_OpenLoop.md#shelved).

## From

The owner's ruling, 2026-12-19 to 2026-12-21, after a trial on `svpwm_math.h` and `Blinky.h` and a Doxygen 1.18.0 build of both; the options not taken are in Decision 0016.
The `## Shelved` section is the owner's, 2026-12-30.
The block's form is Doxygen's ([doxygen.nl](https://www.doxygen.nl/manual/docblocks.html)).
API in source comments with the design in separate files is Linux's split between kernel-doc and `Documentation/` ([kernel-doc](https://docs.kernel.org/doc-guide/kernel-doc.html)); Linux also allows small warnings inside a body, which this rule moves to the block.

## Check

- `grep -rnE '@details|^\s*//' --include=*.h --include=*.c Modules` finds a details section or a `//` line.
- A comment inside a function body, and a `@note` or `@remark` over two sentences, are found in review.

## Not Yet

Every file but those under Instance is in the old form: prose `/*!` blocks, comments inside bodies, and the full GPL notice.

## Open

- **Section heads.**
  A `/****/` banner, or a plain comment that describes a group of declarations, attaches to no one declaration.
  Either it becomes a Doxygen named group (`@name` with `@{ @}`), or it is dropped and the outline moves to the file split or the note beside the source.
  `svpwm_math.h` still has one of each.
- **Types and other symbols.**
  `CLAUDE.md`'s notation for C comments is `[TypeName_T]`, which the comment-reference grammar highlights and Doxygen leaves as plain text; whether a type takes a form Doxygen links is not settled.
- **The build.**
  How the Doxygen site is built and published: a brief, DoxygenBuild, in the local proposals folder.
- **The conversion.**
  A sweep of the other files, or each file as it is touched.

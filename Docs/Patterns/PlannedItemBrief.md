# PlannedItemBrief

**Level** — process: how deferred work is carried, not a shape in code.

**Force** — a block deferred for weeks loses its context: the reasons live in session logs, the owner's answers in
filled forms, the design in someone's head. Picked up later, the work starts with re-research, and the decisions that
were already made get re-asked. A plan that is prose alone also does not carry into implementation: the first coding
step re-derives the design.

**Shape and lifecycle** — the `/proposal` skill (owner's `workflow` plugin) holds both: one self-contained file per
block — **Status**, **Context**, **Design** (drawn), **Sketch**, **Done already**, **Open for you** (the owner's
boxes) — written when the block is deferred, the plan's seed at pickup, moved to the dated log when it lands.

**Here** — instances live in the checkout's `.claude/Proposals/`, local and untracked, created with its first deferred
block (in `Docs/Proposals/` from 2026-11-22 to 2026-12-03, `Docs/planned/` before); its `README.md` indexes every entry
with what each waits on. A brief others need is landed, or moved into `Docs/`. The app consumer keeps its own instances
in its `doc/proposals/`. The library keeps no dated log: a landed brief closes into a Decision in
[Decisions/](../Decisions/README.md), a new record or a dated Amendment to the record it refines (since 2026-11-24).
- Context and Design condense into the record's Context.
- The ticked boxes become the Decision, with the options not taken named as rejected.
- Sketch and Done already are dropped: the code is the record of what was built.
- An outcome that is mechanism only, with no real alternatives, goes into the module's `.exp.md` instead.
- A rule that applies across modules goes into [Conventions/](../Conventions/README.md), with a short Decision as well
  if alternatives were rejected.
- A brief abandoned instead of landed closes the same way, as a rejected record with the reason, which keeps the idea
  from being proposed again. The brief and its index row are then deleted.

**Source** — none published; grown from this project's fill-out decision forms (2026-11-20) and their drift.

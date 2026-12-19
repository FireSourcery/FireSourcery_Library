# Design

How a part of the library works and why it has that shape, the alternatives included: the documents whose topic spans modules. A module's own notes stay in the module's folder, beside its source (Placement, in [../README.md](../README.md)).

---

## Entry shape

`TopicName.md`.

1. **The sheet** — what is the case: facts, rules, options and their defaults, limits.
2. **Why** — the reasons it has that shape.
3. **Alternatives** — what each was, why it was not taken, and what would reopen it.

The alternatives section follows the RFC template's "Rationale and alternatives" (rust-lang/rfcs, `0000-template.md`); the sheet-first order is ours.

---

## Documents

| Document | About |
|---|---|
| [EnumIds.md](EnumIds.md) | A function or a struct is selected by its pointer, not by an enum id that a `switch` or a table maps back to it; an id stays only where its value is fixed from outside, and it is resolved to the pointer once, where it enters. |

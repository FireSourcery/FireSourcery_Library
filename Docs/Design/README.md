# Design

A feature of the library and the reasoning behind it: how it works, its decisions and their alternatives, analysis. A note that spans modules is here too. Lookup sheets are in `Refsheets/`, motor theory in `Modules/Motor/Docs/Theory/`, and what one source file does is described beside it (Placement, in [../README.md](../README.md)).

---

## Entry shape

`TopicName.md`, one topic per file. A feature with several notes gets a subfolder, `Feature/TopicName.md` (`Modules/Motor/Docs/Design/Sensorless/`). Files stay granular: a note that grows a second topic is split.

A note that explains a choice has three parts:

1. **The decision or the result** — stated first, with a link to the note that says how it is now.
2. **Why** — the reasons, or the derivation.
3. **Alternatives** — what each was, why it was not taken, and what would reopen it.

The alternatives section follows the RFC template's "Rationale and alternatives" (rust-lang/rfcs, `0000-template.md`).

---

## Documents

| Document | About |
|---|---|
| [EnumIds.md](EnumIds.md) | A function or a struct is selected by its pointer, not by an enum id that a `switch` or a table maps back to it; an id stays only where its value is fixed from outside, and it is resolved to the pointer once, where it enters. |

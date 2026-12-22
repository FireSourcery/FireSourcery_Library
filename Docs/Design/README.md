# Design

A feature of the library and the reasoning behind it: how it works, its decisions and their alternatives, analysis. A note that spans modules is here too. Lookup sheets are in `Refsheets/`, motor theory in `Modules/Motor/Docs/Theory/`, and what one source file does is described beside it (Placement, in [Modules/Motor/Docs/README.md](../../Modules/Motor/Docs/README.md#placement)).

---

## Entry shape

`TopicName.md`, one topic per file. A feature with several notes gets a subfolder, `Feature/TopicName.md` (`Modules/Motor/Docs/Design/Sensorless/`). Files stay granular: a note that grows a second topic is split. Filed by feature, with subfolders as needed and granular files: the owner, 2026-12-19.

```markdown
---
type: design
status: open
---

# <Topic>

The decision or the result in one sentence, with a link to the note that says how it is now.

## <Sections>
How it works, and why: the reasons, or the derivation. Each under a heading that names its topic.

## Alternatives
What each was, why it was not taken, and what would reopen it.

## Open
Optional. What is not settled, and what would settle it.

## Source
Optional. The published work it follows.
```

`status: open` stays only while the note's decision is not made. The alternatives, open and source sections follow the RFC template's "Rationale and alternatives", "Unresolved questions" and "Prior art" (rust-lang/rfcs, `0000-template.md`). The entry contract, with the front matter keys, is in [../README.md](../README.md#entry-contract).

---

## Documents

| Document | About |
|---|---|
| [ConfigStateRef.md](ConfigStateRef.md) | `Config_T` is the storage boundary, and only a hardware module has one: each persisted value has one writable copy there, in the form the control loop runs on, and a module with no hardware takes its parameters as a `Tuning_T` that a Config nests. |
| [Descriptor.md](Descriptor.md) | Every descriptor pattern splits an instance into a const portion in FLASH and a RAM portion, and each pattern is one answer to how code reaches the RAM portion from the const one. |
| [EnumIds.md](EnumIds.md) | A function or a struct is selected by its pointer, not by an enum id that a `switch` or a table maps back to it; an id stays only where its value is fixed from outside, and it is resolved to the pointer once, where it enters. |
| [SubtypeOrOptionalField.md](SubtypeOrOptionalField.md) | An option lives in the module of the hardware that achieves it: what only one kind of hardware achieves goes in that hardware's module, which wraps the hardware-agnostic base, and what every instance of a hardware achieves is a field of that hardware's module, allocated when each instance chooses it and precompiled when the build does. |

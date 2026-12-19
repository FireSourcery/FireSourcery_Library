# Scripts

Maintenance scripts for the library's documents. Python 3, standard library only; run from the repo root.

| Script | Does | Run |
|---|---|---|
| `move_docs.py` | Moves files and rewrites every link and path mention that points at them, or out of them | `python Scripts/move_docs.py <moves file> [--roots <file>] [--moved] [--apply]` |
| `check_links.py` | Lists the relative markdown links whose target is missing; exit status 1 when there is one | `python Scripts/check_links.py [--roots <file>]` |
| `doc_links.py` | Shared by both: which files are read, and the link parsing | not run |

`move_docs.py` prints what it would change and moves nothing until `--apply`. Tracked files move with `git mv`, so the renames end up staged.

For files that were already moved by hand, add `--moved`: the moves file then records where each came from, nothing is moved, and only the links that are broken are rewritten.

## Moves file

One move per line, `old -> new`, paths relative to the repo root. `#` starts a comment.

```text
# pull two notes into Docs/Design
Motor/SomeNote.md -> Docs/Design/SomeNote.md
Framework/SomeModule/Layers.md -> Docs/Design/SomeModule_Layers.md
```

## What is rewritten

| Where | What |
|---|---|
| A markdown link to a moved file | its target, recomputed from the linking file's folder |
| A moved file | every relative link in it: to source, images, other notes |
| A link's label | when it is the moved file's name or its repo path |
| Text in `.md`, `.h`, `.c`, `.py` | a mention of the moved file's repo path, with either slash |

- **A mention by bare name or by a partial path is left alone,** such as `Architecture.md` or `Math/VLimitPolicy.md` in prose. Search for the file's name after a move that renames it.
- **Links inside fenced code are left alone.**

## What is read

| Files | Treatment |
|---|---|
| The repo's files that git tracks or does not ignore | read and rewritten |
| `External/` | not read |
| A dot path, or a draft note `_*.md` | read and reported, never rewritten ([LeadingDot.md](../Docs/Conventions/LeadingDot.md)) |
| Folders outside the repo | only those a roots file names |

## Roots file

Other projects cite the library's documents: the board project that builds it, private notes. A roots file names their folders, so the same run fixes those links too. It belongs with the project that owns those folders, not in this repo. Paths are relative to the roots file.

```text
scan  ../Docs            # link targets and path mentions are rewritten
links Decisions          # link targets only: a dated record keeps its text
skip  tasks/Frozen.md    # never read
```

The deepest root decides a file's treatment, and `skip` wins.

## Related tools

- VS Code rewrites markdown links when a file is moved in its explorer: the setting `markdown.updateLinksOnFileMove.enabled`. It covers links between markdown files in the open workspace, not path mentions in comments or scripts.
- [lychee](https://github.com/lycheeverse/lychee) with `--offline` checks local links as `check_links.py` does, and remote ones without it.

# comment-reference

A local VS Code extension for C and C++ comments. It marks bracketed references such as `[Motor_FOC_ProcAngleControl]` so a theme can color them. It also makes a Markdown link such as `[Zero-sequence placement](../../Docs/Design/ModulationLimit.md#zero-sequence-placement)`, or a bare path after `@see`, clickable: Ctrl+click opens the file at that heading.

| | |
|---|---|
| Grammar | [comment-reference.injection.json](syntaxes/comment-reference.injection.json): its `patterns` include, in order, `#markdown-link`, `#see-link`, then `#reference`, any `[...]` in a comment. Each rule is written once, in `repository` |
| Alternative reference rule | `#reference-identifiers`: identifiers only, with an uppercase letter or `_`, and `.` or `->` member chains: `[Motor_FOC]`, `[pMotor->Foc]`, `[Phase.Duty]`; not `[0]`, `[n]`, `[see below]`. To switch, change the third include to `#reference-identifiers` and reload |
| Links | [extension.js](extension.js) registers the link provider; [links.js](links.js) finds the links, with no VS Code dependency |
| Install | Command Palette → **Developer: Install Extension from Location…** → pick this folder |
| Applies to | The active profile. The profile points at this folder; nothing is copied |
| After an edit | **Developer: Reload Window** |
| Scopes | A reference: `entity.name.reference.comment` for the text, `punctuation.definition.reference.begin.comment` and `.end.comment` for the brackets. A link: `string.other.link.title.comment` for the text, `markup.underline.link.comment` for the path |
| Colors | None of its own: add theme rules on those scopes in `editor.tokenColorCustomizations` |

It is not on the Marketplace, so `extensions.json` cannot recommend it and a profile export cannot carry it.

## Links

| Written in a comment | Opens |
|---|---|
| `[text](File.md)`, `[text](../Docs/File.md)` | The file, relative to the source file's folder |
| `[text](/Docs/File.md)` | The file, from the repo root, as GitHub reads a leading `/` |
| `[text](Docs/File.md)` | The file from the source file's folder if it is there, else from the repo root |
| `[text](File.md#heading-anchor)` | The file at that heading. The anchor is GitHub's: lower case, punctuation dropped, spaces as hyphens |
| `[text](File.md#L60)` | The file at line 60 |
| `@see File.md`, `@see ../Docs/File.md#heading-anchor`, also `\see` | The same, for a bare path after Doxygen's see command. Only the path is the link and is underlined; `@see` keeps its own color |
| `[text](https://...)`, `@see https://...` | Not handled here: VS Code links URLs itself |

- **The target must end in a file extension,** such as `.md` or `.h`. This keeps a commented-out call such as `table[i](arg)` from becoming a link, and leaves a symbol such as `@see svpwm_clamp` alone.
- **Only comments are scanned.** String and character literals are skipped, and so is code such as `p_this->Table[id](p_context)`.
- **The repo root is the nearest folder above the source file that holds `.git`,** a folder, or the file a worktree or submodule has. Without one it is the workspace folder.
- **The path and heading are looked up when the link is followed,** so files are read only when a link is clicked. If no file is found, the first place looked is opened; if no heading matches, the file opens at the top.
- **The grammar and [links.js](links.js) each hold both link patterns.** A TextMate grammar cannot share a JavaScript regular expression, so change them together.

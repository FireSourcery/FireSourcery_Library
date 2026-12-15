# comment-reference

A VS Code grammar injection that marks bracketed references such as `[Motor_FOC_ProcAngleControl]` inside C and C++ comments, so a theme can color them. No code: [package.json](package.json) and a grammar in [syntaxes/](syntaxes/).

| | |
|---|---|
| Grammar in use | [comment-reference.injection.json](syntaxes/comment-reference.injection.json): any `[...]` in a comment |
| Alternative | [comment-reference.injection.identifiers.json](syntaxes/comment-reference.injection.identifiers.json): identifiers only, with an uppercase letter or `_`, and `.` or `->` member chains: `[Motor_FOC]`, `[pMotor->Foc]`, `[Phase.Duty]`; not `[0]`, `[n]`, `[see below]`. To switch, point `contributes.grammars[0].path` in `package.json` at it and reload |
| Install | Command Palette → **Developer: Install Extension from Location…** → pick this folder |
| Applies to | The active profile. The profile points at this folder; nothing is copied |
| After an edit | **Developer: Reload Window** |
| Scopes | `entity.name.reference.comment` for the text, `punctuation.definition.reference.begin.comment` and `.end.comment` for the brackets |
| Colors | None of its own: add theme rules on those scopes in `editor.tokenColorCustomizations` |

It is not on the Marketplace, so `extensions.json` cannot recommend it and a profile export cannot carry it.

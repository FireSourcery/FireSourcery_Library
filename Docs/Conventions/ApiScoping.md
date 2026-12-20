---
type: convention
---

# API Scoping

The rules that apply [InterfaceSegregation.md](../Principles/InterfaceSegregation.md). `CLAUDE.md`
holds the same rules under "API Scoping".

- **A parameter is the narrowest struct that contains every field the function reads or writes.**
  Taking a Config_T states "reads only config".
- **Name by scope where several scopes share a module's namespace:** `Module_Scope_Verb()`, where
  Scope names the struct, e.g. [Motor_Config_IsValid]. The primary structs, the module's
  `_State_T` and `_Config_T`, are exempt.
- **A public function's scope prefix follows the widest struct its effects reach**, not the struct
  it takes. A mutator whose change propagates scopes up even when its parameter is narrow:
  `Motor_SetPolePairs(Motor_State_T *)`, not `Motor_Config_SetPolePairs`, since pole pairs
  invalidate `AngleCounter.Ref`, cached speed derivations and limits. The verb signals the cost:
  `Set` is runtime-safe; `Reconfigure`, `Apply`, `Reset*FromDefaults` are init or stop only.
  Precedent: Linux `inode_set_bytes` (inode only) vs `truncate_setsize` (propagates to the page
  cache), the same parameter type under different names.
- **A leading underscore marks a function outside the public API: protected or internal.** It is not
  used for a narrower-scope public API.
  - **Protected:** the counterpart of a public function, under the same name with a leading `_`,
    taking the parts the public one unpacks from its descriptor: `_TimerT_Poll(p_base, p_state)`
    beside `TimerT_Poll(p_timer)`. A composite that holds both parts calls it
    ([DescriptorComposition.md](../Patterns/DescriptorComposition.md)); the owner, 2026-12-20.
  - **Internal:** a helper with no public counterpart, e.g. [_FOC_ProcVCircle]. Only its own module
    calls it.
  - A composite reaches protected functions through the part's public header, never by including a
    `_` file ([Naming.md](Naming.md)).
- **Promote to a wider scope only on demand:** add a thin forwarder taking the wider handle only when
  a real caller holds it often enough that the extra typing matters.

Related: [ParameterizedFunction.md](../Patterns/ParameterizedFunction.md), the same rules for a
parameter that merges variants: on the API every caller passes a real argument; behind the API an
internal may take optional slots no caller sees.

# StateMachine

Hierarchical state machine: const `State_T` nodes in ROM, one leaf pointer in RAM per instance.

- [Architecture.md](Architecture.md): the model, the tree, entry and exit, threads and the lock, path ids, adding a state.
- [CallPaths.md](CallPaths.md): the Input path and the periodic output (`LOOP`) path, the proc segments, and the flat, leaf-first and root-first modes.
- Public API: [StateMachine.h](StateMachine.h), the handle and the flat inputs; [StateMachine_Tree.h](StateMachine_Tree.h), the hierarchical inputs, the one in use, which includes it. Node definition [State.h](State.h), [State_PathId.h](State_PathId.h).
- Engine: [_StateMachine_Tree.c](_StateMachine_Tree.c), hierarchical, the one in use; [_StateMachine.c](_StateMachine.c), flat, `Reset` only today; [_StateMachine_Lock.h](_StateMachine_Lock.h); [_State_Node.c](_State_Node.c).
- Proc compositions, available, not used: [StateMachine_Thread.h](StateMachine_Thread.h), flat; [StateMachine_Tree_Thread.h](StateMachine_Tree_Thread.h), hierarchical. [Extension/](Extension/), templates behind their own enables.
- Open thread decisions: Decision 0010 (shared word writes), Decision 0011 (lock nesting).

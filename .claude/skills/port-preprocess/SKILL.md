---
name: port-preprocess
description: First stage of porting a C or C++ codebase to a language without a preprocessor (C#). Inventories every macro the source depends on, records one strategy per macro, and produces a stripped copy of the source that later stages translate from. Use before building the dependency graph, and again whenever the source is updated or a macro decision changes.
---

# port-preprocess

The preprocessor decides which code exists, so it is settled before anything else. Every macro
gets exactly one strategy, recorded in a file. Translators never decide what a macro means; they
look it up. An unclassified macro stops the run.

## Files

All paths are relative to the port config, `port/port.json` by default.

| File | Role | Written by |
|---|---|---|
| `port/port.json` | Source root, directories, extensions, excluded globs, output paths | hand |
| `port/macros.json` | The classification: one strategy per macro | hand, reviewed by the user |
| `port/generated/macro-inventory.json` | Every macro with usage counts and its strategy | `inventory` |
| `port/generated/stripped/` | Source with pinned macros resolved; the input to every later stage | `strip` |

`port/generated/` is reproducible and should not be edited.

## Strategies

| Strategy | Meaning | Required fields |
|---|---|---|
| `pin` | Fixed for the port. Dead branches are removed from the stripped source. | `define`: `true`, `false`, or a value string |
| `carry` | Survives as a target-language `#if` symbol; both configurations stay buildable. | `symbol` |
| `dispatch` | A compile-time choice becomes a runtime check (CPU feature detection). All branches are translated. | `target`: the runtime expression |
| `rewrite` | One fixed textual rule, applied at every use. | `rule` |
| `design` | No mechanical equivalent. The target construct is designed by hand once; uses are then translated against that design. | `note` |

Choosing between them:

- Prefer `pin` for anything describing the build machine (platform, compiler, CPU architecture),
  for debug-only instrumentation nobody will use in the port, and for backends that are out of scope.
- Use `carry` only when both configurations are wanted in the port. Each carried symbol doubles a
  slice of the test matrix.
- Use `dispatch` when the branches are alternative implementations of the same behaviour, the
  target runtime can pick one at run time, and one build must run on every CPU. Do not use it for
  SIMD selection when the target is compiled per architecture (Native AOT is): a run-time check
  keeps every branch in the IL, and the ahead-of-time inliner costs a method by its whole IL, so
  small math helpers with three branches stay calls inside large callers. `carry` the source's
  SIMD macros instead, defined from the target architecture, and make the library build for the
  application's target (not RID agnostic). A JIT build with no target falls back to the build
  machine.
- Use `rewrite` for function-like and object-like macros whose expansion has a direct equivalent.
  File-local helper macros are `rewrite` with a rule of "expand inline" or "local function".
- Use `design` for macros that generate declarations, paste tokens, or build reflection tables.
  If a `design` macro has no sensible hand-designed target, the fallback is to expand it with the
  real preprocessor and translate the expansion.

`macros.json` has two sections. `macros` maps exact names to a rule. `patterns` is an ordered list
of `{"match": <regex>, ...rule}` tried when there is no exact entry; the first match wins.

## Procedure

Run from the port repository root.

1. Inventory:
   `python3 .claude/skills/port-preprocess/scripts/preprocess.py inventory --unclassified`
2. Classify everything it lists. Read the definition (the inventory gives `defined_at`) and at
   least one use before choosing. Macros marked `ext` are defined outside the source, by the build
   system or the compiler; find the build option that sets them and its default.
3. Present the classification to the user grouped by strategy, calling out every `carry` and
   `dispatch` entry and every `pin` that departs from the source project's default build. These are
   product decisions, not mechanical ones. Do not continue until they agree.
4. `python3 .claude/skills/port-preprocess/scripts/preprocess.py check` must pass.
5. `python3 .claude/skills/port-preprocess/scripts/preprocess.py strip` must exit zero. It fails if
   a pinned symbol survives inside a condition it could not fold; resolve those by hand or extend
   `simplify_condition` in the script.
6. Spot-check the stripped tree: the only names left in `#if` lines should be `carry` and
   `dispatch` macros.

## What later stages rely on

- The dependency graph is built from the stripped tree, so includes inside removed branches do not
  create edges and units that become empty disappear.
- Translator prompts are given stripped files only, plus the `carry`, `dispatch` and `rewrite`
  rules from `macros.json`. They never see a pinned branch.
- Units that exist mainly to define macros (a project's core configuration header) are not
  translated mechanically; mark them for hand design at the graph stage.

## When the source is updated

Re-run `check`. New macros appear as unclassified; classify them, then re-run `strip`.

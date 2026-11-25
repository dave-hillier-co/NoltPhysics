---
name: port-graph
description: Second stage of porting a C or C++ codebase. Builds the leveled dependency graph of the stripped source, assigns every unit a disposition (translate, hand, map, exclude), maps tests to the level at which they become runnable, and routes units to a model tier. Use after port-preprocess and port-types, and again whenever dispositions or macro decisions change.
---

# port-graph

Translation proceeds bottom-up: a level is translated, built and tested before the next one starts.
This stage produces the plan every later stage reads. It is a script, not a model, so the plan is
reproducible; the judgment is in the dispositions file.

## Concepts

- **Unit**: the source files sharing a path stem (`Vec3.h`, `Vec3.inl`, `Vec3.cpp`). One unit
  becomes one target file at the mirrored path.
- **Dependency**: unit A includes a file of unit B, or A forward-declares and uses a type that only
  B defines. The second kind matters because the target language needs the type to exist even
  where C++ did not need its definition.
- **Cluster**: units that depend on each other in a cycle. A cluster is translated and gated as
  one batch; cycles are harmless once the target compiles as a single assembly.
- **Level**: 0 for units with no dependencies, otherwise one more than the highest level depended
  on. Every unit of a cluster has the same level.
- **Gate level** (tests and test support): the highest library level the test reaches. The test
  becomes runnable when that level is green.

## Files

| File | Role | Written by |
|---|---|---|
| `port/port.json`, `graph` section | Test directories, include roots, target path mapping, tier thresholds | hand |
| `port/dispositions.json` | Disposition of every unit that is not a plain translation | hand, reviewed by the user |
| `port/generated/graph.json` | Units, dependencies, clusters, levels, tests, tiers, problems | `build` |

Whole subtrees that are out of scope belong in `source.exclude` of `port.json`, so they are never
stripped, inventoried or graphed. `dispositions.json` is for individual units.

## Dispositions

| Disposition | Meaning | Produces a target file |
|---|---|---|
| `translate` | Mechanical translation by a subagent. The default. | yes |
| `hand` | Written by the coordinator or the user against a recorded design, keeping the source API so call sites stay mechanical and the unit's tests still apply. Stays in the graph at its level. | yes |
| `map` | Replaced by a target-platform type. Never written in `dispositions.json`: a unit is mapped because `port/types.json` names it as a `source`. Edges to it are satisfied. | no |
| `exclude` | Out of scope. Anything still depending on it is reported as a problem. | no |

Choosing between them:

- A source type with a corresponding platform type is mapped, through the type map, not
  hand-written. `hand` is for what has no platform equivalent.
- Use `hand` for units that are mostly macros or typedefs, that manage raw memory, or whose
  behaviour the platform type cannot reproduce (fixed-capacity inline arrays, lock-free arenas).
- Keep `translate` for the source's own algorithms even where the platform has one (sorts, heaps):
  a platform sort orders equal elements differently, which changes results.
- A `hand` unit's real dependencies are those of the design, not of the source. List source
  includes it will not need under `drop_deps`.
- Units with nothing left after stripping are excluded automatically.

`dispositions.json` has `units` (exact unit id to rule) and `patterns` (ordered regex rules).
Each rule has `disposition`, a `note` saying why, and optionally `drop_deps`.

## Flags and tiers

`build` flags each unit: `large` (over `large_unit_lines`), `dispatch` (contains runtime-dispatch
conditionals), `design-macros` (uses macros classified `design`), `empty`.

A `translate` unit is tier `capable` if it carries any flag listed in `capable_flags`, otherwise
`cheap`. The tier selects the translator model in the translation stage.

A library unit's `tests` are the tests that include it directly or are named after it. An empty
list means no test targets the unit, not that nothing exercises it; those units get a fidelity
review in place of a test gate.

## Procedure

Run from the port repository root, after `port-preprocess` has produced the stripped tree and
`port-types` passes its check.

1. `python3 .claude/skills/port-graph/scripts/graph.py build`
2. Draft dispositions. Read the level table bottom-up and look at:
   - level 0 and 1 units: most library plumbing lives here and most `hand` units are found here;
   - units flagged `design-macros` or `empty`;
   - test-support units, especially the test entry point, which is always `hand`;
   - the largest clusters, to confirm they are real cycles and not an artefact of one include.
3. Resolve every reported problem. There are two kinds:
   - a unit depends on something excluded: exclude the dependent, or add the dependency to its
     `drop_deps` if the design does not need it;
   - a test targets a mapped or excluded unit: give the test a disposition. Tests of a replaced
     container test the source's implementation and are normally excluded.
4. Check the plan is workable: tests should start becoming runnable within the first few levels.
   If they all gate at one late level, a test-support unit is dragging in a high-level dependency;
   make it `hand` and drop that dependency.
5. Present the plan to the user: the level table, every `hand`, mapped and `exclude` unit with its
   note, and the clusters. Dispositions are scope and design decisions. Do not continue until they
   agree.
6. `build` must exit zero.

Inspect with `graph.py level <n>` and `graph.py unit <id>`.

## What later stages rely on

- Translation works one level at a time, lowest first, and never starts a level until the one
  below is green.
- `hand` units of a level must exist before that level's translated units are gated.
- Each unit's `target` is the only file its translator may write.
- Progress is tracked separately from the graph, so rebuilding the graph never loses state.

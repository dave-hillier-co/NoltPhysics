---
name: port-run
description: Driver for porting a whole C or C++ codebase. Runs the stage skills (port-preprocess, port-types, port-graph, port-translate, port-gate) as four concurrent tracks - translation of every level into a staging directory, hand-written units, early fidelity review, and a level-by-level gate that promotes from staging - so that only the gate is serial. Use to start, resume or check the progress of the port as a whole.
---

# port-run

The goal is the whole port: every level green, every translated test passing, every difference
from the source written down. The stage skills each do one step. This skill says what runs when,
and what may run at the same time.

## Why most of it can run in parallel

A translator needs only its own source files and its brief. It never reads another translated
file, so the order of translation does not matter and every level can be translated before any
level compiles. The same holds for a fidelity review, which compares one translated file with its
source. Only two things are ordered:

- the decisions (macros, type map, kinds, contracts, conventions) come before translation,
  because they are the brief;
- the gate goes level by level, because a level only compiles on top of the levels below it.

So translators write into a staging directory, not the build tree, and the gate promotes one
level at a time. Staging is also the record of the untouched translation: the difference between
a staged file and its promoted file is exactly what the gate changed.

## Tracks

| Track | What | Parallelism | Ordered by |
|---|---|---|---|
| Decide | preprocess, types, graph, kinds, contracts, conventions | research subagents per open question | must finish first |
| Translate | every `translate` unit into staging | one subagent per unit, all levels at once | nothing |
| Hand | every `hand` unit and type-map helper, into the build tree | one capable subagent per unit or per group | its design note |
| Review | parity and fidelity review of staged files | one subagent per untested unit, all levels | the unit being staged |
| Gate | promote, build loop, test loop, log, green | fixers in parallel per unit; levels in order | the level below being green |

The coordinator's own time goes to the gate and to the conventions. Everything else is dispatch.

## Procedure

`B` is `python3 .claude/skills/port-translate/scripts/brief.py` and `G` is
`python3 .claude/skills/port-gate/scripts/gate.py`. Run from the port repository root.

### 1. Decide

Run port-preprocess, port-types and port-graph to completion, then `B kinds`. The exit condition
is: every macro classified, the type check clean, no pending contract on a unit about to be
translated, no graph problems, and the conventions written. Open questions that need the source
read (a contract's signatures, whether a type can stay a struct) go to research subagents in
parallel; the coordinator decides from their reports and the user confirms what is a judgment.

Run the small trial from port-translate (three or four units into a scratch directory) until it
comes back clean.

### 2. First wave and first gate

1. `B wave 0 2` and dispatch every row. Start the hand-written units of all levels at the same
   time; they do not depend on the wave.
2. `B status`, then gate level 0 with port-gate, starting from `G promote 0`.
3. The first build loop is where most convention gaps appear, because it is the first time the
   translations meet each other. Fix the conventions as they are found (port-gate, step 5).

The first wave is kept to a few levels only because a rule that is wrong everywhere is cheaper to
find on eighty files than on three hundred.

### 3. Flood

Flood when the level that holds the types most other units call has built: in a physics or
graphics codebase that is the level with the vector and matrix types, which may not be level 0.
Until then every gate round changes rules that nearly every unit's brief contains, and a flood
would be translated twice. Then: `B wave` for everything, dispatch all rows. From here
translation is always ahead of the gate.

Dispatch through a workflow when the user has asked for one. Three are kept in
`.claude/workflows/`: `port-wave.js` (one translator per manifest row, one retry on the capable
tier), `port-gate-build.js` (the build loop of one level; it stops when the error count has not
fallen for two rounds) and `port-dispatch.js` (one agent per brief, for reviews and test fixers). Otherwise dispatch with parallel subagent calls in
batches. Either way the prompt is never varied per unit.

After each wave: `B status` (it stamps each staged file with the brief it was written under),
re-dispatch missing units once on the capable tier, and read the marker summary.

### 4. Review ahead of the gate

For any level that is fully staged: `G parity --staged <n>` and `G review --staged <n>`, and
dispatch the review briefs. Findings wait in the log. When that level reaches the gate, the build
loop hands each unit its findings in the same brief as its compiler errors, so a unit is fixed
once, not twice.

### 5. Gate, level by level

For each level in order, follow port-gate from `G promote <n>` to `G green <n>`. Commit when a
level is green if the user has asked for commits.

### 6. Keep staging true

Whenever the conventions, macro rules, type map, kinds or contracts change:

1. `B stale`. A unit whose own brief sections changed is listed outright. When only the
   conventions changed, the changed sections are named; pass `--affects <regex>` with a pattern
   for the source construct the new rule covers.
2. `B stale [--affects ...] --drop` deletes the stale staged files, then `B wave --missing` and
   dispatch. Reviews of a re-translated unit are repeated.
3. Stale units that are already promoted are the gate's: if the rule fixes wrong behaviour,
   dispatch a fix with the rule quoted; otherwise leave them.

A rule that arrives after a unit is promoted costs a fixer; a rule that arrives before costs a
cheap re-translation. That is the reason to feed the conventions at every level and not at the
end.

### 7. Performance

Once the port is green, follow port-perf. Its rules fold back into the type map defaults and the
conventions, so a regeneration produces the faster form without the optimisation being redone.
Retire the staging directory, or regenerate it under the current rules, before any later
promotion: staged files written under old rules bring removed code back.

## What the first levels teach

Expect the first wave to be translated more than once. The first marker summary and the first
build loop each surface a batch of missing rules, and re-translating a hundred small units is
cheaper than fixing them one by one. Read both before deciding anything else:

- Markers that repeat are missing rules. Add the rule and drop the stale files.
- A build loop that stalls is never a fixer problem. The causes seen so far: a dependency the
  graph missed (the source reached a type through a precompiled header), a generated file that
  was out of date, and a member missing from a hand-written unit.
- `convention-gap` entries in the log are proposals. Fold the general ones into the conventions
  and the type map before the next wave.
- When a rule change only rewords a brief, keep the staged files with `B stale --accept`.

## Reporting

`B status` gives staged, promoted and missing per level; `port/status.json` gives the green
levels; `G log <n>` gives what the gate changed. Report progress from those three, not from
memory.

## Rules for the coordinator

- Never let a translator or reviewer write into the build tree, and never let a fixer write into
  staging.
- Never gate two levels at once in one build tree. Parallelism in the gate is across units.
- Do not hold the translation wave back for a decision that affects a handful of units. Translate,
  let those units carry a marker, and re-translate them when the decision is made.
- Stop the flood, not the gate, when a convention change touches most units: fix the rule, drop
  the stale files, and dispatch again.

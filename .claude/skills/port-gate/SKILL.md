---
name: port-gate
description: Gate stage of porting a C or C++ codebase. Takes one translated level to green - it builds, buckets compiler errors by unit and dispatches fixers, runs the tests and dispatches diagnosers, reviews units no test covers, and records every change in a categorised log that feeds back into the conventions. Use after port-translate has written a level, before the next level is translated.
---

# port-gate

Translators work blind to each other, so a freshly translated level does not compile. The gate is
where it is made to compile and pass its tests, and where every correction is written down. The
corrections matter as much as the green build: a correction that recurs is a missing convention,
and fixing the convention is what keeps later levels mechanical.

The coordinator runs the script, dispatches the subagents it lists, and makes the judgment calls.
It does not fix translated files itself, with one exception: hand-written units are its own.

## Files

| File | Role | Written by |
|---|---|---|
| `port/port.json`, `gate` section | Build and test commands, diagnostic pattern, model roles, thresholds | hand |
| `port/generated/gate/L<n>/` | Build and test rounds, fix briefs, review briefs | script |
| `port/log/L<n>/<unit>.jsonl` | The change log: one JSON line per change or open problem | fixers |
| `port/log/L<n>/<unit>.review.jsonl` | Review findings; an empty file means the unit passed | reviewers |
| `port/status.json` | Which levels are green; accepted items and deferred markers | `green`, coordinator |

`port/log/` and `port/status.json` are records and are kept. `port/generated/gate/` is working
state.

## Log categories

| Category | Meaning | What the coordinator does with it |
|---|---|---|
| `call-site` | Added `out`, `ref` or `in` at a call | Expected. Watch the volume. |
| `cast` | Added an explicit numeric cast | Expected. |
| `convention-violation` | A rule existed and the translator did not follow it | If frequent for one rule, the rule is unclear: reword it. |
| `convention-gap` | No rule covered it; the entry proposes one | Decide: add the rule, or note why not. |
| `type-map` | A mapped type's member or behaviour was wrong or missing | Correct the type map. |
| `marker` | A `PORT-TODO` resolved as a one-off | None. |
| `library-bug` | The translation differed from the C++ | If a pattern, find the rule that would prevent it. |
| `test-translation` | The test translation differed from the C++ test | As above. |
| `deviation` | The C# must differ in structure from the C++ | Review each one. These are the port's known differences. |
| `needs` | The fix belongs in another file | Route it: see below. |
| `blocked` | The fixer could not resolve it | Take it over, or escalate to the user. |
| `finding` | A reviewer found a difference from the source | Confirm, then dispatch a fix. |

## Procedure

Run from the port repository root. `G` is
`python3 .claude/skills/port-gate/scripts/gate.py`.

### 1. Promote and preflight

`G promote <n>` copies the level's staged translations into the build tree. It leaves files that
are already there alone, so repeating it never undoes a fix. From here on the staged copy is the
record of the untouched translation and nobody edits it.

`G preflight <n>`. Every target of levels up to `n` must exist, including this level's
hand-written units and the helpers the type map names. Write the hand-written units now if they
are missing; they follow the same conventions and keep the source's names.

### 2. Build loop

1. `G build <n>`. It builds, groups errors by unit, and writes one fix brief per unit that has
   errors or unresolved markers. It prints a table: kind, model, unit, counts, brief path.
2. Dispatch every listed brief in parallel, one subagent each, with the listed model and exactly:

   > Read the brief at `<brief path>` completely and carry it out exactly.

   Each fixer edits only its own unit's file, so they cannot collide.
3. Rows marked `coordinator` are yours: errors in hand-written units, and errors in a lower level.
   A lower level was green, so an error there means something edited it; find out what.
4. `needs` entries route themselves: the next `G build <n>` puts each request into the named
   unit's brief, and that unit is dispatched even if it has no errors of its own. Two cases come
   to you instead, as `coordinator` rows: a request against a hand-written unit, and a request
   against a lower level. For a lower level, stop and decide. A green unit that does not follow
   the conventions is fixed at its source, and the levels above it are rebuilt. Requests the
   script cannot match to a unit are printed as unrouted; read them.
5. Repeat from 1 until the build is clean.

The script moves a unit to the capable model when its error count stops falling, or after
`cheap_rounds` rounds. If a unit is still failing two rounds after that, read it yourself: it
usually needs a convention, a type map entry, or a `hand` disposition, not another attempt.

Errors of one code spread across most units of the level are a convention problem, not forty
separate problems. Stop the loop, fix the convention or the hand-written unit responsible,
re-translate if the convention changed, and start the build loop again.

### 3. Test loop

1. `G test <n>`. It runs every translated test, groups failures, and writes one brief per group.
   Tests that could require editing the same library file share a brief.
2. Dispatch the listed briefs in parallel with the listed model and the same one-sentence prompt.
3. Rebuild with `G build <n>` (fixes can break the build), then repeat until tests are clean.

A test fixer may never change what a test checks. If a log entry or a diff shows an expected
value, tolerance or check changed, revert that file and re-dispatch.

A failure that no fixer can explain after two rounds goes to the user with what was ruled out.
Do not accept a tolerance change or a skipped test to get a level green.

### 4. Fidelity

These commands take `--staged`, which reads the staging directory, so this step can be run on a
level as soon as it is translated and long before it is gated. Findings made early are delivered
by the build loop: each unit's fix brief lists its findings next to its compiler errors, and a
fixer closes a finding by logging the fix, or a refusal, with the finding's line number.

1. `G parity <n>`. Because names are kept verbatim, a source identifier that is absent from the
   translated file usually means dropped code. Look at every flagged unit.
2. `G defaults <n>` lists fields declared without an initialiser whose type is a struct with a
   non-trivial parameterless constructor. In the source such a member starts in that constructor's
   state (an invalid ID, an empty box); in the translation it starts zeroed, and nothing fails until
   code reads it before assigning it. Each line names the fix. A type whose constructor only sets
   zeros is listed in the gate config under `zeroing_defaults` so the report stays empty when the
   level is correct. On the first port this check found 71 such fields after the levels were green.
3. `G review <n>` writes a review brief for each unit of the level that no test targets. Dispatch
   them in parallel with the listed model and the same one-sentence prompt. Reviewers only report.
4. Run `G build <n>` again: units with unanswered findings get a fix brief. A finding the fixer
   refused comes to you as `blocked`; check it against the two files, and if the reviewer was
   wrong record it as accepted in `port/status.json` under `accepted`.

### 5. Feed the conventions

Read `G log <n>` in full before declaring the level green.

- Every `convention-gap`: add the rule to the conventions, the macro rules or the type map, or
  record why it stays a one-off.
- Every `type-map` entry: correct the type map and re-run the type check.
- Any category whose count is far above the others: ask what single rule would have removed it.
- Tell the user what changed in the conventions and why. They own the conventions.

Rules added now apply to the next level. Units already green are not re-translated for a new
rule unless the rule fixes wrong behaviour.

### 6. Green

The log is append-only, so `needs`, `blocked` and finding entries remain in it after they are
solved. When you have read `G log <n>` and confirmed each is solved or is a known difference,
`G accept <n>` records them as settled.

`G green <n>` rebuilds, reruns the tests, and checks that no markers, `needs`, `blocked` or
unaccepted findings remain and that every untested unit was reviewed. Only this command marks a
level green; it refuses if the level below is not.

A marker may be deferred only with the user's agreement, by listing its unit in
`port/status.json` under `deferred_markers` for that level.

If the port is a git repository, commit when the level is green, with the level number in the
message.

## Rules for the coordinator

- The subagent prompt is always the one sentence. Anything a fixer needs is in its brief; anything
  every fixer needs belongs in the prompts or the conventions.
- Never mark a level green by hand, and never start translating the next level before this one is
  green.
- Do not fix a translated file yourself to save a round. An undocumented fix is a lost lesson.
- When the same fixer and model fails twice on the same unit, change something: the model, the
  brief, the convention or the disposition.
- For trial runs, `--target-root <dir>` gates a scratch copy and `--partial` builds even though
  targets are missing.

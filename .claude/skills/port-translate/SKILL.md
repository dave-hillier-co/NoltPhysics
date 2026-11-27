---
name: port-translate
description: Translation stage of porting a C or C++ codebase. Holds the translator prompts and assembles, for each unit, a complete brief from the project conventions, the macro rules, the type map and a generated struct-or-class table, then dispatches one subagent per unit on the model tier the graph chose. Use after port-preprocess, port-types and port-graph, one level at a time, lowest level first.
---

# port-translate

Each unit is translated by a subagent that sees only its own source files and a brief. That works
only if every translator follows the same rules, so the rules are assembled by a script, not
retyped by the coordinator. The coordinator dispatches and inspects; it does not translate.

## Files

| File | Role | Written by |
|---|---|---|
| `port/conventions.md` | Language-level translation rules for this project | hand, reviewed by the user |
| `port/kinds.json` | Overrides to the struct-or-class decision | hand |
| `port/generated/kinds.json` | Struct, class or enum for every type in the source | `kinds` |
| `port/generated/briefs/<unit>.md` | The complete brief for one unit | `brief`, `level`, `wave` |
| `port/generated/briefs/wave.json` | The dispatch manifest of the last wave: unit, level, model, brief | `wave` |
| `port/staging/` | The translators' output, mirroring the target tree. Kept: it is the untouched translation | translators |
| `port/staging/.stamps.json` | Which brief each staged file was translated under | `status` |
| `prompts/translate-unit.md`, `prompts/translate-test.md` | The translator prompts, project-independent | this skill |

## What a brief contains

In this order: the prompt; the source files to read; the one target file to write; cycle mates if
the unit is in a cluster; the rule for every macro and conditional symbol that occurs in the unit;
the kind of every type the unit names; the template contracts it defines or calls; the type map
entries and standard-library names the unit uses; then the full conventions. Only what the unit actually uses is included, which keeps a brief
near 300 lines and within reach of the cheap tier.

The subagent's instruction is always the same single sentence pointing at the brief. Never add
unit-specific advice to that sentence. If a translator needs to know something, it belongs in the
conventions, the macro rules or the type map, where every translator will get it.

## Staging

Translators write into `port/staging/`, never into the build tree. A translator reads no other
translated file, so any level can be translated at any time; the gate promotes one level at a
time. `wave` writes the briefs for a range of levels, or all of them, in one table. `status`
records the brief each staged file was written under, and `stale` lists the staged files whose
brief has changed since, which is how a change to the conventions reaches units that were
translated early. The port-run skill says when to run each.

## Struct or class

`kinds` decides from the source: a type with a base class or virtual members is a class;
everything else is a struct, which preserves the source's value semantics. Types whose names
collide (a nested helper named like a top-level type) are reported per definition.

A base that only forbids copying (`NonCopyable`) is not a reason on its own. Such a type stays a
class by default, because C# cannot forbid copying a struct and a copy of a type that owns storage
would share it. `kinds` lists the ones the source only ever holds by value (never through a
pointer, a reference, `new` or a reference-counting holder). Decide each one: plain data whose
copy is correct (a GJK solver state, a small result) is a struct; a scope guard is a `ref struct`
by the conventions; an owner of storage stays a class. Missing a plain-data one costs a heap
allocation wherever the source has a stack object, which in a hot loop is the largest
allocation in the program.

Review the table before the first translation and record exceptions in `port/kinds.json`
(`{"overrides": {"Name": "class"}}`). Changing a kind after units that use the type have been
translated means re-translating those units.

## Conventions for a new project

`port/conventions.md` is written once per project. It must settle, in this order of importance:

1. what is never changed (names, order, arithmetic);
2. file and namespace layout, such that no translator needs to know where a dependency lives;
3. where free functions and globals go, such that call sites stay unqualified;
4. how parameter passing modes are derived from the declaration alone;
5. storage layout of any type whose representation is conditional in the source;
6. how surviving conditional compilation is expressed;
7. the test framework mapping;
8. the marker format for uncovered cases.

A convention is good when a translator can apply it without seeing any other unit.

## Procedure

Run from the port repository root. Work one level at a time.

1. Once per project, and again when the source or the dispositions change:
   `python3 .claude/skills/port-translate/scripts/brief.py kinds`
2. Before the first level, run a trial: write briefs for three or four small units into a scratch
   directory with `--target-root <scratch>`, dispatch them, and read the output against the
   source. Fix the conventions, not the output, until the trial is clean. Show the user one trial
   file next to its source.
3. For level `n`: `python3 .claude/skills/port-translate/scripts/brief.py level <n>`, or for
   levels `a` to `b` at once: `... brief.py wave <a> <b>`, or for everything: `... brief.py wave`.
   This writes the briefs and prints one line per unit: kind, model, unit, brief path. Units
   marked `hand` are listed first; they must exist before the level is gated and are not
   dispatched.
4. Dispatch every listed unit in parallel, one subagent each, with the model from the table and
   exactly this prompt:

   > Read the brief at `<brief path>` completely and carry it out exactly. The brief names the
   > source files to read and the single target file to write. Everything you need is in the brief.

   Units of one cluster are dispatched together like any others.
5. When all have returned: `python3 .claude/skills/port-translate/scripts/brief.py status <n>`
   - A missing target or a `blocked:` reply is re-dispatched once on the capable tier. If it fails
     again, read the unit yourself; it probably needs a `hand` disposition or a new convention.
   - Read the marker summary. A category that recurs across units is a gap in the conventions:
     add the rule, then re-dispatch the affected units. Do not hand-fix recurring markers.
6. Spot-check two or three outputs per level against their source for fidelity: same members in
   the same order, no invented helpers, no dropped comments.
7. Hand the level to the gate stage, which promotes it from staging.

## Rules for the coordinator

- Never edit a translated file to resolve a marker at this stage. Either the rule is missing, in
  which case add it and re-dispatch, or the case is a one-off, in which case the gate resolves it
  and logs the change.
- When a convention changes, run `brief.py stale` to list the staged units it affects, drop them
  with `--drop`, and re-dispatch with `wave --missing`. A convention that only some files follow
  is worse than no convention.
- Keep the translator prompts project-independent. Project knowledge goes in `port/`.

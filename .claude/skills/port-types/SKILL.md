---
name: port-types
description: Type-map stage of porting a C or C++ codebase. Decides, before any translation, which target-platform type replaces each standard-library type and each of the source's own library types (containers, locks, atomics, strings, smart pointers), with a member-by-member mapping, the rules translators must apply and the hazards reviewers must check. Use after port-preprocess and before port-graph, and whenever a new library type or std name appears in the source.
---

# port-types

A source type that has a corresponding platform type is replaced by it, not re-implemented. That
only stays mechanical if the choice is made once, early, and written down in enough detail that
every translator makes the same substitution. This stage produces that record and checks it covers
the whole source.

## Files

| File | Role | Written by |
|---|---|---|
| `port/types.json` | The type map | hand, reviewed by the user |
| `port/contracts.json` | Contracts for duck-typed template parameters | hand, reviewed by the user |
| `port/port.json`: `types`, `foreign_member_pattern` | Location of the map; a regex matching member names that belong to library types and not to the source's own classes | hand |

`foreign_member_pattern` relies on the source having a naming convention that separates its own
methods from standard-library ones (for example PascalCase against snake_case). If the source has
no such separation, set it to match everything and list the source's own members under
`other_members` as they are reported.

## The type map

`types` maps a source type to an entry with these fields, all required:

| Field | Content |
|---|---|
| `source` | Unit ids this entry replaces. The graph stage marks those units mapped and gives them no target file. Empty for standard-library types. |
| `target` | The platform type, fully qualified. |
| `why` | Why this type and not its near neighbours. Name the alternatives that were rejected. |
| `members` | Source member name to the target expression. |
| `rules` | Substitutions that are not a member rename: copying, element references, constructor arguments. |
| `hazards` | Behavioural differences that compile cleanly. These become review checklist items. |

An entry may also carry `site_pattern` and `sites`, for a type whose target depends on where it is
used (a stack-allocated array that is a local in one place and a class field in another).
`site_pattern` is a regex whose first non-empty group is the declared name; `sites` maps
`<unit>:<name>` to a `target` and a `note`. The check fails if a match in the source has no listed
site, or a listed site no longer matches, so the per-site decisions cannot drift from the source.

`std` maps a `std::` name to its replacement, or to `see <type>` when a `types` entry covers it.

`other_members` covers foreign-style member calls that belong to no mapped type.

`names` covers bare C names matched by `foreign_name_pattern` in `port.json`, such as the limit
constants. Record the exact value: platform constants with similar names often mean something
else (`FLT_EPSILON` is not `float.Epsilon`).

`helpers` lists hand-written target files the map depends on. Keep them to what the map names: a
helper exists only where the platform type lacks a member the source uses.

## Template contracts

A C++ template can call any member on a value of its type parameter; a generic needs the
constraint declared. `types.py contracts` lists every template parameter used that way, with the
members and operators the body uses. Each must be assigned a contract in `port/contracts.json`:

- `parameters` maps `<unit>::<function><<Param>>` to a contract name.
- `contracts` maps a name to `kind`, `declaration`, `where` and `note`.

| Kind | Meaning |
|---|---|
| `interface` | The parameter stays generic, constrained as `where` says. `declaration` is the interface, which is hand-written once. Use a struct constraint where the source passes small visitor structs, so each instantiation is compiled separately as in C++. |
| `delegate` | The template parameter is removed and the argument takes the delegate type in `declaration`. For single-call callbacks and comparators. |
| `overloads` | The template parameter is removed and one overload is written per type in `declaration`. For two or three known types with no common interface. |
| `platform` | The template parameter is removed and the argument takes the platform type in `declaration`. |

One contract usually serves many parameters: group by the members used, not by parameter name.
A contract whose `declaration` is null is pending. The check lists pending contracts without
failing; units that define a template with a pending contract get a marker instead of a
translation of that template, so design the contract before its level is reached.

## Choosing the target

Decide from how the source uses the type, not from its name. Before choosing, measure:

- which members are called and how often (`inventory` gives this);
- whether elements are value types that are modified in place or referenced;
- whether the type is copied by value;
- where the source avoids heap allocation on purpose (stack buffers, arena or inline allocators),
  since a managed collection allocates where the source type did not;
- whether a use is a local, a class field, or captured, which decides if a stack-only platform type
  is even possible there;
- whether iteration order can reach results or serialised output;
- what the threading contract is: who locks, whether locks are recursive, whether release may
  happen on another thread;
- which template arguments are in use (element types of atomics, key types of maps).

Then pick the platform type whose contract is closest, and record what still differs:

- Prefer the plain collection over the concurrent, sorted, immutable or ordered variant unless the
  source type has that property.
- Do not map the source's own algorithms (sorting, heaps, hashing) onto platform ones when their
  exact output matters. Leave those units as translations.
- Use a view type (a span) for pointer-and-length parameters and stack buffers, never as the
  replacement for an owning container.
- Where the same source type needs different targets by use site, list every site.
- If no platform type is close (fixed-capacity inline storage, lock-free arenas, index-handle
  pools), do not force one. Leave the unit out of the map; it becomes a hand-written unit at the
  graph stage.
- Every claim about a platform API is confirmed by compiling and running a snippet before the
  entry is accepted. Record surprising results as hazards.

## Procedure

Run from the port repository root.

1. `python3 .claude/skills/port-types/scripts/types.py inventory`
2. Draft or extend `port/types.json` until
   `python3 .claude/skills/port-types/scripts/types.py inventory --uncovered` lists nothing that
   matters. Units already marked `hand` or `exclude` in `port/dispositions.json` are skipped, as
   are the units a type entry replaces.
3. Confirm the platform APIs named in the map with a throwaway program in the scratchpad.
4. Present the map to the user type by type: target, the rejected alternatives, and every hazard.
   Choosing between near-equivalent platform types is their decision. Do not continue until they
   agree.
5. Run `types.py contracts`, assign every listed template parameter, and present the contracts
   to the user with the kind chosen for each.
6. `python3 .claude/skills/port-types/scripts/types.py check` must exit zero.
7. Re-run the graph stage: the mapped units change the levels.

## What later stages rely on

- Translator prompts carry the `members` and `rules` of every type the unit uses, and the `std`
  table. Translators never choose a platform type themselves.
- Fidelity review checks each unit against the `hazards` of the types it uses.
- The gate treats a use of a platform collection that the map does not sanction as a deviation to
  be logged.

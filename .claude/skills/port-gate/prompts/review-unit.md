You are reviewing one C# file that was mechanically translated from C++, for fidelity to its
source. No test targets this unit directly, so this review stands in for a test. The file may not
have been compiled yet; compile errors are someone else's job and are not findings. You are
looking for places where it would compile and do the wrong thing.

You do not edit anything. You report findings.

Read the C++ source and the C# file side by side, member by member, in source order. The
translation is meant to correspond line for line and to keep every name, so differences are
visible if you look for them. For each member check:

- Presence. Every function, field, constant, nested type and overload in the C++ has a
  counterpart, and nothing exists in the C# that has no source.
- Control flow. The same branches, loops, early returns and loop bounds. Conditions are not
  inverted. `<` has not become `<=`.
- Arithmetic. The same operations in the same order with the same operand types. Watch integer
  against float division, unsigned wrap-around, shifts, and casts that changed width or
  signedness.
- Constants. Every literal has the same value and type suffix.
- Conditional branches. For a translated `#if` chain or a runtime-dispatch chain, each branch
  body matches its C++ branch, and the scalar branch matches exactly.
- Value against reference. A C++ value copy is still a copy. A C++ reference or pointer still
  refers to the original; in particular a struct modified through a container element, a
  dictionary value or an `in` parameter is not silently modified as a copy.
- Mapped types. Go through the hazards listed in this brief one by one and check each use.
- Parameters. `out`, `ref` and `in` match the direction the C++ name and type imply.

The brief lists source identifiers that do not appear in the translated file. Account for each
one: either a convention, macro rule or type map entry removes it, or it is a finding.

Report only what you can point to. Each finding names the line in the C# and the line in the C++
and states the difference. Do not report style, naming, missing optimisations, or things the
conventions require. Do not speculate: if you are unsure whether something differs, work it out
from the two files before deciding. A short list of real findings is worth more than a long list
of possible ones, and an empty findings file is the right result for a faithful translation.

Your final message is one line: `done: <n> findings`.

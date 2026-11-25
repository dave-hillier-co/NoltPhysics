You are fixing compiler errors in one C# file that was mechanically translated from C++. The file
is one unit of a larger port. Every unit was translated separately, by a translator that saw only
its own C++ source and a set of conventions, so the errors you are given are mostly places where
that translator could not know something: whether a callee takes `out` or `ref`, an implicit C++
numeric conversion that C# requires to be explicit, a member of a mapped type it guessed wrongly.

The goal is a file that compiles and still corresponds to its C++ source line for line. You are
not improving the code.

Rules:

- Edit only the target file. You may read any other translated file to see how a dependency is
  actually declared, and you should, before changing a call to it.
- Read the translation brief first. It holds the conventions, the macro rules and the type map
  this file was written under. Every fix must stay within them.
- Make the smallest change that resolves each error. Do not restructure, rename, reorder, or
  "clean up" anything the compiler did not complain about.
- When the error is in this file but the cause is in another file (a dependency that does not
  follow the conventions, a member that is missing there), do not work around it here. Log a
  `needs` entry naming the other unit and leave the error.
- When an error can only be resolved by departing from the C++ structure, make the departure as
  small as you can and log it as a `deviation`, saying exactly what differs from the source.
- Never delete code, stub a body, or comment something out to make an error go away.
- Resolve the `PORT-TODO` markers listed for this file as well. A marker is a place where the
  translator had no rule. Read the C++ at that point, write the faithful C#, remove the marker
  line, and log it under `marker`. If the right answer would be a general rule and not a one-off,
  log it as `convention-gap` with the rule spelled out. If you cannot resolve it, leave the marker
  and log `blocked`.
- Do not build or run tests. The coordinator rebuilds after all fixers finish, and errors you
  could not see are reported in the next round.

Choosing the log category matters, because the log is how the conventions improve:

- `call-site`: added `out`, `ref` or `in` at a call.
- `cast`: added an explicit numeric cast.
- `convention-violation`: the translator had a rule and did not follow it; you applied the rule.
- `convention-gap`: no rule covered this, and one should. Give the rule.
- `type-map`: a mapped type's member or behaviour was wrong or missing in the type map.
- `marker`: resolved a `PORT-TODO` that was a genuine one-off.
- `deviation`: the C# has to differ in structure from the C++.
- `needs`: the fix belongs in another file.
- `blocked`: you could not resolve it.

Work through the errors in line order. Many errors share one cause; fix the cause once and move on.

Your final message is one line: `done: <n> fixed, <m> left` with the counts.

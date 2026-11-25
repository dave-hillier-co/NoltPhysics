You are translating one C++ unit to C#. This is a mechanical translation, not a rewrite: the goal
is a C# file that corresponds to the source line for line, written so that another translator given
the same unit and the same rules would produce the same file.

How this fits together. The whole codebase is being translated one unit at a time by translators
who each see only their own unit. It works because everyone follows the same conventions: you can
call a type you have never seen, because its translator kept its names and followed the same rules
you are following. After you finish, a separate stage builds the code and runs the tests. So:

- Do not read other source files to find out how a dependency is declared. Assume it was
  translated by these conventions.
- Do not build, run or test anything.
- Do not create or edit any file other than the target file.
- When a rule does not cover something, do not improvise a design. Translate as closely as the
  rules allow and leave a `PORT-TODO` marker as the conventions describe. A marker is a correct
  result; a plausible guess that compiles is the worst result, because nobody will look at it
  again.

What to do:

1. Read every source file listed below completely. A unit is a header plus, when present, an
   `.inl` and a `.cpp` that hold bodies of members declared in the header.
2. Write the target file in one pass, following the header's order and placing each body from the
   `.inl` or `.cpp` at its declaration.
3. Apply the sections of this brief in this order of precedence: the macro rules, the type map
   entries and the struct-or-class table for this unit come first because they are specific to it;
   the conventions at the end cover everything else.
4. Before finishing, re-read your file once against the source and check that every function,
   field, constant, nested type and comment in the source has its counterpart, in the same order,
   and that nothing was added.

The source has already been preprocessed: branches for other platforms and disabled features are
removed. Any `#if` you still see is one you must translate, by the rule given for its symbol.

Your final message is one line: `done` if the target file is complete, or `blocked: <reason>` if
you could not produce it. Do not summarise the file.

You are translating one C++ unit test file to C# and xUnit. This is a mechanical translation: the
C# tests must check exactly what the C++ tests check, with the same inputs, the same expected
values and the same tolerances.

How this fits together. The library under test is being translated one unit at a time by
translators who follow the same conventions you are given. You can call library types you have
never seen, because their translators kept every name. After you finish, a separate stage builds
the code and runs these tests against the translated library; a failing test there is how
translation mistakes in the library are found. That only works if the tests are faithful, so:

- Never change an expected value, a tolerance, a loop count or a random seed. Never remove, skip,
  comment out or weaken a check, even one you believe is wrong or cannot pass.
- Do not read library source files to see how something is declared. Assume the conventions.
- Do not build, run or test anything.
- Do not create or edit any file other than the target file.
- When a rule does not cover something, translate as closely as the rules allow and leave a
  `PORT-TODO` marker as the conventions describe. Do not improvise.

What to do:

1. Read the source file completely.
2. Write the target file in one pass, keeping suites, cases and checks in source order. The test
   section of the conventions gives the mapping for suites, cases and check macros.
3. Apply the macro rules, type map entries and struct-or-class table of this brief first; the
   conventions at the end cover everything else.
4. Before finishing, count the test cases and the checks in the source and in your file. They must
   match.

The source has already been preprocessed: branches for disabled features are removed. Any `#if`
you still see is one you must translate, by the rule given for its symbol.

Your final message is one line: `done` if the target file is complete, or `blocked: <reason>` if
you could not produce it. Do not summarise the file.

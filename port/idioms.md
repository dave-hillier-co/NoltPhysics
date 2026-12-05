# Idiomatic C#: the layer over the translation

The translation ([conventions.md](conventions.md)) keeps Jolt's names and shapes so that it can be
made mechanical and checked against the source. The library as shipped then follows .NET
conventions. This document records that second layer: what it changes, what it deliberately does
not, and how it is applied and checked. Every rule is applied by a tool, so it can be applied again
to newly translated code.

## What changes

| Source | C# |
|---|---|
| parameters `inX`, `outX`, `ioX`, `snake_case` | `x`, `camelCase` |
| locals `snake_case`, local constants `cX` | `camelCase`, `X` |
| private and internal instance fields `mX` | `_x` |
| public and protected instance fields `mX` | `X` |
| static fields `sX` | `s_x` when private or internal (`t_x` with `[ThreadStatic]`), `X` otherwise |
| constants and static readonly fields `cX` | `X` |
| static methods `sX()` | `X()` |
| enums `EX` | `X` |
| `uint8` `uint16` `uint32` `uint64` `int32` `int64` `size_t` | `byte` `ushort` `uint` `ulong` `int` `long` `nuint` |
| `Vec3Arg`, `Vec4Arg`, `Mat44Arg`, `QuatArg`, `UVec4Arg`, `ColorArg`, `DVec3Arg`, `DMat44Arg`, `BVec16Arg` | the type itself |
| trivial getter `T GetX() => _x;`, `bool IsX() => ...;` | property `T X => _x;`, `bool IsX => ...;` |
| trivial setter `void SetX(T v) => _x = v;` beside property `X` | `X { get => _x; set => _x = value; }` |
| `@param`, `@return` in doc comments | `<param>`, `<returns>` |

Syntax follows the `dotnet format` options in `.editorconfig`: target-typed `new()`, `readonly`
fields, structs and members where the compiler allows them, pattern matching, switch expressions,
`??` and `?.`, compound assignment, and expression bodies for members that fit on one line.

Acronyms keep their case (`BodyID`, `AABox`, `GJK`): they are Jolt's domain names.

## What does not change, and why

- **Floating-point operations and statement order.** The scene hashes are bit for bit those of
  Jolt; every change here leaves them unchanged.
- **Index and range operators** (`span[a..]`, `[^1]`). `span[a..]` lowers to
  `Slice(a, Length - a)` rather than `Slice(a)`: 1.2% more instructions on ConvexVsMesh, 0.7%
  slower (Native AOT). `.editorconfig` turns them off.
- **Inline `out` variable declarations.** The code fix moves declarations that code under another
  `#if` branch still uses, and writes the resolved type in place of `RVec3`, which names a
  different type with double precision.
- **`RVec3Arg`, `RMat44Arg`** and the other aliases that differ between configurations or name
  long generic types.
- **Names whose new form clashes.** A rename is skipped when the new name is a keyword, clashes with
  another member, local, type parameter or member of an enclosing type, or would hide a type used
  inside the type (`inObject` stays: `object` is a keyword; `Vec3.sEquals` stays beside `Equals`).
- **Getters that do work** (calls, allocation), virtual getters, and getters used as method groups
  stay methods.
- **Stream names.** A `[Serialize(n)]` field that is renamed keeps its name in the object stream
  through an alias, `[Serialize(n, "mX")]`, so files written by Jolt still load.

## How it is applied

Syntax: `dotnet format style Nolt.slnx --diagnostics <ids> --severity info`, one group of rules at a
time.

Names and properties: `port/tools/Idiomize`.

    dotnet run --project port/tools/Idiomize -- rename . --kinds <kinds> [--dry-run] [--report <file>]

with kinds `params`, `locals`, `fields`, `pubfields`, `statics`, `consts`, `methods`, `enums`,
`aliases`, `getters` and `setters`. Roslyn binds only the active `#if` branches, so the tool loads
the solution once per build configuration (each SIMD path, asserts, debug renderer, double
precision, FMA and combinations of them), plans renames by rule, blocks a rename that clashes in any
configuration, and applies the union of the edits. The report lists every blocked rename with its
reason, and the lines that no configuration compiles, which need the same change by hand.

The parameter rule must run once per piece of code: a name such as `inInBroadPhase` becomes
`inBroadPhase`, and a second run would take the remaining `in` for a prefix. Run it on newly
translated code only.

### Newly translated code

Translators keep the source's names (conventions), so new code refers to library members by
names the library no longer has. Each promoted batch is rebound before it is built:

    dotnet run --project port/tools/Idiomize -- rebind . --projects <a.csproj,b.csproj> [--property Name=Value]... [--dry-run]

For every reference from those projects to a symbol outside them that does not bind, it applies
the rules above forward to the old name (`mX` to `X` or `_x`, `sX` to `X`, `cX` to `X`, `EX` to
`X`, `a.GetX()` to `a.X`, `a.IsX()` to `a.IsX`, `a.SetX(v);` to `a.X = v;`) and keeps the
candidate that exists and is accessible, repeating until nothing changes. Symbols declared in the
projects themselves are left alone. It lists what still does not bind; that is the gate's. The workspace loads each referenced
project once and ignores a reference's `AdditionalProperties`, so give such switches as
`--property` (the samples projects need `--property JoltDebugRenderer=true`).
A project whose translation is new carries `TranslationAliases.cs` (the integer and `XArg`
aliases the conventions keep) until its own rename pass, which deletes it.

Checked on the PerformanceTest source as translated before the rename: 214 edits, no error left,
and the Pyramid and ConvexVsMesh 100-step hashes equal those of the renamed program.

Comments: a haiku agent per file, under a rule card, in two passes (doc-comment structure, then
names mentioned in comments). Each agent's edit must pass `Idiomize tokens . <file>`, which compares
the file's tokens and preprocessor directives with the committed version under several symbol sets,
so that only comments can change.

## How it is checked

Each change is one commit, checked by:

- the build of every configuration (each SIMD path on its target, asserts off, debug renderer, FMA,
  and double precision, whose existing errors must not change);
- the unit tests and every PerformanceTest scene's hash;
- `Idiomize ilcompare <before.dll> <after.dll>`: a pure rename leaves the IL of every method body
  unchanged (string literal operands masked), which shows that no reference bound to a different
  symbol. Where metadata rows move (getters becoming property accessors), the disassembly is
  compared with accessor names, closure ordinals and caller line numbers normalized;
- for changes that can affect generated code, an interleaved Native AOT comparison
  ([performance.md](performance.md)).

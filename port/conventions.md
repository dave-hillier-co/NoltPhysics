# Translation conventions: Jolt C++ to C#

These rules make translation mechanical. Two translators given the same unit must produce the same
file, and a translator that has never seen a dependency must still call it correctly. Where a rule
does not cover something, leave a marker (see the end); never invent a design.

## 1. Fidelity

The managed job system is the one job system. It is hand written, not translated: see
`dotnet-threading.md` and `dotnet-adaptations.json`, which also records the adaptations that were
measured and rejected. Do not translate `JobSystemThreadPool.cpp` or reintroduce native job
reference counting, and do not modernize other translated units on the strength of it.

- Translate what is there. Do not optimise, simplify, modernise, reorder or rename.
  The library is then brought to .NET conventions by tools, as a separate step after a unit
  is green: see [idioms.md](idioms.md). A translator never anticipates that step.
- Keep every name exactly: types, methods, fields, parameters, locals, constants. `sZero`,
  `mValue`, `inPoint`, `GetX` stay as written.
- Keep member order as in the header. A member whose body is in the `.inl` or `.cpp` gets that body
  at the position of its declaration.
- Keep comments. The three licence lines stay at the top of the file. `///` documentation becomes a
  `/// <summary>` block with `<`, `>` and `&` escaped; `//` comments stay as they are.
- Indent with tabs, as the source does.
- Keep statement structure: the same loops, the same branches, the same temporaries, the same
  order of floating point operations. Never reassociate or factor arithmetic.

## 2. Files and namespaces

- One unit becomes one `.cs` file at the target path given in the brief. Write no other file.
- Every file is `namespace Nolt;` (file-scoped). There are no sub-namespaces, so no `using` is ever
  needed for another translated unit.
- `#include` lines are deleted. The project declares the common platform namespaces globally
  (`System`, `System.Collections.Generic`, `System.IO`, `System.Threading`,
  `System.Runtime.CompilerServices`, `System.Runtime.InteropServices`,
  `System.Diagnostics.CodeAnalysis`, `System.Runtime.Intrinsics` and its `X86` and `Arm`
  namespaces), so a file needs a `using` only for anything else.
- Types nest exactly as in the source.

## 3. Free functions, globals and macros-as-constants

- A free function becomes a `public static` method of `public static partial class JPH`, declared
  in the unit's own file. The project has `global using static Nolt.JPH;`, so call sites stay
  unqualified: `Square(x)`, `Sign(x)`, `Clamp(a, b, c)`. A unit whose target is in another
  assembly than the library uses that assembly's class instead, because a second `JPH` would hide
  the library's: `TestFrameworkGlobals` for targets under `samples/TestFramework/`,
  `SamplesGlobals` for targets under `samples/Samples/`. Everything else in this section applies
  to them as to `JPH`.
- Functions and constants inside a named sub-namespace (`namespace ClosestPoint { ... }`) become
  members of `public static partial class ClosestPoint`, not of `JPH`. Callers write
  `ClosestPoint.GetClosestPointOnLine(...)` where the source writes `ClosestPoint::...`.
- A namespace-scope constant or variable becomes a `public const` or `public static readonly`
  member of `JPH` in the same way.
- A `static` function or variable private to a `.cpp` becomes a `private static` member of the
  unit's main type, or of `JPH` if the unit has no main type.
- A function-local `static` variable becomes a `private static` field named
  `<function>_<variable>`.

## 4. Struct or class

The brief lists the kind of every type the unit defines or references. Follow it; never decide
locally.

- A `struct` kind is a C# `struct`. Value copies in the source are value copies in C#.
  - `const` methods are `readonly` members.
  - A copy of a struct kind (`T a(b);`, `T a = b;`) is plain assignment, `T a = b;`.
  - C++ default-constructs what C# zeroes, and the two differ for any struct kind that has default
    member initialisers or a default constructor (an ID that starts invalid, settings that start
    at 1). So:
    - a field of such a type declared without an initialiser in the source is declared
      `T mField = new T();` (and its owner, if a struct, gets the explicit parameterless
      constructor these rules already require);
    - a parameter defaulted with `= T()` in the source is never `= default`: write an overload
      without the parameter that passes `new T()`;
    - an array of such a type has every element assigned `new T()` after the array is created.
    - a local declared without an initialiser in the source (`SkeletonPose pose;`) is
      `T pose = new T();`, never `= default` and never `Unsafe.SkipInit`, unless it is only passed
      as an `out` argument or every field is assigned before any read. A `ref` argument is read.
  - Construct with `new T(...)` always, never `default`, so field initialisers run. If the source
    has default member initialisers or a user default constructor, emit an explicit parameterless
    constructor.
  - A non-`const` method called through a `const` reference or an `in` parameter is a marker
    (`PORT-TODO(readonly)`).
- A struct that derives from another struct in the source is listed in the brief under "Flattened
  bases". It is still a C# `struct`, with no base list. It repeats the base:
  - Directly after the opening brace, under the comment `// Members of <Base>`, write every member
    of the base in the base's order (fields, constants, nested types, methods, static functions),
    translated by these same rules. If the base is a template, substitute the arguments the
    derived type passes. A static function of the base that returns the base type returns the
    derived type. Then, under `// Members of <Derived>`, the type's own members.
  - A constructor of the base is not repeated on its own. Where a derived constructor calls a base
    constructor, inline that base constructor's initialisation as the first statements. If the
    derived type inherits constructors (`using Base::Base;`), write each base constructor as a
    constructor of the derived type.
  - Add `public static implicit operator <Base>(in <Derived> inValue)` that builds a `<Base>` from
    the repeated fields, so the value can be passed where the source passes it as its base. This
    is a copy, as slicing is in the source.
  - If the derived type hides or overrides a base member of the same name, keep only the derived
    one.
  - A class template that exists only as the base of flattened structs (the derived type passes
    itself as a template argument, as `RayCast : RayCastT<Vec3, Mat44, RayCast>` does) is not
    emitted as a C# type. Keep its documentation as a comment block where it stood; its members
    live in the structs that repeat it.
  - Code that needs to modify the object through a reference to its base type cannot be expressed:
    mark it `PORT-TODO(flatten)`.
- A mixin is a base that exists to give several types the same members: a helper template that
  other types derive from to share an implementation (`BodyLockRead : BodyLockBase<false, const Body>`),
  including one that takes the deriving type as an argument. A mixin does not make the deriving
  type a class, and it is not itself emitted as a type. It becomes:
  - an interface named `I<Mixin>` that exposes the mixin's fields as `ref`-returning properties,
    each marked `[UnscopedRef]` on the interface member and on its explicit implementation. A
    template type argument of the mixin that is the same C# type in every use (`const Body` and
    `Body`) is not a parameter of the interface;
  - a static class `<Mixin>Extensions` holding each of the mixin's methods once, as an extension
    method on `ref T` (`this ref T`, `where T : struct, I<Mixin>, allows ref struct`), with the
    body translated by these same rules and a compile-time template argument of the mixin
    (`Write`) read from a `static abstract` member of the interface;
  - in each deriving type: the mixin's fields, repeated under `// Fields of <Mixin>`, the interface
    implementation, and the mixin's constructors and destructor written as the deriving type's
    own (they cannot be extension methods), and one forwarding instance method per mixin method,
    `public bool Succeeded() => <Mixin>Extensions.Succeeded(ref this);`. The forwarders are
    needed because a `using` variable cannot be passed by `ref`, so an extension method on
    `ref T` cannot be called on it; inside the type always call the static form, never
    `this.Succeeded()`, which would bind to the forwarder.
  Call sites are unchanged, and each method body exists once.
- A scope guard is a type the source only ever declares as a local (never a member, never behind
  a pointer or `new`, never in a container) and whose destructor releases something. It is a
  `ref struct` with `public void Dispose()`, declared with `using var`, so it lives on the stack
  as in the source and cannot be stored or boxed. A guard that the source passes to another
  function by reference cannot be a `using` variable: declare it as a plain local, wrap the rest
  of its scope in `try { ... } finally { guard.Dispose(); }`, and pass it by `ref`. Deriving from
  `NonCopyable` does not make a type a class: that base is removed.
- A `class` kind is a C# `class`. Pointers and references to it are plain references.
  - Where the source copies a class-kind object by value (`T a = b;`, pass or return by value),
    write `new T(b)`. Every class-kind type without virtual methods gets a memberwise copy
    constructor `public T(T inRHS)` for this purpose, except a type that derives from
    `NonCopyable` or deletes its copy constructor: the source never copies it, so it gets none.
  - `const` is dropped.
- An unnamed `enum { A, B = 4 }` is a list of `public const int` members of the enclosing type
  (of `JPH` at namespace scope), with the values the source gives or implies.
- An `enum class E : T` becomes `enum E : T`. An unscoped `enum` becomes a C# `enum`, and its
  enumerators are also emitted as `public const` members of the enclosing type so unqualified uses
  still compile.

## 5. Parameters and pointers

Jolt names parameters by direction, which fixes the C# passing mode:

| Source | C# |
|---|---|
| `T inX`, `TArg inX` (by value) | `T inX` |
| `const T &inX`, struct kind | `in T inX` |
| `const T &inX`, class kind | `T inX` |
| `T &outX`, struct kind or primitive | `out T outX` |
| `T &ioX`, struct kind or primitive | `ref T ioX` |
| `T &outX` or `T &ioX`, class kind (including every collector, `Body`, `Shape`, listener and interface type) | `T outX` / `T ioX`, passed plainly: the object is already a reference |
| `T &` with any other name, struct kind | `ref T` |
| `T *` or `const T *` to a class kind | `T` (nullable where the source tests for null) |
| `T *` to a struct kind, or to several elements | see "pointer parameters and stack buffers" in the type map |

- The `XArg` aliases (`Vec3Arg`, `Mat44Arg`, `QuatArg`) are kept as written; they are global
  aliases of the type.
- A class-kind argument is never passed with `ref` or `out`, whatever its name: C# cannot pass a
  derived object to a `ref Base` parameter, and the source's reference to an object is a plain C#
  reference. The one exception is a function that makes the caller's variable refer to a different
  object, which the source writes as a pointer to a pointer or a reference to a pointer.
- At a call site, write `out` or `ref` when the callee is in this unit or its name shows the mode.
  When you cannot see the callee, pass the argument plainly; the build gate adds the keyword.
- A method of a class kind returning `T &` to a struct kind returns `ref T`; `const T &` returns
  `ref readonly T`.
- A method of a struct kind cannot return a reference to its own field. `const T &` returns `T` by
  value; a non-const `T &` return is marked `[UnscopedRef]` and returns `ref T`.
- A function that fills its argument from a stream or a buffer (`Read(T &outT)`, `ReadBytes`) takes it
  by `ref`: the source reads into the existing value, and callers such as state validation rely on
  what was there before. A caller's local that the source leaves uninitialised is initialised to
  `default` so that it can be passed.
- A parameter named `outX` whose body reads it before assigning the whole value (it clears,
  appends to, or indexes a caller-owned object) is `ref T outX`, not `out`. This needs no marker.
- An `out` parameter must be assigned on every path in C#. Where the source returns without
  assigning it, make `outX = default;` the first statement of the function. This needs no marker.
- `nullptr` is `null`. `this->` is dropped. `*this` is `this`.

## 6. Members

- Access levels are kept. If the type declares any `friend`, its `private` and `protected`
  members become `internal` and `private protected` becomes `protected internal`; the `friend`
  line is deleted.
- C# has one base class. Where a type derives from two classes of the port, the base that has only
  pure virtual functions and no fields becomes a C# `interface` with the same name and members,
  and every type deriving from it lists it as an interface and implements its members without
  `override`. If neither base qualifies, mark the type `PORT-TODO(type)`.
  A second base that is a class with default bodies (a listener whose members do nothing) is
  served by a nested adapter class deriving from it, passed where the source passes `this`; every
  member of the adapter is `override` and forwards to the outer type. A member without `override`
  hides the base member and is never called through it (CS0114, an error in the sample projects).
- `virtual` stays `virtual`; `override` stays `override`; `= 0` is `abstract` and makes the type
  `abstract`. A trivial or defaulted destructor is deleted. A destructor whose body only asserts
  (`JPH_ASSERT` lines and comments) is deleted too: keep its lines as comments where it stood, with
  no marker. Any other destructor with a body becomes `public void Dispose()` on `IDisposable`,
  with `PORT-TODO(destructor)`, unless the type map gives the type a different rule.
  Where the source deletes through a base pointer whose destructor is `virtual` (a test deleted
  as `Test *`), the base implements `IDisposable` with `public virtual void Dispose() { }`, each
  derived destructor is `public override void Dispose()` ending with `base.Dispose()` when the
  base's does work, and the owner calls `Dispose()` where the source has `delete`: a
  `public void Dispose()` on each derived type is never reached through the base.
- An override has the access of the member it overrides, as C# requires, whatever access label
  the source puts it under. This needs no marker.
- A pure virtual function with a body (`= 0` declared, defined in the `.cpp`) is `virtual` with
  that body, not `abstract`; the type is still `abstract` if the source's is. This needs no marker.
- A qualified call that skips the direct base (`Grandparent::F()` from a class whose parent
  overrides `F`) has no C# form. The class that defines the skipped body moves it into a
  `protected` non-virtual method named `<Class><Method>` (`UIElementDraw`), which its own `F` calls;
  the caller calls that method. A unit that only calls it writes the call and assumes the method.
- A const and a non-const overload that differ only in constness or return type are one member:
  the non-const form. Keep the other as a comment, with no marker. Where their bodies differ in a
  check (`IsLockedForRead()` against `IsLockedForWrite()`), the member checks what either caller
  satisfies (`IsLocked()`), since const callers now reach it too.
- A function declared in this unit and defined in another (a factory, a platform hook such as
  `Renderer::sCreate`) is not declared here: the defining unit declares it. Keep the declaration
  as a comment, with no marker.
- A default argument that is not a C# constant (`Color::sWhite`, `Vec3::sZero()`) becomes an
  overload without that parameter which forwards the value. This needs no marker.
- `= default` constructors are omitted for classes and follow section 4 for structs. `= delete`
  members are omitted.
- A move constructor or an overload taking `T &&` becomes one taking `T` by value, with
  `std::move` dropped. If that duplicates another overload once both are translated, keep one and
  leave the other as a comment. This needs no marker.
- `operator =` on a struct kind is not declared: C# assignment copies the fields. Keep the source
  body as a comment, with no marker, unless it does more than copy fields, in which case mark it
  `PORT-TODO(other)`. A copy constructor `T(const T &inRHS)` is `public T(in T inRHS)` for a
  struct and never gets an implicit conversion operator.
- A free or friend operator on an enum type (`|`, `&`, `^`, `~` and their assignments) is not
  declared: C# enums have them. Keep the source as a comment, with no marker.
- A friend `operator <<` writing a type to an `ostream` becomes
  `public static TextWriter WriteToStream(TextWriter inStream, in T inV)` at the position of the
  friend declaration, writing the same fields and separators with the invariant culture; the
  type's `ToString()` override calls it. `stream << x` for such a type is
  `T.WriteToStream(stream, x)`.
- An explicit destructor call on a value (`x.~T()`) is kept as a comment, with no marker.
- A non-`explicit` single-argument constructor also gets
  `public static implicit operator T(Arg v) => new T(v);`.
- Operators map one to one. A member operator's implicit left operand becomes a first parameter
  named `inLHS`. `operator ==` and `!=` are both emitted, plus `Equals(object)` and
  `GetHashCode()`. A type with a `uint64 GetHash()` member implements `IHashable`, which is how
  `Hash<T>` reaches it (no reflection). The hash calls the type's Jolt hash function if the unit defines one; otherwise
  it is `throw new NotSupportedException();` with no marker, since a type without a hash is never
  used as a key in the source. `operator []` becomes an indexer, returning `ref` when the source returns a
  reference. Where the source declares a const and a non-const `operator []`, declare only the
  ref-returning one, marked `readonly`, and keep the other as a comment. `operator ()` becomes a method named `Invoke`, except on a
  type that is indexed with it (`m(row, column)`), where it is an indexer with the same parameters:
  `m(r, c)` is `m[r, c]`.
- C# requires comparison operators in pairs. Where the source declares `<` without `>` (or `<=`
  without `>=`), add the missing one directly below with the operands swapped, under the comment
  `// Required by C#: not in the source`. This needs no marker.
- Compound assignment operators (`+=`) are not declared; C# derives them from the binary operator.
  If the source defines `+=` but not `+`, define `+` with the same arithmetic.
- `static constexpr` and `static const` members with a constant initialiser are `public const`;
  otherwise `public static readonly`.
- `static_assert` is kept as a comment. A `#error` line, and a branch that contains nothing else,
  is deleted. Where the stripped source leaves a function body holding only a `#error` (the
  platform branch was removed) and the function is a bit count or bit scan, write the
  `System.Numerics.BitOperations` call of the same meaning (`CountTrailingZeros` is
  `TrailingZeroCount`, `CountLeadingZeros` is `LeadingZeroCount`, `CountBits` is `PopCount`).
- `thread_local` is `[ThreadStatic]` on a static field. A thread-static initialiser runs on one
  thread only, so if the source initialises the variable to anything but zero or null, declare the
  field with no initialiser plus a `[ThreadStatic] private static bool <name>_Initialized;`, and
  read and write the variable through a private static property that assigns the initial value
  when the flag is false. This needs no marker.
- `[UnscopedRef]` is never put on a static method.
- `volatile` on a local is dropped.
- Specifiers with no C# counterpart are deleted without a marker: `[[nodiscard]]` and other
  attributes, `alignas`, `inline`, `constexpr` on functions, `noexcept`, `explicit`, `mutable`.
- Bit fields become a private backing integer with properties that mask and shift, same widths and
  order.

### Native AOT

The library must work under Native AOT with trimming, and builds with `IsAotCompatible` and no
IL warnings. So nothing in it finds members or creates types at run time:

- never `Activator.CreateInstance`, `Type.GetMethod`/`GetField`/`GetProperty` by name,
  `MakeGenericType`/`MakeGenericMethod`, `System.Linq.Expressions` or `Reflection.Emit`;
- `rtti->CreateObject()` is `PortRTTI.CreateObject(rtti)`;
- `JPH_IMPLEMENT_SERIALIZABLE_*(X)` in a library unit adds `Declare<X>()` to
  `src/Nolt/Port/PortRTTIDeclarations.cs`, plus a `Declare` for every base class and every struct
  or class it holds, and `DeclareInlineArray<...>()` for each inline array a serialised field
  uses. In a test unit the test class's static constructor makes those calls. Registration with
  the factory accepts only declared types.

## 7. Types and literals

- `uint8`, `uint16`, `uint32`, `uint64`, `int32`, `int64`, `uint` and `size_t` are kept as written;
  they are global aliases. `float`, `double`, `bool`, `int` are the same. `char` holding text is
  `char`; `char` holding bytes is `byte`.
- Casts: `T(x)`, `(T)x` and `static_cast<T>(x)` are `(T)x`. `reinterpret_cast` between numeric
  types of the same size is `BitConverter` or `Unsafe.As`; any other `reinterpret_cast` is
  `PORT-TODO(cast)`.
- Add an explicit cast wherever C++ converts implicitly and C# does not (`int` to `uint`,
  `Count` to an unsigned local, `double` to `float`). Keep the declared type of the variable.
- All integer arithmetic is unchecked and wraps, as in the source. Do not add `checked`.
- A shift count is `int` in C#: where the source shifts by an unsigned value, cast the count,
  `x << (int)n`.
- `sizeof(T)` is `Unsafe.SizeOf<T>()`; `sizeof` of a primitive is its constant.
- Float literals keep their suffix and digits. Literals without `f` are `double`, as in C++.
  A hexadecimal float literal (`0x1.000002p1f`) is written as
  `BitConverter.UInt32BitsToSingle(0x........)` (or `UInt64BitsToDouble`) with the exact bit
  pattern, and the source literal in a trailing comment. This needs no marker.
- The precision literal suffix `_r` is a cast: `1.0_r` is `(Real)1.0`.
- `auto` becomes `var`. `constexpr` on a local is dropped; if its initialiser is not a C# constant
  expression the local is a plain local.
- `BitCast<To>(x)` is `BitCast<To, From>(x)`, with `From` the type of `x`.
- A type alias that the brief lists as project-wide (`using ObjectLayer = uint16;`,
  `using VertexList = Array<Float3>;`) is declared once for the whole project, outside the
  translated files. Keep its declaration as a
  comment and keep the alias name at every use, in this unit and in others. This needs no marker.
  An alias template (`template <class T> using IDToObjectMap = Array<Ref<T>>;`) has no C# form:
  keep the declaration as a comment and write the aliased type at every use; for an alias template
  from another unit, the brief gives it.
- A type alias declared inside a class, inside a function or inside a test suite
  (`using Type = uint32;`) has no C# form at that scope. Keep the
  line as a comment and write the aliased type at every use. This needs no marker. For
  `Owner::Alias` of a type from another unit, the brief gives the aliased type.
- C limit constants (`FLT_MAX`, `FLT_MIN`, `FLT_EPSILON`, `INT_MAX`, `UINT_MAX`, `DBL_EPSILON`)
  are kept as written; they are constants of `JPH` with the C values. Never substitute
  `float.Epsilon` or `float.MinValue`, which mean something different.

- `#pragma pack(N)` around a struct is `[StructLayout(LayoutKind.Sequential, Pack = N)]` on it.
  This needs no marker.
- A pointer to a member function (`&UIElement::GetWidth`) is a delegate taking the object first:
  the typedef becomes a delegate type of the same name (`delegate int fGetSize(UIElement inElement)`),
  `&C::F` becomes `static (C inObject) => inObject.F()`, and `(p->*f)(args)` becomes `f(p, args)`.
  This needs no marker.

## 8. Templates

- A class or function template becomes a generic with the same parameter names.
- A non-type template parameter becomes an ordinary parameter of the same name, placed after the
  function's own parameters, in template order, keeping any default:
  `v.Swizzle<SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_UNUSED>()` is
  `v.Swizzle(SWIZZLE_Z, SWIZZLE_X, SWIZZLE_Y, SWIZZLE_UNUSED)`, and
  `GetClosestPointOnTriangle<true>(a, b, c, set)` is
  `GetClosestPointOnTriangle(a, b, c, out set, true)`.
- An explicit specialisation becomes an overload.
- A template that calls methods or operators on a value of its type parameter (a visitor,
  collector, comparator or callback) has a contract, given in the brief under "Template
  contracts". Follow it exactly: it says whether the parameter stays generic with a named
  interface constraint, becomes a delegate, or becomes overloads. Never declare the interface
  yourself and never pick a constraint yourself. If the brief gives no contract for such a
  parameter, mark it `PORT-TODO(template)`.
- C# has no types local to a function. A struct or class declared inside a function is hoisted to
  a private nested type of the enclosing type, named `<Function>_<Name>`, placed directly above
  the function. It keeps its members unchanged; a C++ local type cannot capture locals, so nothing
  else moves.
- A template that does arithmetic or comparisons on values of its type parameter, and has no
  contract in the brief, is a generic with `where T : System.Numerics.INumber<T>`; add
  `System.Numerics.IBinaryInteger<T>` instead when it shifts or uses bit operators. Literals
  become `T.CreateChecked(2)`, `T.Zero`, `T.One`. The arithmetic itself is unchanged.

## 9. Control flow and expressions

- Range-for becomes `foreach`. By-reference iteration over struct elements follows the element
  reference rules of the type map.
- A braced list that initialises an aggregate (`Vertex v = { pos, uv, col };`,
  `return { a, b };`) is an object initialiser naming the members in declaration order:
  `new Vertex { mPosition = pos, mTex = uv, mColor = col }`. This needs no marker.
- A call to a function that never returns (`FatalError`, `JPH_ASSERT(false)` followed by nothing)
  at the end of a non-void function is followed by `return default;`, with no marker.
- Lambdas stay lambdas. A lambda that captures a span or a `ref` local becomes a local function.
- `if (T *p = f())` splits into a declaration and an `if (p != null)`.
- Integer truthiness is made explicit: `if (n)` is `if (n != 0)`, `if (p)` is `if (p != null)`,
  `!n` is `n == 0`.
- The comma operator, `goto` and assignment inside a condition are `PORT-TODO(flow)` unless the
  rewrite is a plain statement split.
- A C printf-style call `f(const char *inFMT, ...)` becomes `f(string inMessage)` and every caller passes
  an interpolated string. `snprintf` and `vsnprintf` into a buffer are an interpolated string. There is no
  format-string parser. Numeric specifiers map to the interpolation format: `%d` and `%u` to `{x}`
  (integers format the same whatever their width), `%x`, `%08X` to `{x:x}`, `{x:X8}`, `%.2f` to `{x:F2}`,
  `%f` to `{x:F6}`, `%02d` to `{x:00}`, `%s` to `{s}`, `%%` to `%`, and `%.Ng` to `FormatG(x, N)`
  (printf `%g` and .NET `G` differ). A fractional argument keeps its `(double)` cast. Wrap any string that
  uses a format specifier in `string.Create(CultureInfo.InvariantCulture, $"...")`; interpolation alone uses
  the current culture. `%p` has no value in C#; print `RuntimeHelpers.GetHashCode(x)` in hex.
- `int main(int argc, char **argv)` is `public static int Main(string[] args)` in
  `public static class Program`; `argv[0]` is `Environment.ProcessPath`, `argv[i]` is `args[i - 1]`
  and `argc` is `args.Length + 1`.
- No exceptions are introduced. The source does not throw.

## 10. Memory

- `new T(...)` is `new T(...)`. `delete p` is deleted. `new T[n]` is `new T[n]`.
- Placement new into a buffer the caller provides (`new (&inBuffer) T(args)`) is
  `inBuffer.Construct<T>().Init(args)`: the buffer takes reusable storage from a per-thread pool,
  and the source's constructor becomes `Init`, which must leave the object exactly as the
  constructor would. The caller releases the buffer where the source's buffer goes out of scope
  (`try`/`finally` for a local, `Dispose()` on the owning type for a member), and no reference to
  the constructed object is used after that.
- A class-kind object that the source declares as a local inside a function that runs per body
  pair, per contact or per query is not allocated per call: one instance per thread is reused and
  reset to exactly the state the source's constructor gives it.
- Any other placement new, and explicit destructor calls, are `PORT-TODO(memory)`.
- `memcpy`, `memset` and `memmove` on arrays become `Span<T>.CopyTo`, `Clear` and `Fill`.
  On anything else they are `PORT-TODO(memory)`.
- Containers, locks, atomics, strings and smart pointers follow the type map entries in the brief
  exactly. Never choose a platform type yourself.

## 10a. Cost: what the source does on the stack stays off the heap

The source's cost model is part of its behaviour. A translation that allocates where the source
does not is correct and several times slower. Each rule below is triggered by what the source
text says, not by a judgment about which code is hot. Allocation in itself is not a defect: a
small object created once per call outside a loop is fine. These rules are about objects that are
large, or created inside a loop or in a function the source calls per body pair, per contact or
per query. Section 4 (mixin, scope guard) and section 10 (placement new, per-call class locals)
hold the rules about kinds and lifetimes; these are the rest.

- A local of a struct kind that the source declares without an initialiser and then fills
  (`ContactManifold manifold;`) is declared without `new`: `Unsafe.SkipInit(out manifold)` when
  the type holds no references, and the enclosing method is `[SkipLocalsInit]`. Never write
  `= new T()` for it: the JIT zeroes the whole value, and for a type holding a `StaticArray` that
  is kilobytes per call. A type that holds references is always zeroed; test with
  `RuntimeHelpers.IsReferenceOrContainsReferences<T>()` in generic code.
- A struct the source constructs directly in its destination (`mHits.emplace_back(...)`, a
  return value, a member initialised in a constructor) is built in place: write through the
  destination's `ref`, or through an `out` parameter. Do not build a temporary and copy it.
- A struct constructor does not take `in` or `ref` parameters when it is used to initialise a
  local: C# builds the value in a zeroed temporary and copies it. Use an `Init` method on the
  declared local, or `out`.
- A field of a class is not given `= new BigStruct()` when the source default-constructs it to
  nothing: a new object's memory is already zero. (This does not relax the default construction
  rule of section 6: a member whose source constructor sets non-zero state is still constructed.)
- A fixed-size array member or local (`T m[N]`) is an `[InlineArray(N)]` struct or a
  `stackalloc`, never a `T[]`.
- A buffer the source declares only so that something can be placement-constructed into it
  follows the placement new rule of section 10; it is never a managed byte array.
- A lambda the source passes as a template argument to an algorithm (`QuickSort(b, e, [..]{..})`)
  is a struct implementing the algorithm's comparer or visitor interface, passed as a generic
  argument (contract `Less`). A delegate is an indirect call per use and a capturing lambda
  allocates per call.
- A library type the source implements with an atomic fast path keeps that algorithm: check the
  type map before substituting a platform type, and when the platform type takes a lock on a
  path the source keeps lock-free (`SemaphoreSlim.Release`), port the source's own algorithm.
- `inline` on a function is dropped, and `JPH_INLINE` is `AggressiveInlining`. Do not add
  inlining attributes beyond that: forcing mid-sized functions into large callers measured slower.
  The one exception: a small function that takes a caller's local by `ref` and is called inside
  a loop is marked `AggressiveInlining`, because otherwise that local lives in memory for the
  whole caller. A second exception is in hand-written port types: a one-line accessor that every
  element access goes through (a span over inline storage, for example) is marked
  `AggressiveInlining`, because Native AOT does not always inline such a helper even when the JIT
  does, and the missed call is then paid on every element. Check the AOT binary, not the JIT
  output, when deciding.
- A function template over a non-type argument that the source reaches through a dispatch table
  (`template <EMotionType Type1, EMotionType Type2>`) is generic over a tag struct per value
  (`IMotionTypeArg`, read as `Type1.Value`), so each combination is compiled separately with
  the branches on it removed. The source's table of function pointers
  (`using DispatchFunc = R (*)(...)`) is an array of C# function pointers (`delegate*<...>`),
  not of delegates.
- A struct used as a hash-map or dictionary key implements `IEquatable<T>`, forwarding to its
  `operator ==`. Without it every comparison boxes both keys.
- The const and non-const `operator[]` of a container merge into one `readonly` indexer
  returning `ref`. An indexer that is not `readonly` makes every read through an `in` parameter
  copy the whole container first.
- A container's copy constructor copies only the elements in use (`size()`), and its default
  constructor sets only the size, as the source does; neither touches the unused capacity.
- A struct constructor that initialises a local takes its struct arguments by value, and
  members the source leaves uninitialised are `Unsafe.SkipInit`, not zeroed.
- `uint8 mPadding[N]` members and `alignas(JPH_CACHE_LINE_SIZE)` are inline storage that
  reproduces the source's field offsets (`CacheLine` in `Port/CacheLine.cs`), never a reference
  to an array: they exist to keep fields written by different threads on different cache
  lines, and a reference puts those fields next to each other.
- An object handed out by a free list records its own slot index when the source's free list
  returns an index; no side table maps objects to slots.
- Generic code never writes `new T()` for a struct type parameter: it compiles to
  `Activator.CreateInstance<T>()` and a copy. Construct the value where the type is known and
  pass it in, or use `default` when the source's constructor sets nothing.

## 11. SIMD storage and selection

Storage of the math types is fixed here because every unit must agree on it:

| Type | Field | Element access |
|---|---|---|
| `Vec3`, `Vec4` | `Vector128<float> mValue` | `mF32[i]` reads `mValue.GetElement(i)`; a write is `mValue = mValue.WithElement(i, v)` |
| `UVec4` | `Vector128<uint> mValue` | `mU32[i]`, same pattern |
| `DVec3` | `Vector256<double> mValue` | `mF64[i]`, same pattern |
| `BVec16` | `Vector128<byte> mValue` | `mU8[i]`, same pattern |
| `Quat` | `Vec4 mValue` | as in the source |
| `Mat44`, `DMat44` | columns as in the source | as in the source |

- `Type` and `TypeArg` aliases inside these types are replaced by the field type above.
- `DVec3` is two 128-bit halves in the source's SSE and NEON branches (`mValue.mLow`,
  `mValue.mHigh`; `mValue.val[0]`, `mValue.val[1]`). Translate those branches too: a read of the
  low or high half is `mValue.GetLower()` or `mValue.GetUpper()`, and a statement that assigns
  both halves builds `Vector256.Create(low, high)`. A branch that assigns one half is
  `mValue = mValue.WithLower(x)` or `WithUpper(x)`. Every branch of a SIMD chain is
  translated; storage that differs from the source is never a reason to skip one.
- SIMD is selected at compile time, as in the source. A chain
  `#if defined(JPH_USE_SSE) ... #elif defined(JPH_USE_NEON) ... #else ... #endif` stays a chain:
  `#if JPH_USE_SSE ... #elif JPH_USE_NEON ... #else ... #endif`, with the same branch bodies in the
  same order, each in its own `{ }` block. `Directory.Build.props` defines the symbols from
  `NoltSimd` (`neon`, `sse4.2`, `avx2`, `avx512`, `none`), which defaults from the target's runtime
  identifier. Never test `IsSupported` at run time: every branch then stays in the IL, and Native
  AOT costs a method by its whole IL, so helpers with three branches were left as calls in large
  callers.
- `JPH_CROSS_PLATFORM_DETERMINISTIC` (default) and `JPH_USE_FMADD` are carried symbols, selected by
  the `NoltFma` property (default false: deterministic; true: `JPH_USE_FMADD`, no deterministic
  symbol). Both branches of every site in the source are translated as `#if`/`#else`; the
  deterministic branch is the default. `_mm_fmadd_ps` is `Fma.MultiplyAdd` under `JPH_USE_AVX2`,
  `vfmaq_f32(add, a, b)` is `AdvSimd.FusedMultiplyAdd(add, a, b)`, `std::fma` is `MathF.FusedMultiplyAdd`.
- A nested feature test (`JPH_USE_SSE4_1`, `JPH_USE_AVX`) is a nested `#if` on its own symbol with
  the fallback in the `#else`.
- Intrinsics map by name to `System.Runtime.Intrinsics.X86` and `.Arm`:
  - `_mm_<op>_ps` is `Sse.<Op>`, `_mm_<op>_pd` and `_mm_<op>_epi32` are `Sse2.<Op>`, and later
    instruction sets use their own class (`Sse41`, `Avx`, `Avx2`). `_mm_castps_si128` and its
    family are `.AsInt32()`, `.AsUInt32()`, `.AsSingle()`.
  - `v<op>q_f32` is `AdvSimd.<Op>`; AArch64-only operations are `AdvSimd.Arm64.<Op>`.
    `vreinterpretq_*` is the matching `.As*()`.
  - `_MM_SHUFFLE(z, y, x, w)` is the same byte constant: `(byte)((z << 6) | (y << 4) | (x << 2) | w)`.
- Loads and stores take pointers in the source and values in C#. A load from the address of a
  field followed by its neighbours (`_mm_loadu_ps(&inV->x)`, `vld1q_f32(&inV->x)`) is
  `Vector128.Create(inV.x, inV.y, inV.z, inV.w)` with as many fields as the vector has lanes; a
  load from an array or span is `Vector128.Create<T>(span)` on the slice starting at that element.
  A store to the address of a field assigns each field from `GetElement(i)`; a store to an array
  or span is `v.CopyTo(span)` on that slice. These need no marker and apply in every branch.
- Multiply-accumulate intrinsics that are not fused in the source are never fused in C#:
  `vmlaq_f32(a, b, c)` is `AdvSimd.Add(a, AdvSimd.Multiply(b, c))` and `vmlsq_f32` is the same
  with `Subtract`. `FusedMultiplyAdd` and `Fma` are used only where the source calls a fused
  intrinsic by name.
- An intrinsic with no direct method is `PORT-TODO(intrinsic)` with the scalar branch's arithmetic
  as the body. Never approximate an intrinsic with a different one. The marker is resolved by hand,
  hottest first: an exact whole-vector equivalent (`HalfFloatConversion.ToFloatNeon` for
  `vcvt_f32_f16`), with a test that compares it bit for bit with the scalar branch over every input
  where the domain allows (all 65536 halves), and over the edge cases where it does not. A scalar
  fallback left in a SIMD branch of a hot path is a measured cost: the half float node decode cost
  2% of ConvexVsMesh.
- The scalar branch is translated exactly; it is the reference for the other two.

### Keeping the whole-vector idiom

A SIMD branch translates each source intrinsic to one whole-vector operation. It never becomes
per-lane `GetElement`/`WithElement` or scalar arithmetic, which costs several times as much:

- lanes packed with `vcreate`/`vcombine`, or `_mm_set_ps`, are `Vector128.Create(lanes)`;
- `JPH_NEON_SHUFFLE_F32x4(v, v, i...)` and `_mm_shuffle_ps(v, v, ...)` are
  `Vector128.Shuffle(v, Vector128.Create(i...))`;
- `vaddvq_f32` is `AdvSimd.Arm64.AddPairwise` applied twice (same order of additions).
- `vmulq_n_f32(v, s)` is `AdvSimd.MultiplyByScalar`, and `vmulq_f32(x, vdupq_laneq_f32(v, i))`
  is `AdvSimd.MultiplyBySelectedScalar`; do not splat the scalar into a vector first.

A conditional assignment of a vector inside a loop (`if (dot > best_dot) { best_dot = dot; best_point = p; }`,
the support-function search) is a compare mask and `Vector128.ConditionalSelect`, with the scalar broadcast
by `Vector128.Create(dot)`: `Vector128.GreaterThan` is false for NaN like the scalar `>`, so ties and NaN keep
the same point. RyuJIT does not if-convert inside loops, so the plain `if` is a data-dependent branch where
the C++ compiler emits `fcsel`. Mark it `// Port:`.

A fixed array member of a SIMD math type (`Vec4 mCol[4]`) is named fields with a `ref` indexer
over `Unsafe.Add`, not an `[InlineArray]`: with an inline array every local of the type is kept
in memory instead of registers.

## 12. Conditional compilation that survives

Only the carried symbols remain in the stripped source. `#ifdef X ... #endif` becomes
`#if X ... #endif` with the C# symbol named in the brief. Everything else in the source that looks
like a macro has a rule in the brief; apply it literally.

## 13. Tests

- `TEST_SUITE("Name") { ... }` becomes `public class Name`.
- `TEST_CASE("Name") { ... }` becomes `[Fact] public void Name()`. If two cases in a suite would
  collide, keep the first and suffix later ones `_2`, `_3`.
- `SUBCASE` becomes a block with the name as a comment.
- `CHECK`, `CHECK_FALSE`, `CHECK_APPROX_EQUAL` and `FAIL` are kept as written; they are static
  methods of the test harness, in scope everywhere. xUnit is also in scope through a global using;
  a test file needs no `using` for either.
- Never change an expected value, a tolerance, an iteration count or a random seed. Never delete,
  skip or weaken a check.
- Helper functions and types in the test file become private members of the test class. A
  variable at namespace scope in a test file becomes a private static field of the test class.
- If the brief gives a class name for a suite, use it: two files may declare a suite of the same
  name.
- A local of a type whose destructor became `Dispose()` is declared with `using var`, so it is
  disposed where the source destroys it.

## 14. Markers

When a construct is not covered, or a rule cannot be applied without guessing, translate as
closely as the rules allow and put this on the line above:

    // PORT-TODO(<category>): <what is unresolved, in one line>

Categories: `readonly`, `destructor`, `hash`, `cast`, `template`, `flow`, `memory`, `intrinsic`,
`macro`, `type`, `flatten`, `other`. A marker is the correct output for an uncovered case. A guess is not.

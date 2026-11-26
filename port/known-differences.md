# Known differences from the C++ library

Places where the port's results are known to differ from Jolt's, with the cause and what fixing
it would take. Each is a deliberate or accepted difference, not an open defect.

Matching C++ bit for bit is not a goal in itself. The scene hashes matter as a self-consistency
check: the port must give the same result on every platform and the same result as its own
previous build unless a change means to alter it. The port may depart from Jolt's results on
purpose, for example to simplify the code; each such departure is recorded here, and the expected
hashes in [performance.md](performance.md) are updated with it.

## CharacterVirtual's final hash differs from the C++ hash

**What differs.** The PerformanceTest CharacterVirtual scene ends with hash `0xcadf9c8214a36495`
in the port. The C++ build gives a different value. The port's hash is the same on every .NET
platform tested (ARM64 with NEON, the scalar path, and emulated x64 with AVX2, SSE4.2 and SSE2),
so the port is deterministic; it is only the match with C++ that is missing.

**Cause.** Iteration order of hash maps and sets. Jolt's `UnorderedMap` and `UnorderedSet` are
not `std::unordered_map`; they are built on Jolt's own `Core/HashTable.h`, an open-addressing
table that probes 16 control bytes at a time with `BVec16` and iterates in bucket order. The type
map replaces them with `Dictionary<K, V>` and `HashSet<T>`, whose iteration order follows .NET's
own layout. Where a loop over a map or set lets its order reach simulation state, the results
diverge. Which loop does so in CharacterVirtual has not been pinned down: the loop over
`mListenerContacts` that resets counts is order-independent.

**What would fix it.** Porting `HashTable.h`, `UnorderedMap.h` and `UnorderedSet.h` (about 990
lines) as translated units and pointing the type map's `UnorderedMap` and `UnorderedSet` at them.
Their dependencies are already in the port (`BVec16`, and `Hash<T>`, which is bit-identical to
the C++). An order-preserving wrapper around `Dictionary` would not help: it would replace one
deterministic order with another, still not Jolt's. Porting the table would also remove the type
map's two hazards for these types (iteration order, and erasing during iteration, which Jolt
allows and `Dictionary` does not), and might be faster, which is unmeasured.

**Why it has not been done.** It is not considered important: the port is deterministic across
platforms, which is what matters for a .NET application, and matching C++ bit for bit is only
needed when exchanging simulation state with a C++ build of Jolt.

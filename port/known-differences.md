# Known differences from the C++ library

Places where the port's results are known to differ from Jolt's, with the cause and what fixing
it would take. Each is a deliberate or accepted difference, not an open defect.

Matching C++ bit for bit is not a goal in itself. The scene hashes matter as a self-consistency
check: the port must give the same result on every platform and the same result as its own
previous build unless a change means to alter it. The port may depart from Jolt's results on
purpose, for example to simplify the code; each such departure is recorded here, and the expected
hashes in [performance.md](performance.md) are updated with it.

None at present. Every PerformanceTest scene hash in [performance.md](performance.md) equals the C++ hash.

## Resolved: CharacterVirtual's final hash

The CharacterVirtual scene used to end with `0xcadf9c8214a36495` against the C++ `0xdecf506b4c0601f8`.
The cause was the iteration order of `UnorderedMap`: Jolt's `UnorderedMap` and `UnorderedSet` are not
`std::unordered_map`, they are built on `Core/HashTable.h`, an open-addressing table that probes 16 control
bytes at a time and iterates in bucket order, and the type map had replaced them with `Dictionary` and
`HashSet`, whose order follows .NET's own layout. CharacterVirtual's `FinishTrackingContactChanges` walks
`mListenerContacts` and calls `OnContactRemoved` in iteration order; the table also keeps its buckets between
updates (`ClearAndKeepMemory`, as in the source), which the layout of the next update depends on.

The fix was to translate `HashTable.h`, `UnorderedMap.h` and `UnorderedSet.h` (`src/Nolt/Core/HashTable.cs`,
`UnorderedMap.cs`, `UnorderedSet.cs`, with the control bytes, probing, growth, load factor, tombstones and
erase semantics of the source) and point the type map at them. Every map and set whose key is a value (not an
object address) now uses them, so the type map has one answer. Keys that are object references (shape,
material and group filter id maps of the serialisers, `ObjectToIDMap`, `VisitedShapes`, the recorder's
geometry map) and the hand-written object stream stay on `Dictionary` and `HashSet`: the source hashes the
address, which has no value in C#, so their order cannot match and they are only searched.

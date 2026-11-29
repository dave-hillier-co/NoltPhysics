using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Nolt;

// Port: the source's std::vector::data() is a pointer to the first element. CollectionsMarshal.AsSpan(list) gives the same view but
// checks the list against its array (a ConcurrentOperationsNotSupported throw path) on every call, and a span indexer checks bounds.
// DataRef is the unchecked pointer: a reference to element 0 of the list's backing array. Valid until the list grows; the caller
// indexes it only below list.Count, as the source indexes the vector.
public static class ListData<T>
{
	// The accessor is a member of a generic class, not a generic method: the runtime does not resolve a field of List<T> through a generic method's type parameter
	[UnsafeAccessor(UnsafeAccessorKind.Field, Name = "_items")]
	private static extern ref T[] Items(List<T> inList);

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static ref T DataRef(List<T> inList)
	{
		return ref MemoryMarshal.GetArrayDataReference(Items(inList));
	}
}

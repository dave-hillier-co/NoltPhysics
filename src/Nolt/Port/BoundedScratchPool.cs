// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Process-wide scratch retention, independent of how many CLR threads visit physics.
/// An item is removed while leased, so nested queries cannot overwrite outer query storage.
/// Owners reset references before Return. A full pool drops the item; it never blocks a query.
/// </summary>
internal sealed class BoundedScratchPool<T> where T : class
{
	private readonly T?[] mItems;

	internal BoundedScratchPool(int inCapacity)
	{
		if (inCapacity < 1)
			throw new ArgumentOutOfRangeException(nameof(inCapacity));
		mItems = new T[inCapacity];
	}

	internal int Capacity => mItems.Length;

	// Fixed slots avoid queue segment allocation and per-thread retained state. Different
	// threads begin at different slots to distribute contention on the common short path.
	internal T? TryRent()
	{
		int start = (int)((uint)Environment.CurrentManagedThreadId % (uint)mItems.Length);
		for (int offset = 0; offset < mItems.Length; ++offset)
		{
			int index = (start + offset) % mItems.Length;
			if (Volatile.Read(ref mItems[index]) != null)
			{
				T? item = Interlocked.Exchange(ref mItems[index], null);
				if (item != null)
					return item;
			}
		}
		return null;
	}

	internal void Return(T inItem)
	{
		int start = (int)((uint)Environment.CurrentManagedThreadId % (uint)mItems.Length);
		for (int offset = 0; offset < mItems.Length; ++offset)
		{
			int index = (start + offset) % mItems.Length;
			if (Volatile.Read(ref mItems[index]) == null
				&& Interlocked.CompareExchange(ref mItems[index], inItem, null) == null)
				return;
		}
	}
}

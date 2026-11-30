// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Internal helper class to provide context for UnorderedSet
/// </summary>
public readonly struct UnorderedSetDetail<Key> : IHashTableDetail<Key, Key>
{
	/// <summary>
	/// The key is the key, just return it
	/// </summary>
	public static ref readonly Key sGetKey(in Key inKey)
	{
		return ref inKey;
	}
}

/// <summary>
/// Hash Set class
/// @tparam Key Key type
/// @tparam Hash Hash function (note should be 64-bits)
/// @tparam KeyEqual Equality comparison function
/// </summary>
public class UnorderedSet<Key, Hash, KeyEqual> : HashTable<Key, Key, UnorderedSetDetail<Key>, Hash, KeyEqual>
	where Hash : struct, IHashFunction<Key>
	where KeyEqual : struct, IKeyEqual<Key>
{
	public UnorderedSet()
	{
	}

	public UnorderedSet(UnorderedSet<Key, Hash, KeyEqual> inRHS) : base(inRHS)
	{
	}
}

/// <summary>
/// UnorderedSet with the source's default Hash and KeyEqual arguments (UnorderedSetFwd.h)
/// </summary>
// Port: C# has no default type arguments, so the one argument form is its own type
public class UnorderedSet<Key> : UnorderedSet<Key, DefaultHash<Key>, DefaultKeyEqual<Key>>
{
	public UnorderedSet()
	{
	}

	public UnorderedSet(UnorderedSet<Key> inRHS) : base(inRHS)
	{
	}
}

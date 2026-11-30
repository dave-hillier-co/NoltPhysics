// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Internal helper class to provide context for UnorderedMap
/// </summary>
// Port: std::pair<Key, Value> is ValueTuple<Key, Value>: first is Item1 and second is Item2 (type map)
public readonly struct UnorderedMapDetail<Key, Value> : IHashTableDetail<Key, (Key, Value)>
{
	/// <summary>
	/// Get key from key value pair
	/// </summary>
	public static ref readonly Key sGetKey(in (Key, Value) inKeyValue)
	{
		return ref inKeyValue.Item1;
	}
}

/// <summary>
/// Hash Map class
/// @tparam Key Key type
/// @tparam Value Value type
/// @tparam Hash Hash function (note should be 64-bits)
/// @tparam KeyEqual Equality comparison function
/// </summary>
public class UnorderedMap<Key, Value, Hash, KeyEqual> : HashTable<Key, (Key, Value), UnorderedMapDetail<Key, Value>, Hash, KeyEqual>
	where Hash : struct, IHashFunction<Key>
	where KeyEqual : struct, IKeyEqual<Key>
{
	// using Base = HashTable<Key, std::pair<Key, Value>, UnorderedMapDetail<Key, Value>, Hash, KeyEqual>;

	// using size_type = typename Base::size_type;
	// using iterator = typename Base::iterator;
	// using const_iterator = typename Base::const_iterator;
	// using value_type = typename Base::value_type;

	public UnorderedMap()
	{
	}

	public UnorderedMap(UnorderedMap<Key, Value, Hash, KeyEqual> inRHS) : base(inRHS)
	{
	}

	/// <summary>
	/// operator [], inserts a default value if the key is not in the map
	/// </summary>
	// Port: the new value is default(Value), which differs from the source's Value() for a Value with a default constructor
	// that sets state or for a class kind; such a caller passes the value to try_emplace instead
	public ref Value this[in Key inKey]
	{
		get
		{
			uint32 index;
			bool inserted = InsertKey(inKey, out index);
			ref (Key, Value) key_value = ref GetElement(index);
			if (inserted)
				key_value = (inKey, default!);
			return ref key_value.Item2;
		}
	}

	// Port: the Args of the source are the value; the rvalue overload of the key is the same overload
	public (iterator, bool) try_emplace(in Key inKey, Value inValue)
	{
		uint32 index;
		bool inserted = InsertKey(inKey, out index);
		if (inserted)
			GetElement(index) = (inKey, inValue);
		return (new iterator(this, index), inserted);
	}

	// Const version of find: Base.find

	/// <summary>
	/// Non-const version of find
	/// </summary>
	public new iterator find(in Key inKey)
	{
		const_iterator it = base.find(inKey);
		return new iterator(this, it.mIndex);
	}
}

/// <summary>
/// UnorderedMap with the source's default Hash and KeyEqual arguments (UnorderedMapFwd.h)
/// </summary>
// Port: C# has no default type arguments, so the two argument form is its own type
public class UnorderedMap<Key, Value> : UnorderedMap<Key, Value, DefaultHash<Key>, DefaultKeyEqual<Key>>
{
	public UnorderedMap()
	{
	}

	public UnorderedMap(UnorderedMap<Key, Value> inRHS) : base(inRHS)
	{
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Threading;

namespace Nolt;

/// <summary>
/// ID of a character. Used primarily to identify deleted characters and to sort deterministically.
/// </summary>
public struct CharacterID : IHashable
{
	/// <summary>
	/// The value for an invalid character ID
	/// </summary>
	public const uint32 InvalidCharacterID = 0xffffffff;

	/// <summary>
	/// Construct invalid character ID
	/// </summary>
	public CharacterID()
	{
		_id = InvalidCharacterID;
	}

	/// <summary>
	/// Construct with specific value, make sure you don't use the same value twice!
	/// </summary>
	public CharacterID(uint32 id)
	{
		_id = id;
	}

	/// <summary>
	/// Get the numeric value of the ID
	/// </summary>
	public readonly uint32 GetValue() => _id;

	/// <summary>
	/// Check if the ID is valid
	/// </summary>
	public readonly bool IsInvalid() => _id == InvalidCharacterID;

	/// <summary>
	/// Equals check
	/// </summary>
	public static bool operator ==(in CharacterID lhs, in CharacterID rhs) => lhs._id == rhs._id;

	/// <summary>
	/// Not equals check
	/// </summary>
	public static bool operator !=(in CharacterID lhs, in CharacterID rhs) => lhs._id != rhs._id;

	/// <summary>
	/// Smaller than operator, can be used for sorting characters
	/// </summary>
	public static bool operator <(in CharacterID lhs, in CharacterID rhs) => lhs._id < rhs._id;

	/// <summary>
	/// Greater than operator, can be used for sorting characters
	/// </summary>
	public static bool operator >(in CharacterID lhs, in CharacterID rhs) => lhs._id > rhs._id;

	public override readonly bool Equals(object obj) => obj is CharacterID other && this == other;

	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Get the hash for this character ID
	/// </summary>
	public readonly uint64 GetHash() => Hash(_id);

	/// <summary>
	/// Generate the next available character ID
	/// </summary>
	public static CharacterID sNextCharacterID()
	{
		for (;;)
		{
			uint32 next = Interlocked.Add(ref s_nextID, 1) - 1;
			if (next != InvalidCharacterID)
				return new CharacterID(next);
		}
	}

	/// <summary>
	/// Set the next available character ID, can be used after destroying all character to prepare for a second deterministic run
	/// </summary>
	public static void sSetNextCharacterID(uint32 nextValue = 1) => Volatile.Write(ref s_nextID, nextValue);

	/// <summary>
	/// Next character ID to be assigned
	/// </summary>
	private static uint32 s_nextID = 1;

	/// <summary>
	/// ID value
	/// </summary>
	private readonly uint32 _id;
}

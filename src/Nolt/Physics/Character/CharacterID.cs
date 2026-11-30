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
	public const uint32 cInvalidCharacterID = 0xffffffff;

	/// <summary>
	/// Construct invalid character ID
	/// </summary>
	public CharacterID()
	{
		mID = cInvalidCharacterID;
	}

	/// <summary>
	/// Construct with specific value, make sure you don't use the same value twice!
	/// </summary>
	public CharacterID(uint32 inID)
	{
		mID = inID;
	}

	/// <summary>
	/// Get the numeric value of the ID
	/// </summary>
	public readonly uint32 GetValue()
	{
		return mID;
	}

	/// <summary>
	/// Check if the ID is valid
	/// </summary>
	public readonly bool IsInvalid()
	{
		return mID == cInvalidCharacterID;
	}

	/// <summary>
	/// Equals check
	/// </summary>
	public static bool operator ==(in CharacterID inLHS, in CharacterID inRHS)
	{
		return inLHS.mID == inRHS.mID;
	}

	/// <summary>
	/// Not equals check
	/// </summary>
	public static bool operator !=(in CharacterID inLHS, in CharacterID inRHS)
	{
		return inLHS.mID != inRHS.mID;
	}

	/// <summary>
	/// Smaller than operator, can be used for sorting characters
	/// </summary>
	public static bool operator <(in CharacterID inLHS, in CharacterID inRHS)
	{
		return inLHS.mID < inRHS.mID;
	}

	/// <summary>
	/// Greater than operator, can be used for sorting characters
	/// </summary>
	public static bool operator >(in CharacterID inLHS, in CharacterID inRHS)
	{
		return inLHS.mID > inRHS.mID;
	}

	public override readonly bool Equals(object obj)
	{
		return obj is CharacterID other && this == other;
	}

	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>
	/// Get the hash for this character ID
	/// </summary>
	public readonly uint64 GetHash()
	{
		return Hash(mID);
	}

	/// <summary>
	/// Generate the next available character ID
	/// </summary>
	public static CharacterID sNextCharacterID()
	{
		for (;;)
		{
			uint32 next = Interlocked.Add(ref sNextID, 1) - 1;
			if (next != cInvalidCharacterID)
				return new CharacterID(next);
		}
	}

	/// <summary>
	/// Set the next available character ID, can be used after destroying all character to prepare for a second deterministic run
	/// </summary>
	public static void sSetNextCharacterID(uint32 inNextValue = 1)
	{
		Volatile.Write(ref sNextID, inNextValue);
	}

	/// <summary>
	/// Next character ID to be assigned
	/// </summary>
	private static uint32 sNextID = 1;

	/// <summary>
	/// ID value
	/// </summary>
	private readonly uint32 mID;
}

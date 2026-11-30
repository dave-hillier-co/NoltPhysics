// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// ID of a body. This is a way of reasoning about bodies in a multithreaded simulation while avoiding race conditions.
/// </summary>
public struct BodyID : IHashable, IEquatable<BodyID>
{
	/// <summary>
	/// The value for an invalid body ID
	/// </summary>
	public const uint32 cInvalidBodyID = 0xffffffff;

	/// <summary>
	/// This bit is used by the broadphase
	/// </summary>
	public const uint32 cBroadPhaseBit = 0x80000000;

	/// <summary>
	/// Maximum value for body index (also the maximum amount of bodies supported - 1)
	/// </summary>
	public const uint32 cMaxBodyIndex = 0x7fffff;

	/// <summary>
	/// Maximum value for the sequence number
	/// </summary>
	public const uint8 cMaxSequenceNumber = 0xff;

	/// <summary>
	/// Number of bits to shift to get the sequence number
	/// </summary>
	public const uint cSequenceNumberShift = 23;

	/// <summary>
	/// Construct invalid body ID
	/// </summary>
	public BodyID()
	{
		mID = cInvalidBodyID;
	}

	/// <summary>
	/// Construct from index and sequence number combined in a single uint32 (use with care!)
	/// </summary>
	public BodyID(uint32 inID)
	{
		mID = inID;
		JPH.Assert((inID & cBroadPhaseBit) == 0 || inID == cInvalidBodyID); // Check bit used by broadphase
	}

	/// <summary>
	/// Construct from index and sequence number
	/// </summary>
	public BodyID(uint32 inID, uint8 inSequenceNumber)
	{
		mID = ((uint32)inSequenceNumber << (int)cSequenceNumberShift) | inID;
		JPH.Assert(inID <= cMaxBodyIndex); // Should not overlap with broadphase bit or sequence number
	}

	/// <summary>
	/// Get index in body array
	/// </summary>
	public readonly uint32 GetIndex()
	{
		return mID & cMaxBodyIndex;
	}

	/// <summary>
	/// Get sequence number of body.
	/// The sequence number can be used to check if a body ID with the same body index has been reused by another body.
	/// It is mainly used in multi threaded situations where a body is removed and its body index is immediately reused by a body created from another thread.
	/// Functions querying the broadphase can (after acquiring a body lock) detect that the body has been removed (we assume that this won't happen more than 128 times in a row).
	/// </summary>
	public readonly uint8 GetSequenceNumber()
	{
		return (uint8)(mID >> (int)cSequenceNumberShift);
	}

	/// <summary>
	/// Returns the index and sequence number combined in an uint32
	/// </summary>
	public readonly uint32 GetIndexAndSequenceNumber()
	{
		return mID;
	}

	/// <summary>
	/// Check if the ID is valid
	/// </summary>
	public readonly bool IsInvalid()
	{
		return mID == cInvalidBodyID;
	}

	/// <summary>
	/// Equals check
	/// </summary>
	public static bool operator ==(in BodyID inLHS, in BodyID inRHS)
	{
		return inLHS.mID == inRHS.mID;
	}

	/// <summary>
	/// Not equals check
	/// </summary>
	public static bool operator !=(in BodyID inLHS, in BodyID inRHS)
	{
		return inLHS.mID != inRHS.mID;
	}

	/// <summary>
	/// Equals check for object
	/// </summary>
	public override readonly bool Equals(object obj)
	{
		return obj is BodyID other && this == other;
	}

	// Port: so that the hash table's default KeyEqual compares without boxing
	public readonly bool Equals(BodyID inRHS)
	{
		return this == inRHS;
	}

	/// <summary>
	/// Hash code for use in hash containers
	/// </summary>
	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>
	/// Smaller than operator, can be used for sorting bodies
	/// </summary>
	public static bool operator <(in BodyID inLHS, in BodyID inRHS)
	{
		return inLHS.mID < inRHS.mID;
	}

	/// <summary>
	/// Greater than operator, can be used for sorting bodies
	/// </summary>
	public static bool operator >(in BodyID inLHS, in BodyID inRHS)
	{
		return inLHS.mID > inRHS.mID;
	}

	private readonly uint32 mID;

	public readonly uint64 GetHash() { return HashCombineArgs(GetIndexAndSequenceNumber()); }
}

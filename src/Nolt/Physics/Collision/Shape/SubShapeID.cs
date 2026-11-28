// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;

namespace Nolt;

/// <summary>
/// @brief A sub shape id contains a path to an element (usually a triangle or other primitive type) of a compound shape
///
/// Each sub shape knows how many bits it needs to encode its ID, so knows how many bits to take from the sub shape ID.
///
/// For example:
/// * We have a CompoundShape A with 5 child shapes (identify sub shape using 3 bits AAA)
/// * One of its child shapes is CompoundShape B which has 3 child shapes (identify sub shape using 2 bits BB)
/// * One of its child shapes is MeshShape C which contains enough triangles to need 7 bits to identify a triangle (identify sub shape using 7 bits CCCCCCC, note that MeshShape is block based and sorts triangles spatially, you can't assume that the first triangle will have bit pattern 0000000).
///
/// The bit pattern of the sub shape ID to identify a triangle in MeshShape C will then be CCCCCCCBBAAA.
///
/// A sub shape ID will become invalid when the structure of the shape changes. For example, if a child shape is removed from a compound shape, the sub shape ID will no longer be valid.
/// This can be a problem when caching sub shape IDs from one frame to the next. See comments at ContactListener::OnContactPersisted / OnContactRemoved.
/// </summary>
public struct SubShapeID
{
	/// <summary>
	/// Underlying storage type
	/// </summary>
	// using Type = uint32;

	/// <summary>
	/// Type that is bigger than the underlying storage type for operations that would otherwise overflow
	/// </summary>
	// using BiggerType = uint64;

	// static_assert(sizeof(BiggerType) > sizeof(Type), "The calculation below assumes BiggerType is a bigger type than Type");

	/// <summary>
	/// How many bits we can store in this ID
	/// </summary>
	public const uint MaxBits = 8 * 4;

	/// <summary>
	/// Constructor
	/// </summary>
	public SubShapeID()
	{
	}

	/// <summary>
	/// Get the next id in the chain of ids (pops parents before children)
	/// </summary>
	public readonly uint32 PopID(uint inBits, out SubShapeID outRemainder)
	{
		uint32 mask_bits = (uint32)(((uint64)1 << (int)inBits) - 1);
		uint32 fill_bits = (uint32)((uint64)cEmpty << (int)(MaxBits - inBits)); // Fill left side bits with 1 so that if there's no remainder all bits will be set, note that we do this using a BiggerType since on intel 0xffffffff << 32 == 0xffffffff
		uint32 v = mValue & mask_bits;
		outRemainder = new SubShapeID((uint32)((uint64)mValue >> (int)inBits) | fill_bits);
		return v;
	}

	/// <summary>
	/// Get the value of the path to the sub shape ID
	/// </summary>
	public readonly uint32 GetValue()
	{
		return mValue;
	}

	/// <summary>
	/// Set the value of the sub shape ID (use with care!)
	/// </summary>
	public void SetValue(uint32 inValue)
	{
		mValue = inValue;
	}

	/// <summary>
	/// Check if there is any bits of subshape ID left.
	/// Note that this is not a 100% guarantee as the subshape ID could consist of all 1 bits. Use for asserts only.
	/// </summary>
	public readonly bool IsEmpty()
	{
		return mValue == cEmpty;
	}

	/// <summary>
	/// Check equal
	/// </summary>
	public static bool operator ==(in SubShapeID inLHS, in SubShapeID inRHS)
	{
		return inLHS.mValue == inRHS.mValue;
	}

	/// <summary>
	/// Check not-equal
	/// </summary>
	public static bool operator !=(in SubShapeID inLHS, in SubShapeID inRHS)
	{
		return inLHS.mValue != inRHS.mValue;
	}

	public override bool Equals(object obj)
	{
		return obj is SubShapeID other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// An empty SubShapeID has all bits set
	/// </summary>
	internal const uint32 cEmpty = ~(uint32)0;

	/// <summary>
	/// Constructor
	/// </summary>
	internal SubShapeID(in uint32 inValue)
	{
		mValue = inValue;
	}

	/// <summary>
	/// Adds an id at a particular position in the chain
	/// (this should really only be called by the SubShapeIDCreator)
	/// </summary>
	// Port: small function defined in the class body in the source (inline there); a separate frame under Native AOT in the mesh triangle walk
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	internal void PushID(uint32 inValue, uint inFirstBit, uint inBits)
	{
		// First clear the bits
		mValue &= ~((uint32)(((uint64)1 << (int)inBits) - 1) << (int)inFirstBit);

		// Then set them to the new value
		mValue |= inValue << (int)inFirstBit;
	}

	internal uint32 mValue = cEmpty;
}

/// <summary>
/// A sub shape id creator can be used to create a new sub shape id by recursing through the shape
/// hierarchy and pushing new ID's onto the chain
/// </summary>
public struct SubShapeIDCreator
{
	public SubShapeIDCreator()
	{
	}

	/// <summary>
	/// Add a new id to the chain of id's and return it
	/// </summary>
	// Port: small function defined in the class body in the source (inline there); a separate frame under Native AOT in the mesh triangle walk
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public readonly SubShapeIDCreator PushID(uint inValue, uint inBits)
	{
		JPH.Assert(inValue < ((uint64)1 << (int)inBits));
		SubShapeIDCreator copy = this;
		copy.mID.PushID(inValue, mCurrentBit, inBits);
		copy.mCurrentBit += inBits;
		JPH.Assert(copy.mCurrentBit <= SubShapeID.MaxBits);
		return copy;
	}

	// Get the resulting sub shape ID
	public readonly SubShapeID GetID()
	{
		return mID;
	}

	/// <summary>
	/// Get the number of bits that have been written to the sub shape ID so far
	/// </summary>
	public readonly uint GetNumBitsWritten()
	{
		return mCurrentBit;
	}

	private SubShapeID mID = new SubShapeID();
	private uint mCurrentBit = 0;
}

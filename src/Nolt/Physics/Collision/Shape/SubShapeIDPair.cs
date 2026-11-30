// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A pair of bodies and their sub shape ID's. Can be used as a key in a map to find a contact point.
/// </summary>
public struct SubShapeIDPair : IEquatable<SubShapeIDPair>, IHashable
{
	/// <summary>Constructor</summary>
	public SubShapeIDPair(in BodyID inBody1ID, in SubShapeID inSubShapeID1, in BodyID inBody2ID, in SubShapeID inSubShapeID2)
	{
		mBody1ID = inBody1ID;
		mSubShapeID1 = inSubShapeID1;
		mBody2ID = inBody2ID;
		mSubShapeID2 = inSubShapeID2;
	}

	/// <summary>Equality operator</summary>
	public static bool operator ==(in SubShapeIDPair inLHS, in SubShapeIDPair inRHS)
	{
		// return UVec4::sLoadInt4(reinterpret_cast<const uint32 *>(this)) == UVec4::sLoadInt4(reinterpret_cast<const uint32 *>(&inRHS));
		// Port: two 64 bit compares of the same 16 bytes; the UVec4 compare went through a stack copy of both keys and a lane mask reduction
		ref byte lhs = ref Unsafe.As<SubShapeIDPair, byte>(ref Unsafe.AsRef(in inLHS));
		ref byte rhs = ref Unsafe.As<SubShapeIDPair, byte>(ref Unsafe.AsRef(in inRHS));
		return ((Unsafe.ReadUnaligned<uint64>(ref lhs) ^ Unsafe.ReadUnaligned<uint64>(ref rhs)) | (Unsafe.ReadUnaligned<uint64>(ref Unsafe.Add(ref lhs, 8)) ^ Unsafe.ReadUnaligned<uint64>(ref Unsafe.Add(ref rhs, 8)))) == 0;
	}

	public static bool operator !=(in SubShapeIDPair inLHS, in SubShapeIDPair inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override readonly bool Equals(object obj)
	{
		return obj is SubShapeIDPair other && this == other;
	}

	// Required by C#: not in the source. LockFreeHashMap compares keys through EqualityComparer<Key>.Default, which boxes both keys per compare unless the key implements IEquatable<Key>
	public readonly bool Equals(SubShapeIDPair inRHS)
	{
		return this == inRHS;
	}

	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>Less than operator, used to consistently order contact points for a deterministic simulation</summary>
	public static bool operator <(in SubShapeIDPair inLHS, in SubShapeIDPair inRHS)
	{
		if (inLHS.mBody1ID != inRHS.mBody1ID)
			return inLHS.mBody1ID < inRHS.mBody1ID;

		if (inLHS.mSubShapeID1.GetValue() != inRHS.mSubShapeID1.GetValue())
			return inLHS.mSubShapeID1.GetValue() < inRHS.mSubShapeID1.GetValue();

		if (inLHS.mBody2ID != inRHS.mBody2ID)
			return inLHS.mBody2ID < inRHS.mBody2ID;

		return inLHS.mSubShapeID2.GetValue() < inRHS.mSubShapeID2.GetValue();
	}

	// Required by C#: not in the source
	public static bool operator >(in SubShapeIDPair inLHS, in SubShapeIDPair inRHS)
	{
		return inRHS < inLHS;
	}

	public readonly BodyID GetBody1ID()
	{
		return mBody1ID;
	}

	public readonly SubShapeID GetSubShapeID1()
	{
		return mSubShapeID1;
	}

	public readonly BodyID GetBody2ID()
	{
		return mBody2ID;
	}

	public readonly SubShapeID GetSubShapeID2()
	{
		return mSubShapeID2;
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint64 GetHash()
	{
		// Port: HashBytes(this, sizeof(SubShapeIDPair)) with the 16 byte loop unrolled over two 64 bit loads (little endian: byte i of
		// the struct is byte i of the load). Same FNV-1a steps in the same order. The span loop copied the key to the stack and
		// ran a counted loop, where clang unrolls it.
		ref byte data = ref Unsafe.As<SubShapeIDPair, byte>(ref Unsafe.AsRef(in this));
		uint64 lo = Unsafe.ReadUnaligned<uint64>(ref data);
		uint64 hi = Unsafe.ReadUnaligned<uint64>(ref Unsafe.Add(ref data, 8));
		uint64 hash = 0xcbf29ce484222325UL;
		hash = (hash ^ (uint64)(byte)(lo)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(lo >> 8)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(lo >> 16)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(lo >> 24)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(lo >> 32)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(lo >> 40)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(lo >> 48)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(lo >> 56)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi >> 8)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi >> 16)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi >> 24)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi >> 32)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi >> 40)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi >> 48)) * 0x100000001b3UL;
		hash = (hash ^ (uint64)(byte)(hi >> 56)) * 0x100000001b3UL;
		return hash;
	}

	private BodyID mBody1ID = new();
	private SubShapeID mSubShapeID1;
	private BodyID mBody2ID = new();
	private SubShapeID mSubShapeID2;
}

// static_assert(sizeof(SubShapeIDPair) == 16, "Unexpected size");
// static_assert(alignof(SubShapeIDPair) == 4, "Assuming 4 byte aligned");

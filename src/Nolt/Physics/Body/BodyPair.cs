// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Structure that holds a body pair
/// </summary>
public struct BodyPair : IEquatable<BodyPair>, IHashable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public BodyPair(BodyID a, BodyID b)
	{
		mBodyA = a;
		mBodyB = b;
	}

	/// <summary>
	/// Equals operator
	/// </summary>
	public static bool operator ==(in BodyPair lhs, in BodyPair rhs) => Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in lhs)) == Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in rhs));

	// Required by C#: not in the source
	public static bool operator !=(in BodyPair lhs, in BodyPair rhs) => !(lhs == rhs);

	// Required by C#: not in the source
	public override readonly bool Equals(object? obj) => obj is BodyPair other && this == other;

	// Required by C#: not in the source. LockFreeHashMap compares keys through EqualityComparer<Key>.Default, which boxes both keys per compare unless the key implements IEquatable<Key>
	public readonly bool Equals(BodyPair rhs) => this == rhs;

	// Required by C#: not in the source
	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Smaller than operator, used for consistently ordering body pairs
	/// </summary>
	public static bool operator <(in BodyPair lhs, in BodyPair rhs) => Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in lhs)) < Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in rhs));

	// Required by C#: not in the source
	public static bool operator >(in BodyPair lhs, in BodyPair rhs) => rhs < lhs;

	/// <summary>
	/// Get the hash value of this object
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint64 GetHash() => Hash64(Unsafe.As<BodyPair, uint64>(ref Unsafe.AsRef(in this)));

	public BodyID mBodyA = new();
	public BodyID mBodyB = new();
}

// static_assert(sizeof(BodyPair) == sizeof(uint64), "Mismatch in class size");

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Text;

namespace Nolt;

// Hand-written unit. The hash functions are bit-identical to the C++ (they reach binary state through
// RTTI::GetHash and decide mutex and map slots). All arithmetic is unchecked uint64. Values are hashed
// as little-endian memory images, as on every platform Jolt supports.
//
// The C++ Hash<T> template and its specialisations have no C# form. The generic entry point is
// Hash<T>(T inValue), which reproduces each specialisation:
//   float, double              Hash<float>, Hash<double> (-0 is converted to +0 first)
//   string                     Hash<const char *>, Hash<std::string_view>, Hash<String>: FNV-1a over the UTF-8 bytes
//   char                       Hash<char>: the single byte (uint8)c
//   int, uint32, uint64        JPH_DEFINE_TRIVIAL_HASH: FNV-1a over the little-endian bytes of the value
//   any other T                the fallback Hash<T>: calls inValue.GetHash(), which T has by implementing IHashable
// There is no Hash<T *>: the address of a managed reference has no stable value.

/// <summary>
/// A type that has the uint64 GetHash() member the source's fallback Hash<T> calls (JPH_MAKE_HASHABLE and the hand-written
/// GetHash members). Hash<T> reaches it through this interface, so the call is resolved when the code is compiled.
/// </summary>
public interface IHashable
{
	uint64 GetHash();
}

public static partial class JPH
{
	private const uint64 HashCombine_FNVOffsetBasis = 0xcbf29ce484222325UL;
	private const uint64 HashCombine_FNVPrime = 0x100000001b3UL;

	/// Implements the FNV-1a hash algorithm
	/// @see https://en.wikipedia.org/wiki/Fowler%E2%80%93Noll%E2%80%93Vo_hash_function
	/// @param inData Data block of bytes (its length is the number of bytes)
	/// @param inSeed Seed of the hash (can be used to pass in the hash of a previous operation, otherwise leave default)
	/// @return Hash
	public static uint64 HashBytes(ReadOnlySpan<byte> inData, uint64 inSeed = 0xcbf29ce484222325UL)
	{
		uint64 hash = inSeed;
		for (int i = 0; i < inData.Length; ++i)
		{
			hash ^= (uint64)inData[i];
			hash *= 0x100000001b3UL;
		}
		return hash;
	}

	/// As above for a block of memory given as pointer and size, as the source passes it
	public static unsafe uint64 HashBytes(void* inData, uint inSize, uint64 inSeed = 0xcbf29ce484222325UL)
	{
		return HashBytes(new ReadOnlySpan<byte>(inData, (int)inSize), inSeed);
	}

	/// Hash the memory image of a value (the source's HashBytes(&value, sizeof(value)) and HashBytes(this, sizeof(Type))).
	/// The result depends on the field layout of T, so it is only bit-identical to the source for types with the source's layout.
	public static uint64 HashBytes<T>(in T inValue, uint64 inSeed = 0xcbf29ce484222325UL) where T : unmanaged
	{
		return HashBytes(MemoryMarshal.AsBytes(new ReadOnlySpan<T>(in inValue)), inSeed);
	}

	/// Calculate the FNV-1a hash of inString (hashed as UTF-8 bytes, zero extended: identical to the source for ASCII).
	/// @see https://en.wikipedia.org/wiki/Fowler%E2%80%93Noll%E2%80%93Vo_hash_function
	public static uint64 HashString(string inString, uint64 inSeed = 0xcbf29ce484222325UL)
	{
		uint64 hash = inSeed;

		bool ascii = true;
		foreach (char c in inString)
			if (c >= 0x80)
			{
				ascii = false;
				break;
			}

		if (ascii)
		{
			foreach (char c in inString)
			{
				hash ^= (uint64)c;
				hash *= 0x100000001b3UL;
			}
			return hash;
		}

		return HashBytes(Encoding.UTF8.GetBytes(inString), inSeed);
	}

	/// A 64 bit hash function by Thomas Wang, Jan 1997
	/// See: http://web.archive.org/web/20071223173210/http://www.concentric.net/~Ttwang/tech/inthash.htm
	/// @param inValue Value to hash
	/// @return Hash
	// Port: the source inlines this into its callers; as a call its dependent chain cannot overlap the surrounding work
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public static uint64 Hash64(uint64 inValue)
	{
		uint64 hash = inValue;
		hash = (~hash) + (hash << 21); // hash = (hash << 21) - hash - 1;
		hash = hash ^ (hash >> 24);
		hash = (hash + (hash << 3)) + (hash << 8); // hash * 265
		hash = hash ^ (hash >> 14);
		hash = (hash + (hash << 2)) + (hash << 4); // hash * 21
		hash = hash ^ (hash >> 28);
		hash = hash + (hash << 31);
		return hash;
	}

	/// The fallback Hash<T> (calls GetHash() on the value) and all its specialisations, see the comment at the top of this file
	public static uint64 Hash<T>(T inValue)
	{
		if (typeof(T) == typeof(float))
		{
			float v = Unsafe.As<T, float>(ref inValue);
			float value = v == 0.0f ? 0.0f : v; // Convert -0.0f to 0.0f
			return HashBytes(in value);
		}
		if (typeof(T) == typeof(double))
		{
			double v = Unsafe.As<T, double>(ref inValue);
			double value = v == 0.0 ? 0.0 : v; // Convert -0.0 to 0.0
			return HashBytes(in value);
		}
		if (typeof(T) == typeof(string))
		{
			string? s = Unsafe.As<string?>((object?)inValue);
			return HashString(s ?? "");
		}
		if (typeof(T) == typeof(char))
		{
			byte value = (byte)Unsafe.As<T, char>(ref inValue);
			return HashBytes(in value);
		}
		if (typeof(T) == typeof(int))
			return HashBytes(in Unsafe.As<T, int>(ref inValue));
		if (typeof(T) == typeof(uint32))
			return HashBytes(in Unsafe.As<T, uint32>(ref inValue));
		if (typeof(T) == typeof(uint64))
			return HashBytes(in Unsafe.As<T, uint64>(ref inValue));

		// For a struct T the type test is a constant of the instantiation and the interface call is devirtualised with the box removed,
		// so this is a direct call of T.GetHash() on a copy of the value
		if (inValue is IHashable)
			return ((IHashable)inValue).GetHash();

		throw new NotSupportedException(typeof(T).Name + " has no Hash specialisation and does not implement IHashable");
	}

	/// Helper function that hashes a single value into ioSeed
	/// Based on https://github.com/jonmaiga/mx3 by Jon Maiga
	public static void HashCombine<T>(ref uint64 ioSeed, in T inValue)
	{
		const uint64 c = 0xbea225f9eb34556dUL;

		uint64 h = ioSeed;
		uint64 x = Hash(inValue);

		// See: https://github.com/jonmaiga/mx3/blob/master/mx3.h
		// mix_stream(h, x)
		x *= c;
		x ^= x >> 39;
		h += x * c;
		h *= c;

		// mix(h)
		h ^= h >> 32;
		h *= c;
		h ^= h >> 29;
		h *= c;
		h ^= h >> 32;
		h *= c;
		h ^= h >> 29;

		ioSeed = h;
	}

	/// Hash combiner to use a custom struct in an unordered map or set
	///
	/// Usage (see JPH_MAKE_HASHABLE, which becomes a GetHash member):
	///
	///		public uint64 GetHash() { return HashCombineArgs(key1, key2, key3); }
	public static uint64 HashCombineArgs<T1>(T1 inFirstValue)
	{
		// Prime the seed by hashing the first value
		uint64 seed = Hash(inFirstValue);
		return seed;
	}

	public static uint64 HashCombineArgs<T1, T2>(T1 inFirstValue, T2 inValue2)
	{
		uint64 seed = Hash(inFirstValue);
		HashCombine(ref seed, inValue2);
		return seed;
	}

	public static uint64 HashCombineArgs<T1, T2, T3>(T1 inFirstValue, T2 inValue2, T3 inValue3)
	{
		uint64 seed = Hash(inFirstValue);
		HashCombine(ref seed, inValue2);
		HashCombine(ref seed, inValue3);
		return seed;
	}

	public static uint64 HashCombineArgs<T1, T2, T3, T4>(T1 inFirstValue, T2 inValue2, T3 inValue3, T4 inValue4)
	{
		uint64 seed = Hash(inFirstValue);
		HashCombine(ref seed, inValue2);
		HashCombine(ref seed, inValue3);
		HashCombine(ref seed, inValue4);
		return seed;
	}

	public static uint64 HashCombineArgs<T1, T2, T3, T4, T5>(T1 inFirstValue, T2 inValue2, T3 inValue3, T4 inValue4, T5 inValue5)
	{
		uint64 seed = Hash(inFirstValue);
		HashCombine(ref seed, inValue2);
		HashCombine(ref seed, inValue3);
		HashCombine(ref seed, inValue4);
		HashCombine(ref seed, inValue5);
		return seed;
	}

	public static uint64 HashCombineArgs<T1, T2, T3, T4, T5, T6>(T1 inFirstValue, T2 inValue2, T3 inValue3, T4 inValue4, T5 inValue5, T6 inValue6)
	{
		uint64 seed = Hash(inFirstValue);
		HashCombine(ref seed, inValue2);
		HashCombine(ref seed, inValue3);
		HashCombine(ref seed, inValue4);
		HashCombine(ref seed, inValue5);
		HashCombine(ref seed, inValue6);
		return seed;
	}

	public static uint64 HashCombineArgs<T1, T2, T3, T4, T5, T6, T7>(T1 inFirstValue, T2 inValue2, T3 inValue3, T4 inValue4, T5 inValue5, T6 inValue6, T7 inValue7)
	{
		uint64 seed = Hash(inFirstValue);
		HashCombine(ref seed, inValue2);
		HashCombine(ref seed, inValue3);
		HashCombine(ref seed, inValue4);
		HashCombine(ref seed, inValue5);
		HashCombine(ref seed, inValue6);
		HashCombine(ref seed, inValue7);
		return seed;
	}

	public static uint64 HashCombineArgs<T1, T2, T3, T4, T5, T6, T7, T8>(T1 inFirstValue, T2 inValue2, T3 inValue3, T4 inValue4, T5 inValue5, T6 inValue6, T7 inValue7, T8 inValue8)
	{
		uint64 seed = Hash(inFirstValue);
		HashCombine(ref seed, inValue2);
		HashCombine(ref seed, inValue3);
		HashCombine(ref seed, inValue4);
		HashCombine(ref seed, inValue5);
		HashCombine(ref seed, inValue6);
		HashCombine(ref seed, inValue7);
		HashCombine(ref seed, inValue8);
		return seed;
	}

	// JPH_DEFINE_TRIVIAL_HASH, JPH_MAKE_HASH_STRUCT, JPH_MAKE_STD_HASH and JPH_MAKE_HASHABLE have no C# form: see the macro rule.
}

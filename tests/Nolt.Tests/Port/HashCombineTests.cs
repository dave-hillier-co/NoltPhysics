using System;
using System.Collections.Generic;

namespace Nolt.Tests;

public class HashCombineTests
{
	[Fact]
	public void TestHashBytes()
	{
		Xunit.Assert.Equal(2733878766136413408UL, HashBytes("This is a test"u8));
	}

	[Fact]
	public void TestHashString()
	{
		Xunit.Assert.Equal(2733878766136413408UL, HashString("This is a test"));
	}

	[Fact]
	public void TestHashStruct()
	{
		Xunit.Assert.Equal(2733878766136413408UL, Hash("This is a test"));
		Xunit.Assert.Equal(2733878766136413408UL, Hash<string>("This is a test"));
	}

	[Fact]
	public void TestHashCombine()
	{
		int val1 = 0;
		uint64 val1_hash = Hash(val1);
		int val2 = 1;
		uint64 val2_hash = Hash(val2);

		// Check non-commutative
		uint64 seed1 = val1_hash;
		HashCombine(ref seed1, val2);
		uint64 seed2 = val2_hash;
		HashCombine(ref seed2, val1);
		Xunit.Assert.NotEqual(seed1, seed2);

		// Check that adding a 0 changes the hash
		uint64 seed3 = val1_hash;
		HashCombine(ref seed3, val1);
		Xunit.Assert.NotEqual(val1_hash, seed3);
	}

	// Expected values below are computed independently from the C++ algorithm

	[Fact]
	public void TrivialHashesAreFnvOverLittleEndianBytes()
	{
		Xunit.Assert.Equal(5558979605539197941UL, Hash(0));
		Xunit.Assert.Equal(12478008331234465636UL, Hash(1));
		Xunit.Assert.Equal(12478008331234465636UL, Hash(1u));
		Xunit.Assert.Equal(4029383781087845461UL, Hash(0x0123456789abcdefUL));
		Xunit.Assert.Equal(12638222384927744748UL, Hash('A'));
	}

	[Fact]
	public void FloatAndDoubleHashes()
	{
		Xunit.Assert.Equal(5436486313599315864UL, Hash(1.0f));
		Xunit.Assert.Equal(12158065543832551521UL, Hash(2.5));
		// -0 hashes as +0, which is the 4 zero bytes, equal to Hash(0)
		Xunit.Assert.Equal(Hash(0.0f), Hash(-0.0f));
		Xunit.Assert.Equal(5558979605539197941UL, Hash(-0.0f));
		Xunit.Assert.Equal(Hash(0.0), Hash(-0.0));
	}

	[Fact]
	public void HashCombineMatchesMx3()
	{
		uint64 seed = Hash(0);
		HashCombine(ref seed, 1);
		Xunit.Assert.Equal(10440734672628505188UL, seed);

		seed = Hash(1);
		HashCombine(ref seed, 0);
		Xunit.Assert.Equal(15458495208689462774UL, seed);

		seed = Hash(0);
		HashCombine(ref seed, 0);
		Xunit.Assert.Equal(6669119139534179511UL, seed);
	}

	[Fact]
	public void HashCombineArgsPrimesWithFirstAndCombinesRest()
	{
		Xunit.Assert.Equal(14779652026080443559UL, HashCombineArgs(1.0f, 2.0f, 3.0f));
		Xunit.Assert.Equal(Hash(1.0f), HashCombineArgs(1.0f));
		Xunit.Assert.Equal(10440734672628505188UL, HashCombineArgs(0, 1));
	}

	[Fact]
	public void Hash64IsThomasWang()
	{
		Xunit.Assert.Equal(8633297058295171728UL, Hash64(0));
		Xunit.Assert.Equal(6614235796240398542UL, Hash64(1));
	}

	private struct Hashable : IHashable
	{
		public float x, y, z;
		public readonly uint64 GetHash() { return HashCombineArgs(x, y, z); }
	}

	[Fact]
	public void FallbackCallsGetHash()
	{
		var h = new Hashable { x = 1.0f, y = 2.0f, z = 3.0f };
		Xunit.Assert.Equal(14779652026080443559UL, Hash(h));

		// Types without GetHash are not hashable
		Xunit.Assert.Throws<NotSupportedException>(() => Hash(new List<int>()));

		// A hashable value as a later argument of HashCombine
		uint64 seed = 5;
		HashCombine(ref seed, h);
		Xunit.Assert.Equal(4188292469219712419UL, seed); // mx3 mix of 5 with GetHash(), computed independently
	}

	[Fact]
	public void HashBytesOfValueAndPointer()
	{
		int one = 1;
		Xunit.Assert.Equal(12478008331234465636UL, HashBytes(in one));
		unsafe
		{
			Xunit.Assert.Equal(12478008331234465636UL, HashBytes(&one, 4));
		}
		Xunit.Assert.Equal(HashBytes("ab"u8), HashBytes("b"u8, HashBytes("a"u8)));
	}

	[Fact]
	public void NonAsciiStringIsHashedAsUtf8()
	{
		Xunit.Assert.Equal(HashBytes(System.Text.Encoding.UTF8.GetBytes("café")), HashString("café"));
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HashCombineTest
{
	[Fact]
	public void TestHashBytes() => CHECK(HashBytes("This is a test"u8) == 2733878766136413408UL);

	[Fact]
	public void TestHashString() => CHECK(HashString("This is a test") == 2733878766136413408UL);

	[Fact]
	public void TestHashStruct()
	{
		string charTest = "This is a test";
		CHECK(Hash(charTest) == 2733878766136413408UL);

		string strViewTest = "This is a test";
		CHECK(Hash(strViewTest) == 2733878766136413408UL);

		string strTest = "This is a test";
		CHECK(Hash(strTest) == 2733878766136413408UL);
	}

	[Fact]
	public void TestHashCombine()
	{
		int val1 = 0;
		uint64 val1Hash = Hash(val1);
		int val2 = 1;
		uint64 val2Hash = Hash(val2);

		// Check non-commutative
		uint64 seed1 = val1Hash;
		HashCombine(ref seed1, val2);
		uint64 seed2 = val2Hash;
		HashCombine(ref seed2, val1);
		CHECK(seed1 != seed2);

		// Check that adding a 0 changes the hash
		uint64 seed3 = val1Hash;
		HashCombine(ref seed3, val1);
		CHECK(seed3 != val1Hash);
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HashCombineTest
{
	[Fact]
	public void TestHashBytes()
	{
		CHECK(HashBytes("This is a test"u8) == 2733878766136413408UL);
	}

	[Fact]
	public void TestHashString()
	{
		CHECK(HashString("This is a test") == 2733878766136413408UL);
	}

	[Fact]
	public void TestHashStruct()
	{
		string char_test = "This is a test";
		CHECK(Hash(char_test) == 2733878766136413408UL);

		string str_view_test = "This is a test";
		CHECK(Hash(str_view_test) == 2733878766136413408UL);

		string str_test = "This is a test";
		CHECK(Hash(str_test) == 2733878766136413408UL);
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
		CHECK(seed1 != seed2);

		// Check that adding a 0 changes the hash
		uint64 seed3 = val1_hash;
		HashCombine(ref seed3, val1);
		CHECK(seed3 != val1_hash);
	}
}

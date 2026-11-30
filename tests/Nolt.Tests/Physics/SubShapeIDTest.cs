// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SubShapeIDTest
{
	public struct SSPair
	{
		public uint Value;
		public uint NumBits;
	}

	// using SSPairs = Array<SSPair>;  (written as List<SSPair> at every use)

	// Helper function that pushes sub shape ID's on the creator and checks that they come out again
	private static void TestPushPop(List<SSPair> pairs)
	{
		// Push all id's on the creator
		SubShapeIDCreator creator = new();
		int totalBits = 0;
		foreach (SSPair p in pairs)
		{
			creator = creator.PushID(p.Value, p.NumBits);
			totalBits += (int)p.NumBits;
		}
		CHECK(creator.GetNumBitsWritten() == totalBits);

		// Now pop all parts
		SubShapeID id = creator.GetID();
		foreach (SSPair p in pairs)
		{
			// There should be data (note there is a possibility of a false positive if the bit pattern is all 1's)
			CHECK(!id.IsEmpty());

			// Pop the part
			SubShapeID remainder;
			uint value = id.PopID(p.NumBits, out remainder);

			// Check value
			CHECK(value == p.Value);

			// Continue with the remainder
			id = remainder;
		}

		CHECK(id.IsEmpty());
	}

	[Fact]
	public void SubShapeIDTest_2()
	{
		// Test storing some values
		TestPushPop([ new SSPair { Value = 0b110101010, NumBits = 9 }, new SSPair { Value = 0b0101010101, NumBits = 10 }, new SSPair { Value = 0b10110101010, NumBits = 11 } ]);

		// Test storing some values with a different pattern
		TestPushPop([ new SSPair { Value = 0b001010101, NumBits = 9 }, new SSPair { Value = 0b1010101010, NumBits = 10 }, new SSPair { Value = 0b01001010101, NumBits = 11 } ]);

		// Test storing up to 32 bits
		TestPushPop([ new SSPair { Value = 0b10, NumBits = 2 }, new SSPair { Value = 0b1110101010, NumBits = 10 }, new SSPair { Value = 0b0101010101, NumBits = 10 }, new SSPair { Value = 0b1010101010, NumBits = 10 } ]);

		// Test storing up to 32 bits with a different pattern
		TestPushPop([ new SSPair { Value = 0b0001010101, NumBits = 10 }, new SSPair { Value = 0b1010101010, NumBits = 10 }, new SSPair { Value = 0b0101010101, NumBits = 10 }, new SSPair { Value = 0b01, NumBits = 2 } ]);

		// Test storing 0 bits
		TestPushPop([ new SSPair { Value = 0b10, NumBits = 2 }, new SSPair { Value = 0b1110101010, NumBits = 10 }, new SSPair { Value = 0, NumBits = 0 }, new SSPair { Value = 0b0101010101, NumBits = 10 }, new SSPair { Value = 0, NumBits = 0 }, new SSPair { Value = 0b1010101010, NumBits = 10 } ]);

		// Test 32 bits at once
		TestPushPop([ new SSPair { Value = 0b10101010101010101010101010101010, NumBits = 32 } ]);

		// Test 32 bits at once with a different pattern
		TestPushPop([ new SSPair { Value = 0b01010101010101010101010101010101, NumBits = 32 } ]);
	}
}

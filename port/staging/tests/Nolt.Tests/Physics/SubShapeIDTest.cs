// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SubShapeIDTest
{
	// PORT-TODO(other): The source builds SSPair values from brace lists; they are written below as object initialisers, as no rule covers aggregate initialisation of a struct without a constructor.
	public struct SSPair
	{
		public uint32 mValue;
		public uint mNumBits;
	}

	// using SSPairs = Array<SSPair>;  (written as List<SSPair> at every use)

	// Helper function that pushes sub shape ID's on the creator and checks that they come out again
	private static void TestPushPop(List<SSPair> inPairs)
	{
		// Push all id's on the creator
		SubShapeIDCreator creator = new SubShapeIDCreator();
		int total_bits = 0;
		foreach (SSPair p in inPairs)
		{
			creator = creator.PushID(p.mValue, p.mNumBits);
			total_bits += p.mNumBits;
		}
		CHECK(creator.GetNumBitsWritten() == total_bits);

		// Now pop all parts
		SubShapeID id = creator.GetID();
		foreach (SSPair p in inPairs)
		{
			// There should be data (note there is a possibility of a false positive if the bit pattern is all 1's)
			CHECK(!id.IsEmpty());

			// Pop the part
			SubShapeID remainder = new SubShapeID();
			uint32 value = id.PopID(p.mNumBits, remainder);

			// Check value
			CHECK(value == p.mValue);

			// Continue with the remainder
			id = remainder;
		}

		CHECK(id.IsEmpty());
	}

	// PORT-TODO(other): The test case name is the same as its suite class name, which C# does not allow for a member; rename once decided.
	[Fact]
	public void SubShapeIDTest()
	{
		// Test storing some values
		TestPushPop([ new SSPair { mValue = 0b110101010, mNumBits = 9 }, new SSPair { mValue = 0b0101010101, mNumBits = 10 }, new SSPair { mValue = 0b10110101010, mNumBits = 11 } ]);

		// Test storing some values with a different pattern
		TestPushPop([ new SSPair { mValue = 0b001010101, mNumBits = 9 }, new SSPair { mValue = 0b1010101010, mNumBits = 10 }, new SSPair { mValue = 0b01001010101, mNumBits = 11 } ]);

		// Test storing up to 32 bits
		TestPushPop([ new SSPair { mValue = 0b10, mNumBits = 2 }, new SSPair { mValue = 0b1110101010, mNumBits = 10 }, new SSPair { mValue = 0b0101010101, mNumBits = 10 }, new SSPair { mValue = 0b1010101010, mNumBits = 10 } ]);

		// Test storing up to 32 bits with a different pattern
		TestPushPop([ new SSPair { mValue = 0b0001010101, mNumBits = 10 }, new SSPair { mValue = 0b1010101010, mNumBits = 10 }, new SSPair { mValue = 0b0101010101, mNumBits = 10 }, new SSPair { mValue = 0b01, mNumBits = 2 } ]);

		// Test storing 0 bits
		TestPushPop([ new SSPair { mValue = 0b10, mNumBits = 2 }, new SSPair { mValue = 0b1110101010, mNumBits = 10 }, new SSPair { mValue = 0, mNumBits = 0 }, new SSPair { mValue = 0b0101010101, mNumBits = 10 }, new SSPair { mValue = 0, mNumBits = 0 }, new SSPair { mValue = 0b1010101010, mNumBits = 10 } ]);

		// Test 32 bits at once
		TestPushPop([ new SSPair { mValue = 0b10101010101010101010101010101010, mNumBits = 32 } ]);

		// Test 32 bits at once with a different pattern
		TestPushPop([ new SSPair { mValue = 0b01010101010101010101010101010101, mNumBits = 32 } ]);
	}
}

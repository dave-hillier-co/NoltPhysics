// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class StringToolsTest
{
	[Fact]
	public void TestStringFormat()
	{
		CHECK(StringFormat("Test: %d", 1234) == "Test: 1234");
	}

	[Fact]
	public void TestConvertToString()
	{
		CHECK(ConvertToString(1234) == "1234");
		CHECK(ConvertToString(-1) == "-1");
		CHECK(ConvertToString(0x7fffffffffffffffUL) == "9223372036854775807");
	}

	[Fact]
	public void StringReplace()
	{
		string value = "Hello this si si a test";
		JPH.StringReplace(ref value, "si", "is");
		CHECK(value == "Hello this is is a test");
		JPH.StringReplace(ref value, "is is", "is");
		CHECK(value == "Hello this is a test");
		JPH.StringReplace(ref value, "Hello", "Bye");
		CHECK(value == "Bye this is a test");
		JPH.StringReplace(ref value, "a test", "complete");
		CHECK(value == "Bye this is complete");
	}

	[Fact]
	public void StringToVector()
	{
		List<string> value = new List<string>();
		JPH.StringToVector("", ref value);
		CHECK(value.Count == 0);

		JPH.StringToVector("a,b,c", ref value);
		CHECK(value[0] == "a");
		CHECK(value[1] == "b");
		CHECK(value[2] == "c");

		JPH.StringToVector("a,.b,.c,", ref value, ".");
		CHECK(value[0] == "a,");
		CHECK(value[1] == "b,");
		CHECK(value[2] == "c,");
	}

	[Fact]
	public void VectorToString()
	{
		List<string> input = new List<string>();
		string value = "";
		JPH.VectorToString(input, out value);
		CHECK(value.Length == 0);

		input = ["a", "b", "c"];
		JPH.VectorToString(input, out value);
		CHECK(value == "a,b,c");

		JPH.VectorToString(input, out value, ", ");
		CHECK(value == "a, b, c");
	}

	[Fact]
	public void ToLower()
	{
		CHECK(JPH.ToLower("123 HeLlO!") == "123 hello!");
	}

	[Fact]
	public void NibbleToBinary()
	{
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0000), "0000") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0001), "0001") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0010), "0010") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0011), "0011") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0100), "0100") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0101), "0101") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0110), "0110") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b0111), "0111") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1000), "1000") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1001), "1001") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1010), "1010") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1011), "1011") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1100), "1100") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1101), "1101") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1110), "1110") == 0);
		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0b1111), "1111") == 0);

		CHECK(string.CompareOrdinal(JPH.NibbleToBinary(0xfffffff0), "0000") == 0);
	}
}

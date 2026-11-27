// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class StringToolsTest
{
	[Fact]
	public void TestFormatG()
	{
		CHECK(FormatG(0.1f, 9) == "0.100000001");
		CHECK(FormatG(0.1, 17) == "0.10000000000000001");
		CHECK(FormatG(100000, 6) == "100000");
		CHECK(FormatG(1000000, 6) == "1e+06");
		CHECK(FormatG(0.0001, 6) == "0.0001");
		CHECK(FormatG(0.00001234, 6) == "1.234e-05");
		CHECK(FormatG(-2.5, 6) == "-2.5");
		CHECK(FormatG(0, 6) == "0");
		CHECK(FormatG(1.0e100, 17) == "1e+100");
		CHECK(FormatG(double.PositiveInfinity, 9) == "inf");
		CHECK(FormatG(double.NaN, 9) == "nan");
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

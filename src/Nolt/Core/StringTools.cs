// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Formats like printf %.{inPrecision}g (invariant culture): inPrecision significant digits, exponent form for exponents
	/// below -4 or at least inPrecision, trailing zeros removed. Used where text must match the precision of the source's streams.
	/// </summary>
	public static string FormatG(double value, int precision)
	{
		if (double.IsNaN(value))
			return "nan";
		if (double.IsInfinity(value))
			return value < 0 ? "-inf" : "inf";

		if (precision == 0)
			precision = 1;

		// Round to inPrecision significant digits to find the decimal exponent, "d.ddde+XXX"
		string exponential = value.ToString("e" + (precision - 1), CultureInfo.InvariantCulture);
		int e = exponential.IndexOf('e');
		int exponent = int.Parse(exponential.AsSpan(e + 1), NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture);

		if (exponent < -4 || exponent >= precision)
		{
			string mantissa = exponential.Substring(0, e);
			if (mantissa.Contains('.'))
				mantissa = mantissa.TrimEnd('0').TrimEnd('.');
			return $"{mantissa}e{(exponent < 0 ? '-' : '+')}{Math.Abs(exponent):00}";
		}

		string fixedPoint = value.ToString("F" + (precision - 1 - exponent), CultureInfo.InvariantCulture);
		return fixedPoint.Contains('.') ? fixedPoint.TrimEnd('0').TrimEnd('.') : fixedPoint;
	}

	/// <summary>
	/// Convert type to string
	/// </summary>
	public static string ConvertToString<T>(in T value)
	{
		// using OStringStream = std::basic_ostringstream<char, std::char_traits<char>, STLAllocator<char>>;
		StringBuilder oss = new();
		oss.Append(CultureInfo.InvariantCulture, $"{value}");
		return oss.ToString();
	}

	/// <summary>
	/// Replace substring with other string
	/// </summary>
	public static void StringReplace(ref string ioString, string search, string replace)
	{
		int index = 0;
		for (;;)
		{
			index = ioString.IndexOf(search, index, StringComparison.Ordinal);
			if (index == -1)
				break;

			ioString = ioString.Substring(0, index) + replace + ioString.Substring(index + search.Length);

			index += replace.Length;
		}
	}

	/// <summary>
	/// Convert a delimited string to an array of strings
	/// </summary>
	public static void StringToVector(string inString, ref List<string> vector, string delimiter = ",", bool clearVector = true)
	{
		JPH.Assert(delimiter.Length > 0);

		// Ensure vector empty
		if (clearVector)
			vector.Clear();

		// No string? no elements
		if (inString.Length == 0)
			return;

		// Start with initial string
		string s = inString;

		// Add to vector while we have a delimiter
		int i;
		while (s.Length != 0 && (i = s.IndexOf(delimiter, StringComparison.Ordinal)) != -1)
		{
			vector.Add(s.Substring(0, i));
			s = s.Substring(i + delimiter.Length);
		}

		// Add final element
		vector.Add(s);
	}

	/// <summary>
	/// Convert an array strings to a delimited string
	/// </summary>
	public static void VectorToString(List<string> vector, out string outString, string delimiter = ",")
	{
		// Ensure string empty
		outString = "";

		foreach (string s in vector)
		{
			// Add delimiter if not first element
			if (outString.Length != 0)
				outString += delimiter;

			// Add element
			outString += s;
		}
	}

	/// <summary>
	/// Convert a string to lower case
	/// </summary>
	public static string ToLower(string inString)
	{
		string @out = "";
		// out.reserve(inString.Length);
		foreach (char c in inString)
			@out += (char)(c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : c);
		return @out;
	}

	private static readonly string[] NibbleToBinary_nibbles = { "0000", "0001", "0010", "0011", "0100", "0101", "0110", "0111", "1000", "1001", "1010", "1011", "1100", "1101", "1110", "1111" };

	/// <summary>
	/// Converts the lower 4 bits of inNibble to a string that represents the number in binary format
	/// </summary>
	public static string NibbleToBinary(uint32 nibble) => NibbleToBinary_nibbles[nibble & 0xf];
}

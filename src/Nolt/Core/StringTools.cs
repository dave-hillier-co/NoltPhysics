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
	public static string FormatG(double inValue, int inPrecision)
	{
		if (double.IsNaN(inValue))
			return "nan";
		if (double.IsInfinity(inValue))
			return inValue < 0 ? "-inf" : "inf";

		if (inPrecision == 0)
			inPrecision = 1;

		// Round to inPrecision significant digits to find the decimal exponent, "d.ddde+XXX"
		string exponential = inValue.ToString("e" + (inPrecision - 1), CultureInfo.InvariantCulture);
		int e = exponential.IndexOf('e');
		int exponent = int.Parse(exponential.AsSpan(e + 1), NumberStyles.AllowLeadingSign, CultureInfo.InvariantCulture);

		if (exponent < -4 || exponent >= inPrecision)
		{
			string mantissa = exponential.Substring(0, e);
			if (mantissa.Contains('.'))
				mantissa = mantissa.TrimEnd('0').TrimEnd('.');
			return $"{mantissa}e{(exponent < 0 ? '-' : '+')}{Math.Abs(exponent):00}";
		}

		string fixedPoint = inValue.ToString("F" + (inPrecision - 1 - exponent), CultureInfo.InvariantCulture);
		return fixedPoint.Contains('.') ? fixedPoint.TrimEnd('0').TrimEnd('.') : fixedPoint;
	}

	/// <summary>
	/// Convert type to string
	/// </summary>
	public static string ConvertToString<T>(in T inValue)
	{
		// using OStringStream = std::basic_ostringstream<char, std::char_traits<char>, STLAllocator<char>>;
		StringBuilder oss = new StringBuilder();
		oss.Append(CultureInfo.InvariantCulture, $"{inValue}");
		return oss.ToString();
	}

	/// <summary>
	/// Replace substring with other string
	/// </summary>
	public static void StringReplace(ref string ioString, string inSearch, string inReplace)
	{
		int index = 0;
		for (;;)
		{
			index = ioString.IndexOf(inSearch, index, StringComparison.Ordinal);
			if (index == -1)
				break;

			ioString = ioString.Substring(0, index) + inReplace + ioString.Substring(index + inSearch.Length);

			index += inReplace.Length;
		}
	}

	/// <summary>
	/// Convert a delimited string to an array of strings
	/// </summary>
	public static void StringToVector(string inString, ref List<string> outVector, string inDelimiter = ",", bool inClearVector = true)
	{
		JPH.Assert(inDelimiter.Length > 0);

		// Ensure vector empty
		if (inClearVector)
			outVector.Clear();

		// No string? no elements
		if (inString.Length == 0)
			return;

		// Start with initial string
		string s = inString;

		// Add to vector while we have a delimiter
		int i;
		while (s.Length != 0 && (i = s.IndexOf(inDelimiter, StringComparison.Ordinal)) != -1)
		{
			outVector.Add(s.Substring(0, i));
			s = s.Substring(i + inDelimiter.Length);
		}

		// Add final element
		outVector.Add(s);
	}

	/// <summary>
	/// Convert an array strings to a delimited string
	/// </summary>
	public static void VectorToString(List<string> inVector, out string outString, string inDelimiter = ",")
	{
		// Ensure string empty
		outString = "";

		foreach (string s in inVector)
		{
			// Add delimiter if not first element
			if (outString.Length != 0)
				outString += inDelimiter;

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

	private static string[] NibbleToBinary_nibbles = { "0000", "0001", "0010", "0011", "0100", "0101", "0110", "0111", "1000", "1001", "1010", "1011", "1100", "1101", "1110", "1111" };

	/// <summary>
	/// Converts the lower 4 bits of inNibble to a string that represents the number in binary format
	/// </summary>
	public static string NibbleToBinary(uint32 inNibble)
	{
		return NibbleToBinary_nibbles[inNibble & 0xf];
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Collections.Generic;
using System.Text;

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Create a formatted text string for debugging purposes.
	/// Note that this function has an internal buffer of 1024 characters, so long strings will be trimmed.
	/// </summary>
	// PORT-TODO(other): variadic arguments of the C signature have no mapping in the brief; the formatting must be rebuilt in C# with the 1024 character limit kept
	public static string StringFormat(string inFMT, params object[] inArgs)
	{
		Span<char> buffer = stackalloc char[1024];

		// Format the string
		// PORT-TODO(other): va_list, va_start, vsnprintf and va_end have no C# form; the formatting into buffer is not translated
		throw new NotSupportedException();
	}

	/// <summary>
	/// Convert type to string
	/// </summary>
	// PORT-TODO(template): the body applies operator<< to a value of the type parameter T; the brief gives no contract for T
	public static string ConvertToString<T>(in T inValue)
	{
		// using OStringStream = std::basic_ostringstream<char, std::char_traits<char>, STLAllocator<char>>;
		StringBuilder oss = new StringBuilder();
		oss.Append(inValue);
		return oss.ToString();
	}

	/// <summary>
	/// Replace substring with other string
	/// </summary>
	// PORT-TODO(type): std::string find(s, pos), replace(pos, n, s) and npos have no mapping in the type map; ordinal IndexOf is used with -1 for not found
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
	// PORT-TODO(other): outVector is cleared and then appended to in place, so it is read as well as written; the out rule would replace the caller's list. Reviewer must choose between out and ref
	// PORT-TODO(type): std::string empty, find(delimiter), erase(0, n) and npos have no mapping in the type map; Length, ordinal IndexOf and Substring are used with -1 for npos
	public static void StringToVector(string inString, out List<string> outVector, string inDelimiter = ",", bool inClearVector = true)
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
	// PORT-TODO(type): std::string clear, empty and append have no mapping in the type map beyond +=; clear is an assignment of the empty string and empty is a Length test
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
	// PORT-TODO(other): tolower from <cctype> has no mapping in the brief; the call is kept as written
	public static string ToLower(string inString)
	{
		// PORT-TODO(type): std::string reserve and push_back have no mapping in the type map; the capacity hint is kept as a comment and characters are appended
		string @out = "";
		// out.reserve(inString.Length);
		foreach (char c in inString)
			@out += (char)tolower(c);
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

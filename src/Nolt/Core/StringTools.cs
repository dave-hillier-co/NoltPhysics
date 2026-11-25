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
	/// Create a formatted text string for debugging purposes.
	/// Note that this function has an internal buffer of 1024 characters, so long strings will be trimmed.
	/// </summary>
	public static string StringFormat(string inFMT, params object[] inArgs)
	{
		const int bufferSize = 1024;

		// Format the string
		string buffer = StringFormat_VSNPrintf(inFMT, inArgs);

		// vsnprintf writes at most sizeof(buffer) - 1 characters followed by a terminator
		if (buffer.Length > bufferSize - 1)
			buffer = buffer.Substring(0, bufferSize - 1);

		return buffer;
	}

	private static string StringFormat_VSNPrintf(string inFMT, object[] inArgs)
	{
		StringBuilder sb = new StringBuilder();
		int argIndex = 0;
		int n = inFMT.Length;
		for (int i = 0; i < n; ++i)
		{
			char ch = inFMT[i];
			if (ch != '%')
			{
				sb.Append(ch);
				continue;
			}
			++i;
			if (i >= n)
				break;

			// Flags
			bool left = false, plus = false, space = false, alt = false, zero = false;
			for (; i < n; ++i)
			{
				char f = inFMT[i];
				if (f == '-') left = true;
				else if (f == '+') plus = true;
				else if (f == ' ') space = true;
				else if (f == '#') alt = true;
				else if (f == '0') zero = true;
				else break;
			}

			// Width
			int width = 0;
			if (i < n && inFMT[i] == '*')
			{
				width = Convert.ToInt32(inArgs[argIndex++], CultureInfo.InvariantCulture);
				if (width < 0)
				{
					left = true;
					width = -width;
				}
				++i;
			}
			else
			{
				while (i < n && inFMT[i] >= '0' && inFMT[i] <= '9')
					width = width * 10 + (inFMT[i++] - '0');
			}

			// Precision
			int precision = -1;
			if (i < n && inFMT[i] == '.')
			{
				++i;
				precision = 0;
				if (i < n && inFMT[i] == '*')
				{
					precision = Convert.ToInt32(inArgs[argIndex++], CultureInfo.InvariantCulture);
					++i;
				}
				else
				{
					while (i < n && inFMT[i] >= '0' && inFMT[i] <= '9')
						precision = precision * 10 + (inFMT[i++] - '0');
				}
			}

			// Length modifiers
			int longs = 0;
			int shorts = 0;
			while (i < n && (inFMT[i] == 'l' || inFMT[i] == 'h' || inFMT[i] == 'z' || inFMT[i] == 'j' || inFMT[i] == 't' || inFMT[i] == 'L' || inFMT[i] == 'q'))
			{
				if (inFMT[i] == 'h')
					++shorts;
				else
					++longs;
				++i;
			}
			if (i >= n)
				break;

			char conv = inFMT[i];
			string body;
			string sign = "";
			bool numeric = false;
			switch (conv)
			{
			case '%':
				sb.Append('%');
				continue;

			case 'd':
			case 'i':
				{
					long v = StringFormat_ToInt64(inArgs[argIndex++]);
					if (longs == 0)
						v = shorts == 0 ? (int)v : shorts == 1 ? (short)v : (sbyte)v;
					body = v < 0 ? (v == long.MinValue ? "9223372036854775808" : (-v).ToString(CultureInfo.InvariantCulture)) : v.ToString(CultureInfo.InvariantCulture);
					sign = v < 0 ? "-" : plus ? "+" : space ? " " : "";
					if (precision >= 0)
					{
						zero = false;
						body = precision == 0 && v == 0 ? "" : body.PadLeft(precision, '0');
					}
					numeric = true;
					break;
				}

			case 'u':
			case 'x':
			case 'X':
			case 'o':
				{
					ulong v = (ulong)StringFormat_ToInt64(inArgs[argIndex++]);
					if (longs == 0)
						v = shorts == 0 ? (uint)v : shorts == 1 ? (ushort)v : (byte)v;
					if (conv == 'u')
						body = v.ToString(CultureInfo.InvariantCulture);
					else if (conv == 'o')
						body = Convert.ToString((long)v, 8);
					else
						body = v.ToString(conv == 'x' ? "x" : "X", CultureInfo.InvariantCulture);
					if (precision >= 0)
					{
						zero = false;
						body = precision == 0 && v == 0 ? "" : body.PadLeft(precision, '0');
					}
					if (alt && v != 0)
						sign = conv == 'x' ? "0x" : conv == 'X' ? "0X" : "";
					numeric = true;
					break;
				}

			case 'c':
				{
					object a = inArgs[argIndex++];
					body = a is char c ? c.ToString() : ((char)StringFormat_ToInt64(a)).ToString();
					break;
				}

			case 's':
				{
					object a = inArgs[argIndex++];
					body = a == null ? "(null)" : Convert.ToString(a, CultureInfo.InvariantCulture) ?? "";
					if (precision >= 0 && body.Length > precision)
						body = body.Substring(0, precision);
					break;
				}

			case 'p':
				{
					object a = inArgs[argIndex++];
					body = a == null ? "(nil)" : "0x" + StringFormat_ToInt64(a).ToString("x", CultureInfo.InvariantCulture);
					break;
				}

			case 'f':
			case 'F':
			case 'e':
			case 'E':
			case 'g':
			case 'G':
				{
					double v = Convert.ToDouble(inArgs[argIndex++], CultureInfo.InvariantCulture);
					bool neg = double.IsNegative(v);
					double av = Math.Abs(v);
					if (double.IsNaN(v))
					{
						body = char.IsUpper(conv) ? "NAN" : "nan";
						neg = false;
						zero = false;
					}
					else if (double.IsInfinity(v))
					{
						body = char.IsUpper(conv) ? "INF" : "inf";
						zero = false;
					}
					else
					{
						int prec = precision < 0 ? 6 : precision;
						if (conv == 'f' || conv == 'F')
							body = av.ToString("F" + prec, CultureInfo.InvariantCulture);
						else if (conv == 'e' || conv == 'E')
							body = StringFormat_Exponent(av, prec, conv);
						else
						{
							if (prec == 0)
								prec = 1;
							int exp = av == 0 ? 0 : int.Parse(StringFormat_Exponent(av, prec - 1, 'e').Substring(StringFormat_Exponent(av, prec - 1, 'e').IndexOf('e') + 1), CultureInfo.InvariantCulture);
							if (exp < -4 || exp >= prec)
							{
								body = StringFormat_Exponent(av, prec - 1, conv == 'g' ? 'e' : 'E');
								if (!alt)
								{
									int e = body.IndexOfAny(new[] { 'e', 'E' });
									string mant = body.Substring(0, e);
									if (mant.Contains('.'))
										mant = mant.TrimEnd('0').TrimEnd('.');
									body = mant + body.Substring(e);
								}
							}
							else
							{
								body = av.ToString("F" + (prec - 1 - exp), CultureInfo.InvariantCulture);
								if (!alt && body.Contains('.'))
									body = body.TrimEnd('0').TrimEnd('.');
							}
						}
					}
					sign = neg ? "-" : plus ? "+" : space ? " " : "";
					numeric = true;
					break;
				}

			default:
				// Unknown conversion, emit as is
				sb.Append('%').Append(conv);
				continue;
			}

			// Apply width
			int len = sign.Length + body.Length;
			if (len >= width)
				sb.Append(sign).Append(body);
			else if (left)
				sb.Append(sign).Append(body).Append(' ', width - len);
			else if (zero && numeric)
				sb.Append(sign).Append('0', width - len).Append(body);
			else
				sb.Append(' ', width - len).Append(sign).Append(body);
		}
		return sb.ToString();
	}

	private static long StringFormat_ToInt64(object inArg)
	{
		if (inArg is ulong u)
			return unchecked((long)u);
		if (inArg is char c)
			return c;
		if (inArg is bool b)
			return b ? 1 : 0;
		// size_t and ptrdiff_t map to nuint and nint, which are not IConvertible; vsnprintf takes any integer argument
		if (inArg is nuint nu)
			return unchecked((long)(ulong)nu);
		if (inArg is nint ni)
			return ni;
		return Convert.ToInt64(inArg, CultureInfo.InvariantCulture);
	}

	// Formats like printf %e: d.ddde+XX with at least two exponent digits
	private static string StringFormat_Exponent(double inValue, int inPrecision, char inConv)
	{
		string r = inValue.ToString((inConv == 'E' ? "E" : "e") + inPrecision, CultureInfo.InvariantCulture);
		int e = r.IndexOfAny(new[] { 'e', 'E' });
		string mant = r.Substring(0, e + 2);
		string digits = r.Substring(e + 2).TrimStart('0');
		return mant + digits.PadLeft(2, '0');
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

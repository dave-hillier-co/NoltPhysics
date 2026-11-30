// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;
using System.Text;

namespace Nolt;

/// <summary>
/// Implementation of ObjectStream text input stream.
/// </summary>
public class ObjectStreamTextIn : ObjectStreamIn
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ObjectStreamTextIn(Stream stream) :
		base(stream)
	{
	}

	///@name Input type specific operations
	public override bool ReadDataType(out EOSDataType type)
	{
		type = EOSDataType.Invalid;
		string token;
		if (ReadWord(out token))
		{
			token = sToLower(token);
			if (token == "declare")
				type = EOSDataType.Declare;
			else if (token == "object")
				type = EOSDataType.Object;
			else if (token == "instance")
				type = EOSDataType.Instance;
			else if (token == "pointer")
				type = EOSDataType.Pointer;
			else if (token == "array")
				type = EOSDataType.Array;
			else if (token == "uint8")
				type = EOSDataType.T_uint8;
			else if (token == "uint16")
				type = EOSDataType.T_uint16;
			else if (token == "int")
				type = EOSDataType.T_int;
			else if (token == "uint32")
				type = EOSDataType.T_uint32;
			else if (token == "uint64")
				type = EOSDataType.T_uint64;
			else if (token == "float")
				type = EOSDataType.T_float;
			else if (token == "double")
				type = EOSDataType.T_double;
			else if (token == "bool")
				type = EOSDataType.T_bool;
			else if (token == "string")
				type = EOSDataType.T_String;
			else if (token == "float3")
				type = EOSDataType.T_Float3;
			else if (token == "float4")
				type = EOSDataType.T_Float4;
			else if (token == "double3")
				type = EOSDataType.T_Double3;
			else if (token == "vec3")
				type = EOSDataType.T_Vec3;
			else if (token == "dvec3")
				type = EOSDataType.T_DVec3;
			else if (token == "vec4")
				type = EOSDataType.T_Vec4;
			else if (token == "uvec4")
				type = EOSDataType.T_UVec4;
			else if (token == "quat")
				type = EOSDataType.T_Quat;
			else if (token == "mat44")
				type = EOSDataType.T_Mat44;
			else if (token == "dmat44")
				type = EOSDataType.T_DMat44;
			else
			{
				Trace("ObjectStreamTextIn: Found unknown data type.");
				return false;
			}
			return true;
		}
		return false;
	}

	public override bool ReadName(out string name) => ReadWord(out name);

	public override bool ReadIdentifier(out uint32 identifier)
	{
		identifier = sNullIdentifier;
		string token;
		if (!ReadWord(out token))
			return false;

		// std::strtoul(token, nullptr, 16): an overflow (ERANGE) fails
		if (!sStrToUL(token, 16, out uint64 value))
		{
			identifier = sNullIdentifier;
			return false;
		}
		identifier = (uint32)value;
		return true;
	}

	public override bool ReadCount(out uint32 count) => ReadPrimitiveData(out count);

	public override bool ReadPrimitiveData(out uint8 primitive)
	{
		primitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (sParseUnsigned(token, uint32.MaxValue, out uint64 temporary))
		{
			primitive = (uint8)temporary;
			return true;
		}
		return false;
	}

	public override bool ReadPrimitiveData(out uint16 primitive)
	{
		primitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (sParseUnsigned(token, uint32.MaxValue, out uint64 temporary))
		{
			primitive = (uint16)temporary;
			return true;
		}
		return false;
	}

	public override bool ReadPrimitiveData(out int primitive)
	{
		primitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (!sParseSigned(token, out int64 value) || value < int.MinValue || value > int.MaxValue)
			return false;
		primitive = (int)value;
		return true;
	}

	public override bool ReadPrimitiveData(out uint32 primitive)
	{
		primitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (!sParseUnsigned(token, uint32.MaxValue, out uint64 value))
			return false;
		primitive = (uint32)value;
		return true;
	}

	public override bool ReadPrimitiveData(out uint64 primitive)
	{
		primitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		return sParseUnsigned(token, uint64.MaxValue, out primitive);
	}

	public override bool ReadPrimitiveData(out float primitive)
	{
		primitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		string? number = sFloatPrefix(token);
		if (number == null)
			return false;
		float value = float.Parse(number, NumberStyles.Float, CultureInfo.InvariantCulture);
		if (float.IsInfinity(value))
			return false; // Out of range sets the fail bit
		primitive = value;
		return true;
	}

	public override bool ReadPrimitiveData(out double primitive)
	{
		primitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		string? number = sFloatPrefix(token);
		if (number == null)
			return false;
		double value = double.Parse(number, NumberStyles.Float, CultureInfo.InvariantCulture);
		if (double.IsInfinity(value))
			return false; // Out of range sets the fail bit
		primitive = value;
		return true;
	}

	public override bool ReadPrimitiveData(out bool primitive)
	{
		primitive = false;
		string token;
		if (!ReadWord(out token))
			return false;
		token = sToLower(token);
		primitive = token == "true";
		return primitive || token == "false";
	}

	public override bool ReadPrimitiveData(out string primitive)
	{
		primitive = "";

		byte c;

		// Skip whitespace
		for (;;)
		{
			if (!ReadChar(out c))
				return false;

			if (!sIsSpace(c))
				break;
		}

		// Check if it is a opening quote
		if (c != '\"')
			return false;

		// Read string and interpret special characters
		List<byte> result = new();
		bool escaped = false;
		for (;;)
		{
			if (!ReadChar(out c))
				break;

			switch (c)
			{
			case (byte)'\n':
			case (byte)'\t':
				break;

			case (byte)'\\':
				if (escaped)
				{
					result.Add((byte)'\\');
					escaped = false;
				}
				else
					escaped = true;
				break;

			case (byte)'n':
				if (escaped)
				{
					result.Add((byte)'\n');
					escaped = false;
				}
				else
					result.Add((byte)'n');
				break;

			case (byte)'t':
				if (escaped)
				{
					result.Add((byte)'\t');
					escaped = false;
				}
				else
					result.Add((byte)'t');
				break;

			case (byte)'\"':
				if (escaped)
				{
					result.Add((byte)'\"');
					escaped = false;
				}
				else
				{
					// Found closing double quote
					primitive = Encoding.UTF8.GetString(result.ToArray());
					return true;
				}
				break;

			default:
				if (escaped)
					escaped = false;
				else
					result.Add(c);
				break;
			}
		}

		return false;
	}

	public override bool ReadPrimitiveData(out Float3 primitive)
	{
		primitive = new Float3();
		float x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		primitive = new Float3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Float4 primitive)
	{
		primitive = new Float4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		primitive = new Float4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Double3 primitive)
	{
		primitive = new Double3();
		double x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		primitive = new Double3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Vec3 primitive)
	{
		primitive = new Vec3();
		float x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		primitive = new Vec3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out DVec3 primitive)
	{
		primitive = new DVec3();
		double x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		primitive = new DVec3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Vec4 primitive)
	{
		primitive = new Vec4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		primitive = new Vec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out UVec4 primitive)
	{
		primitive = new UVec4();
		uint32 x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		primitive = new UVec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Quat primitive)
	{
		primitive = new Quat();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		primitive = new Quat(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Mat44 primitive)
	{
		primitive = new Mat44();
		Vec4 c0, c1, c2, c3;
		if (!ReadPrimitiveData(out c0) || !ReadPrimitiveData(out c1) || !ReadPrimitiveData(out c2) || !ReadPrimitiveData(out c3))
			return false;
		primitive = new Mat44(c0, c1, c2, c3);
		return true;
	}

	public override bool ReadPrimitiveData(out DMat44 primitive)
	{
		primitive = new DMat44();
		Vec4 c0, c1, c2;
		DVec3 c3;
		if (!ReadPrimitiveData(out c0) || !ReadPrimitiveData(out c1) || !ReadPrimitiveData(out c2) || !ReadPrimitiveData(out c3))
			return false;
		primitive = new DMat44(c0, c1, c2, c3);
		return true;
	}

	private bool ReadChar(out byte outChar) => StreamGet(out outChar);

	// Reads one whitespace separated word; the bytes are UTF-8
	private bool ReadWord(out string outWord)
	{
		outWord = "";

		byte c;

		// Skip whitespace
		for (;;)
		{
			if (!ReadChar(out c))
				return false;

			if (!sIsSpace(c))
				break;
		}

		// Read word
		List<byte> word = new();
		for (;;)
		{
			word.Add(c);

			if (!ReadChar(out c))
				break;

			if (sIsSpace(c))
				break;
		}

		outWord = Encoding.UTF8.GetString(word.ToArray());
		return outWord.Length != 0;
	}

	// isspace in the C locale
	private static bool sIsSpace(byte c) => c == ' ' || c == '\t' || c == '\n' || c == '\v' || c == '\f' || c == '\r';

	// tolower in the C locale
	private static string sToLower(string inString)
	{
		StringBuilder result = new(inString.Length);
		foreach (char c in inString)
			result.Append(c >= 'A' && c <= 'Z' ? (char)(c + ('a' - 'A')) : c);
		return result.ToString();
	}

	private static int sDigitValue(char c)
	{
		if (c >= '0' && c <= '9') return c - '0';
		if (c >= 'a' && c <= 'z') return c - 'a' + 10;
		if (c >= 'A' && c <= 'Z') return c - 'A' + 10;
		return 99;
	}

	// strtoul: optional sign, optional 0x for base 16, the longest run of digits; no digits gives 0, an overflow of 64 bits fails
	private static bool sStrToUL(string token, int inBase, out uint64 outValue)
	{
		outValue = 0;
		int i = 0;
		bool negative = false;
		if (i < token.Length && (token[i] == '+' || token[i] == '-'))
			negative = token[i++] == '-';
		if (inBase == 16 && i + 2 < token.Length && token[i] == '0' && (token[i + 1] == 'x' || token[i + 1] == 'X') && sDigitValue(token[i + 2]) < 16)
			i += 2;
		uint64 value = 0;
		for (; i < token.Length && sDigitValue(token[i]) < inBase; ++i)
		{
			uint64 digit = (uint64)sDigitValue(token[i]);
			if (value > (uint64.MaxValue - digit) / (uint64)inBase)
				return false;
			value = value * (uint64)inBase + digit;
		}
		outValue = negative ? (uint64)(-(int64)value) : value;
		return true;
	}

	// istream >> unsigned: optional sign and at least one decimal digit; a minus negates modulo the type, out of range fails
	private static bool sParseUnsigned(string token, uint64 max, out uint64 outValue)
	{
		outValue = 0;
		int i = 0;
		bool negative = false;
		if (i < token.Length && (token[i] == '+' || token[i] == '-'))
			negative = token[i++] == '-';
		if (i >= token.Length || token[i] < '0' || token[i] > '9')
			return false;
		uint64 value = 0;
		for (; i < token.Length && token[i] >= '0' && token[i] <= '9'; ++i)
		{
			uint64 digit = (uint64)(token[i] - '0');
			if (value > (max - digit) / 10)
			{
				outValue = max;
				return false;
			}
			value = value * 10 + digit;
		}
		outValue = negative ? (uint64)(-(int64)value) & max : value;
		return true;
	}

	// istream >> int: optional sign and at least one decimal digit
	private static bool sParseSigned(string token, out int64 outValue)
	{
		outValue = 0;
		int i = 0;
		bool negative = false;
		if (i < token.Length && (token[i] == '+' || token[i] == '-'))
			negative = token[i++] == '-';
		if (i >= token.Length || token[i] < '0' || token[i] > '9')
			return false;
		int64 value = 0;
		for (; i < token.Length && token[i] >= '0' && token[i] <= '9'; ++i)
		{
			value = value * 10 + (token[i] - '0');
			if (value > (int64)uint32.MaxValue + 1)
				return false;
		}
		outValue = negative ? -value : value;
		return true;
	}

	// istream >> float: the longest prefix of the form [+-]digits[.digits][(e|E)[+-]digits] with at least one digit, null if there is none
	private static string? sFloatPrefix(string token)
	{
		int i = 0;
		if (i < token.Length && (token[i] == '+' || token[i] == '-'))
			++i;
		int digits = 0;
		for (; i < token.Length && token[i] >= '0' && token[i] <= '9'; ++i)
			++digits;
		if (i < token.Length && token[i] == '.')
		{
			++i;
			for (; i < token.Length && token[i] >= '0' && token[i] <= '9'; ++i)
				++digits;
		}
		if (digits == 0)
			return null;
		if (i < token.Length && (token[i] == 'e' || token[i] == 'E'))
		{
			int j = i + 1;
			if (j < token.Length && (token[j] == '+' || token[j] == '-'))
				++j;
			int exponent_digits = 0;
			for (; j < token.Length && token[j] >= '0' && token[j] <= '9'; ++j)
				++exponent_digits;
			if (exponent_digits > 0)
				i = j;
		}
		return token.Substring(0, i);
	}
}

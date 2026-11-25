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
	public ObjectStreamTextIn(Stream inStream) :
		base(inStream)
	{
	}

	///@name Input type specific operations
	public override bool ReadDataType(out EOSDataType outType)
	{
		outType = EOSDataType.Invalid;
		string token;
		if (ReadWord(out token))
		{
			token = sToLower(token);
			if (token == "declare")
				outType = EOSDataType.Declare;
			else if (token == "object")
				outType = EOSDataType.Object;
			else if (token == "instance")
				outType = EOSDataType.Instance;
			else if (token == "pointer")
				outType = EOSDataType.Pointer;
			else if (token == "array")
				outType = EOSDataType.Array;
			else if (token == "uint8")
				outType = EOSDataType.T_uint8;
			else if (token == "uint16")
				outType = EOSDataType.T_uint16;
			else if (token == "int")
				outType = EOSDataType.T_int;
			else if (token == "uint32")
				outType = EOSDataType.T_uint32;
			else if (token == "uint64")
				outType = EOSDataType.T_uint64;
			else if (token == "float")
				outType = EOSDataType.T_float;
			else if (token == "double")
				outType = EOSDataType.T_double;
			else if (token == "bool")
				outType = EOSDataType.T_bool;
			else if (token == "string")
				outType = EOSDataType.T_String;
			else if (token == "float3")
				outType = EOSDataType.T_Float3;
			else if (token == "float4")
				outType = EOSDataType.T_Float4;
			else if (token == "double3")
				outType = EOSDataType.T_Double3;
			else if (token == "vec3")
				outType = EOSDataType.T_Vec3;
			else if (token == "dvec3")
				outType = EOSDataType.T_DVec3;
			else if (token == "vec4")
				outType = EOSDataType.T_Vec4;
			else if (token == "uvec4")
				outType = EOSDataType.T_UVec4;
			else if (token == "quat")
				outType = EOSDataType.T_Quat;
			else if (token == "mat44")
				outType = EOSDataType.T_Mat44;
			else if (token == "dmat44")
				outType = EOSDataType.T_DMat44;
			else
			{
				Trace("ObjectStreamTextIn: Found unknown data type.");
				return false;
			}
			return true;
		}
		return false;
	}

	public override bool ReadName(out string outName)
	{
		return ReadWord(out outName);
	}

	public override bool ReadIdentifier(out uint32 outIdentifier)
	{
		outIdentifier = sNullIdentifier;
		string token;
		if (!ReadWord(out token))
			return false;

		// std::strtoul(token, nullptr, 16): an overflow (ERANGE) fails
		if (!sStrToUL(token, 16, out uint64 value))
		{
			outIdentifier = sNullIdentifier;
			return false;
		}
		outIdentifier = (uint32)value;
		return true;
	}

	public override bool ReadCount(out uint32 outCount)
	{
		return ReadPrimitiveData(out outCount);
	}

	public override bool ReadPrimitiveData(out uint8 outPrimitive)
	{
		outPrimitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (sParseUnsigned(token, uint32.MaxValue, out uint64 temporary))
		{
			outPrimitive = (uint8)temporary;
			return true;
		}
		return false;
	}

	public override bool ReadPrimitiveData(out uint16 outPrimitive)
	{
		outPrimitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (sParseUnsigned(token, uint32.MaxValue, out uint64 temporary))
		{
			outPrimitive = (uint16)temporary;
			return true;
		}
		return false;
	}

	public override bool ReadPrimitiveData(out int outPrimitive)
	{
		outPrimitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (!sParseSigned(token, out int64 value) || value < int.MinValue || value > int.MaxValue)
			return false;
		outPrimitive = (int)value;
		return true;
	}

	public override bool ReadPrimitiveData(out uint32 outPrimitive)
	{
		outPrimitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		if (!sParseUnsigned(token, uint32.MaxValue, out uint64 value))
			return false;
		outPrimitive = (uint32)value;
		return true;
	}

	public override bool ReadPrimitiveData(out uint64 outPrimitive)
	{
		outPrimitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		return sParseUnsigned(token, uint64.MaxValue, out outPrimitive);
	}

	public override bool ReadPrimitiveData(out float outPrimitive)
	{
		outPrimitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		string? number = sFloatPrefix(token);
		if (number == null)
			return false;
		float value = float.Parse(number, NumberStyles.Float, CultureInfo.InvariantCulture);
		if (float.IsInfinity(value))
			return false; // Out of range sets the fail bit
		outPrimitive = value;
		return true;
	}

	public override bool ReadPrimitiveData(out double outPrimitive)
	{
		outPrimitive = 0;
		string token;
		if (!ReadWord(out token))
			return false;
		string? number = sFloatPrefix(token);
		if (number == null)
			return false;
		double value = double.Parse(number, NumberStyles.Float, CultureInfo.InvariantCulture);
		if (double.IsInfinity(value))
			return false; // Out of range sets the fail bit
		outPrimitive = value;
		return true;
	}

	public override bool ReadPrimitiveData(out bool outPrimitive)
	{
		outPrimitive = false;
		string token;
		if (!ReadWord(out token))
			return false;
		token = sToLower(token);
		outPrimitive = token == "true";
		return outPrimitive || token == "false";
	}

	public override bool ReadPrimitiveData(out string outPrimitive)
	{
		outPrimitive = "";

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
		List<byte> result = new List<byte>();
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
					outPrimitive = Encoding.UTF8.GetString(result.ToArray());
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

	public override bool ReadPrimitiveData(out Float3 outPrimitive)
	{
		outPrimitive = new Float3();
		float x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		outPrimitive = new Float3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Float4 outPrimitive)
	{
		outPrimitive = new Float4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		outPrimitive = new Float4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Double3 outPrimitive)
	{
		outPrimitive = new Double3();
		double x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		outPrimitive = new Double3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Vec3 outPrimitive)
	{
		outPrimitive = new Vec3();
		float x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		outPrimitive = new Vec3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out DVec3 outPrimitive)
	{
		outPrimitive = new DVec3();
		double x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z))
			return false;
		outPrimitive = new DVec3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Vec4 outPrimitive)
	{
		outPrimitive = new Vec4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		outPrimitive = new Vec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out UVec4 outPrimitive)
	{
		outPrimitive = new UVec4();
		uint32 x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		outPrimitive = new UVec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Quat outPrimitive)
	{
		outPrimitive = new Quat();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w))
			return false;
		outPrimitive = new Quat(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Mat44 outPrimitive)
	{
		outPrimitive = new Mat44();
		Vec4 c0, c1, c2, c3;
		if (!ReadPrimitiveData(out c0) || !ReadPrimitiveData(out c1) || !ReadPrimitiveData(out c2) || !ReadPrimitiveData(out c3))
			return false;
		outPrimitive = new Mat44(c0, c1, c2, c3);
		return true;
	}

	public override bool ReadPrimitiveData(out DMat44 outPrimitive)
	{
		outPrimitive = new DMat44();
		Vec4 c0, c1, c2;
		DVec3 c3;
		if (!ReadPrimitiveData(out c0) || !ReadPrimitiveData(out c1) || !ReadPrimitiveData(out c2) || !ReadPrimitiveData(out c3))
			return false;
		outPrimitive = new DMat44(c0, c1, c2, c3);
		return true;
	}

	private bool ReadChar(out byte outChar)
	{
		return StreamGet(out outChar);
	}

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
		List<byte> word = new List<byte>();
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
	private static bool sIsSpace(byte inC)
	{
		return inC == ' ' || inC == '\t' || inC == '\n' || inC == '\v' || inC == '\f' || inC == '\r';
	}

	// tolower in the C locale
	private static string sToLower(string inString)
	{
		StringBuilder result = new StringBuilder(inString.Length);
		foreach (char c in inString)
			result.Append(c >= 'A' && c <= 'Z' ? (char)(c + ('a' - 'A')) : c);
		return result.ToString();
	}

	private static int sDigitValue(char inC)
	{
		if (inC >= '0' && inC <= '9') return inC - '0';
		if (inC >= 'a' && inC <= 'z') return inC - 'a' + 10;
		if (inC >= 'A' && inC <= 'Z') return inC - 'A' + 10;
		return 99;
	}

	// strtoul: optional sign, optional 0x for base 16, the longest run of digits; no digits gives 0, an overflow of 64 bits fails
	private static bool sStrToUL(string inToken, int inBase, out uint64 outValue)
	{
		outValue = 0;
		int i = 0;
		bool negative = false;
		if (i < inToken.Length && (inToken[i] == '+' || inToken[i] == '-'))
			negative = inToken[i++] == '-';
		if (inBase == 16 && i + 2 < inToken.Length && inToken[i] == '0' && (inToken[i + 1] == 'x' || inToken[i + 1] == 'X') && sDigitValue(inToken[i + 2]) < 16)
			i += 2;
		uint64 value = 0;
		for (; i < inToken.Length && sDigitValue(inToken[i]) < inBase; ++i)
		{
			uint64 digit = (uint64)sDigitValue(inToken[i]);
			if (value > (uint64.MaxValue - digit) / (uint64)inBase)
				return false;
			value = value * (uint64)inBase + digit;
		}
		outValue = negative ? (uint64)(-(int64)value) : value;
		return true;
	}

	// istream >> unsigned: optional sign and at least one decimal digit; a minus negates modulo the type, out of range fails
	private static bool sParseUnsigned(string inToken, uint64 inMax, out uint64 outValue)
	{
		outValue = 0;
		int i = 0;
		bool negative = false;
		if (i < inToken.Length && (inToken[i] == '+' || inToken[i] == '-'))
			negative = inToken[i++] == '-';
		if (i >= inToken.Length || inToken[i] < '0' || inToken[i] > '9')
			return false;
		uint64 value = 0;
		for (; i < inToken.Length && inToken[i] >= '0' && inToken[i] <= '9'; ++i)
		{
			uint64 digit = (uint64)(inToken[i] - '0');
			if (value > (inMax - digit) / 10)
			{
				outValue = inMax;
				return false;
			}
			value = value * 10 + digit;
		}
		outValue = negative ? (uint64)(-(int64)value) & inMax : value;
		return true;
	}

	// istream >> int: optional sign and at least one decimal digit
	private static bool sParseSigned(string inToken, out int64 outValue)
	{
		outValue = 0;
		int i = 0;
		bool negative = false;
		if (i < inToken.Length && (inToken[i] == '+' || inToken[i] == '-'))
			negative = inToken[i++] == '-';
		if (i >= inToken.Length || inToken[i] < '0' || inToken[i] > '9')
			return false;
		int64 value = 0;
		for (; i < inToken.Length && inToken[i] >= '0' && inToken[i] <= '9'; ++i)
		{
			value = value * 10 + (inToken[i] - '0');
			if (value > (int64)uint32.MaxValue + 1)
				return false;
		}
		outValue = negative ? -value : value;
		return true;
	}

	// istream >> float: the longest prefix of the form [+-]digits[.digits][(e|E)[+-]digits] with at least one digit, null if there is none
	private static string? sFloatPrefix(string inToken)
	{
		int i = 0;
		if (i < inToken.Length && (inToken[i] == '+' || inToken[i] == '-'))
			++i;
		int digits = 0;
		for (; i < inToken.Length && inToken[i] >= '0' && inToken[i] <= '9'; ++i)
			++digits;
		if (i < inToken.Length && inToken[i] == '.')
		{
			++i;
			for (; i < inToken.Length && inToken[i] >= '0' && inToken[i] <= '9'; ++i)
				++digits;
		}
		if (digits == 0)
			return null;
		if (i < inToken.Length && (inToken[i] == 'e' || inToken[i] == 'E'))
		{
			int j = i + 1;
			if (j < inToken.Length && (inToken[j] == '+' || inToken[j] == '-'))
				++j;
			int exponent_digits = 0;
			for (; j < inToken.Length && inToken[j] >= '0' && inToken[j] <= '9'; ++j)
				++exponent_digits;
			if (exponent_digits > 0)
				i = j;
		}
		return inToken.Substring(0, i);
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;
using System.Text;

namespace Nolt;

/// <summary>
/// Implementation of ObjectStream text output stream.
/// </summary>
public class ObjectStreamTextOut : ObjectStreamOut
{
	/// <summary>
	/// Constructor and destructor
	/// </summary>
	public ObjectStreamTextOut(Stream inStream) :
		base(inStream)
	{
		WriteWord(string.Format(CultureInfo.InvariantCulture, "TOS{0,2}.{1:D2}", ObjectStream.sVersion, ObjectStream.sRevision));
	}

	///@name Output type specific operations
	public override void WriteDataType(EOSDataType inType)
	{
		switch (inType)
		{
		case EOSDataType.Declare:		WriteWord("declare ");		break;
		case EOSDataType.Object:		WriteWord("object ");		break;
		case EOSDataType.Instance:		WriteWord("instance ");		break;
		case EOSDataType.Pointer:		WriteWord("pointer ");		break;
		case EOSDataType.Array:			WriteWord("array ");		break;
		case EOSDataType.T_uint8:		WriteWord("uint8");			break;
		case EOSDataType.T_uint16:		WriteWord("uint16");		break;
		case EOSDataType.T_int:			WriteWord("int");			break;
		case EOSDataType.T_uint32:		WriteWord("uint32");		break;
		case EOSDataType.T_uint64:		WriteWord("uint64");		break;
		case EOSDataType.T_float:		WriteWord("float");			break;
		case EOSDataType.T_double:		WriteWord("double");		break;
		case EOSDataType.T_bool:		WriteWord("bool");			break;
		case EOSDataType.T_String:		WriteWord("string");		break;
		case EOSDataType.T_Float3:		WriteWord("float3");		break;
		case EOSDataType.T_Float4:		WriteWord("float4");		break;
		case EOSDataType.T_Double3:		WriteWord("double3");		break;
		case EOSDataType.T_Vec3:		WriteWord("vec3");			break;
		case EOSDataType.T_DVec3:		WriteWord("dvec3");			break;
		case EOSDataType.T_Vec4:		WriteWord("vec4");			break;
		case EOSDataType.T_UVec4:		WriteWord("uvec4");			break;
		case EOSDataType.T_Quat:		WriteWord("quat");			break;
		case EOSDataType.T_Mat44:		WriteWord("mat44");			break;
		case EOSDataType.T_DMat44:		WriteWord("dmat44");		break;
		case EOSDataType.Invalid:
		default:						Assert(false);				break;
		}
	}

	public override void WriteName(string inName)
	{
		WriteWord(inName + " ");
	}

	public override void WriteIdentifier(uint32 inIdentifier)
	{
		WriteWord(inIdentifier.ToString("X8", CultureInfo.InvariantCulture));
	}

	public override void WriteCount(uint32 inCount)
	{
		WriteWord(inCount.ToString(CultureInfo.InvariantCulture));
	}

	public override void WritePrimitiveData(uint8 inPrimitive)
	{
		WriteWord(inPrimitive.ToString(CultureInfo.InvariantCulture));
	}

	public override void WritePrimitiveData(uint16 inPrimitive)
	{
		WriteWord(inPrimitive.ToString(CultureInfo.InvariantCulture));
	}

	public override void WritePrimitiveData(int inPrimitive)
	{
		WriteWord(inPrimitive.ToString(CultureInfo.InvariantCulture));
	}

	public override void WritePrimitiveData(uint32 inPrimitive)
	{
		WriteWord(inPrimitive.ToString(CultureInfo.InvariantCulture));
	}

	public override void WritePrimitiveData(uint64 inPrimitive)
	{
		WriteWord(inPrimitive.ToString(CultureInfo.InvariantCulture));
	}

	public override void WritePrimitiveData(float inPrimitive)
	{
		// std::ostringstream with precision 9 and the default float field: printf's %.9g
		WriteWord(StringFormat("%.9g", (double)inPrimitive));
	}

	public override void WritePrimitiveData(double inPrimitive)
	{
		// std::ostringstream with precision 17 and the default float field: printf's %.17g
		WriteWord(StringFormat("%.17g", inPrimitive));
	}

	public override void WritePrimitiveData(bool inPrimitive)
	{
		WriteWord(inPrimitive? "true" : "false");
	}

	public override void WritePrimitiveData(in Float3 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.x);
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.y);
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.z);
	}

	public override void WritePrimitiveData(in Float4 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.x);
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.y);
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.z);
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.w);
	}

	public override void WritePrimitiveData(in Double3 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.x);
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.y);
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.z);
	}

	public override void WritePrimitiveData(in Vec3 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetY());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetZ());
	}

	public override void WritePrimitiveData(in DVec3 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetY());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetZ());
	}

	public override void WritePrimitiveData(in Vec4 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetY());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetZ());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetW());
	}

	public override void WritePrimitiveData(in UVec4 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetY());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetZ());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetW());
	}

	public override void WritePrimitiveData(in Quat inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetY());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetZ());
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetW());
	}

	public override void WritePrimitiveData(in Mat44 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetColumn4(0));
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetColumn4(1));
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetColumn4(2));
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetColumn4(3));
	}

	public override void WritePrimitiveData(in DMat44 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetColumn4(0));
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetColumn4(1));
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetColumn4(2));
		WriteChar(' ');
		WritePrimitiveData(inPrimitive.GetTranslation());
	}

	public override void WritePrimitiveData(string inPrimitive)
	{
		string temporary = inPrimitive;
		StringReplace(ref temporary, "\\", "\\\\");
		StringReplace(ref temporary, "\n", "\\n");
		StringReplace(ref temporary, "\t", "\\t");
		StringReplace(ref temporary, "\"", "\\\"");
		WriteWord("\"" + temporary + "\"");
	}

	///@name Layout hints (for text output)
	public override void HintNextItem()
	{
		WriteWord("\r\n");
		for (int i = 0; i < mIndentation; ++i)
			WriteWord("  ");
	}

	public override void HintIndentUp()
	{
		++mIndentation;
	}

	public override void HintIndentDown()
	{
		--mIndentation;
	}

	private void WriteChar(char inChar)
	{
		Span<byte> c = stackalloc byte[1];
		c[0] = (byte)inChar;
		StreamWrite(c);
	}

	// Text is written as UTF-8, the encoding a String holds in the source
	private void WriteWord(string inWord)
	{
		StreamWrite(Encoding.UTF8.GetBytes(inWord));
	}

	private int mIndentation = 0;
}

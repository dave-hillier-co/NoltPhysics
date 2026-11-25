// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Buffers.Binary;
using System.Globalization;
using System.Text;

namespace Nolt;

/// <summary>
/// Implementation of ObjectStream binary output stream.
/// </summary>
public class ObjectStreamBinaryOut : ObjectStreamOut
{
	/// <summary>
	/// Constructor and destructor
	/// </summary>
	public ObjectStreamBinaryOut(Stream inStream) :
		base(inStream)
	{
		string header;
		header = string.Format(CultureInfo.InvariantCulture, "BOS{0,2}.{1:D2}", ObjectStream.sVersion, ObjectStream.sRevision);
		StreamWrite(Encoding.ASCII.GetBytes(header));
	}

	// The source writes the bytes of each value in memory order; every platform it supports is little endian, so this writes little endian

	///@name Output type specific operations
	public override void WriteDataType(EOSDataType inType)
	{
		Span<byte> b = stackalloc byte[sizeof(uint32)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, (uint32)inType);
		StreamWrite(b);
	}

	public override void WriteName(string inName)
	{
		WritePrimitiveData(inName);
	}

	public override void WriteIdentifier(uint32 inIdentifier)
	{
		Span<byte> b = stackalloc byte[sizeof(uint32)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, inIdentifier);
		StreamWrite(b);
	}

	public override void WriteCount(uint32 inCount)
	{
		Span<byte> b = stackalloc byte[sizeof(uint32)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, inCount);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(uint8 inPrimitive)
	{
		Span<byte> b = stackalloc byte[1];
		b[0] = inPrimitive;
		StreamWrite(b);
	}

	public override void WritePrimitiveData(uint16 inPrimitive)
	{
		Span<byte> b = stackalloc byte[sizeof(uint16)];
		BinaryPrimitives.WriteUInt16LittleEndian(b, inPrimitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(int inPrimitive)
	{
		Span<byte> b = stackalloc byte[sizeof(int)];
		BinaryPrimitives.WriteInt32LittleEndian(b, inPrimitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(uint32 inPrimitive)
	{
		Span<byte> b = stackalloc byte[sizeof(uint32)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, inPrimitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(uint64 inPrimitive)
	{
		Span<byte> b = stackalloc byte[sizeof(uint64)];
		BinaryPrimitives.WriteUInt64LittleEndian(b, inPrimitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(float inPrimitive)
	{
		Span<byte> b = stackalloc byte[sizeof(float)];
		BinaryPrimitives.WriteSingleLittleEndian(b, inPrimitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(double inPrimitive)
	{
		Span<byte> b = stackalloc byte[sizeof(double)];
		BinaryPrimitives.WriteDoubleLittleEndian(b, inPrimitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(bool inPrimitive)
	{
		Span<byte> b = stackalloc byte[1];
		b[0] = inPrimitive ? (byte)1 : (byte)0;
		StreamWrite(b);
	}

	public override void WritePrimitiveData(string inPrimitive)
	{
		// Empty strings are trivial
		if (string.IsNullOrEmpty(inPrimitive))
		{
			WritePrimitiveData((uint32)0);
			return;
		}

		// Check if we've already written this string
		if (mStringTable.TryGetValue(inPrimitive, out uint32 i))
		{
			WritePrimitiveData(i);
			return;
		}

		// Insert string in table
		mStringTable.TryAdd(inPrimitive, mNextStringID);
		mNextStringID++;

		// Write string (the bytes of a String are UTF-8)
		byte[] bytes = Encoding.UTF8.GetBytes(inPrimitive);
		uint32 len = Math.Min((uint32)bytes.Length, (uint32)0x7fffffff);
		WritePrimitiveData(len);
		StreamWrite(bytes.AsSpan(0, (int)len));
	}

	public override void WritePrimitiveData(in Float3 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.x);
		WritePrimitiveData(inPrimitive.y);
		WritePrimitiveData(inPrimitive.z);
	}

	public override void WritePrimitiveData(in Float4 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.x);
		WritePrimitiveData(inPrimitive.y);
		WritePrimitiveData(inPrimitive.z);
		WritePrimitiveData(inPrimitive.w);
	}

	public override void WritePrimitiveData(in Double3 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.x);
		WritePrimitiveData(inPrimitive.y);
		WritePrimitiveData(inPrimitive.z);
	}

	public override void WritePrimitiveData(in Vec3 inPrimitive)
	{
		// 3 * sizeof(float): the W component is not written
		WritePrimitiveData(inPrimitive.GetX());
		WritePrimitiveData(inPrimitive.GetY());
		WritePrimitiveData(inPrimitive.GetZ());
	}

	public override void WritePrimitiveData(in DVec3 inPrimitive)
	{
		// 3 * sizeof(double): the W component is not written
		WritePrimitiveData(inPrimitive.GetX());
		WritePrimitiveData(inPrimitive.GetY());
		WritePrimitiveData(inPrimitive.GetZ());
	}

	public override void WritePrimitiveData(in Vec4 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WritePrimitiveData(inPrimitive.GetY());
		WritePrimitiveData(inPrimitive.GetZ());
		WritePrimitiveData(inPrimitive.GetW());
	}

	public override void WritePrimitiveData(in UVec4 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WritePrimitiveData(inPrimitive.GetY());
		WritePrimitiveData(inPrimitive.GetZ());
		WritePrimitiveData(inPrimitive.GetW());
	}

	public override void WritePrimitiveData(in Quat inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetX());
		WritePrimitiveData(inPrimitive.GetY());
		WritePrimitiveData(inPrimitive.GetZ());
		WritePrimitiveData(inPrimitive.GetW());
	}

	public override void WritePrimitiveData(in Mat44 inPrimitive)
	{
		// sizeof(Mat44): the four columns
		WritePrimitiveData(inPrimitive.GetColumn4(0));
		WritePrimitiveData(inPrimitive.GetColumn4(1));
		WritePrimitiveData(inPrimitive.GetColumn4(2));
		WritePrimitiveData(inPrimitive.GetColumn4(3));
	}

	public override void WritePrimitiveData(in DMat44 inPrimitive)
	{
		WritePrimitiveData(inPrimitive.GetColumn4(0));
		WritePrimitiveData(inPrimitive.GetColumn4(1));
		WritePrimitiveData(inPrimitive.GetColumn4(2));
		WritePrimitiveData(inPrimitive.GetTranslation());
	}

	// using StringTable = UnorderedMap<String, uint32>;

	private Dictionary<string, uint32> mStringTable = new Dictionary<string, uint32>(StringComparer.Ordinal);
	private uint32 mNextStringID = 0x80000000;
}

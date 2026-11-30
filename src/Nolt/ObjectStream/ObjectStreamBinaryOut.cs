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
	public ObjectStreamBinaryOut(Stream stream) :
		base(stream)
	{
		string header;
		header = string.Format(CultureInfo.InvariantCulture, "BOS{0,2}.{1:D2}", ObjectStream.Version, ObjectStream.Revision);
		StreamWrite(Encoding.ASCII.GetBytes(header));
	}

	// The source writes the bytes of each value in memory order; every platform it supports is little endian, so this writes little endian

	///@name Output type specific operations
	public override void WriteDataType(OSDataType type)
	{
		Span<byte> b = stackalloc byte[sizeof(uint)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, (uint)type);
		StreamWrite(b);
	}

	public override void WriteName(string name) => WritePrimitiveData(name);

	public override void WriteIdentifier(uint identifier)
	{
		Span<byte> b = stackalloc byte[sizeof(uint)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, identifier);
		StreamWrite(b);
	}

	public override void WriteCount(uint count)
	{
		Span<byte> b = stackalloc byte[sizeof(uint)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, count);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(byte primitive)
	{
		Span<byte> b = stackalloc byte[1];
		b[0] = primitive;
		StreamWrite(b);
	}

	public override void WritePrimitiveData(ushort primitive)
	{
		Span<byte> b = stackalloc byte[sizeof(ushort)];
		BinaryPrimitives.WriteUInt16LittleEndian(b, primitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(int primitive)
	{
		Span<byte> b = stackalloc byte[sizeof(int)];
		BinaryPrimitives.WriteInt32LittleEndian(b, primitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(uint primitive)
	{
		Span<byte> b = stackalloc byte[sizeof(uint)];
		BinaryPrimitives.WriteUInt32LittleEndian(b, primitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(ulong primitive)
	{
		Span<byte> b = stackalloc byte[sizeof(ulong)];
		BinaryPrimitives.WriteUInt64LittleEndian(b, primitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(float primitive)
	{
		Span<byte> b = stackalloc byte[sizeof(float)];
		BinaryPrimitives.WriteSingleLittleEndian(b, primitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(double primitive)
	{
		Span<byte> b = stackalloc byte[sizeof(double)];
		BinaryPrimitives.WriteDoubleLittleEndian(b, primitive);
		StreamWrite(b);
	}

	public override void WritePrimitiveData(bool primitive)
	{
		Span<byte> b = stackalloc byte[1];
		b[0] = primitive ? (byte)1 : (byte)0;
		StreamWrite(b);
	}

	public override void WritePrimitiveData(string primitive)
	{
		// Empty strings are trivial
		if (string.IsNullOrEmpty(primitive))
		{
			WritePrimitiveData((uint)0);
			return;
		}

		// Check if we've already written this string
		if (_stringTable.TryGetValue(primitive, out uint i))
		{
			WritePrimitiveData(i);
			return;
		}

		// Insert string in table
		_stringTable.TryAdd(primitive, _nextStringID);
		_nextStringID++;

		// Write string (the bytes of a String are UTF-8)
		byte[] bytes = Encoding.UTF8.GetBytes(primitive);
		uint len = Math.Min((uint)bytes.Length, (uint)0x7fffffff);
		WritePrimitiveData(len);
		StreamWrite(bytes.AsSpan(0, (int)len));
	}

	public override void WritePrimitiveData(in Float3 primitive)
	{
		WritePrimitiveData(primitive.x);
		WritePrimitiveData(primitive.y);
		WritePrimitiveData(primitive.z);
	}

	public override void WritePrimitiveData(in Float4 primitive)
	{
		WritePrimitiveData(primitive.x);
		WritePrimitiveData(primitive.y);
		WritePrimitiveData(primitive.z);
		WritePrimitiveData(primitive.w);
	}

	public override void WritePrimitiveData(in Double3 primitive)
	{
		WritePrimitiveData(primitive.x);
		WritePrimitiveData(primitive.y);
		WritePrimitiveData(primitive.z);
	}

	public override void WritePrimitiveData(in Vec3 primitive)
	{
		// 3 * sizeof(float): the W component is not written
		WritePrimitiveData(primitive.GetX());
		WritePrimitiveData(primitive.GetY());
		WritePrimitiveData(primitive.GetZ());
	}

	public override void WritePrimitiveData(in DVec3 primitive)
	{
		// 3 * sizeof(double): the W component is not written
		WritePrimitiveData(primitive.GetX());
		WritePrimitiveData(primitive.GetY());
		WritePrimitiveData(primitive.GetZ());
	}

	public override void WritePrimitiveData(in Vec4 primitive)
	{
		WritePrimitiveData(primitive.GetX());
		WritePrimitiveData(primitive.GetY());
		WritePrimitiveData(primitive.GetZ());
		WritePrimitiveData(primitive.GetW());
	}

	public override void WritePrimitiveData(in UVec4 primitive)
	{
		WritePrimitiveData(primitive.GetX());
		WritePrimitiveData(primitive.GetY());
		WritePrimitiveData(primitive.GetZ());
		WritePrimitiveData(primitive.GetW());
	}

	public override void WritePrimitiveData(in Quat primitive)
	{
		WritePrimitiveData(primitive.GetX());
		WritePrimitiveData(primitive.GetY());
		WritePrimitiveData(primitive.GetZ());
		WritePrimitiveData(primitive.GetW());
	}

	public override void WritePrimitiveData(in Mat44 primitive)
	{
		// sizeof(Mat44): the four columns
		WritePrimitiveData(primitive.GetColumn4(0));
		WritePrimitiveData(primitive.GetColumn4(1));
		WritePrimitiveData(primitive.GetColumn4(2));
		WritePrimitiveData(primitive.GetColumn4(3));
	}

	public override void WritePrimitiveData(in DMat44 primitive)
	{
		WritePrimitiveData(primitive.GetColumn4(0));
		WritePrimitiveData(primitive.GetColumn4(1));
		WritePrimitiveData(primitive.GetColumn4(2));
		WritePrimitiveData(primitive.GetTranslation());
	}

	// using StringTable = UnorderedMap<String, uint32>;

	private readonly Dictionary<string, uint> _stringTable = new(StringComparer.Ordinal);
	private uint _nextStringID = 0x80000000;
}

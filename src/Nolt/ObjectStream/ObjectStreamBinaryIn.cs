// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Buffers.Binary;
using System.Text;

namespace Nolt;

/// <summary>
/// Implementation of ObjectStream binary input stream.
/// </summary>
public class ObjectStreamBinaryIn : ObjectStreamIn
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ObjectStreamBinaryIn(Stream stream) :
		base(stream)
	{
	}

	// The source reads the bytes of each value in memory order; every platform it supports is little endian, so this reads little endian

	///@name Input type specific operations
	public override bool ReadDataType(out EOSDataType outType)
	{
		outType = EOSDataType.Invalid;
		uint32 type;
		if (!ReadUInt32(out type)) return false;
		outType = (EOSDataType)type;
		return true;
	}

	public override bool ReadName(out string name) => ReadPrimitiveData(out name);

	public override bool ReadIdentifier(out uint32 identifier) => ReadUInt32(out identifier);

	public override bool ReadCount(out uint32 count) => ReadUInt32(out count);

	public override bool ReadPrimitiveData(out uint8 primitive)
	{
		primitive = 0;
		Span<byte> b = stackalloc byte[1];
		if (!StreamRead(b)) return false;
		primitive = b[0];
		return true;
	}

	public override bool ReadPrimitiveData(out uint16 primitive)
	{
		primitive = 0;
		Span<byte> b = stackalloc byte[sizeof(uint16)];
		if (!StreamRead(b)) return false;
		primitive = BinaryPrimitives.ReadUInt16LittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out int primitive)
	{
		primitive = 0;
		Span<byte> b = stackalloc byte[sizeof(int)];
		if (!StreamRead(b)) return false;
		primitive = BinaryPrimitives.ReadInt32LittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out uint32 primitive) => ReadUInt32(out primitive);

	public override bool ReadPrimitiveData(out uint64 primitive)
	{
		primitive = 0;
		Span<byte> b = stackalloc byte[sizeof(uint64)];
		if (!StreamRead(b)) return false;
		primitive = BinaryPrimitives.ReadUInt64LittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out float primitive)
	{
		primitive = 0;
		Span<byte> b = stackalloc byte[sizeof(float)];
		if (!StreamRead(b)) return false;
		primitive = BinaryPrimitives.ReadSingleLittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out double primitive)
	{
		primitive = 0;
		Span<byte> b = stackalloc byte[sizeof(double)];
		if (!StreamRead(b)) return false;
		primitive = BinaryPrimitives.ReadDoubleLittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out bool primitive)
	{
		primitive = false;
		Span<byte> b = stackalloc byte[1];
		if (!StreamRead(b)) return false;
		primitive = b[0] != 0;
		return true;
	}

	public override bool ReadPrimitiveData(out string primitive)
	{
		primitive = "";

		// Read length or ID of string
		uint32 len;
		if (!ReadPrimitiveData(out len))
			return false;

		// Check empty string
		if (len == 0)
		{
			primitive = "";
			return true;
		}

		// Check if it is an ID in the string table
		if ((len & 0x80000000) != 0)
		{
			if (!_stringTable.TryGetValue(len, out string? i))
				return false;
			primitive = i;
			return true;
		}

		// Read the string
		byte[] data = new byte[len];
		if (!StreamRead(data)) return false;
		int terminator = Array.IndexOf(data, (byte)0); // The source makes a C string of the bytes
		primitive = Encoding.UTF8.GetString(data, 0, terminator >= 0 ? terminator : data.Length);

		// Insert string in table
		_stringTable.TryAdd(_nextStringID, primitive);
		_nextStringID++;
		return true;
	}

	public override bool ReadPrimitiveData(out Float3 primitive)
	{
		primitive = new Float3();
		float x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z)) return false;
		primitive = new Float3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Float4 primitive)
	{
		primitive = new Float4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w)) return false;
		primitive = new Float4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Double3 primitive)
	{
		primitive = new Double3();
		double x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z)) return false;
		primitive = new Double3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Vec3 outPrimitive)
	{
		outPrimitive = new Vec3();
		Float3 primitive;
		if (!ReadPrimitiveData(out primitive)) return false;
		outPrimitive = new Vec3(primitive); // Use Float3 constructor so that we initialize W too
		return true;
	}

	public override bool ReadPrimitiveData(out DVec3 outPrimitive)
	{
		outPrimitive = new DVec3();
		Double3 primitive;
		if (!ReadPrimitiveData(out primitive)) return false;
		outPrimitive = new DVec3(primitive); // Use Float3 constructor so that we initialize W too
		return true;
	}

	public override bool ReadPrimitiveData(out Vec4 primitive)
	{
		primitive = new Vec4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w)) return false;
		primitive = new Vec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out UVec4 primitive)
	{
		primitive = new UVec4();
		uint32 x, y, z, w;
		if (!ReadUInt32(out x) || !ReadUInt32(out y) || !ReadUInt32(out z) || !ReadUInt32(out w)) return false;
		primitive = new UVec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Quat primitive)
	{
		primitive = new Quat();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w)) return false;
		primitive = new Quat(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Mat44 primitive)
	{
		primitive = new Mat44();
		Vec4 c0, c1, c2, c3;
		if (!ReadPrimitiveData(out c0) || !ReadPrimitiveData(out c1) || !ReadPrimitiveData(out c2) || !ReadPrimitiveData(out c3)) return false;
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

	private bool ReadUInt32(out uint32 value)
	{
		value = 0;
		Span<byte> b = stackalloc byte[sizeof(uint32)];
		if (!StreamRead(b)) return false;
		value = BinaryPrimitives.ReadUInt32LittleEndian(b);
		return true;
	}

	// using StringTable = UnorderedMap<uint32, String>;

	private readonly Dictionary<uint32, string> _stringTable = new();
	private uint32 _nextStringID = 0x80000000;
}

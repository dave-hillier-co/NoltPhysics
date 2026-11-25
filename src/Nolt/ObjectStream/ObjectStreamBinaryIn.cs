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
	public ObjectStreamBinaryIn(Stream inStream) :
		base(inStream)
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

	public override bool ReadName(out string outName)
	{
		return ReadPrimitiveData(out outName);
	}

	public override bool ReadIdentifier(out uint32 outIdentifier)
	{
		return ReadUInt32(out outIdentifier);
	}

	public override bool ReadCount(out uint32 outCount)
	{
		return ReadUInt32(out outCount);
	}

	public override bool ReadPrimitiveData(out uint8 outPrimitive)
	{
		outPrimitive = 0;
		Span<byte> b = stackalloc byte[1];
		if (!StreamRead(b)) return false;
		outPrimitive = b[0];
		return true;
	}

	public override bool ReadPrimitiveData(out uint16 outPrimitive)
	{
		outPrimitive = 0;
		Span<byte> b = stackalloc byte[sizeof(uint16)];
		if (!StreamRead(b)) return false;
		outPrimitive = BinaryPrimitives.ReadUInt16LittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out int outPrimitive)
	{
		outPrimitive = 0;
		Span<byte> b = stackalloc byte[sizeof(int)];
		if (!StreamRead(b)) return false;
		outPrimitive = BinaryPrimitives.ReadInt32LittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out uint32 outPrimitive)
	{
		return ReadUInt32(out outPrimitive);
	}

	public override bool ReadPrimitiveData(out uint64 outPrimitive)
	{
		outPrimitive = 0;
		Span<byte> b = stackalloc byte[sizeof(uint64)];
		if (!StreamRead(b)) return false;
		outPrimitive = BinaryPrimitives.ReadUInt64LittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out float outPrimitive)
	{
		outPrimitive = 0;
		Span<byte> b = stackalloc byte[sizeof(float)];
		if (!StreamRead(b)) return false;
		outPrimitive = BinaryPrimitives.ReadSingleLittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out double outPrimitive)
	{
		outPrimitive = 0;
		Span<byte> b = stackalloc byte[sizeof(double)];
		if (!StreamRead(b)) return false;
		outPrimitive = BinaryPrimitives.ReadDoubleLittleEndian(b);
		return true;
	}

	public override bool ReadPrimitiveData(out bool outPrimitive)
	{
		outPrimitive = false;
		Span<byte> b = stackalloc byte[1];
		if (!StreamRead(b)) return false;
		outPrimitive = b[0] != 0;
		return true;
	}

	public override bool ReadPrimitiveData(out string outPrimitive)
	{
		outPrimitive = "";

		// Read length or ID of string
		uint32 len;
		if (!ReadPrimitiveData(out len))
			return false;

		// Check empty string
		if (len == 0)
		{
			outPrimitive = "";
			return true;
		}

		// Check if it is an ID in the string table
		if ((len & 0x80000000) != 0)
		{
			if (!mStringTable.TryGetValue(len, out string? i))
				return false;
			outPrimitive = i;
			return true;
		}

		// Read the string
		byte[] data = new byte[len];
		if (!StreamRead(data)) return false;
		int terminator = Array.IndexOf(data, (byte)0); // The source makes a C string of the bytes
		outPrimitive = Encoding.UTF8.GetString(data, 0, terminator >= 0 ? terminator : data.Length);

		// Insert string in table
		mStringTable.TryAdd(mNextStringID, outPrimitive);
		mNextStringID++;
		return true;
	}

	public override bool ReadPrimitiveData(out Float3 outPrimitive)
	{
		outPrimitive = new Float3();
		float x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z)) return false;
		outPrimitive = new Float3(x, y, z);
		return true;
	}

	public override bool ReadPrimitiveData(out Float4 outPrimitive)
	{
		outPrimitive = new Float4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w)) return false;
		outPrimitive = new Float4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Double3 outPrimitive)
	{
		outPrimitive = new Double3();
		double x, y, z;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z)) return false;
		outPrimitive = new Double3(x, y, z);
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

	public override bool ReadPrimitiveData(out Vec4 outPrimitive)
	{
		outPrimitive = new Vec4();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w)) return false;
		outPrimitive = new Vec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out UVec4 outPrimitive)
	{
		outPrimitive = new UVec4();
		uint32 x, y, z, w;
		if (!ReadUInt32(out x) || !ReadUInt32(out y) || !ReadUInt32(out z) || !ReadUInt32(out w)) return false;
		outPrimitive = new UVec4(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Quat outPrimitive)
	{
		outPrimitive = new Quat();
		float x, y, z, w;
		if (!ReadPrimitiveData(out x) || !ReadPrimitiveData(out y) || !ReadPrimitiveData(out z) || !ReadPrimitiveData(out w)) return false;
		outPrimitive = new Quat(x, y, z, w);
		return true;
	}

	public override bool ReadPrimitiveData(out Mat44 outPrimitive)
	{
		outPrimitive = new Mat44();
		Vec4 c0, c1, c2, c3;
		if (!ReadPrimitiveData(out c0) || !ReadPrimitiveData(out c1) || !ReadPrimitiveData(out c2) || !ReadPrimitiveData(out c3)) return false;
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

	private bool ReadUInt32(out uint32 outValue)
	{
		outValue = 0;
		Span<byte> b = stackalloc byte[sizeof(uint32)];
		if (!StreamRead(b)) return false;
		outValue = BinaryPrimitives.ReadUInt32LittleEndian(b);
		return true;
	}

	// using StringTable = UnorderedMap<uint32, String>;

	private Dictionary<uint32, string> mStringTable = new Dictionary<uint32, string>();
	private uint32 mNextStringID = 0x80000000;
}

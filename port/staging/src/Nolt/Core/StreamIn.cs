// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public delegate void StreamReadElement<T>(StreamIn inS, ref T outElement);

/// <summary>
/// Simple binary input stream
/// </summary>
public abstract class StreamIn
{
	// Virtual destructor

	/// <summary>
	/// Read a string of bytes from the binary stream
	/// </summary>
	public abstract void ReadBytes(Span<byte> outData);

	/// <summary>
	/// Returns true when an attempt has been made to read past the end of the file.
	/// Note that this follows the convention of std::basic_ios::eof which only returns true when an attempt is made to read past the end, not when the read pointer is at the end.
	/// </summary>
	public abstract bool IsEOF();

	/// <summary>
	/// Returns true if there was an IO failure
	/// </summary>
	public abstract bool IsFailed();

	/// <summary>
	/// Read a primitive (e.g. float, int, etc.) from the binary stream
	/// </summary>
	public void Read<T>(out T outT) where T : unmanaged
	{
		outT = default;
		ReadBytes(MemoryMarshal.AsBytes(new Span<T>(ref outT)));
	}

	/// <summary>
	/// Read a vector of primitives from the binary stream
	/// </summary>
	public void Read<T>(ref List<T> outT) where T : unmanaged
	{
		uint32 len = (uint32)outT.Count; // Initialize to previous array size, this is used for validation in the StateRecorder class
		Read(out len);
		if (!IsEOF() && !IsFailed())
		{
			outT.Resize((int)len);
			// PORT-TODO(template): if constexpr selects Read(Vec3), Read(DVec3) or Read(DMat44) at compile time; the generic call below resolves to Read<T>, which reads the whole element including W
			if (typeof(T) == typeof(Vec3) || typeof(T) == typeof(DVec3) || typeof(T) == typeof(DMat44))
			{
				// These types have unused components that we don't want to read
				// PORT-TODO(type): Array<T, A>::size_type has no entry in the type map; int is used to index List<T>
				for (int i = 0; i < len; ++i)
					Read(out CollectionsMarshal.AsSpan(outT)[i]);
			}
			else
			{
				// Read all elements at once
				ReadBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(outT)));
			}
		}
		else
			outT.Clear();
	}

	/// <summary>
	/// Read a string from the binary stream (reads the number of characters and then the characters)
	/// </summary>
	// PORT-TODO(type): std::basic_string is a mutable buffer that ReadBytes fills in place; System.String is immutable and has no data() form
	public void Read(ref string outString)
	{
		uint32 len = 0;
		Read(out len);
		if (!IsEOF() && !IsFailed())
		{
			// outString.resize(len);
			// ReadBytes(outString.data(), len * sizeof(Type));
		}
		else
			outString = "";
	}

	/// <summary>
	/// Read a vector of primitives from the binary stream using a custom function to read the elements
	/// </summary>
	public void Read<T>(List<T> outT, StreamReadElement<T> inReadElement)
	{
		uint32 len = (uint32)outT.Count; // Initialize to previous array size, this is used for validation in the StateRecorder class
		Read(out len);
		if (!IsEOF() && !IsFailed())
		{
			outT.Resize((int)len);
			// PORT-TODO(type): Array<T, A>::size_type has no entry in the type map; int is used to index List<T>
			for (int i = 0; i < len; ++i)
				inReadElement(this, ref CollectionsMarshal.AsSpan(outT)[i]);
		}
		else
			outT.Clear();
	}

	/// <summary>
	/// Read a Vec3 (don't read W)
	/// </summary>
	public void Read(out Vec3 outVec)
	{
		outVec = default;
		// PORT-TODO(memory): ReadBytes(&outVec, 3 * sizeof(float)) reads 3 of the 4 lanes of Vec3 storage; the Span<byte> form has no byte count, so the read is held back
		// ReadBytes(&outVec, 3 * sizeof(float));
		outVec = Vec3.sFixW(outVec.mValue);
	}

	/// <summary>
	/// Read a DVec3 (don't read W)
	/// </summary>
	public void Read(out DVec3 outVec)
	{
		outVec = default;
		// PORT-TODO(memory): ReadBytes(&outVec, 3 * sizeof(double)) reads 3 of the 4 lanes of DVec3 storage; the Span<byte> form has no byte count, so the read is held back
		// ReadBytes(&outVec, 3 * sizeof(double));
		outVec = DVec3.sFixW(outVec.mValue);
	}

	/// <summary>
	/// Read a DMat44 (don't read W component of translation)
	/// </summary>
	public void Read(out DMat44 outVec)
	{
		Vec4 x = new Vec4(), y = new Vec4(), z = new Vec4();
		Read(out x);
		Read(out y);
		Read(out z);

		DVec3 t = new DVec3();
		Read(out t);

		outVec = new DMat44(x, y, z, t);
	}
}

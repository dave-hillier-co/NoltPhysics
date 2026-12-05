// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public delegate void StreamReadElement<T>(StreamIn s, ref T element);

/// <summary>
/// Simple binary input stream
/// </summary>
public abstract class StreamIn
{
	// Virtual destructor

	/// <summary>
	/// Read a string of bytes from the binary stream
	/// </summary>
	public abstract void ReadBytes(Span<byte> data);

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
	public void Read<T>(ref T t) where T : unmanaged => ReadBytes(MemoryMarshal.AsBytes(new Span<T>(ref t)));

	/// <summary>
	/// Read a vector of primitives from the binary stream
	/// </summary>
	public void Read<T>(ref List<T> t) where T : unmanaged
	{
		uint len = (uint)t.Count; // Initialize to previous array size, this is used for validation in the StateRecorder class
		Read(ref len);
		if (!IsEOF() && !IsFailed())
		{
			t.Resize((int)len);
			if (typeof(T) == typeof(Vec3) || typeof(T) == typeof(DVec3) || typeof(T) == typeof(DMat44))
			{
				// These types have unused components that we don't want to read
				for (int i = 0; i < len; ++i)
				{
					if (typeof(T) == typeof(Vec3))
						Read(ref Unsafe.As<T, Vec3>(ref CollectionsMarshal.AsSpan(t)[i]));
					else if (typeof(T) == typeof(DVec3))
						Read(ref Unsafe.As<T, DVec3>(ref CollectionsMarshal.AsSpan(t)[i]));
					else
						Read(ref Unsafe.As<T, DMat44>(ref CollectionsMarshal.AsSpan(t)[i]));
				}
			}
			else
			{
				// Read all elements at once
				ReadBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(t)));
			}
		}
		else
			t.Clear();
	}

	/// <summary>
	/// Read a string from the binary stream (reads the number of characters and then the characters)
	/// </summary>
	public void Read(ref string outString)
	{
		uint len = 0;
		Read(ref len);
		if (!IsEOF() && !IsFailed())
		{
			// The source resizes the string and reads the characters into it in place. A C# string is
			// immutable, so the characters (one byte each, as in the source's String) are read into a buffer.
			byte[] characters = new byte[len];
			// outString.resize(len) keeps the existing characters, which StateRecorder validation compares against
			if (outString != null)
				System.Text.Encoding.Latin1.GetBytes(outString.AsSpan(0, Math.Min(outString.Length, (int)len)), characters);
			ReadBytes(characters);
			outString = System.Text.Encoding.Latin1.GetString(characters);
		}
		else
			outString = "";
	}

	/// <summary>
	/// Read a vector of primitives from the binary stream using a custom function to read the elements
	/// </summary>
	public void Read<[System.Diagnostics.CodeAnalysis.DynamicallyAccessedMembers(System.Diagnostics.CodeAnalysis.DynamicallyAccessedMemberTypes.PublicParameterlessConstructor)] T>(List<T> t, StreamReadElement<T> readElement)
	{
		uint len = (uint)t.Count; // Initialize to previous array size, this is used for validation in the StateRecorder class
		Read(ref len);
		if (!IsEOF() && !IsFailed())
		{
			t.Resize((int)len);
			for (int i = 0; i < len; ++i)
				readElement(this, ref CollectionsMarshal.AsSpan(t)[i]);
		}
		else
			t.Clear();
	}

	/// <summary>
	/// Read a Vec3 (don't read W)
	/// </summary>
	public void Read(ref Vec3 vec)
	{
		// ReadBytes(&outVec, 3 * sizeof(float));
		Span<float> lanes = stackalloc float[4];
		vec.Value.CopyTo(lanes); // ReadBytes reads into the existing value, which StateRecorder validation compares against
		ReadBytes(MemoryMarshal.AsBytes(lanes.Slice(0, 3)));
		vec.Value = Vector128.Create<float>(lanes);
		vec = Vec3.FixW(vec.Value);
	}

	/// <summary>
	/// Read a DVec3 (don't read W)
	/// </summary>
	public void Read(ref DVec3 vec)
	{
		// ReadBytes(&outVec, 3 * sizeof(double));
		Span<double> lanes = stackalloc double[4];
		vec.Value.CopyTo(lanes); // ReadBytes reads into the existing value, which StateRecorder validation compares against
		ReadBytes(MemoryMarshal.AsBytes(lanes.Slice(0, 3)));
		vec.Value = Vector256.Create<double>(lanes);
		vec = DVec3.FixW(vec.Value);
	}

	/// <summary>
	/// Read a DMat44 (don't read W component of translation)
	/// </summary>
	public void Read(ref DMat44 vec)
	{
		Vec4 x = new(), y = new(), z = new();
		Read(ref x);
		Read(ref y);
		Read(ref z);

		DVec3 t = new();
		Read(ref t);

		vec = new DMat44(x, y, z, t);
	}
}

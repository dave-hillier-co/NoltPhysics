// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Simple binary output stream
/// </summary>
public abstract class StreamOut
{
	// Virtual destructor

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public abstract void WriteBytes(ReadOnlySpan<byte> data);

	/// <summary>
	/// Returns true if there was an IO failure
	/// </summary>
	public abstract bool IsFailed();

	/// <summary>
	/// Write a primitive (e.g. float, int, etc.) to the binary stream
	/// </summary>
	public void Write<T>(in T t) where T : unmanaged => WriteBytes(MemoryMarshal.AsBytes(new ReadOnlySpan<T>(in t)));

	/// <summary>
	/// Write a vector of primitives to the binary stream
	/// </summary>
	public void Write<T>(List<T> t) where T : unmanaged
	{
		uint32 len = (uint32)t.Count;
		Write(len);
		if (!IsFailed())
		{
			if (typeof(T) == typeof(Vec3) || typeof(T) == typeof(DVec3) || typeof(T) == typeof(DMat44))
			{
				// These types have unused components that we don't want to write
				for (size_t i = 0; i < len; ++i)
					{
						if (typeof(T) == typeof(Vec3))
							Write((Vec3)(object)t[(int)i]);
						else if (typeof(T) == typeof(DVec3))
							Write((DVec3)(object)t[(int)i]);
						else
							Write((DMat44)(object)t[(int)i]);
					}
			}
			else
			{
				// Write all elements at once
				WriteBytes(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(t)));
			}
		}
	}

	/// <summary>
	/// Write a string to the binary stream (writes the number of characters and then the characters)
	/// </summary>
	public void Write(string inString)
	{
		uint32 len = (uint32)inString.Length;
		Write(len);
		if (!IsFailed())
			WriteBytes(System.Text.Encoding.Latin1.GetBytes(inString));
	}

	/// <summary>
	/// Write a vector of primitives to the binary stream using a custom write function
	/// </summary>
	public void Write<T>(List<T> t, StreamWriteElement<T> writeElement)
	{
		uint32 len = (uint32)t.Count;
		Write(len);
		if (!IsFailed())
			for (size_t i = 0; i < len; ++i)
				writeElement(t[(int)i], this);
	}

	/// <summary>
	/// Write a Vec3 (don't write W)
	/// </summary>
	public void Write(in Vec3 vec) => WriteBytes(MemoryMarshal.AsBytes(new ReadOnlySpan<Vec3>(in vec)).Slice(0, 3 * sizeof(float)));

	/// <summary>
	/// Write a DVec3 (don't write W)
	/// </summary>
	public void Write(in DVec3 vec) => WriteBytes(MemoryMarshal.AsBytes(new ReadOnlySpan<DVec3>(in vec)).Slice(0, 3 * sizeof(double)));

	/// <summary>
	/// Write a DMat44 (don't write W component of translation)
	/// </summary>
	public void Write(in DMat44 vec)
	{
		Write(vec.GetColumn4(0));
		Write(vec.GetColumn4(1));
		Write(vec.GetColumn4(2));

		Write(vec.GetTranslation());
	}
}

public delegate void StreamWriteElement<T>(in T element, StreamOut s);

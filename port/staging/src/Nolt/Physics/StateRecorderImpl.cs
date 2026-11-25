// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Diagnostics;
using System.Globalization;

namespace Nolt;

/// <summary>
/// Implementation of the StateRecorder class that uses a stringstream as underlying store and that implements checking if the state doesn't change upon reading
/// </summary>
public sealed class StateRecorderImpl : StateRecorder
{
	// PORT-TODO(other): the move constructor is kept, but its implicit conversion operator is not emitted because it would convert the type to itself; the parameterless constructor from "= default" is omitted by convention, so C# only has this constructor
	/// <summary>
	/// Constructor
	/// </summary>
	public StateRecorderImpl(StateRecorderImpl inRHS) : base(inRHS)
	{
		mStream = inRHS.mStream;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void WriteBytes(ReadOnlySpan<byte> inData)
	{
		mStream.Write(inData);
	}

	/// <summary>
	/// Rewind the stream for reading
	/// </summary>
	public void Rewind()
	{
		mStream.Seek(0, SeekOrigin.Begin);
	}

	/// <summary>
	/// Clear the stream for reuse
	/// </summary>
	public void Clear()
	{
		// PORT-TODO(type): clear() resets the fail flag and str({}) empties the buffer; the type map gives no StringWriter form for either
		mStream.clear();
		mStream.str({});
	}

	/// <summary>
	/// Read a string of bytes from the binary stream
	/// </summary>
	public override void ReadBytes(Span<byte> outData)
	{
		if (IsValidating())
		{
			// Read data in temporary buffer to compare with current value
			Span<byte> data = stackalloc byte[(int)outData.Length];
			mStream.ReadExactly(data);
			// PORT-TODO(memory): memcmp has no entry in the conventions; SequenceEqual is the candidate, to be confirmed
			if (!data.SequenceEqual(outData))
			{
				// Mismatch, print error
				Trace("Mismatch reading %u bytes", (uint)outData.Length);
				for (size_t i = 0; i < (size_t)outData.Length; ++i)
				{
					int b1 = outData[(int)i];
					int b2 = data[(int)i];
					if (b1 != b2)
						Trace("Offset %d: %02X -> %02X", i, b1, b2);
				}
				Debugger.Break();
			}

			// Copy the temporary data to the final destination
			data.CopyTo(outData);
			return;
		}

		mStream.ReadExactly(outData);
	}

	// See StreamIn
	public override bool IsEOF() { return mStream.Position == mStream.Length; }

	// See StreamIn / StreamOut
	// PORT-TODO(type): fail() is a flag tracked by the wrapper; the type map names no wrapper member for it
	public override bool IsFailed() { return mStream.fail(); }

	/// <summary>
	/// Compare this state with a reference state and ensure they are the same
	/// </summary>
	public bool IsEqual(StateRecorderImpl inReference)
	{
		// Get length of new state
		mStream.Seek(0, SeekOrigin.End);
		long this_len = mStream.Position;
		mStream.Seek(0, SeekOrigin.Begin);

		// Get length of old state
		inReference.mStream.Seek(0, SeekOrigin.End);
		long reference_len = inReference.mStream.Position;
		inReference.mStream.Seek(0, SeekOrigin.Begin);

		// Compare size
		bool fail = reference_len != this_len;
		if (fail)
		{
			Trace("Failed to properly recover state, different stream length!");
			return false;
		}

		// Compare byte by byte
		for (long i = 0, l = this_len; !fail && i < l; ++i)
		{
			fail = inReference.mStream.Read() != mStream.Read();
			if (fail)
			{
				Trace("Failed to properly recover state, different at offset %d!", (int)i);
				return false;
			}
		}

		return true;
	}

	/// <summary>
	/// Convert the binary data to a string
	/// </summary>
	public string GetData() { return mStream.ToString(); }

	/// <summary>
	/// Get size of the binary data in bytes
	/// </summary>
	public size_t GetDataSize() { return (size_t)mStream.Position; }

	// PORT-TODO(type): std::stringstream maps to StringWriter, but this unit also reads, seeks and rewinds the stream, which StringWriter cannot do; the field type needs a decision
	private StringWriter mStream = new StringWriter(CultureInfo.InvariantCulture);
}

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
	/// <summary>
	/// Constructor
	/// </summary>
	public StateRecorderImpl() { }

	public StateRecorderImpl(StateRecorderImpl inRHS) : base(inRHS)
	{
		mStream = inRHS.mStream;
		mReadPosition = inRHS.mReadPosition;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void WriteBytes(ReadOnlySpan<byte> inData)
	{
		// std::stringstream has separate read and write positions, writes always append
		mStream.Seek(0, SeekOrigin.End);
		mStream.Write(inData);
	}

	/// <summary>
	/// Rewind the stream for reading
	/// </summary>
	public void Rewind()
	{
		mReadPosition = 0;
	}

	/// <summary>
	/// Clear the stream for reuse
	/// </summary>
	public void Clear()
	{
		mFailed = false;
		mStream.SetLength(0);
		mReadPosition = 0;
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
			mStream.Seek(mReadPosition, SeekOrigin.Begin);
			try { mStream.ReadExactly(data); } catch (EndOfStreamException) { mFailed = true; }
			mReadPosition = mStream.Position;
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

		mStream.Seek(mReadPosition, SeekOrigin.Begin);
		try { mStream.ReadExactly(outData); } catch (EndOfStreamException) { mFailed = true; }
		mReadPosition = mStream.Position;
	}

	// See StreamIn
	public override bool IsEOF() { return mReadPosition == mStream.Length; }

	// See StreamIn / StreamOut
	public override bool IsFailed() { return mFailed; }

	/// <summary>
	/// Compare this state with a reference state and ensure they are the same
	/// </summary>
	public bool IsEqual(StateRecorderImpl inReference)
	{
		// Get length of new state
		long this_len = mStream.Length;
		mReadPosition = 0;

		// Get length of old state
		long reference_len = inReference.mStream.Length;
		inReference.mReadPosition = 0;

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
			inReference.mStream.Seek(inReference.mReadPosition++, SeekOrigin.Begin);
			int reference_byte = inReference.mStream.ReadByte();
			mStream.Seek(mReadPosition++, SeekOrigin.Begin);
			fail = reference_byte != mStream.ReadByte();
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
	public string GetData() { return System.Text.Encoding.Latin1.GetString(mStream.ToArray()); }

	/// <summary>
	/// Get size of the binary data in bytes
	/// </summary>
	public size_t GetDataSize() { return (size_t)mStream.Length; }

	private MemoryStream mStream = new MemoryStream();
	private long mReadPosition = 0;
	private bool mFailed = false;
}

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

	public StateRecorderImpl(StateRecorderImpl rhs) : base(rhs)
	{
		_stream = rhs._stream;
		_readPosition = rhs._readPosition;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void WriteBytes(ReadOnlySpan<byte> data)
	{
		// std::stringstream has separate read and write positions, writes always append
		_stream.Seek(0, SeekOrigin.End);
		_stream.Write(data);
	}

	/// <summary>
	/// Rewind the stream for reading
	/// </summary>
	public void Rewind() => _readPosition = 0;

	/// <summary>
	/// Clear the stream for reuse
	/// </summary>
	public void Clear()
	{
		_failed = false;
		_stream.SetLength(0);
		_readPosition = 0;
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
			_stream.Seek(_readPosition, SeekOrigin.Begin);
			try { _stream.ReadExactly(data); } catch (EndOfStreamException) { _failed = true; }
			_readPosition = _stream.Position;
			if (!data.SequenceEqual(outData))
			{
				// Mismatch, print error
				Trace($"Mismatch reading {(uint)outData.Length} bytes");
				for (size_t i = 0; i < (size_t)outData.Length; ++i)
				{
					int b1 = outData[(int)i];
					int b2 = data[(int)i];
					if (b1 != b2)
						Trace($"Offset {i}: {b1:X2} -> {b2:X2}");
				}
				Debugger.Break();
			}

			// Copy the temporary data to the final destination
			data.CopyTo(outData);
			return;
		}

		_stream.Seek(_readPosition, SeekOrigin.Begin);
		try { _stream.ReadExactly(outData); } catch (EndOfStreamException) { _failed = true; }
		_readPosition = _stream.Position;
	}

	// See StreamIn
	public override bool IsEOF() => _readPosition == _stream.Length;

	// See StreamIn / StreamOut
	public override bool IsFailed() => _failed;

	/// <summary>
	/// Compare this state with a reference state and ensure they are the same
	/// </summary>
	public bool IsEqual(StateRecorderImpl reference)
	{
		// Get length of new state
		long thisLen = _stream.Length;
		_readPosition = 0;

		// Get length of old state
		long referenceLen = reference._stream.Length;
		reference._readPosition = 0;

		// Compare size
		bool fail = referenceLen != thisLen;
		if (fail)
		{
			Trace("Failed to properly recover state, different stream length!");
			return false;
		}

		// Compare byte by byte
		for (long i = 0, l = thisLen; !fail && i < l; ++i)
		{
			reference._stream.Seek(reference._readPosition++, SeekOrigin.Begin);
			int referenceByte = reference._stream.ReadByte();
			_stream.Seek(_readPosition++, SeekOrigin.Begin);
			fail = referenceByte != _stream.ReadByte();
			if (fail)
			{
				Trace($"Failed to properly recover state, different at offset {(int)i}!");
				return false;
			}
		}

		return true;
	}

	/// <summary>
	/// Convert the binary data to a string
	/// </summary>
	public string GetData() => System.Text.Encoding.Latin1.GetString(_stream.ToArray());

	/// <summary>
	/// Get size of the binary data in bytes
	/// </summary>
	public size_t GetDataSize() => (size_t)_stream.Length;

	private readonly MemoryStream _stream = new();
	private long _readPosition = 0;
	private bool _failed = false;
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Wrapper around std::ostream
/// </summary>
public class StreamOutWrapper : StreamOut
{
	/// <summary>
	/// Constructor
	/// </summary>
	public StreamOutWrapper(Stream? wrapped)
	{
		_wrapped = wrapped;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void WriteBytes(ReadOnlySpan<byte> data)
	{
		// C#: a std::ofstream that was never opened maps to a null Stream (type map: is_open is stream != null); writing to it sets the fail flag, as write() on an unopened ofstream sets badbit
		if (_wrapped == null)
		{
			_failed = true;
			return;
		}
		try
		{
			_wrapped.Write(data);
		}
		catch (IOException)
		{
			_failed = true;
		}
	}

	/// <summary>
	/// Returns true if there was an IO failure
	/// </summary>
	public override bool IsFailed() => _failed;

	private readonly Stream? _wrapped;
	private bool _failed;
}

/// <summary>
/// Wrapper around std::istream
/// </summary>
public class StreamInWrapper : StreamIn
{
	/// <summary>
	/// Constructor
	/// </summary>
	public StreamInWrapper(Stream? wrapped)
	{
		_wrapped = wrapped;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void ReadBytes(Span<byte> data)
	{
		// C#: a std::ifstream that was never opened maps to a null Stream (type map: is_open is stream != null); read() on it sets failbit
		if (_wrapped == null)
		{
			_failed = true;
			return;
		}
		try
		{
			_wrapped.ReadExactly(data);
		}
		catch (EndOfStreamException)
		{
			// Like std::istream::read, a short read sets both eofbit and failbit
			_eof = true;
			_failed = true;
		}
		catch (IOException)
		{
			_failed = true;
		}
	}

	/// <summary>
	/// Returns true when an attempt has been made to read past the end of the file
	/// </summary>
	public override bool IsEOF() => _eof;

	/// <summary>
	/// Returns true if there was an IO failure
	/// </summary>
	public override bool IsFailed() => _failed;

	private readonly Stream? _wrapped;
	private bool _eof;
	private bool _failed;
}

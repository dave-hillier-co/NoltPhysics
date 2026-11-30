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
	public StreamOutWrapper(Stream? ioWrapped)
	{
		mWrapped = ioWrapped;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void WriteBytes(ReadOnlySpan<byte> inData)
	{
		// C#: a std::ofstream that was never opened maps to a null Stream (type map: is_open is stream != null); writing to it sets the fail flag, as write() on an unopened ofstream sets badbit
		if (mWrapped == null)
		{
			mFailed = true;
			return;
		}
		try
		{
			mWrapped.Write(inData);
		}
		catch (IOException)
		{
			mFailed = true;
		}
	}

	/// <summary>
	/// Returns true if there was an IO failure
	/// </summary>
	public override bool IsFailed()
	{
		return mFailed;
	}

	private readonly Stream? mWrapped;
	private bool mFailed;
}

/// <summary>
/// Wrapper around std::istream
/// </summary>
public class StreamInWrapper : StreamIn
{
	/// <summary>
	/// Constructor
	/// </summary>
	public StreamInWrapper(Stream? ioWrapped)
	{
		mWrapped = ioWrapped;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void ReadBytes(Span<byte> outData)
	{
		// C#: a std::ifstream that was never opened maps to a null Stream (type map: is_open is stream != null); read() on it sets failbit
		if (mWrapped == null)
		{
			mFailed = true;
			return;
		}
		try
		{
			mWrapped.ReadExactly(outData);
		}
		catch (EndOfStreamException)
		{
			// Like std::istream::read, a short read sets both eofbit and failbit
			mEOF = true;
			mFailed = true;
		}
		catch (IOException)
		{
			mFailed = true;
		}
	}

	/// <summary>
	/// Returns true when an attempt has been made to read past the end of the file
	/// </summary>
	public override bool IsEOF()
	{
		return mEOF;
	}

	/// <summary>
	/// Returns true if there was an IO failure
	/// </summary>
	public override bool IsFailed()
	{
		return mFailed;
	}

	private readonly Stream? mWrapped;
	private bool mEOF;
	private bool mFailed;
}

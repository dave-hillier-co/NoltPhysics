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
	public StreamOutWrapper(Stream ioWrapped)
	{
		mWrapped = ioWrapped;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void WriteBytes(ReadOnlySpan<byte> inData)
	{
		// PORT-TODO(other): brief does not name the exception types that set the fail flag; IOException only is used here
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

	private Stream mWrapped;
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
	public StreamInWrapper(Stream ioWrapped)
	{
		mWrapped = ioWrapped;
	}

	/// <summary>
	/// Write a string of bytes to the binary stream
	/// </summary>
	public override void ReadBytes(Span<byte> outData)
	{
		// PORT-TODO(other): brief does not name the exception types that set the fail flag; IOException only is used here
		try
		{
			mWrapped.ReadExactly(outData);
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
		return mWrapped.Position >= mWrapped.Length;
	}

	/// <summary>
	/// Returns true if there was an IO failure
	/// </summary>
	public override bool IsFailed()
	{
		return mFailed;
	}

	private Stream mWrapped;
	private bool mFailed;
}

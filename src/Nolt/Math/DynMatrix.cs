// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Collections.Generic;
using System.Runtime.InteropServices;

namespace Nolt;

/// <summary>
/// Dynamic resizable matrix class
/// </summary>
public readonly struct DynMatrix : IMatrix
{
	private readonly uint mRows;
	private readonly uint mCols;
	private readonly List<float> mElements;

	/// <summary>
	/// Constructor
	/// </summary>
	public DynMatrix(in DynMatrix inRHS)
	{
		mRows = inRHS.mRows;
		mCols = inRHS.mCols;
		mElements = new List<float>(inRHS.mElements);
	}

	public DynMatrix(uint inRows, uint inCols)
	{
		mRows = inRows;
		mCols = inCols;
		mElements = new List<float>();
		mElements.Resize((int)(inRows * inCols));
	}

	/// <summary>
	/// Access an element
	/// </summary>
	public readonly ref float this[uint inRow, uint inCol]
	{
		get
		{
			JPH.Assert(inRow < mRows && inCol < mCols);
			return ref CollectionsMarshal.AsSpan(mElements)[(int)(inRow * mCols + inCol)];
		}
	}

	/// <summary>
	/// Get dimensions
	/// </summary>
	public readonly uint GetCols()
	{
		return mCols;
	}

	public readonly uint GetRows()
	{
		return mRows;
	}
}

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
	public DynMatrix(in DynMatrix rhs)
	{
		mRows = rhs.mRows;
		mCols = rhs.mCols;
		mElements = new List<float>(rhs.mElements);
	}

	public DynMatrix(uint rows, uint cols)
	{
		mRows = rows;
		mCols = cols;
		mElements = new List<float>();
		mElements.Resize((int)(rows * cols));
	}

	/// <summary>
	/// Access an element
	/// </summary>
	public readonly ref float this[uint row, uint col]
	{
		get
		{
			JPH.Assert(row < mRows && col < mCols);
			return ref CollectionsMarshal.AsSpan(mElements)[(int)(row * mCols + col)];
		}
	}

	/// <summary>
	/// Get dimensions
	/// </summary>
	public readonly uint GetCols() => mCols;

	public readonly uint GetRows() => mRows;
}

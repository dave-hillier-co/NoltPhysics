// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Collections.Generic;
using System.Runtime.InteropServices;

namespace Nolt;

/// <summary>
/// Dynamic resizable matrix class
/// </summary>
public struct DynMatrix
{
	// PORT-TODO(other): the C++ defaulted copy constructor copies the elements of mElements; a C# struct copy shares the List<float> instance, so copies alias each other
	private uint mRows;
	private uint mCols;
	private List<float> mElements;

	/// <summary>
	/// Constructor
	/// </summary>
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
	// PORT-TODO(other): the C++ const and non-const operator () overloads share one ref-returning indexer, since C# has no const overload; reads return the element by reference
	public ref float this[uint inRow, uint inCol]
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

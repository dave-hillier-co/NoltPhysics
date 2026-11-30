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
	private readonly uint _rows;
	private readonly uint _cols;
	private readonly List<float> _elements;

	/// <summary>
	/// Constructor
	/// </summary>
	public DynMatrix(in DynMatrix rhs)
	{
		_rows = rhs._rows;
		_cols = rhs._cols;
		_elements = new List<float>(rhs._elements);
	}

	public DynMatrix(uint rows, uint cols)
	{
		_rows = rows;
		_cols = cols;
		_elements = new List<float>();
		_elements.Resize((int)(rows * cols));
	}

	/// <summary>
	/// Access an element
	/// </summary>
	public readonly ref float this[uint row, uint col]
	{
		get
		{
			JPH.Assert(row < _rows && col < _cols);
			return ref CollectionsMarshal.AsSpan(_elements)[(int)(row * _cols + col)];
		}
	}

	/// <summary>
	/// Get dimensions
	/// </summary>
	public readonly uint GetCols() => _cols;

	public readonly uint GetRows() => _rows;
}

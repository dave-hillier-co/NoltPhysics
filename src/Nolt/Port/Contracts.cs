using System;

namespace Nolt;

// Template contracts from port/contracts.json (kind: interface) whose dependencies exist today.
// The others are in Contracts.Pending.cs.
public interface IMatrix
{
	uint GetRows();
	uint GetCols();
	ref float this[uint inRow, uint inColumn] { get; }
}

public interface IVector
{
	uint GetRows();
	ref float this[uint inIndex] { get; }
}

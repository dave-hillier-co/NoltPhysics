// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// A set of points (x, y) that form a linear curve
public struct LinearCurve
{
	/// <summary>
	/// A point on the curve
	/// </summary>
	public struct Point
	{
		[Serialize(0, "mX")]
		public float X = 0.0f;

		[Serialize(1, "mY")]
		public float Y = 0.0f;

		public Point() { }
	}

	/// <summary>
	/// Remove all points
	/// </summary>
	public readonly void Clear() => Points.Clear();

	/// <summary>
	/// Reserve memory for inNumPoints points
	/// </summary>
	public readonly void Reserve(uint numPoints) => Points.EnsureCapacity((int)numPoints);

	/// <summary>
	/// Add a point to the curve. Points must be inserted in ascending X or Sort() needs to be called when all points have been added.
	/// @param inX X value
	/// @param inY Y value
	/// </summary>
	public void AddPoint(float x, float y) => Points.Add(new Point { X = x, Y = y });

	/// <summary>
	/// Sort the points on X ascending
	/// </summary>
	public readonly void Sort() => QuickSort(CollectionsMarshal.AsSpan(Points), 0, Points.Count, (lhs, rhs) => lhs.X < rhs.X);

	/// <summary>
	/// Get the lowest X value
	/// </summary>
	public readonly float GetMinX() => Points.Count == 0 ? 0.0f : Points[0].X;

	/// <summary>
	/// Get the highest X value
	/// </summary>
	public readonly float GetMaxX() => Points.Count == 0 ? 0.0f : Points[^1].X;

	/// <summary>
	/// Sample value on the curve
	/// @param inX X value to sample at
	/// @return Interpolated Y value
	/// </summary>
	public readonly float GetValue(float x)
	{
		if (Points.Count == 0)
			return 0.0f;

		int i2 = PortAlgorithms.LowerBound(CollectionsMarshal.AsSpan(Points), x, (point, value) => point.X < value);

		if (i2 == 0)
			return Points[0].Y;
		else if (i2 == Points.Count)
			return Points[^1].Y;

		int i1 = i2 - 1;
		return Points[i1].Y + (x - Points[i1].X) * (Points[i2].Y - Points[i1].Y) / (Points[i2].X - Points[i1].X);
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut stream) => stream.Write(Points);

	/// <summary>
	/// Restore the state of this object from inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream) => stream.Read(ref Points);

	/// <summary>
	/// The points on the curve, should be sorted ascending by x
	/// </summary>
	// using Points = Array<Point>;
	[Serialize(0, "mPoints")]
	public List<Point> Points;

	public LinearCurve()
	{
		Points = new List<Point>();
	}
}

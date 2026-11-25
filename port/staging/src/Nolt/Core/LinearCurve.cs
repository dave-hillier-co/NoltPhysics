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
		[Serialize(0)]
		public float mX = 0.0f;

		[Serialize(1)]
		public float mY = 0.0f;

		public Point() { }
	}

	/// <summary>
	/// Remove all points
	/// </summary>
	public void Clear()
	{
		mPoints.Clear();
	}

	/// <summary>
	/// Reserve memory for inNumPoints points
	/// </summary>
	public void Reserve(uint inNumPoints)
	{
		mPoints.EnsureCapacity((int)inNumPoints);
	}

	/// <summary>
	/// Add a point to the curve. Points must be inserted in ascending X or Sort() needs to be called when all points have been added.
	/// @param inX X value
	/// @param inY Y value
	/// </summary>
	public void AddPoint(float inX, float inY)
	{
		mPoints.Add(new Point { mX = inX, mY = inY });
	}

	/// <summary>
	/// Sort the points on X ascending
	/// </summary>
	public void Sort()
	{
		QuickSort(CollectionsMarshal.AsSpan(mPoints), 0, mPoints.Count, (inLHS, inRHS) => inLHS.mX < inRHS.mX);
	}

	/// <summary>
	/// Get the lowest X value
	/// </summary>
	public readonly float GetMinX()
	{
		return mPoints.Count == 0 ? 0.0f : mPoints[0].mX;
	}

	/// <summary>
	/// Get the highest X value
	/// </summary>
	public readonly float GetMaxX()
	{
		return mPoints.Count == 0 ? 0.0f : mPoints[^1].mX;
	}

	/// <summary>
	/// Sample value on the curve
	/// @param inX X value to sample at
	/// @return Interpolated Y value
	/// </summary>
	public readonly float GetValue(float inX)
	{
		if (mPoints.Count == 0)
			return 0.0f;

		// PORT-TODO(other): PortAlgorithms.LowerBound signature is not given in the brief; confirm the argument form and that it returns an index
		int i2 = PortAlgorithms.LowerBound(CollectionsMarshal.AsSpan(mPoints), inX, (inPoint, inValue) => inPoint.mX < inValue);

		if (i2 == 0)
			return mPoints[0].mY;
		else if (i2 == mPoints.Count)
			return mPoints[^1].mY;

		int i1 = i2 - 1;
		return mPoints[i1].mY + (inX - mPoints[i1].mX) * (mPoints[i2].mY - mPoints[i1].mY) / (mPoints[i2].mX - mPoints[i1].mX);
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mPoints);
	}

	/// <summary>
	/// Restore the state of this object from inStream.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(mPoints);
	}

	/// <summary>
	/// The points on the curve, should be sorted ascending by x
	/// </summary>
	// using Points = Array<Point>;
	[Serialize(0)]
	// PORT-TODO(other): C++ default-constructs mPoints to an empty Array; a default-constructed LinearCurve here leaves the List null
	public List<Point> mPoints;
}

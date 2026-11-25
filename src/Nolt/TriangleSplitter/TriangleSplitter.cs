// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A class that splits a triangle list into two parts for building a tree
/// </summary>
public abstract class TriangleSplitter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TriangleSplitter(VertexList inVertices, IndexedTriangleList inTriangles)
	{
		mVertices = inVertices;
		mTriangles = inTriangles;
		mSortedTriangleIdx.Resize(inTriangles.Count);
		mCentroids.Resize(inTriangles.Count + 1); // Add 1 so we can load with Vec3::sLoadFloat3Unsafe

		for (uint t = 0; t < (uint)inTriangles.Count; ++t)
		{
			// Initially triangles start unsorted
			mSortedTriangleIdx[(int)t] = t;

			// Calculate centroid
			ref Float3 centroid = ref CollectionsMarshal.AsSpan(mCentroids)[(int)t];
			inTriangles[(int)t].GetCentroid(inVertices).StoreFloat3(out centroid);
		}

		// Make sure Vec3::sLoatFloat3Unsafe doesn't read uninitialized data
		mCentroids[^1] = new Float3(0, 0, 0);
	}

	// Virtual destructor

	public struct Stats
	{
		public string? mSplitterName = null;
		public int mLeafSize = 0;

		public Stats() { }
	}

	/// <summary>
	/// Get stats of splitter
	/// </summary>
	public abstract void GetStats(ref Stats outStats);

	/// <summary>
	/// Helper struct to indicate triangle range before and after the split
	/// </summary>
	public struct Range
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Range(uint inBegin, uint inEnd)
		{
			mBegin = inBegin;
			mEnd = inEnd;
		}

		/// <summary>
		/// Get number of triangles in range
		/// </summary>
		public readonly uint Count()
		{
			return mEnd - mBegin;
		}

		/// <summary>
		/// Start and end index (end = 1 beyond end)
		/// </summary>
		public uint mBegin;
		public uint mEnd;
	}

	/// <summary>
	/// Range of triangles to start with
	/// </summary>
	public Range GetInitialRange()
	{
		return new Range(0, (uint)mSortedTriangleIdx.Count);
	}

	/// <summary>
	/// Split triangles into two groups left and right, returns false if no split could be made
	/// @param inTriangles The range of triangles (in mSortedTriangleIdx) to process
	/// @param outLeft On return this will contain the ranges for the left subpart. mSortedTriangleIdx may have been shuffled.
	/// @param outRight On return this will contain the ranges for the right subpart. mSortedTriangleIdx may have been shuffled.
	/// @return Returns true when a split was found
	/// </summary>
	public abstract bool Split(in Range inTriangles, out Range outLeft, out Range outRight);

	/// <summary>
	/// Get the list of vertices
	/// </summary>
	public VertexList GetVertices()
	{
		return mVertices;
	}

	/// <summary>
	/// Get triangle by index
	/// </summary>
	public ref readonly IndexedTriangle GetTriangle(uint inIdx)
	{
		return ref CollectionsMarshal.AsSpan(mTriangles)[(int)mSortedTriangleIdx[(int)inIdx]];
	}

	/// <summary>
	/// Helper function to split triangles based on dimension and split value
	/// </summary>
	protected bool SplitInternal(in Range inTriangles, uint inDimension, float inSplit, out Range outLeft, out Range outRight)
	{
		// Divide triangles
		int start = (int)inTriangles.mBegin;
		int end = (int)inTriangles.mEnd;
		while (start < end)
		{
			// Search for first element that is on the right hand side of the split plane
			while (start < end && mCentroids[(int)mSortedTriangleIdx[start]][(int)inDimension] < inSplit)
				++start;

			// Search for the first element that is on the left hand side of the split plane
			while (start < end && mCentroids[(int)mSortedTriangleIdx[end - 1]][(int)inDimension] >= inSplit)
				--end;

			if (start < end)
			{
				// Swap the two elements
				--end;
				(mSortedTriangleIdx[start], mSortedTriangleIdx[end]) = (mSortedTriangleIdx[end], mSortedTriangleIdx[start]);
				++start;
			}
		}
		JPH.Assert(start == end);

		uint start_idx = (uint)start;

#if JPH_ENABLE_ASSERTS
		// Validate division algorithm
		JPH.Assert(inTriangles.mBegin <= start_idx);
		JPH.Assert(start_idx <= inTriangles.mEnd);
		for (uint i = inTriangles.mBegin; i < start_idx; ++i)
			JPH.Assert(mCentroids[(int)mSortedTriangleIdx[(int)i]][(int)inDimension] < inSplit);
		for (uint i = start_idx; i < inTriangles.mEnd; ++i)
			JPH.Assert(mCentroids[(int)mSortedTriangleIdx[(int)i]][(int)inDimension] >= inSplit);
#endif

		outLeft = new Range(inTriangles.mBegin, start_idx);
		outRight = new Range(start_idx, inTriangles.mEnd);
		return outLeft.Count() > 0 && outRight.Count() > 0;
	}

	/// <summary>
	/// Vertices of the indexed triangles
	/// </summary>
	protected VertexList mVertices;

	/// <summary>
	/// Unsorted triangles
	/// </summary>
	protected IndexedTriangleList mTriangles;

	/// <summary>
	/// Unsorted centroids of triangles
	/// </summary>
	protected List<Float3> mCentroids = new List<Float3>();

	/// <summary>
	/// Indices to sort triangles
	/// </summary>
	protected List<uint> mSortedTriangleIdx = new List<uint>();
}

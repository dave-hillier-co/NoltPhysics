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
	public TriangleSplitter(VertexList vertices, IndexedTriangleList triangles)
	{
		Vertices = vertices;
		Triangles = triangles;
		SortedTriangleIdx.Resize(triangles.Count);
		Centroids.Resize(triangles.Count + 1); // Add 1 so we can load with Vec3.LoadFloat3Unsafe

		for (uint t = 0; t < (uint)triangles.Count; ++t)
		{
			// Initially triangles start unsorted
			SortedTriangleIdx[(int)t] = t;

			// Calculate centroid
			ref Float3 centroid = ref CollectionsMarshal.AsSpan(Centroids)[(int)t];
			triangles[(int)t].GetCentroid(vertices).StoreFloat3(out centroid);
		}

		// Make sure Vec3.LoatFloat3Unsafe doesn't read uninitialized data
		Centroids[^1] = new Float3(0, 0, 0);
	}

	// Virtual destructor

	public struct Stats
	{
		public string? SplitterName = null;
		public int LeafSize = 0;

		public Stats() { }
	}

	/// <summary>
	/// Get stats of splitter
	/// </summary>
	public abstract void GetStats(ref Stats stats);

	/// <summary>
	/// Helper struct to indicate triangle range before and after the split
	/// </summary>
	public struct Range
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Range(uint begin, uint end)
		{
			Begin = begin;
			End = end;
		}

		/// <summary>
		/// Get number of triangles in range
		/// </summary>
		public readonly uint Count() => End - Begin;

		/// <summary>
		/// Start and end index (end = 1 beyond end)
		/// </summary>
		public uint Begin;
		public uint End;
	}

	/// <summary>
	/// Range of triangles to start with
	/// </summary>
	public Range GetInitialRange() => new Range(0, (uint)SortedTriangleIdx.Count);

	/// <summary>
	/// Split triangles into two groups left and right, returns false if no split could be made
	/// </summary>
	/// <param name="triangles">The range of triangles (in SortedTriangleIdx) to process</param>
	/// <param name="left">On return this will contain the ranges for the left subpart. SortedTriangleIdx may have been shuffled.</param>
	/// <param name="right">On return this will contain the ranges for the right subpart. SortedTriangleIdx may have been shuffled.</param>
	/// <returns>Returns true when a split was found</returns>
	public abstract bool Split(in Range triangles, out Range left, out Range right);

	/// <summary>
	/// Get the list of vertices
	/// </summary>
	public VertexList GetVertices() => Vertices;

	/// <summary>
	/// Get triangle by index
	/// </summary>
	public ref readonly IndexedTriangle GetTriangle(uint idx) => ref CollectionsMarshal.AsSpan(Triangles)[(int)SortedTriangleIdx[(int)idx]];

	/// <summary>
	/// Helper function to split triangles based on dimension and split value
	/// </summary>
	protected bool SplitInternal(in Range triangles, uint dimension, float split, out Range left, out Range right)
	{
		// Divide triangles
		int start = (int)triangles.Begin;
		int end = (int)triangles.End;
		while (start < end)
		{
			// Search for first element that is on the right hand side of the split plane
			while (start < end && Centroids[(int)SortedTriangleIdx[start]][(int)dimension] < split)
				++start;

			// Search for the first element that is on the left hand side of the split plane
			while (start < end && Centroids[(int)SortedTriangleIdx[end - 1]][(int)dimension] >= split)
				--end;

			if (start < end)
			{
				// Swap the two elements
				--end;
				(SortedTriangleIdx[start], SortedTriangleIdx[end]) = (SortedTriangleIdx[end], SortedTriangleIdx[start]);
				++start;
			}
		}
		JPH.Assert(start == end);

		uint startIdx = (uint)start;

#if JPH_ENABLE_ASSERTS
		// Validate division algorithm
		JPH.Assert(triangles.Begin <= startIdx);
		JPH.Assert(startIdx <= triangles.End);
		for (uint i = triangles.Begin; i < startIdx; ++i)
			JPH.Assert(Centroids[(int)SortedTriangleIdx[(int)i]][(int)dimension] < split);
		for (uint i = startIdx; i < triangles.End; ++i)
			JPH.Assert(Centroids[(int)SortedTriangleIdx[(int)i]][(int)dimension] >= split);
#endif

		left = new Range(triangles.Begin, startIdx);
		right = new Range(startIdx, triangles.End);
		return left.Count() > 0 && right.Count() > 0;
	}

	/// <summary>
	/// Vertices of the indexed triangles
	/// </summary>
	protected VertexList Vertices;

	/// <summary>
	/// Unsorted triangles
	/// </summary>
	protected IndexedTriangleList Triangles;

	/// <summary>
	/// Unsorted centroids of triangles
	/// </summary>
	protected List<Float3> Centroids = new();

	/// <summary>
	/// Indices to sort triangles
	/// </summary>
	protected List<uint> SortedTriangleIdx = new();
}

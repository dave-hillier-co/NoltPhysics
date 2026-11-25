// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Splitter using mean of axis with biggest centroid deviation
/// </summary>
public class TriangleSplitterMean : TriangleSplitter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TriangleSplitterMean(VertexList inVertices, IndexedTriangleList inTriangles) :
		base(inVertices, inTriangles)
	{
	}

	// See TriangleSplitter::GetStats
	public override void GetStats(ref Stats outStats)
	{
		outStats.mSplitterName = "TriangleSplitterMean";
	}

	// See TriangleSplitter::Split
	public override bool Split(in Range inTriangles, out Range outLeft, out Range outRight)
	{
		int begin = (int)inTriangles.mBegin;
		int end = (int)inTriangles.mEnd;

		// Calculate mean value for these triangles
		Vec3 mean = Vec3.sZero();
		for (int t = begin; t < end; ++t)
			mean += Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]);
		mean *= 1.0f / inTriangles.Count();

		// Calculate deviation
		Vec3 deviation = Vec3.sZero();
		for (int t = begin; t < end; ++t)
		{
			Vec3 delta = Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]) - mean;
			deviation += delta * delta;
		}
		deviation *= 1.0f / inTriangles.Count();

		// Calculate split plane
		uint dimension = (uint)deviation.GetHighestComponentIndex();
		float split = mean[dimension];

		return SplitInternal(inTriangles, dimension, split, out outLeft, out outRight);
	}
}

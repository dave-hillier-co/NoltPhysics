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
	public TriangleSplitterMean(VertexList vertices, IndexedTriangleList triangles) :
		base(vertices, triangles)
	{
	}

	// See TriangleSplitter::GetStats
	public override void GetStats(ref Stats stats) => stats.mSplitterName = "TriangleSplitterMean";

	// See TriangleSplitter::Split
	public override bool Split(in Range triangles, out Range left, out Range right)
	{
		int begin = (int)triangles.mBegin;
		int end = (int)triangles.mEnd;

		// Calculate mean value for these triangles
		Vec3 mean = Vec3.sZero();
		for (int t = begin; t < end; ++t)
			mean += Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]);
		mean *= 1.0f / triangles.Count();

		// Calculate deviation
		Vec3 deviation = Vec3.sZero();
		for (int t = begin; t < end; ++t)
		{
			Vec3 delta = Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]) - mean;
			deviation += delta * delta;
		}
		deviation *= 1.0f / triangles.Count();

		// Calculate split plane
		uint dimension = (uint)deviation.GetHighestComponentIndex();
		float split = mean[dimension];

		return SplitInternal(triangles, dimension, split, out left, out right);
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Binning splitter approach taken from: Realtime Ray Tracing on GPU with BVH-based Packet Traversal by Johannes Gunther et al.
/// </summary>
public class TriangleSplitterBinning : TriangleSplitter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public TriangleSplitterBinning(VertexList inVertices, IndexedTriangleList inTriangles, uint inMinNumBins = 8, uint inMaxNumBins = 128, uint inNumTrianglesPerBin = 6) :
		base(inVertices, inTriangles)
	{
		mMinNumBins = inMinNumBins;
		mMaxNumBins = inMaxNumBins;
		mNumTrianglesPerBin = inNumTrianglesPerBin;

		mBins.Resize((int)(mMaxNumBins * 3)); // mMaxNumBins per dimension
	}

	// See TriangleSplitter::GetStats
	public override void GetStats(ref Stats outStats)
	{
		outStats.mSplitterName = "TriangleSplitterBinning";
	}

	// See TriangleSplitter::Split
	public override bool Split(in Range inTriangles, out Range outLeft, out Range outRight)
	{
		outLeft = default;
		outRight = default;

		int begin = (int)inTriangles.mBegin;
		int end = (int)inTriangles.mEnd;

		// Calculate bounds for this range
		AABox centroid_bounds = new AABox();
		for (int t = begin; t < end; ++t)
			centroid_bounds.Encapsulate(Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]));

		// Convert bounds to min coordinate and size
		// Prevent division by zero if one of the dimensions is zero
		const float cMinSize = 1.0e-5f;
		Vec3 bounds_min = centroid_bounds.mMin;
		Vec3 bounds_size = Vec3.sMax(centroid_bounds.mMax - bounds_min, Vec3.sReplicate(cMinSize));

		float best_cp = FLT_MAX;
		uint best_dim = 0xffffffff;
		float best_split = 0;

		// Bin in all dimensions
		uint num_bins = Clamp(inTriangles.Count() / mNumTrianglesPerBin, mMinNumBins, mMaxNumBins);

		// Initialize bins
		for (uint dim = 0; dim < 3; ++dim)
		{
			// Get bounding box size for this dimension
			float bounds_min_dim = bounds_min[dim];
			float bounds_size_dim = bounds_size[dim];

			// Get the bins for this dimension
			Span<Bin> bins_dim = CollectionsMarshal.AsSpan(mBins).Slice((int)(num_bins * dim));

			for (uint b = 0; b < num_bins; ++b)
			{
				ref Bin bin = ref bins_dim[(int)b];
				bin.mBounds.SetEmpty();
				bin.mMinCentroid = bounds_min_dim + bounds_size_dim * (b + 1) / num_bins;
				bin.mNumTriangles = 0;
			}
		}

		// Bin all triangles in all dimensions at once
		for (int t = begin; t < end; ++t)
		{
			Vec3 centroid_pos = Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]);

			AABox triangle_bounds = AABox.sFromTriangle(mVertices, mTriangles[(int)mSortedTriangleIdx[t]]);

			Vec3 bin_no_f = (centroid_pos - bounds_min) / bounds_size * (float)num_bins;
			UVec4 bin_no = UVec4.sMin(bin_no_f.ToInt(), UVec4.sReplicate(num_bins - 1));

			for (uint dim = 0; dim < 3; ++dim)
			{
				// Select bin
				ref Bin bin = ref CollectionsMarshal.AsSpan(mBins)[(int)(num_bins * dim + bin_no[dim])];

				// Accumulate triangle in bin
				bin.mBounds.Encapsulate(triangle_bounds);
				bin.mMinCentroid = centroid_pos[dim] < bin.mMinCentroid ? centroid_pos[dim] : bin.mMinCentroid;
				bin.mNumTriangles++;
			}
		}

		for (uint dim = 0; dim < 3; ++dim)
		{
			// Skip axis if too small
			if (bounds_size[dim] <= cMinSize)
				continue;

			// Get the bins for this dimension
			Span<Bin> bins_dim = CollectionsMarshal.AsSpan(mBins).Slice((int)(num_bins * dim));

			// Calculate totals left to right
			AABox prev_bounds = new AABox();
			int prev_triangles = 0;
			for (uint b = 0; b < num_bins; ++b)
			{
				ref Bin bin = ref bins_dim[(int)b];
				bin.mBoundsAccumulatedLeft = prev_bounds; // Don't include this node as we'll take a split on the left side of the bin
				bin.mNumTrianglesAccumulatedLeft = (uint)prev_triangles;
				prev_bounds.Encapsulate(bin.mBounds);
				prev_triangles += (int)bin.mNumTriangles;
			}

			// Calculate totals right to left
			prev_bounds.SetEmpty();
			prev_triangles = 0;
			for (int b = (int)(num_bins - 1); b >= 0; --b)
			{
				ref Bin bin = ref bins_dim[b];
				prev_bounds.Encapsulate(bin.mBounds);
				prev_triangles += (int)bin.mNumTriangles;
				bin.mBoundsAccumulatedRight = prev_bounds;
				bin.mNumTrianglesAccumulatedRight = (uint)prev_triangles;
			}

			// Get best splitting plane
			for (uint b = 1; b < num_bins; ++b) // Start at 1 since selecting bin 0 would result in everything ending up on the right side
			{
				// Calculate surface area heuristic and see if it is better than the current best
				ref readonly Bin bin = ref bins_dim[(int)b];
				float cp = bin.mBoundsAccumulatedLeft.GetSurfaceArea() * bin.mNumTrianglesAccumulatedLeft + bin.mBoundsAccumulatedRight.GetSurfaceArea() * bin.mNumTrianglesAccumulatedRight;
				if (cp < best_cp)
				{
					best_cp = cp;
					best_dim = dim;
					best_split = bin.mMinCentroid;
				}
			}
		}

		// No split found?
		if (best_dim == 0xffffffff)
			return false;

		return SplitInternal(inTriangles, best_dim, best_split, out outLeft, out outRight);
	}

	// Configuration
	private readonly uint mMinNumBins;
	private readonly uint mMaxNumBins;
	private readonly uint mNumTrianglesPerBin;

	private struct Bin
	{
		public Bin() { }

		// Properties of this bin
		public AABox mBounds = new AABox();
		public float mMinCentroid;
		public uint mNumTriangles;

		// Accumulated data from left most / right most bin to current (including this bin)
		public AABox mBoundsAccumulatedLeft = new AABox();
		public AABox mBoundsAccumulatedRight = new AABox();
		public uint mNumTrianglesAccumulatedLeft;
		public uint mNumTrianglesAccumulatedRight;
	}

	// Scratch area to store the bins
	private List<Bin> mBins = new List<Bin>();
}

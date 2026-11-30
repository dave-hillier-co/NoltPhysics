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
	public TriangleSplitterBinning(VertexList vertices, IndexedTriangleList triangles, uint minNumBins = 8, uint maxNumBins = 128, uint numTrianglesPerBin = 6) :
		base(vertices, triangles)
	{
		_minNumBins = minNumBins;
		_maxNumBins = maxNumBins;
		_numTrianglesPerBin = numTrianglesPerBin;

		_bins.Resize((int)(_maxNumBins * 3)); // mMaxNumBins per dimension
	}

	// See TriangleSplitter::GetStats
	public override void GetStats(ref Stats stats) => stats.mSplitterName = "TriangleSplitterBinning";

	// See TriangleSplitter::Split
	public override bool Split(in Range triangles, out Range left, out Range right)
	{
		left = default;
		right = default;

		int begin = (int)triangles.mBegin;
		int end = (int)triangles.mEnd;

		// Calculate bounds for this range
		AABox centroidBounds = new();
		for (int t = begin; t < end; ++t)
			centroidBounds.Encapsulate(Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]));

		// Convert bounds to min coordinate and size
		// Prevent division by zero if one of the dimensions is zero
		const float MinSize = 1.0e-5f;
		Vec3 boundsMin = centroidBounds.mMin;
		Vec3 boundsSize = Vec3.sMax(centroidBounds.mMax - boundsMin, Vec3.sReplicate(MinSize));

		float bestCp = FLT_MAX;
		uint bestDim = 0xffffffff;
		float bestSplit = 0;

		// Bin in all dimensions
		uint numBins = Clamp(triangles.Count() / _numTrianglesPerBin, _minNumBins, _maxNumBins);

		// Initialize bins
		for (uint dim = 0; dim < 3; ++dim)
		{
			// Get bounding box size for this dimension
			float boundsMinDim = boundsMin[dim];
			float boundsSizeDim = boundsSize[dim];

			// Get the bins for this dimension
			Span<Bin> binsDim = CollectionsMarshal.AsSpan(_bins).Slice((int)(numBins * dim));

			for (uint b = 0; b < numBins; ++b)
			{
				ref Bin bin = ref binsDim[(int)b];
				bin.mBounds.SetEmpty();
				bin.mMinCentroid = boundsMinDim + boundsSizeDim * (b + 1) / numBins;
				bin.mNumTriangles = 0;
			}
		}

		// Bin all triangles in all dimensions at once
		for (int t = begin; t < end; ++t)
		{
			Vec3 centroidPos = Vec3.sLoadFloat3Unsafe(mCentroids[(int)mSortedTriangleIdx[t]]);

			AABox triangleBounds = AABox.sFromTriangle(mVertices, mTriangles[(int)mSortedTriangleIdx[t]]);

			Vec3 binNoF = (centroidPos - boundsMin) / boundsSize * (float)numBins;
			UVec4 binNo = UVec4.sMin(binNoF.ToInt(), UVec4.sReplicate(numBins - 1));

			for (uint dim = 0; dim < 3; ++dim)
			{
				// Select bin
				ref Bin bin = ref CollectionsMarshal.AsSpan(_bins)[(int)(numBins * dim + binNo[dim])];

				// Accumulate triangle in bin
				bin.mBounds.Encapsulate(triangleBounds);
				bin.mMinCentroid = centroidPos[dim] < bin.mMinCentroid ? centroidPos[dim] : bin.mMinCentroid;
				bin.mNumTriangles++;
			}
		}

		for (uint dim = 0; dim < 3; ++dim)
		{
			// Skip axis if too small
			if (boundsSize[dim] <= MinSize)
				continue;

			// Get the bins for this dimension
			Span<Bin> binsDim = CollectionsMarshal.AsSpan(_bins).Slice((int)(numBins * dim));

			// Calculate totals left to right
			AABox prevBounds = new();
			int prevTriangles = 0;
			for (uint b = 0; b < numBins; ++b)
			{
				ref Bin bin = ref binsDim[(int)b];
				bin.mBoundsAccumulatedLeft = prevBounds; // Don't include this node as we'll take a split on the left side of the bin
				bin.mNumTrianglesAccumulatedLeft = (uint)prevTriangles;
				prevBounds.Encapsulate(bin.mBounds);
				prevTriangles += (int)bin.mNumTriangles;
			}

			// Calculate totals right to left
			prevBounds.SetEmpty();
			prevTriangles = 0;
			for (int b = (int)(numBins - 1); b >= 0; --b)
			{
				ref Bin bin = ref binsDim[b];
				prevBounds.Encapsulate(bin.mBounds);
				prevTriangles += (int)bin.mNumTriangles;
				bin.mBoundsAccumulatedRight = prevBounds;
				bin.mNumTrianglesAccumulatedRight = (uint)prevTriangles;
			}

			// Get best splitting plane
			for (uint b = 1; b < numBins; ++b) // Start at 1 since selecting bin 0 would result in everything ending up on the right side
			{
				// Calculate surface area heuristic and see if it is better than the current best
				ref readonly Bin bin = ref binsDim[(int)b];
				float cp = bin.mBoundsAccumulatedLeft.GetSurfaceArea() * bin.mNumTrianglesAccumulatedLeft + bin.mBoundsAccumulatedRight.GetSurfaceArea() * bin.mNumTrianglesAccumulatedRight;
				if (cp < bestCp)
				{
					bestCp = cp;
					bestDim = dim;
					bestSplit = bin.mMinCentroid;
				}
			}
		}

		// No split found?
		if (bestDim == 0xffffffff)
			return false;

		return SplitInternal(triangles, bestDim, bestSplit, out left, out right);
	}

	// Configuration
	private readonly uint _minNumBins;
	private readonly uint _maxNumBins;
	private readonly uint _numTrianglesPerBin;

	private struct Bin
	{
		public Bin() { }

		// Properties of this bin
		public AABox mBounds = new();
		public float mMinCentroid;
		public uint mNumTriangles;

		// Accumulated data from left most / right most bin to current (including this bin)
		public AABox mBoundsAccumulatedLeft = new();
		public AABox mBoundsAccumulatedRight = new();
		public uint mNumTrianglesAccumulatedLeft;
		public uint mNumTrianglesAccumulatedRight;
	}

	// Scratch area to store the bins
	private readonly List<Bin> _bins = new();
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using static Nolt.HeightFieldShapeConstants;

namespace Nolt;

//#define JPH_DEBUG_HEIGHT_FIELD

// class ConvexShape;
// class CollideShapeSettings;
// class TempAllocator;

/// <summary>
/// Constants for HeightFieldShape, this was moved out of the HeightFieldShape because of a linker bug
/// </summary>
public static partial class HeightFieldShapeConstants
{
	/// <summary>
	/// Value used to create gaps in the height field
	/// </summary>
	public const float cNoCollisionValue = FLT_MAX;

	/// <summary>
	/// Stack size to use during WalkHeightField
	/// </summary>
	public const int cStackSize = 128;

	/// <summary>
	/// A position in the hierarchical grid is defined by a level (which grid), x and y position. We encode this in a single uint32 as: level &lt;&lt; 28 | y &lt;&lt; 14 | x
	/// </summary>
	public const uint cNumBitsXY = 14;
	public const uint cMaskBitsXY = (1 << (int)cNumBitsXY) - 1;
	public const uint cLevelShift = 2 * cNumBitsXY;

	/// <summary>
	/// When height samples are converted to 16 bit:
	/// </summary>
	/// <summary>
	/// This is the magic value for 'no collision'
	/// </summary>
	public const uint16 cNoCollisionValue16 = 0xffff;
	/// <summary>
	/// This is the maximum allowed height value
	/// </summary>
	public const uint16 cMaxHeightValue16 = 0xfffe;

	/// <summary>
	/// Maximum value for HeightFieldShapeSettings::mBitsPerSample
	/// </summary>
	public const uint32 cMaxBitsPerSample = 16;
}

/// <summary>
/// Class that constructs a HeightFieldShape
/// </summary>
public sealed class HeightFieldShapeSettings : ShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public HeightFieldShapeSettings()
	{
	}

	/// <summary>
	/// Create a height field shape of inSampleCount * inSampleCount vertices.
	/// The height field is a surface defined by: inOffset + inScale * (x, inSamples[y * inSampleCount + x], y).
	/// where x and y are integers in the range x and y e [0, inSampleCount - 1].
	/// inSampleCount: inSampleCount / mBlockSize must be minimally 2 and a power of 2 is the most efficient in terms of performance and storage.
	/// inSamples: inSampleCount^2 vertices.
	/// inMaterialIndices: (inSampleCount - 1)^2 indices that index into inMaterialList.
	/// </summary>
	public HeightFieldShapeSettings(ReadOnlySpan<float> samples, Vec3Arg offset, Vec3Arg scale, uint32 sampleCount, ReadOnlySpan<uint8> materialIndices = default, PhysicsMaterialList materialList = null)
	{
		mOffset = offset;
		mScale = scale;
		mSampleCount = sampleCount;

		materialList ??= new PhysicsMaterialList();

		mHeightSamples.Assign(samples.Slice(0, (int)Square(sampleCount)));

		if (!(materialList.Count == 0) && !materialIndices.IsEmpty)
		{
			mMaterialIndices.Assign(materialIndices.Slice(0, (int)Square(sampleCount - 1)));
			mMaterials = new PhysicsMaterialList(materialList);
		}
		else
		{
			JPH.Assert(materialList.Count == 0);
			JPH.Assert(materialIndices.IsEmpty);
		}
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new HeightFieldShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>
	/// Determine the minimal and maximal value of mHeightSamples (will ignore cNoCollisionValue)
	/// @param outMinValue The minimal value of mHeightSamples or FLT_MAX if no samples have collision
	/// @param outMaxValue The maximal value of mHeightSamples or -FLT_MAX if no samples have collision
	/// @param outQuantizationScale (value - outMinValue) * outQuantizationScale quantizes a height sample to 16 bits
	/// </summary>
	public void DetermineMinAndMaxSample(out float minValue, out float maxValue, out float quantizationScale)
	{
		// Determine min and max value
		minValue = mMinHeightValue;
		maxValue = mMaxHeightValue;
		foreach (float h in mHeightSamples)
			if (h != cNoCollisionValue)
			{
				minValue = (h < minValue ? h : minValue);
				maxValue = (maxValue < h ? h : maxValue);
			}

		// Prevent dividing by zero by setting a minimal height difference
		float heightDiff = ((maxValue - minValue) < 1.0e-6f ? 1.0e-6f : (maxValue - minValue));

		// Calculate the scale factor to quantize to 16 bits
		quantizationScale = (float)cMaxHeightValue16 / heightDiff;
	}

	/// <summary>
	/// Given mBlockSize, mSampleCount and mHeightSamples, calculate the amount of bits needed to stay below absolute error inMaxError
	/// @param inMaxError Maximum allowed error in mHeightSamples after compression (note that this does not take mScale.Y into account)
	/// @return Needed bits per sample in the range [1, 16].
	/// </summary>
	public uint32 CalculateBitsPerSampleForError(float maxError)
	{
		// Start with 1 bit per sample
		uint32 bitsPerSample = 1;

		// Determine total range
		float minValue, maxValue, scale;
		DetermineMinAndMaxSample(out minValue, out maxValue, out scale);
		if (minValue < maxValue)
		{
			// Loop over all blocks
			for (uint y = 0; y < mSampleCount; y += mBlockSize)
				for (uint x = 0; x < mSampleCount; x += mBlockSize)
				{
					// Determine min and max block value + take 1 sample border just like we do while building the hierarchical grids
					float blockMinValue = FLT_MAX, blockMaxValue = -FLT_MAX;
					for (uint bx = x; bx < (mSampleCount < (x + mBlockSize + 1) ? mSampleCount : (x + mBlockSize + 1)); ++bx)
						for (uint by = y; by < (mSampleCount < (y + mBlockSize + 1) ? mSampleCount : (y + mBlockSize + 1)); ++by)
						{
							float h = mHeightSamples[(int)(by * mSampleCount + bx)];
							if (h != cNoCollisionValue)
							{
								blockMinValue = (h < blockMinValue ? h : blockMinValue);
								blockMaxValue = (blockMaxValue < h ? h : blockMaxValue);
							}
						}

					if (blockMinValue < blockMaxValue)
					{
						// Quantize then dequantize block min/max value
						blockMinValue = minValue + MathF.Floor((blockMinValue - minValue) * scale) / scale;
						blockMaxValue = minValue + MathF.Ceiling((blockMaxValue - minValue) * scale) / scale;
						float blockHeight = blockMaxValue - blockMinValue;

						// Loop over the block again
						for (uint bx = x; bx < (mSampleCount < (x + mBlockSize) ? mSampleCount : (x + mBlockSize)); ++bx)
							for (uint by = y; by < (mSampleCount < (y + mBlockSize) ? mSampleCount : (y + mBlockSize)); ++by)
							{
								// Get the height
								float height = mHeightSamples[(int)(by * mSampleCount + bx)];
								if (height != cNoCollisionValue)
								{
									for (;;)
									{
										// Determine bitmask for sample
										uint32 sampleMask = (uint32)((1 << (int)bitsPerSample) - 1);

										// Quantize
										float quantizedHeight = MathF.Floor((height - blockMinValue) * (float)sampleMask / blockHeight);
										quantizedHeight = Clamp(quantizedHeight, 0.0f, (float)(sampleMask - 1));

										// Dequantize and check error
										float dequantizedHeight = blockMinValue + (quantizedHeight + 0.5f) * blockHeight / (float)sampleMask;
										if (MathF.Abs(dequantizedHeight - height) <= maxError)
											break;

										// Not accurate enough, increase bits per sample
										bitsPerSample++;

										// Don't go above cMaxBitsPerSample bits per sample
										if (bitsPerSample == cMaxBitsPerSample)
											return cMaxBitsPerSample;
									}
								}
							}
					}
				}

		}

		return bitsPerSample;
	}

	/// <summary>
	/// The height field is a surface defined by: mOffset + mScale * (x, mHeightSamples[y * mSampleCount + x], y).
	/// where x and y are integers in the range x and y e [0, mSampleCount - 1].
	/// </summary>
	[Serialize(1)]
	public Vec3 mOffset = Vec3.sZero();
	[Serialize(2)]
	public Vec3 mScale = Vec3.sOne();
	[Serialize(6)]
	public uint32 mSampleCount = 0;

	/// <summary>
	/// Artificial minimal value of mHeightSamples, used for compression and can be used to update the terrain after creating with lower height values. If there are any lower values in mHeightSamples, this value will be ignored.
	/// </summary>
	[Serialize(3)]
	public float mMinHeightValue = cLargeFloat;

	/// <summary>
	/// Artificial maximum value of mHeightSamples, used for compression and can be used to update the terrain after creating with higher height values. If there are any higher values in mHeightSamples, this value will be ignored.
	/// </summary>
	[Serialize(4)]
	public float mMaxHeightValue = -cLargeFloat;

	/// <summary>
	/// When bigger than mMaterials.size() the internal material list will be preallocated to support this number of materials.
	/// This avoids reallocations when calling HeightFieldShape::SetMaterials with new materials later.
	/// </summary>
	[Serialize(5)]
	public uint32 mMaterialsCapacity = 0;

	/// <summary>
	/// The heightfield is divided in blocks of mBlockSize * mBlockSize * 2 triangles and the acceleration structure culls blocks only,
	/// bigger block sizes reduce memory consumption but also reduce query performance. Valid values are [2, 8], does not need to be
	/// a power of 2. Note that at run-time we'll perform one more grid subdivision, so the effective block size is half of what is provided here.
	/// </summary>
	[Serialize(7)]
	public uint32 mBlockSize = 2;

	/// <summary>
	/// How many bits per sample to use to compress the height field. Can be in the range [1, 16].
	/// Note that each sample is compressed relative to the min/max value of its block of mBlockSize * mBlockSize samples so the effective precision is higher.
	/// Also note that increasing mBlockSize saves more memory than reducing the amount of bits per sample.
	/// </summary>
	[Serialize(8)]
	public uint32 mBitsPerSample = 8;

	/// <summary>
	/// An array of mSampleCount^2 height samples. Samples are stored in row major order, so the sample at (x, y) is at index y * mSampleCount + x.
	/// </summary>
	[Serialize(0)]
	public List<float> mHeightSamples = new();

	/// <summary>
	/// An array of (mSampleCount - 1)^2 material indices.
	/// </summary>
	[Serialize(9)]
	public List<uint8> mMaterialIndices = new();

	/// <summary>
	/// The materials of square at (x, y) is: mMaterials[mMaterialIndices[x + y * (mSampleCount - 1)]]
	/// </summary>
	[Serialize(10)]
	public PhysicsMaterialList mMaterials = new();

	/// <summary>
	/// Cosine of the threshold angle (if the angle between the two triangles is bigger than this, the edge is active, note that a concave edge is always inactive).
	/// Setting this value too small can cause ghost collisions with edges, setting it too big can cause depenetration artifacts (objects not depenetrating quickly).
	/// Valid ranges are between cos(0 degrees) and cos(90 degrees). The default value is cos(5 degrees).
	/// </summary>
	[Serialize(11)]
	public float mActiveEdgeCosThresholdAngle = 0.996195f;	// cos(5 degrees)
}

/// <summary>
/// A height field shape. Cannot be used as a dynamic object.
///
/// Note: If you're using HeightFieldShape and are querying data while modifying the shape you'll have a race condition.
/// In this case it is best to create a new HeightFieldShape using the Clone function. You replace the shape on a body using BodyInterface::SetShape.
/// If a query is still working on the old shape, it will have taken a reference and keep the old shape alive until the query finishes.
/// </summary>
public sealed unsafe class HeightFieldShape : Shape, IDisposable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public HeightFieldShape() : base(EShapeType.HeightField, EShapeSubType.HeightField) { }

	// Temporary data structure used during creating of a hierarchy of grids
	private struct HeightFieldShape_Range
	{
		public uint16 mMin;
		public uint16 mMax;
	}

	public HeightFieldShape(HeightFieldShapeSettings settings, ref Result<Shape> result) : base(EShapeType.HeightField, EShapeSubType.HeightField, settings, out result)
	{
		mOffset = settings.mOffset;
		mScale = settings.mScale;
		mSampleCount = settings.mBlockSize > 0 ? ((settings.mSampleCount + settings.mBlockSize - 1) / settings.mBlockSize) * settings.mBlockSize : 0; // Round sample count to nearest block size (block size is validated below)
		mBlockSize = settings.mBlockSize;
		mBitsPerSample = (uint8)settings.mBitsPerSample;

		CacheValues();

		// Reserve a bigger materials list if requested
		if (settings.mMaterialsCapacity > 0)
			mMaterials.EnsureCapacity((int)settings.mMaterialsCapacity);
		mMaterials = new PhysicsMaterialList(settings.mMaterials);

		// Check block size
		if (mBlockSize < 2 || mBlockSize > 8)
		{
			result.SetError("HeightFieldShape: Block size must be in the range [2, 8]!");
			return;
		}

		// Check bits per sample
		if (settings.mBitsPerSample < 1 || settings.mBitsPerSample > HeightFieldShapeConstants.cMaxBitsPerSample)
		{
			result.SetError("HeightFieldShape: Bits per sample must be in the range [1, 16]!");
			return;
		}

		// We stop at mBlockSize x mBlockSize height sample blocks
		uint numBlocks = GetNumBlocks();

		// We want at least 1 grid layer
		if (numBlocks < 2)
		{
			result.SetError("HeightFieldShape: Sample count too low!");
			return;
		}

		// Check that we don't overflow our 32 bit 'properties'
		if (numBlocks > (1 << (int)cNumBitsXY))
		{
			result.SetError("HeightFieldShape: Sample count too high!");
			return;
		}

		// Check if we're not exceeding the amount of sub shape id bits
		if (GetSubShapeIDBitsRecursive() > SubShapeID.MaxBits)
		{
			result.SetError("HeightFieldShape: Size exceeds the amount of available sub shape ID bits!");
			return;
		}

		if (!(mMaterials.Count == 0))
		{
			// Validate materials
			if (mMaterials.Count > 256)
			{
				result.SetError("Supporting max 256 materials per height field");
				return;
			}
			foreach (uint8 s in settings.mMaterialIndices)
				if (s >= mMaterials.Count)
				{
					result.SetError($"Material {s} is beyond material list (size: {(uint)mMaterials.Count})");
					return;
				}
		}
		else
		{
			// No materials assigned, validate that no materials have been specified
			if (!(settings.mMaterialIndices.Count == 0))
			{
				result.SetError("No materials present, mMaterialIndices should be empty");
				return;
			}
		}

		// Determine range
		float minValue, maxValue, scale;
		settings.DetermineMinAndMaxSample(out minValue, out maxValue, out scale);
		if (minValue > maxValue)
		{
			// If there is no collision with this heightmap, leave everything empty
			mMaterials.Clear();
			result.Set(this);
			return;
		}

		// Allocate space for this shape
		AllocateBuffers();

		// Quantize to uint16
		List<uint16> quantizedSamples = new();
		quantizedSamples.EnsureCapacity((int)(mSampleCount * mSampleCount));
		for (uint y = 0; y < settings.mSampleCount; ++y)
		{
			for (uint x = 0; x < settings.mSampleCount; ++x)
			{
				float h = settings.mHeightSamples[(int)(x + y * settings.mSampleCount)];
				if (h == cNoCollisionValue)
				{
					quantizedSamples.Add(cNoCollisionValue16);
				}
				else
				{
					// Floor the quantized height to get a lower bound for the quantized value
					int quantizedHeight = (int)MathF.Floor(scale * (h - minValue));

					// Ensure that the height says below the max height value so we can safely add 1 to get the upper bound for the quantized value
					quantizedHeight = Clamp(quantizedHeight, 0, (int)(cMaxHeightValue16 - 1));

					quantizedSamples.Add((uint16)quantizedHeight);
				}
			}
			// Pad remaining columns with no collision
			for (uint x = settings.mSampleCount; x < mSampleCount; ++x)
				quantizedSamples.Add(cNoCollisionValue16);
		}
		// Pad remaining rows with no collision
		for (uint y = settings.mSampleCount; y < mSampleCount; ++y)
			for (uint x = 0; x < mSampleCount; ++x)
				quantizedSamples.Add(cNoCollisionValue16);

		// Update offset and scale to account for the compression to uint16
		if (minValue <= maxValue) // Only when there was collision
		{
			// In GetPosition we always add 0.5 to the quantized sample in order to reduce the average error.
			// We want to be able to exactly quantize min_value (this is important in case the heightfield is entirely flat) so we subtract that value from min_value.
			minValue -= 0.5f / (scale * mSampleMask);

			mOffset.SetY(mOffset.GetY() + mScale.GetY() * minValue);
		}
		mScale.SetY(mScale.GetY() / scale);

		// Calculate amount of grids
		uint maxLevel = sGetMaxLevel(numBlocks);

		// Reserve size for temporary range data + reserve 1 extra for a 1x1 grid that we won't store but use for calculating the bounding box
		List<List<HeightFieldShape_Range>> ranges = new();
		ranges.Resize((int)(maxLevel + 1));
		for (int i = 0; i < ranges.Count; ++i)
			ranges[i] = new List<HeightFieldShape_Range>();

		// Calculate highest detail grid by combining mBlockSize x mBlockSize height samples
		int curRangeVector = ranges.Count - 1;
		uint numBlocksPow2 = GetNextPowerOf2(numBlocks); // We calculate the range blocks as if the heightfield was a power of 2, when we save the range blocks we'll ignore the extra samples (this makes downsampling easier)
		ranges[curRangeVector].Resize((int)(numBlocksPow2 * numBlocksPow2));
		Span<HeightFieldShape_Range> rangeDst = CollectionsMarshal.AsSpan(ranges[curRangeVector]);
		for (uint y = 0; y < numBlocksPow2; ++y)
			for (uint x = 0; x < numBlocksPow2; ++x)
			{
				rangeDst[0].mMin = 0xffff;
				rangeDst[0].mMax = 0;
				uint maxBx = x == numBlocksPow2 - 1 ? mBlockSize : mBlockSize + 1; // for interior blocks take 1 more because the triangles connect to the next block so we must include their height too
				uint maxBy = y == numBlocksPow2 - 1 ? mBlockSize : mBlockSize + 1;
				for (uint by = 0; by < maxBy; ++by)
					for (uint bx = 0; bx < maxBx; ++bx)
					{
						uint sx = x * mBlockSize + bx;
						uint sy = y * mBlockSize + by;
						if (sx < mSampleCount && sy < mSampleCount)
						{
							uint16 h = quantizedSamples[(int)(sy * mSampleCount + sx)];
							if (h != cNoCollisionValue16)
							{
								rangeDst[0].mMin = (h < rangeDst[0].mMin ? h : rangeDst[0].mMin);
								rangeDst[0].mMax = (rangeDst[0].mMax < (uint16)(h + 1) ? (uint16)(h + 1) : rangeDst[0].mMax); // Add 1 to the max so we know the real value is between mMin and mMax
							}
						}
					}
				rangeDst = rangeDst.Slice(1);
			}

		// Calculate remaining grids
		for (uint n = numBlocksPow2 >> 1; n >= 1; n >>= 1)
		{
			// Get source buffer
			ReadOnlySpan<HeightFieldShape_Range> rangeSrc = CollectionsMarshal.AsSpan(ranges[curRangeVector]);

			// Previous array element
			--curRangeVector;

			// Make space for this grid
			ranges[curRangeVector].Resize((int)(n * n));

			// Get target buffer
			rangeDst = CollectionsMarshal.AsSpan(ranges[curRangeVector]);

			// Combine the results of 2x2 ranges
			for (uint y = 0; y < n; ++y)
				for (uint x = 0; x < n; ++x)
				{
					rangeDst[0].mMin = 0xffff;
					rangeDst[0].mMax = 0;
					for (uint by = 0; by < 2; ++by)
						for (uint bx = 0; bx < 2; ++bx)
						{
							ref readonly HeightFieldShape_Range r = ref rangeSrc[(int)((y * 2 + by) * n * 2 + x * 2 + bx)];
							rangeDst[0].mMin = (r.mMin < rangeDst[0].mMin ? r.mMin : rangeDst[0].mMin);
							rangeDst[0].mMax = (rangeDst[0].mMax < r.mMax ? r.mMax : rangeDst[0].mMax);
						}
					rangeDst = rangeDst.Slice(1);
				}
		}
		JPH.Assert(curRangeVector == 0);

		// Store global range for bounding box calculation
		mMinSample = ranges[0][0].mMin;
		mMaxSample = ranges[0][0].mMax;

#if JPH_ENABLE_ASSERTS
		// Validate that we did not lose range along the way
		uint16 minv = 0xffff, maxv = 0;
		foreach (uint16 v in quantizedSamples)
			if (v != cNoCollisionValue16)
			{
				minv = (v < minv ? v : minv);
				maxv = (maxv < (uint16)(v + 1) ? (uint16)(v + 1) : maxv);
			}
		JPH.Assert(mMinSample == minv && mMaxSample == maxv);
#endif

		// Now erase the first element, we need a 2x2 grid to start with
		ranges.RemoveAt(0);

		// Create blocks
		uint maxStride = (numBlocks + 1) >> 1;
		RangeBlock* currentBlock = mRangeBlocks;
		for (uint level = 0; level < ranges.Count; ++level)
		{
			JPH.Assert((uint)(currentBlock - mRangeBlocks) == sGridOffsets[level]);

			uint inN = (uint)(1 << (int)level);
			uint outN = (maxStride < inN ? maxStride : inN); // At the most detailed level we store a non-power of 2 number of blocks

			for (uint y = 0; y < outN; ++y)
				for (uint x = 0; x < outN; ++x)
				{
					// Convert from 2x2 Range structure to 1 RangeBlock structure
					ref RangeBlock rb = ref *currentBlock++;
					for (uint by = 0; by < 2; ++by)
						for (uint bx = 0; bx < 2; ++bx)
						{
							uint srcPos = (y * 2 + by) * 2 * inN + (x * 2 + bx);
							uint dstPos = by * 2 + bx;
							rb.mMin[(int)dstPos] = ranges[(int)level][(int)srcPos].mMin;
							rb.mMax[(int)dstPos] = ranges[(int)level][(int)srcPos].mMax;
						}
				}
		}
		JPH.Assert((uint32)(currentBlock - mRangeBlocks) == mRangeBlocksSize);

		// Quantize height samples
		new Span<uint8>(mHeightSamples, (int)mHeightSamplesSize).Clear();
		int sample = 0;
		for (uint y = 0; y < mSampleCount; ++y)
			for (uint x = 0; x < mSampleCount; ++x)
			{
				uint32 outputValue;

				float h = x < settings.mSampleCount && y < settings.mSampleCount ? settings.mHeightSamples[(int)(x + y * settings.mSampleCount)] : cNoCollisionValue;
				if (h == cNoCollisionValue)
				{
					// No collision
					outputValue = mSampleMask;
				}
				else
				{
					// Get range of block so we know what range to compress to
					uint bx = x / mBlockSize;
					uint by = y / mBlockSize;
					ref readonly HeightFieldShape_Range range = ref CollectionsMarshal.AsSpan(ranges[^1])[(int)(by * numBlocksPow2 + bx)];
					JPH.Assert(range.mMin < range.mMax);

					// Quantize to mBitsPerSample bits, note that mSampleMask is reserved for indicating that there's no collision.
					// We divide the range into mSampleMask segments and use the mid points of these segments as the quantized values.
					// This results in a lower error than if we had quantized our data using the lowest point of all these segments.
					float hMin = minValue + range.mMin / scale;
					float hDelta = (float)(range.mMax - range.mMin) / scale;
					float quantizedHeight = MathF.Floor((h - hMin) * (float)mSampleMask / hDelta);
					outputValue = (uint32)Clamp((int)quantizedHeight, 0, (int)mSampleMask - 1); // mSampleMask is reserved as 'no collision value'
				}

				// Store the sample
				uint bytePos = (uint)(sample >> 3);
				uint bitPos = (uint)(sample & 0b111);
				outputValue <<= (int)bitPos;
				JPH.Assert(bytePos + 2 < mHeightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
				mHeightSamples[bytePos] |= (uint8)outputValue;
				mHeightSamples[bytePos + 1] |= (uint8)(outputValue >> 8);
				mHeightSamples[bytePos + 2] |= (uint8)(outputValue >> 16);
				sample += (int)settings.mBitsPerSample;
			}

		// Calculate the active edges
		CalculateActiveEdges(settings);

		// Compress material indices
		if (mMaterials.Count > 1 || settings.mMaterialsCapacity > 1)
			StoreMaterialIndices(settings);

		result.Set(this);
	}

	// The destructor frees mRangeBlocks, a native block that also holds mHeightSamples and mActiveEdges (see AllocateBuffers).
	// Dispose frees it at a known point; the finalizer frees it when the owner never calls Dispose.
	~HeightFieldShape()
	{
		FreeBuffers();
	}

	public void Dispose()
	{
		FreeBuffers();
		GC.SuppressFinalize(this);
	}

	private void FreeBuffers()
	{
		if (mRangeBlocks != null)
			NativeMemory.AlignedFree(mRangeBlocks);
		mRangeBlocks = null;
		mHeightSamples = null;
		mActiveEdges = null;
	}

	/// <summary>
	/// Clone this shape. Can be used to avoid race conditions. See the documentation of this class for more information.
	/// </summary>
	public HeightFieldShape Clone()
	{
		HeightFieldShape clone = new();
		clone.SetUserData(GetUserData());

		clone.mOffset = mOffset;
		clone.mScale = mScale;
		clone.mSampleCount = mSampleCount;
		clone.mBlockSize = mBlockSize;
		clone.mBitsPerSample = mBitsPerSample;
		clone.mSampleMask = mSampleMask;
		clone.mMinSample = mMinSample;
		clone.mMaxSample = mMaxSample;

		if (mRangeBlocks != null) // Height field without collision has no buffers
		{
			clone.AllocateBuffers();
			new ReadOnlySpan<uint8>(mRangeBlocks, (int)(mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + mHeightSamplesSize + mActiveEdgesSize)).CopyTo(new Span<uint8>(clone.mRangeBlocks, (int)(mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + mHeightSamplesSize + mActiveEdgesSize))); // Copy the entire buffer in 1 go
		}

		clone.mMaterials.EnsureCapacity(mMaterials.Capacity); // Ensure we keep the capacity of the original
		clone.mMaterials = new PhysicsMaterialList(mMaterials);
		clone.mMaterialIndices = new List<uint8>(mMaterialIndices);
		clone.mNumBitsPerMaterialIndex = mNumBitsPerMaterialIndex;

#if JPH_DEBUG_RENDERER
		clone.mGeometry = new List<DebugRenderer.Geometry>(mGeometry);
		clone.mCachedUseMaterialColors = mCachedUseMaterialColors;
#endif // JPH_DEBUG_RENDERER

		return clone;
	}

	// See Shape::MustBeStatic
	public override bool MustBeStatic() => true;

	/// <summary>
	/// Get the size of the height field. Note that this will always be rounded up to the nearest multiple of GetBlockSize().
	/// </summary>
	public uint GetSampleCount() => mSampleCount;

	/// <summary>
	/// Get the size of a block
	/// </summary>
	public uint GetBlockSize() => mBlockSize;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		if (mMinSample == cNoCollisionValue16)
		{
			// This whole height field shape doesn't have any collision, return the center point
			Vec3 center = mOffset + 0.5f * mScale * new Vec3((float)(mSampleCount - 1), 0.0f, (float)(mSampleCount - 1));
			return new AABox(center, center);
		}
		else
		{
			// Bounding box based on min and max sample height
			Vec3 bmin = mOffset + mScale * new Vec3(0.0f, (float)mMinSample, 0.0f);
			Vec3 bmax = mOffset + mScale * new Vec3((float)(mSampleCount - 1), (float)mMaxSample, (float)(mSampleCount - 1));
			return new AABox(bmin, bmax);
		}
	}

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive() => GetSubShapeIDBits();

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => 0.0f;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties() =>
		// Object should always be static, return default mass properties
		new MassProperties();

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID)
	{
		// Decode ID
		uint x, y, triangle;
		DecodeSubShapeID(subShapeID, out x, out y, out triangle);

		// Fetch the material
		return GetMaterial(x, y);
	}

	/// <summary>
	/// Overload to get the material at a particular location
	/// </summary>
	public PhysicsMaterial GetMaterial(uint x, uint y)
	{
		if (mMaterials.Count == 0)
			return PhysicsMaterial.sDefault;
		if (mMaterials.Count == 1)
			return mMaterials[0];

		uint countMin1 = mSampleCount - 1;
		JPH.Assert(x < countMin1);
		JPH.Assert(y < countMin1);

		// Calculate at which bit the material index starts
		uint bitPos = (x + y * countMin1) * mNumBitsPerMaterialIndex;
		uint bytePos = bitPos >> 3;
		bitPos &= 0b111;

		// Read the material index
		JPH.Assert(bytePos + 1 < mMaterialIndices.Count);
		ReadOnlySpan<uint8> materialIndices = CollectionsMarshal.AsSpan(mMaterialIndices).Slice((int)bytePos);
		uint16 materialIndex = (uint16)((uint16)materialIndices[0] + (uint16)((uint16)materialIndices[1] << 8));
		materialIndex >>= (int)bitPos;
		materialIndex &= (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);

		// Return the material
		return mMaterials[materialIndex];
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		// Decode ID
		uint x, y, triangle;
		DecodeSubShapeID(subShapeID, out x, out y, out triangle);

		// Fetch vertices that both triangles share
		Vec3 x1y1 = GetPosition(x, y);
		Vec3 x2y2 = GetPosition(x + 1, y + 1);

		// Get normal depending on which triangle was selected
		Vec3 normal;
		if (triangle == 0)
		{
			Vec3 x1y2 = GetPosition(x, y + 1);
			normal = (x2y2 - x1y2).Cross(x1y1 - x1y2);
		}
		else
		{
			Vec3 x2y1 = GetPosition(x + 1, y);
			normal = (x1y1 - x2y1).Cross(x2y2 - x2y1);
		}

		return normal.Normalized();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		// Decode ID
		uint x, y, triangle;
		DecodeSubShapeID(subShapeID, out x, out y, out triangle);

		// Fetch the triangle
		vertices.resize(3);
		vertices[0] = GetPosition(x, y);
		Vec3 v2 = GetPosition(x + 1, y + 1);
		if (triangle == 0)
		{
			vertices[1] = GetPosition(x, y + 1);
			vertices[2] = v2;
		}
		else
		{
			vertices[1] = v2;
			vertices[2] = GetPosition(x + 1, y);
		}

		// Flip triangle if scaled inside out
		if (ScaleHelpers.IsInsideOut(scale))
			(vertices[1], vertices[2]) = (vertices[2], vertices[1]);

		// Transform to world space
		Mat44 transform = centerOfMassTransform.PreScaled(scale);
		for (int i = 0; i < vertices.Count; ++i)
			vertices[i] = transform * vertices[i];
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
		)
	{
		totalVolume = default;
		submergedVolume = default;
		centerOfBuoyancy = default;
		JPH.Assert(false, "Not supported");
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	// Visitor used to draw the triangle outlines
	private struct Draw_Visitor : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public Draw_Visitor(HeightFieldShape shape, DebugRenderer renderer, RMat44Arg transform)
		{
			mShape = shape;
			mRenderer = renderer;
			mTransform = transform;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			UVec4 valid = Vec4.sLessOrEqual(boundsMinY, boundsMaxY);
			return CountAndSortTrues(valid, ref properties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Determine active edges
			uint8 activeEdges = mShape.GetEdgeFlags(x, y, triangle);

			// Loop through edges
			Span<Vec3> v = [v0, inV1, inV2];
			for (uint edgeIdx = 0; edgeIdx < 3; ++edgeIdx)
			{
				RVec3 v1 = mTransform * v[(int)edgeIdx];
				RVec3 v2 = mTransform * v[(int)((edgeIdx + 1) % 3)];

				// Draw active edge as a green arrow, other edges as grey
				if ((activeEdges & (1 << (int)edgeIdx)) != 0)
					mRenderer.DrawArrow(v1, v2, Color.sGreen, 0.01f);
				else
					mRenderer.DrawLine(v1, v2, Color.sGrey);
			}
		}

		public HeightFieldShape mShape;
		public DebugRenderer mRenderer;
		public RMat44 mTransform;
	}

	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg inColor, bool useMaterialColors, bool drawWireframe)
	{
		// Don't draw anything if we don't have any collision
		if (mHeightSamplesSize == 0)
			return;

		// Reset the batch if we switch coloring mode
		if (mCachedUseMaterialColors != useMaterialColors)
		{
			mGeometry.Clear();
			mCachedUseMaterialColors = useMaterialColors;
		}

		if (mGeometry.Count == 0)
		{
			// Divide terrain in triangle batches of max 64x64x2 triangles to allow better culling of the terrain
			uint32 blockSize = (64u < mSampleCount ? 64u : mSampleCount);
			for (uint32 by = 0; by < mSampleCount; by += blockSize)
				for (uint32 bx = 0; bx < mSampleCount; bx += blockSize)
				{
					// Create vertices for a block
					List<DebugRenderer.Triangle> triangles = new List<DebugRenderer.Triangle>();
					triangles.Resize((int)(blockSize * blockSize * 2));
					Span<DebugRenderer.Triangle> trianglesSpan = CollectionsMarshal.AsSpan(triangles);
					int outTri = 0;
					for (uint32 y = by, maxY = ((mSampleCount - 1) < (by + blockSize) ? (mSampleCount - 1) : (by + blockSize)); y < maxY; ++y)
						for (uint32 x = bx, maxX = ((mSampleCount - 1) < (bx + blockSize) ? (mSampleCount - 1) : (bx + blockSize)); x < maxX; ++x)
							if (!IsNoCollision(x, y) && !IsNoCollision(x + 1, y + 1))
							{
								Vec3 x1y1 = GetPosition(x, y);
								Vec3 x2y2 = GetPosition(x + 1, y + 1);
								Color color = useMaterialColors ? GetMaterial(x, y).GetDebugColor() : Color.sWhite;

								if (!IsNoCollision(x, y + 1))
								{
									Vec3 x1y2 = GetPosition(x, y + 1);

									x1y1.StoreFloat3(out trianglesSpan[outTri].mV[0].mPosition);
									x1y2.StoreFloat3(out trianglesSpan[outTri].mV[1].mPosition);
									x2y2.StoreFloat3(out trianglesSpan[outTri].mV[2].mPosition);

									Vec3 normal = (x2y2 - x1y2).Cross(x1y1 - x1y2).Normalized();
									foreach (ref DebugRenderer.Vertex v in (Span<DebugRenderer.Vertex>)trianglesSpan[outTri].mV)
									{
										v.mColor = color;
										v.mUV = new Float2(0, 0);
										normal.StoreFloat3(out v.mNormal);
									}

									++outTri;
								}

								if (!IsNoCollision(x + 1, y))
								{
									Vec3 x2y1 = GetPosition(x + 1, y);

									x1y1.StoreFloat3(out trianglesSpan[outTri].mV[0].mPosition);
									x2y2.StoreFloat3(out trianglesSpan[outTri].mV[1].mPosition);
									x2y1.StoreFloat3(out trianglesSpan[outTri].mV[2].mPosition);

									Vec3 normal = (x1y1 - x2y1).Cross(x2y2 - x2y1).Normalized();
									foreach (ref DebugRenderer.Vertex v in (Span<DebugRenderer.Vertex>)trianglesSpan[outTri].mV)
									{
										v.mColor = color;
										v.mUV = new Float2(0, 0);
										normal.StoreFloat3(out v.mNormal);
									}

									++outTri;
								}
							}

					// Resize triangles array to actual amount of triangles written
					size_t numTriangles = (size_t)outTri;
					triangles.Resize((int)numTriangles);

					// Create batch
					if (numTriangles > 0)
						mGeometry.Add(new DebugRenderer.Geometry(renderer.CreateTriangleBatch(triangles), DebugRenderer.sCalculateBounds(MemoryMarshal.Cast<DebugRenderer.Triangle, DebugRenderer.Vertex>(CollectionsMarshal.AsSpan(triangles)).Slice(0, (int)(3 * numTriangles)))));
				}
		}

		// Get transform including scale
		RMat44 transform = centerOfMassTransform.PreScaled(scale);

		// Test if the shape is scaled inside out
		DebugRenderer.ECullMode cullMode = ScaleHelpers.IsInsideOut(scale) ? DebugRenderer.ECullMode.CullFrontFace : DebugRenderer.ECullMode.CullBackFace;

		// Determine the draw mode
		DebugRenderer.EDrawMode drawMode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;

		// Draw the geometry
		foreach (DebugRenderer.Geometry b in mGeometry)
			renderer.DrawGeometry(transform, inColor, b, cullMode, DebugRenderer.ECastShadow.On, drawMode);

		if (sDrawTriangleOutlines)
		{
			Draw_Visitor visitor = new Draw_Visitor(this, renderer, centerOfMassTransform.PreScaled(scale));
			WalkHeightField(ref visitor);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	// Visitor used by CastRay
	private ref struct CastRay_Visitor : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor(HeightFieldShape shape, in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
		{
			mHit = ref hit;
			mRayOrigin = ray.mOrigin;
			mRayDirection = ray.mDirection;
			mRayInvDirection = new RayInvDirection(ray.mDirection);
			mShape = shape;
			mSubShapeIDCreator = subShapeIDCreator;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mHit.mFraction <= 0.0f;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => mDistanceStack[stackTop] < mHit.mFraction;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mRayOrigin, mRayInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mHit.mFraction, ref properties, ((Span<float>)mDistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
		{
			float fraction = RayTriangle(mRayOrigin, mRayDirection, v0, v1, v2);
			if (fraction < mHit.mFraction)
			{
				// It's a closer hit
				mHit.mFraction = fraction;
				mHit.mSubShapeID2 = mShape.EncodeSubShapeID(mSubShapeIDCreator, x, y, triangle);
				mReturnValue = true;
			}
		}

		public ref RayCastResult mHit;
		public Vec3 mRayOrigin;
		public Vec3 mRayDirection;
		public RayInvDirection mRayInvDirection;
		public HeightFieldShape mShape;
		public SubShapeIDCreator mSubShapeIDCreator;
		public bool mReturnValue = false;
		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		CastRay_Visitor visitor = new(this, ray, subShapeIDCreator, ref hit);
		WalkHeightField(ref visitor);

		return visitor.mReturnValue;
	}

	// Visitor used by CastRay
	private struct CastRay_Visitor_2 : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor_2(HeightFieldShape shape, in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector)
		{
			mCollector = collector;
			mRayOrigin = ray.mOrigin;
			mRayDirection = ray.mDirection;
			mRayInvDirection = new RayInvDirection(ray.mDirection);
			mBackFaceMode = rayCastSettings.mBackFaceModeTriangles;
			mShape = shape;
			mSubShapeIDCreator = subShapeIDCreator;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => mDistanceStack[stackTop] < mCollector.GetEarlyOutFraction();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mRayOrigin, mRayInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetEarlyOutFraction(), ref properties, ((Span<float>)mDistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
		{
			// Back facing check
			if (mBackFaceMode == EBackFaceMode.IgnoreBackFaces && (v2 - v0).Cross(v1 - v0).Dot(mRayDirection) < 0)
				return;

			// Check the triangle
			float fraction = RayTriangle(mRayOrigin, mRayDirection, v0, v1, v2);
			if (fraction < mCollector.GetEarlyOutFraction())
			{
				RayCastResult hit = new();
				hit.mBodyID = TransformedShape.sGetBodyID(mCollector.GetContext());
				hit.mFraction = fraction;
				hit.mSubShapeID2 = mShape.EncodeSubShapeID(mSubShapeIDCreator, x, y, triangle);
				mCollector.AddHit(hit);
			}
		}

		public CastRayCollector mCollector;
		public Vec3 mRayOrigin;
		public Vec3 mRayDirection;
		public RayInvDirection mRayInvDirection;
		public EBackFaceMode mBackFaceMode;
		public HeightFieldShape mShape;
		public SubShapeIDCreator mSubShapeIDCreator;
		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		// Test shape filter
		shapeFilter ??= new ShapeFilter();
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		CastRay_Visitor_2 visitor = new(this, ray, rayCastSettings, subShapeIDCreator, collector);
		WalkHeightField(ref visitor);
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		// A height field doesn't have volume, so we can't test insideness
	}

	// See: Shape::CollideSoftBodyVertices
	// Visitor used by CollideSoftBodyVertices
	private struct CollideSoftBodyVertices_Visitor : IHeightFieldVisitor
	{
		// Members of CollideSoftBodyVerticesVsTriangles
		public CollideSoftBodyVertices_Visitor(Mat44Arg centerOfMassTransform, Vec3Arg scale)
		{
			mTransform = centerOfMassTransform;
			mInvTransform = mTransform.InversedRotationTranslation();
			mScale = scale;
			mNormalSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void StartVertex(in CollideSoftBodyVertexIterator vertex)
		{
			mLocalPosition = mInvTransform * vertex.GetPosition();
			mClosestDistanceSq = FLT_MAX;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void ProcessTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Apply the scale to the triangle
			Vec3 v0 = mScale * inV0;
			Vec3 v1 = mScale * inV1;
			Vec3 v2 = mScale * inV2;

			// Get the closest point from the vertex to the triangle
			uint32 set;
			Vec3 closestPoint = ClosestPoint.GetClosestPointOnTriangle(v0 - mLocalPosition, v1 - mLocalPosition, v2 - mLocalPosition, out set);
			float distSq = closestPoint.LengthSq();
			if (distSq < mClosestDistanceSq)
			{
				mV0 = v0;
				mV1 = v1;
				mV2 = v2;
				mClosestPoint = closestPoint;
				mClosestDistanceSq = distSq;
				mSet = set;
			}
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void FinishVertex(in CollideSoftBodyVertexIterator vertex, int collidingShapeIndex)
		{
			if (mClosestDistanceSq < FLT_MAX)
			{
				// Convert triangle to world space
				Vec3 v0 = mTransform * mV0;
				Vec3 v1 = mTransform * mV1;
				Vec3 v2 = mTransform * mV2;
				Vec3 triangleNormal = mNormalSign * (v1 - v0).Cross(v2 - v0).NormalizedOr(Vec3.sAxisY());

				if (mSet == 0b111)
				{
					// Closest is interior to the triangle, use plane as collision plane but don't allow more than sTriangleThickness penetration
					// because otherwise a triangle half a level a way will have a huge penetration if it is back facing
					float penetration = triangleNormal.Dot(v0 - vertex.GetPosition());
					if (penetration < sTriangleThickness && vertex.UpdatePenetration(penetration))
						vertex.SetCollision(Plane.sFromPointAndNormal(v0, triangleNormal), collidingShapeIndex);
				}
				else
				{
					// Closest point is on an edge or vertex, use closest point as collision plane
					Vec3 closestPoint = mTransform * (mLocalPosition + mClosestPoint);
					Vec3 normal = vertex.GetPosition() - closestPoint;
					if (normal.Dot(triangleNormal) > 0.0f) // Ignore back facing edges
					{
						float normalLength = normal.Length();
						float penetration = -normalLength;
						if (vertex.UpdatePenetration(penetration))
							vertex.SetCollision(Plane.sFromPointAndNormal(closestPoint, normalLength > 0.0f ? normal / normalLength : triangleNormal), collidingShapeIndex);
					}
				}
			}
		}

		/// <summary>
		/// Triangles are considered to have some thickness. This thickness extends backwards along the negative triangle normal.
		/// Make this value smaller than the smallest 'wall thickness' so that the back side of the triangle doesn't protrude through the other side.
		/// Make this value too small and tunneling is more likely to occur.
		/// </summary>
		public static float sTriangleThickness = 0.1f;

		public Mat44 mTransform;
		public Mat44 mInvTransform;
		public Vec3 mScale;
		public Vec3 mLocalPosition;
		public Vec3 mV0, mV1, mV2;
		public Vec3 mClosestPoint;
		public float mNormalSign;
		public float mClosestDistanceSq;
		public uint32 mSet;

		public static implicit operator CollideSoftBodyVerticesVsTriangles(in CollideSoftBodyVertices_Visitor value)
		{
			CollideSoftBodyVerticesVsTriangles result = new();
			result.mTransform = value.mTransform;
			result.mInvTransform = value.mInvTransform;
			result.mScale = value.mScale;
			result.mLocalPosition = value.mLocalPosition;
			result.mV0 = value.mV0;
			result.mV1 = value.mV1;
			result.mV2 = value.mV2;
			result.mClosestPoint = value.mClosestPoint;
			result.mNormalSign = value.mNormalSign;
			result.mClosestDistanceSq = value.mClosestDistanceSq;
			result.mSet = value.mSet;
			return result;
		}

		// Members of CollideSoftBodyVertices_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => false;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => mDistanceStack[stackTop] < mClosestDistanceSq;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Get distance to vertex
			Vec4 distSq = AABox4DistanceSqToPoint(mLocalPosition, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distSq = Vec4.sSelect(Vec4.sReplicate(FLT_MAX), distSq, Vec4.sLessOrEqual(boundsMinY, boundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distSq, mClosestDistanceSq, ref properties, ((Span<float>)mDistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2) => ProcessTriangle(v0, v1, v2);

		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		CollideSoftBodyVertices_Visitor visitor = new(centerOfMassTransform, scale);

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				visitor.StartVertex(v);
				WalkHeightField(ref visitor);
				visitor.FinishVertex(v, collidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale) =>
		// static_assert(sizeof(HSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH_ASSERT(IsAligned(&ioContext, alignof(HSGetTrianglesContext)));

		context.mData = new HSGetTrianglesContext(this, box, positionCOM, rotation, scale);

	// See Shape::GetTrianglesNext
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 1, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(maxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// Check if we're done
		HSGetTrianglesContext context = (HSGetTrianglesContext)ioContext.mData;
		if (context.mDecodeCtx.IsDoneWalking())
			return 0;

		// The visitor writes through a pointer like the source; the span is pinned for the duration of the walk
		JPH.Assert(triangleVertices.Length >= 3 * maxTrianglesRequested);
		fixed (Float3* triangle_vertices = triangleVertices)
		{
			// Store parameters on context
			context.mMaxTrianglesRequested = maxTrianglesRequested;
			context.mTriangleVertices = triangle_vertices;
			// The context outlives this call and cannot hold a span, so the visitor fills a temporary that is copied out below
			PhysicsMaterial[] materialsBuffer = materials.IsEmpty ? null : new PhysicsMaterial[materials.Length];
			context.mMaterials = materialsBuffer;
			context.mShouldAbort = false; // Reset the abort flag
			context.mNumTrianglesFound = 0;

			// Continue (or start) walking the height field
			int arraySize = GetWalkArraySize();
			Span<Vec3> vertices = stackalloc Vec3[arraySize];
			Span<bool> noCollision = stackalloc bool[arraySize];
			context.mDecodeCtx.WalkHeightField(ref context, vertices, noCollision);

			materialsBuffer?.AsSpan(0, context.mNumTrianglesFound).CopyTo(materials);
		}
		return context.mNumTrianglesFound;
	}

	/// <summary>
	/// Get height field position at sampled location (inX, inY).
	/// where inX and inY are integers in the range inX e [0, mSampleCount - 1] and inY e [0, mSampleCount - 1].
	/// </summary>
	public Vec3 GetPosition(uint x, uint y)
	{
		// Test if there are any samples
		if (mHeightSamplesSize == 0)
			return mOffset + mScale * new Vec3((float)x, 0.0f, (float)y);

		// Get block location
		uint bx = x / mBlockSize;
		uint by = y / mBlockSize;

		// Calculate offset and stride
		uint numBlocks = GetNumBlocks();
		uint rangeBlockOffset, rangeBlockStride;
		sGetRangeBlockOffsetAndStride(numBlocks, sGetMaxLevel(numBlocks), out rangeBlockOffset, out rangeBlockStride);

		float offset, scale;
		GetBlockOffsetAndScale(bx, by, rangeBlockOffset, rangeBlockStride, out offset, out scale);

		bool noCollision;
		return GetPosition(x, y, offset, scale, out noCollision);
	}

	/// <summary>
	/// Check if height field at sampled location (inX, inY) has collision (has a hole or not)
	/// </summary>
	public bool IsNoCollision(uint x, uint y) => mHeightSamplesSize == 0 || GetHeightSample(x, y) == mSampleMask;

	/// <summary>
	/// Projects inLocalPosition (a point in the space of the shape) along the Y axis onto the surface and returns it in outSurfacePosition.
	/// When there is no surface position (because of a hole or because the point is outside the heightfield) the function will return false.
	/// </summary>
	public bool ProjectOntoSurface(Vec3Arg localPosition, out Vec3 surfacePosition, out SubShapeID subShapeID)
	{
		surfacePosition = default;
		subShapeID = default;

		// Check if we have collision
		if (mHeightSamplesSize == 0)
			return false;

		// Convert coordinate to integer space
		Vec3 integerSpace = (localPosition - mOffset) / mScale;

		// Get x coordinate and fraction
		float xFrac = integerSpace.GetX();
		if (xFrac < 0.0f || xFrac >= mSampleCount - 1)
			return false;
		uint x = (uint)MathF.Floor(xFrac);
		xFrac -= x;

		// Get y coordinate and fraction
		float yFrac = integerSpace.GetZ();
		if (yFrac < 0.0f || yFrac >= mSampleCount - 1)
			return false;
		uint y = (uint)MathF.Floor(yFrac);
		yFrac -= y;

		// If one of the diagonal points doesn't have collision, we don't have a height at this location
		if (IsNoCollision(x, y) || IsNoCollision(x + 1, y + 1))
			return false;

		if (yFrac >= xFrac)
		{
			// Left bottom triangle, test the 3rd point
			if (IsNoCollision(x, y + 1))
				return false;

			// Interpolate height value
			Vec3 v1 = GetPosition(x, y);
			Vec3 v2 = GetPosition(x, y + 1);
			Vec3 v3 = GetPosition(x + 1, y + 1);
			surfacePosition = v1 + yFrac * (v2 - v1) + xFrac * (v3 - v2);
			SubShapeIDCreator creator = new();
			subShapeID = EncodeSubShapeID(creator, x, y, 0);
			return true;
		}
		else
		{
			// Right top triangle, test the third point
			if (IsNoCollision(x + 1, y))
				return false;

			// Interpolate height value
			Vec3 v1 = GetPosition(x, y);
			Vec3 v2 = GetPosition(x + 1, y + 1);
			Vec3 v3 = GetPosition(x + 1, y);
			surfacePosition = v1 + yFrac * (v2 - v3) + xFrac * (v3 - v1);
			SubShapeIDCreator creator = new();
			subShapeID = EncodeSubShapeID(creator, x, y, 1);
			return true;
		}
	}

	/// <summary>
	/// Returns the coordinates of the triangle that a sub shape ID represents
	/// @param inSubShapeID The sub shape ID to decode
	/// @param outX X coordinate of the triangle (in the range [0, mSampleCount - 2])
	/// @param outY Y coordinate of the triangle (in the range [0, mSampleCount - 2])
	/// @param outTriangleIndex Triangle within the quad (0 = lower triangle or 1 = upper triangle)
	/// </summary>
	public void GetSubShapeCoordinates(in SubShapeID subShapeID, out uint x, out uint y, out uint triangleIndex) => DecodeSubShapeID(subShapeID, out x, out y, out triangleIndex);

	/// <summary>
	/// Get the range of height values that this height field can encode. Can be used to determine the allowed range when setting the height values with SetHeights.
	/// </summary>
	public float GetMinHeightValue() => mOffset.GetY();
	public float GetMaxHeightValue() => mOffset.GetY() + mScale.GetY() * HeightFieldShapeConstants.cMaxHeightValue16;

	/// <summary>
	/// Get the height values of a block of data.
	/// Note that the height values are decompressed so will be slightly different from what the shape was originally created with.
	/// @param inX Start X position, must be a multiple of mBlockSize and in the range [0, mSampleCount - 1]
	/// @param inY Start Y position, must be a multiple of mBlockSize and in the range [0, mSampleCount - 1]
	/// @param inSizeX Number of samples in X direction, must be a multiple of mBlockSize and in the range [0, mSampleCount - inX]
	/// @param inSizeY Number of samples in Y direction, must be a multiple of mBlockSize and in the range [0, mSampleCount - inY]
	/// @param outHeights Returned height values, must be at least inSizeX * inSizeY floats. Values are returned in x-major order and can be cNoCollisionValue.
	/// @param inHeightsStride Stride in floats between two consecutive rows of outHeights (can be negative if the data is upside down).
	/// </summary>
	// The source's pointer is outHeights[inHeightsStart]: the span covers every element the call touches, so with a negative stride inHeightsStart is the index of the first row, after the rows that follow it.
	public void GetHeights(uint inX, uint inY, uint sizeX, uint sizeY, Span<float> heights, int heightsStart, nint heightsStride)
	{
		if (sizeX == 0 || sizeY == 0)
			return;

		JPH.Assert(inX % mBlockSize == 0 && inY % mBlockSize == 0);
		JPH.Assert(inX < mSampleCount && inY < mSampleCount);
		JPH.Assert(inX + sizeX <= mSampleCount && inY + sizeY <= mSampleCount);

		// Test if there are any samples
		if (mHeightSamplesSize == 0)
		{
			// No samples, return the offset
			float offset = mOffset.GetY();
			int outHeightsStart = heightsStart;
			for (uint y = 0; y < sizeY; ++y, outHeightsStart += (int)heightsStride)
				for (uint x = 0; x < sizeX; ++x)
					heights[outHeightsStart + (int)x] = offset;
		}
		else
		{
			// Calculate offset and stride
			uint numBlocks = GetNumBlocks();
			uint rangeBlockOffset, rangeBlockStride;
			sGetRangeBlockOffsetAndStride(numBlocks, sGetMaxLevel(numBlocks), out rangeBlockOffset, out rangeBlockStride);

			// Loop over blocks
			uint blockStartX = inX / mBlockSize;
			uint blockStartY = inY / mBlockSize;
			uint numBlocksX = sizeX / mBlockSize;
			uint numBlocksY = sizeY / mBlockSize;
			for (uint blockY = 0; blockY < numBlocksY; ++blockY)
				for (uint blockX = 0; blockX < numBlocksX; ++blockX)
				{
					// Get offset and scale for block
					float offset, scale;
					GetBlockOffsetAndScale(blockStartX + blockX, blockStartY + blockY, rangeBlockOffset, rangeBlockStride, out offset, out scale);

					// Adjust by global offset and scale
					// Note: This is the math applied in GetPosition() written out to reduce calculations in the inner loop
					scale *= mScale.GetY();
					offset = mOffset.GetY() + mScale.GetY() * offset + 0.5f * scale;

					// Loop over samples in block
					for (uint sampleY = 0; sampleY < mBlockSize; ++sampleY)
						for (uint sampleX = 0; sampleX < mBlockSize; ++sampleX)
						{
							// Calculate output coordinate
							uint outputX = blockX * mBlockSize + sampleX;
							uint outputY = blockY * mBlockSize + sampleY;

							// Get quantized value
							uint16 heightSample = GetHeightSample(inX + outputX, inY + outputY);

							// Dequantize
							float h = heightSample != mSampleMask ? offset + heightSample * scale : cNoCollisionValue;
							heights[(int)(heightsStart + (nint)outputY * heightsStride + (nint)outputX)] = h;
						}
				}
		}
	}

	/// <summary>
	/// Set the height values of a block of data.
	/// Note that this requires decompressing and recompressing a border of size mBlockSize in the negative x/y direction so will cause some precision loss.
	/// Beware this can create a race condition if you're running collision queries in parallel. See class documentation for more information.
	/// @param inX Start X position, must be a multiple of mBlockSize and in the range [0, mSampleCount - 1]
	/// @param inY Start Y position, must be a multiple of mBlockSize and in the range [0, mSampleCount - 1]
	/// @param inSizeX Number of samples in X direction, must be a multiple of mBlockSize and in the range [0, mSampleCount - inX]
	/// @param inSizeY Number of samples in Y direction, must be a multiple of mBlockSize and in the range [0, mSampleCount - inY]
	/// @param inHeights The new height values to set, must be an array of inSizeX * inSizeY floats, can be cNoCollisionValue. Values outside of the range [GetMinHeightValue(), GetMaxHeightValue()] will be clamped.
	/// @param inHeightsStride Stride in floats between two consecutive rows of inHeights (can be negative if the data is upside down).
	/// @param inAllocator Allocator to use for temporary memory
	/// @param inActiveEdgeCosThresholdAngle Cosine of the threshold angle (if the angle between the two triangles is bigger than this, the edge is active, note that a concave edge is always inactive).
	/// </summary>
	// The source's pointer is inHeights[inHeightsStart]: the span covers every element the call touches, so with a negative stride inHeightsStart is the index of the first row, after the rows that follow it.
	public void SetHeights(uint x, uint inY, uint sizeX, uint sizeY, ReadOnlySpan<float> inHeights, int heightsStart, nint heightsStride, TempAllocator allocator, float activeEdgeCosThresholdAngle = 0.996195f)
	{
		if (sizeX == 0 || sizeY == 0)
			return;

		JPH.Assert(mHeightSamplesSize > 0);
		JPH.Assert(x % mBlockSize == 0 && inY % mBlockSize == 0);
		JPH.Assert(x < mSampleCount && inY < mSampleCount);
		JPH.Assert(x + sizeX <= mSampleCount && inY + sizeY <= mSampleCount);

		// If we have a block in negative x/y direction, we will affect its range so we need to take it into account
		bool needTempHeights = false;
		uint affectedX = x;
		uint affectedY = inY;
		uint affectedSizeX = sizeX;
		uint affectedSizeY = sizeY;
		if (x > 0) { affectedX -= mBlockSize; affectedSizeX += mBlockSize; needTempHeights = true; }
		if (inY > 0) { affectedY -= mBlockSize; affectedSizeY += mBlockSize; needTempHeights = true; }

		// If we have a block in positive x/y direction, our ranges are affected by it so we need to take it into account
		uint heightsSizeX = affectedSizeX;
		uint heightsSizeY = affectedSizeY;
		if (x + sizeX < mSampleCount) { heightsSizeX += mBlockSize; needTempHeights = true; }
		if (inY + sizeY < mSampleCount) { heightsSizeY += mBlockSize; needTempHeights = true; }

		// Get heights for affected area
		ReadOnlySpan<float> heights;
		int heights_start;
		nint heights_stride;
		Span<float> tempHeights;
		if (needTempHeights)
		{
			// Fetch the surrounding height data (note we're forced to recompress this data with a potentially different range so there will be some precision loss here)
			tempHeights = new Span<float>((float*)allocator.Allocate(heightsSizeX * heightsSizeY * (uint)sizeof(float)), (int)(heightsSizeX * heightsSizeY));
			heights = tempHeights;
			heights_start = 0;
			heights_stride = (nint)heightsSizeX;

			// We need to fill in the following areas:
			//
			// +-----------------+
			// |        2        |
			// |---+---------+---|
			// |   |         |   |
			// | 3 |    1    | 4 |
			// |   |         |   |
			// |---+---------+---|
			// |        5        |
			// +-----------------+
			//
			// 1. The area that is affected by the new heights (we just copy these)
			// 2-5. These areas are either needed to calculate the range of the affected blocks or they need to be recompressed with a different range
			uint offsetX = x - affectedX;
			uint offsetY = inY - affectedY;

			// Area 2
			GetHeights(affectedX, affectedY, heightsSizeX, offsetY, tempHeights, 0, (nint)heightsSizeX);
			int area3Start = (int)(offsetY * heightsSizeX);

			// Area 3
			GetHeights(affectedX, inY, offsetX, sizeY, tempHeights, area3Start, (nint)heightsSizeX);

			// Area 1
			int area1Start = area3Start + (int)offsetX;
			int inHeightsStart = heightsStart;
			for (uint y = 0; y < sizeY; ++y, area1Start += (int)heightsSizeX, inHeightsStart += (int)heightsStride)
				inHeights.Slice(inHeightsStart, (int)sizeX).CopyTo(tempHeights.Slice(area1Start));

			// Area 4
			uint area4X = x + sizeX;
			GetHeights(area4X, inY, affectedX + heightsSizeX - area4X, sizeY, tempHeights, area3Start + (int)(area4X - affectedX), (nint)heightsSizeX);

			// Area 5
			uint area5Y = inY + sizeY;
			int area5Start = (int)((area5Y - affectedY) * heightsSizeX);
			GetHeights(affectedX, area5Y, heightsSizeX, affectedY + heightsSizeY - area5Y, tempHeights, area5Start, (nint)heightsSizeX);
		}
		else
		{
			// We can directly use the input buffer because there are no extra edges to take into account
			heights = inHeights;
			heights_start = heightsStart;
			heights_stride = heightsStride;
			tempHeights = default;
		}

		// Calculate offset and stride
		uint numBlocks = GetNumBlocks();
		uint rangeBlockOffset, rangeBlockStride;
		uint maxLevel = sGetMaxLevel(numBlocks);
		sGetRangeBlockOffsetAndStride(numBlocks, maxLevel, out rangeBlockOffset, out rangeBlockStride);

		// Loop over blocks
		uint blockStartX = affectedX / mBlockSize;
		uint blockStartY = affectedY / mBlockSize;
		uint numBlocksX = affectedSizeX / mBlockSize;
		uint numBlocksY = affectedSizeY / mBlockSize;
		for (uint blockY = 0, sampleStartY = 0; blockY < numBlocksY; ++blockY, sampleStartY += mBlockSize)
			for (uint blockX = 0, sampleStartX = 0; blockX < numBlocksX; ++blockX, sampleStartX += mBlockSize)
			{
				// Determine quantized min and max value for block
				// Note that we need to include 1 extra row in the positive x/y direction to account for connecting triangles
				int minValue = 0xffff;
				int maxValue = 0;
				uint sampleXEnd = ((mSampleCount - affectedX) < (sampleStartX + mBlockSize + 1) ? (mSampleCount - affectedX) : (sampleStartX + mBlockSize + 1));
				uint sampleYEnd = ((mSampleCount - affectedY) < (sampleStartY + mBlockSize + 1) ? (mSampleCount - affectedY) : (sampleStartY + mBlockSize + 1));
				for (uint sampleY = sampleStartY; sampleY < sampleYEnd; ++sampleY)
					for (uint sampleX = sampleStartX; sampleX < sampleXEnd; ++sampleX)
					{
						float h = heights[(int)(heights_start + (nint)sampleY * heights_stride + (nint)sampleX)];
						if (h != cNoCollisionValue)
						{
							int quantizedHeight = Clamp((int)MathF.Floor((h - mOffset.GetY()) / mScale.GetY()), 0, (int)(cMaxHeightValue16 - 1));
							minValue = (quantizedHeight < minValue ? quantizedHeight : minValue);
							maxValue = (maxValue < (quantizedHeight + 1) ? (quantizedHeight + 1) : maxValue);
						}
					}
				if (minValue > maxValue)
					minValue = maxValue = cNoCollisionValue16;

				// Update range for block
				RangeBlock* rangeBlock;
				uint indexInBlock;
				GetRangeBlock(blockStartX + blockX, blockStartY + blockY, rangeBlockOffset, rangeBlockStride, out rangeBlock, out indexInBlock);
				rangeBlock->mMin[(int)indexInBlock] = (uint16)minValue;
				rangeBlock->mMax[(int)indexInBlock] = (uint16)maxValue;

				// Get offset and scale for block
				float offsetBlock = (float)minValue;
				float scaleBlock = (float)(maxValue - minValue) / (float)mSampleMask;

				// Calculate scale and offset using the formula used in GetPosition() solved for the quantized height (excluding 0.5 because we round down while quantizing)
				float scale = scaleBlock * mScale.GetY();
				float offset = mOffset.GetY() + offsetBlock * mScale.GetY();

				// Loop over samples in block
				sampleXEnd = sampleStartX + mBlockSize;
				sampleYEnd = sampleStartY + mBlockSize;
				for (uint sampleY = sampleStartY; sampleY < sampleYEnd; ++sampleY)
					for (uint sampleX = sampleStartX; sampleX < sampleXEnd; ++sampleX)
					{
						// Quantize height
						float h = heights[(int)(heights_start + (nint)sampleY * heights_stride + (nint)sampleX)];
						uint16 quantizedHeight = h != cNoCollisionValue ? (uint16)Clamp((int)MathF.Floor((h - offset) / scale), 0, (int)mSampleMask - 1) : mSampleMask;

						// Determine bit position of sample
						uint sample = ((affectedY + sampleY) * mSampleCount + affectedX + sampleX) * (uint)mBitsPerSample;
						uint bytePos = sample >> 3;
						uint bitPos = sample & 0b111;

						// Update the height value sample
						JPH.Assert(bytePos + 2 < mHeightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
						uint8* heightSamples = mHeightSamples + bytePos;
						uint32 heightSample = (uint32)heightSamples[0] | ((uint32)heightSamples[1] << 8) | ((uint32)heightSamples[2] << 16);
						heightSample &= ~((uint32)mSampleMask << (int)bitPos);
						heightSample |= (uint32)quantizedHeight << (int)bitPos;
						heightSamples[0] = (uint8)heightSample;
						heightSamples[1] = (uint8)(heightSample >> 8);
						heightSamples[2] = (uint8)(heightSample >> 16);
					}
			}

		// Update active edges
		// Note that we must take an extra row on all sides to account for connecting triangles
		uint aeX = x > 1 ? x - 2 : 0;
		uint aeY = inY > 1 ? inY - 2 : 0;
		uint aeSx = ((mSampleCount - 1) < (x + sizeX + 1) ? (mSampleCount - 1) : (x + sizeX + 1)) - aeX;
		uint aeSy = ((mSampleCount - 1) < (inY + sizeY + 1) ? (mSampleCount - 1) : (inY + sizeY + 1)) - aeY;
		CalculateActiveEdges(aeX, aeY, aeSx, aeSy, heights, heights_start, affectedX, affectedY, heights_stride, 1.0f, activeEdgeCosThresholdAngle, allocator);

		// Free temporary buffer
		if (!tempHeights.IsEmpty)
			allocator.Free(Unsafe.AsPointer(ref MemoryMarshal.GetReference(tempHeights)), heightsSizeX * heightsSizeY * (uint)sizeof(float));

		// Update hierarchy of range blocks
		while (maxLevel > 1)
		{
			// Get offset and stride for destination blocks. Only the most detailed level is stored with a stride of
			// (num_blocks + 1) / 2, all coarser levels are stored with a stride of 1 << level (see the constructor and
			// WalkHeightField)
			uint dstRangeBlockOffset = sGridOffsets[maxLevel - 2];
			uint dstRangeBlockStride = 1u << (int)(maxLevel - 2);

			// We'll be processing 2x2 blocks below so we need the start coordinates to be even and we extend the number of blocks to correct for that
			if ((blockStartX & 1) != 0) { --blockStartX; ++numBlocksX; }
			if ((blockStartY & 1) != 0) { --blockStartY; ++numBlocksY; }

			// Loop over all affected blocks
			uint blockEndX = blockStartX + numBlocksX;
			uint blockEndY = blockStartY + numBlocksY;
			for (uint blockY = blockStartY; blockY < blockEndY; blockY += 2)
				for (uint blockX = blockStartX; blockX < blockEndX; blockX += 2)
				{
					// Get source range block
					RangeBlock* srcRangeBlock;
					uint indexInSrcBlock;
					GetRangeBlock(blockX, blockY, rangeBlockOffset, rangeBlockStride, out srcRangeBlock, out indexInSrcBlock);

					// Determine quantized min and max value for the entire 2x2 block
					uint16 minValue = 0xffff;
					uint16 maxValue = 0;
					for (uint i = 0; i < 4; ++i)
						if (srcRangeBlock->mMin[(int)i] != cNoCollisionValue16)
						{
							minValue = (srcRangeBlock->mMin[(int)i] < minValue ? srcRangeBlock->mMin[(int)i] : minValue);
							maxValue = (maxValue < srcRangeBlock->mMax[(int)i] ? srcRangeBlock->mMax[(int)i] : maxValue);
						}

					// Write to destination block
					RangeBlock* dstRangeBlock;
					uint indexInDstBlock;
					GetRangeBlock(blockX >> 1, blockY >> 1, dstRangeBlockOffset, dstRangeBlockStride, out dstRangeBlock, out indexInDstBlock);
					dstRangeBlock->mMin[(int)indexInDstBlock] = (uint16)minValue;
					dstRangeBlock->mMax[(int)indexInDstBlock] = (uint16)maxValue;
				}

			// Go up one level
			--maxLevel;
			numBlocks = (numBlocks + 1) >> 1;
			blockStartX >>= 1;
			blockStartY >>= 1;
			numBlocksX = (numBlocks < ((numBlocksX + 1) >> 1) ? numBlocks : ((numBlocksX + 1) >> 1));
			numBlocksY = (numBlocks < ((numBlocksY + 1) >> 1) ? numBlocks : ((numBlocksY + 1) >> 1));

			// Update stride and offset for source to old destination
			rangeBlockOffset = dstRangeBlockOffset;
			rangeBlockStride = dstRangeBlockStride;
		}

		// Calculate new min and max sample for the entire height field
		mMinSample = 0xffff;
		mMaxSample = 0;
		for (uint i = 0; i < 4; ++i)
			if (mRangeBlocks[0].mMin[(int)i] != cNoCollisionValue16)
			{
				mMinSample = (mRangeBlocks[0].mMin[(int)i] < mMinSample ? mRangeBlocks[0].mMin[(int)i] : mMinSample);
				mMaxSample = (mMaxSample < mRangeBlocks[0].mMax[(int)i] ? mRangeBlocks[0].mMax[(int)i] : mMaxSample);
			}

#if JPH_DEBUG_RENDERER
		// Invalidate temporary rendering data
		mGeometry.Clear();
#endif
	}

	/// <summary>
	/// Get the current list of materials, the indices returned by GetMaterials() will index into this list.
	/// </summary>
	public PhysicsMaterialList GetMaterialList() => mMaterials;

	/// <summary>
	/// Get the material indices of a block of data.
	/// @param inX Start X position, must in the range [0, mSampleCount - 1]
	/// @param inY Start Y position, must in the range [0, mSampleCount - 1]
	/// @param inSizeX Number of samples in X direction
	/// @param inSizeY Number of samples in Y direction
	/// @param outMaterials Returned material indices, must be at least inSizeX * inSizeY uint8s. Values are returned in x-major order.
	/// @param inMaterialsStride Stride in uint8s between two consecutive rows of outMaterials (can be negative if the data is upside down).
	/// </summary>
	// The source's pointer is outMaterials[inMaterialsStart]: the span covers every element the call touches, so with a negative stride inMaterialsStart is the index of the first row, after the rows that follow it.
	public void GetMaterials(uint inX, uint inY, uint sizeX, uint sizeY, Span<uint8> materials, int materialsStart, nint materialsStride)
	{
		if (sizeX == 0 || sizeY == 0)
			return;

		if (mMaterialIndices.Count == 0)
		{
			// Return all 0's
			for (uint y = 0; y < sizeY; ++y)
			{
				Span<uint8> outIndices = materials.Slice((int)(materialsStart + (nint)y * materialsStride));
				for (uint x = 0; x < sizeX; ++x)
				{
					outIndices[0] = 0;
					outIndices = outIndices.Slice(1);
				}
			}
			return;
		}

		JPH.Assert(inX < mSampleCount && inY < mSampleCount);
		JPH.Assert(inX + sizeX < mSampleCount && inY + sizeY < mSampleCount);

		uint countMin1 = mSampleCount - 1;
		uint16 materialIndexMask = (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);

		for (uint y = 0; y < sizeY; ++y)
		{
			// Calculate input position
			uint bitPos = (inX + (inY + y) * countMin1) * mNumBitsPerMaterialIndex;
			ReadOnlySpan<uint8> inIndices = CollectionsMarshal.AsSpan(mMaterialIndices).Slice((int)(bitPos >> 3));
			bitPos &= 0b111;

			// Calculate output position
			Span<uint8> outIndices = materials.Slice((int)(materialsStart + (nint)y * materialsStride));

			for (uint x = 0; x < sizeX; ++x)
			{
				// Get material index
				uint16 materialIndex = (uint16)((uint16)inIndices[0] + (uint16)((uint16)inIndices[1] << 8));
				materialIndex >>= (int)bitPos;
				materialIndex &= materialIndexMask;
				outIndices[0] = (uint8)materialIndex;

				// Go to the next index
				bitPos += mNumBitsPerMaterialIndex;
				inIndices = inIndices.Slice((int)(bitPos >> 3));
				bitPos &= 0b111;
				outIndices = outIndices.Slice(1);
			}
		}
	}

	/// <summary>
	/// Set the material indices of a block of data.
	/// Beware this can create a race condition if you're running collision queries in parallel. See class documentation for more information.
	/// @param inX Start X position, must in the range [0, mSampleCount - 1]
	/// @param inY Start Y position, must in the range [0, mSampleCount - 1]
	/// @param inSizeX Number of samples in X direction
	/// @param inSizeY Number of samples in Y direction
	/// @param inMaterials The new material indices, must be at least inSizeX * inSizeY uint8s. Values are returned in x-major order.
	/// @param inMaterialsStride Stride in uint8s between two consecutive rows of inMaterials (can be negative if the data is upside down).
	/// @param inMaterialList The material list to use for the new material indices or nullptr if the material list should not be updated
	/// @param inAllocator Allocator to use for temporary memory
	/// @return True if the material indices were set, false if the total number of materials exceeded 256
	/// </summary>
	// The source's pointer is inMaterials[inMaterialsStart]: the span covers every element the call touches, so with a negative stride inMaterialsStart is the index of the first row, after the rows that follow it.
	public bool SetMaterials(uint inX, uint inY, uint sizeX, uint sizeY, ReadOnlySpan<uint8> materials, int materialsStart, nint materialsStride, PhysicsMaterialList materialList, TempAllocator allocator)
	{
		if (sizeX == 0 || sizeY == 0)
			return true;

		JPH.Assert(inX < mSampleCount && inY < mSampleCount);
		JPH.Assert(inX + sizeX < mSampleCount && inY + sizeY < mSampleCount);

		// Remap materials
		uint materialRemapTableSize = (uint)(materialList != null ? materialList.Count : mMaterials.Count);
		uint8* materialRemapTable = (uint8*)allocator.Allocate(materialRemapTableSize);
		try
		{
			if (materialList != null)
			{
				// Conservatively reserve more space if the incoming material list is bigger
				if (materialList.Count > mMaterials.Count)
					mMaterials.EnsureCapacity(materialList.Count);

				// Create a remap table
				uint8* remapEntry = materialRemapTable;
				foreach (PhysicsMaterial material in materialList)
				{
					// Try to find it in the existing list
					int it = mMaterials.IndexOf(material);
					if (it != -1)
					{
						// Found it, calculate index
						*remapEntry = (uint8)it;
					}
					else
					{
						// Not found, add it
						if (mMaterials.Count >= 256)
						{
							// We can't have more than 256 materials since we use uint8 as indices
							return false;
						}
						*remapEntry = (uint8)mMaterials.Count;
						mMaterials.Add(material);
					}
					++remapEntry;
				}
			}
			else
			{
				// No remapping
				for (uint i = 0; i < materialRemapTableSize; ++i)
					materialRemapTable[i] = (uint8)i;
			}

			if (mMaterials.Count == 1)
			{
				// Only 1 material, we don't need to store the material indices
				return true;
			}

			// Check if we need to resize the material indices array
			uint countMin1 = mSampleCount - 1;
			uint32 newBitsPerMaterialIndex = 32 - CountLeadingZeros((uint32)mMaterials.Count - 1);
			JPH.Assert(mNumBitsPerMaterialIndex <= 8 && newBitsPerMaterialIndex <= 8);
			if (newBitsPerMaterialIndex > mNumBitsPerMaterialIndex)
			{
				// Resize the material indices array
				mMaterialIndices.Resize((int)(((Square(countMin1) * newBitsPerMaterialIndex + 7) >> 3) + 1), (uint8)0); // Add 1 byte so we don't read out of bounds when reading an uint16

				// Calculate old and new mask
				uint16 oldMaterialIndexMask = (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);
				uint16 newMaterialIndexMask = (uint16)((1 << (int)newBitsPerMaterialIndex) - 1);

				// Loop through the array backwards to avoid overwriting data
				Span<uint8> materialIndices = CollectionsMarshal.AsSpan(mMaterialIndices);
				int inBitPos = (int)((countMin1 * countMin1 - 1) * mNumBitsPerMaterialIndex);
				int inIndices = inBitPos >> 3;
				inBitPos &= 0b111;
				int outBitPos = (int)((countMin1 * countMin1 - 1) * newBitsPerMaterialIndex);
				int outIndices = outBitPos >> 3;
				outBitPos &= 0b111;

				while (outIndices >= 0)
				{
					// Read the material index
					uint16 materialIndex = (uint16)((uint16)materialIndices[inIndices] + (uint16)((uint16)materialIndices[inIndices + 1] << 8));
					materialIndex >>= inBitPos;
					materialIndex &= oldMaterialIndexMask;

					// Write the material index
					uint16 outputData = (uint16)((uint16)materialIndices[outIndices] + (uint16)((uint16)materialIndices[outIndices + 1] << 8));
					outputData &= (uint16)~(newMaterialIndexMask << outBitPos);
					outputData |= (uint16)(materialIndex << outBitPos);
					materialIndices[outIndices] = (uint8)outputData;
					materialIndices[outIndices + 1] = (uint8)(outputData >> 8);

					// Go to the previous index
					inBitPos -= (int)mNumBitsPerMaterialIndex;
					inIndices += inBitPos >> 3;
					inBitPos &= 0b111;
					outBitPos -= (int)newBitsPerMaterialIndex;
					outIndices += outBitPos >> 3;
					outBitPos &= 0b111;
				}

				// Accept the new bits per material index
				mNumBitsPerMaterialIndex = newBitsPerMaterialIndex;
			}

			uint16 materialIndexMask = (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);
			for (uint y = 0; y < sizeY; ++y)
			{
				// Calculate input position
				ReadOnlySpan<uint8> inIndices = materials.Slice((int)(materialsStart + (nint)y * materialsStride));

				// Calculate output position
				uint bitPos = (inX + (inY + y) * countMin1) * mNumBitsPerMaterialIndex;
				Span<uint8> outIndices = CollectionsMarshal.AsSpan(mMaterialIndices).Slice((int)(bitPos >> 3));
				bitPos &= 0b111;

				for (uint x = 0; x < sizeX; ++x)
				{
					// Update material
					uint16 outputData = (uint16)((uint16)outIndices[0] + (uint16)((uint16)outIndices[1] << 8));
					outputData &= (uint16)~(materialIndexMask << (int)bitPos);
					outputData |= (uint16)(materialRemapTable[inIndices[0]] << (int)bitPos);
					outIndices[0] = (uint8)outputData;
					outIndices[1] = (uint8)(outputData >> 8);

					// Go to the next index
					inIndices = inIndices.Slice(1);
					bitPos += mNumBitsPerMaterialIndex;
					outIndices = outIndices.Slice((int)(bitPos >> 3));
					bitPos &= 0b111;
				}
			}

			return true;
		}
		finally
		{
			allocator.Free(materialRemapTable, materialRemapTableSize);
		}
	}

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(mOffset);
		stream.Write(mScale);
		stream.Write(mSampleCount);
		stream.Write(mBlockSize);
		stream.Write(mBitsPerSample);
		stream.Write(mMinSample);
		stream.Write(mMaxSample);
		stream.Write(mMaterialIndices);
		stream.Write(mNumBitsPerMaterialIndex);

		if (mRangeBlocks != null)
		{
			stream.Write(true);
			stream.WriteBytes(new ReadOnlySpan<uint8>(mRangeBlocks, (int)(mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + mHeightSamplesSize + mActiveEdgesSize)));
		}
		else
		{
			stream.Write(false);
		}
	}

	public override void SaveMaterialState(PhysicsMaterialList materials)
	{
		materials.Clear();
		materials.AddRange(mMaterials);
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> materials) => mMaterials.Assign(materials);

	// See Shape::GetStats
	// sizeof(*this) has no C# equivalent for a class (Unsafe.SizeOf gives the size of a reference). The statistic uses
	// sObjectSizeEstimate: the object header plus the fields of Shape and of this class, without padding.
	public override Stats GetStats()
	{
		return new Stats(
			(size_t)(sObjectSizeEstimate()
				+ mMaterials.Count * Unsafe.SizeOf<PhysicsMaterial>()
				+ mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>()
				+ mHeightSamplesSize * sizeof(uint8)
				+ mActiveEdgesSize * sizeof(uint8)
				+ mMaterialIndices.Count * sizeof(uint8)),
			mHeightSamplesSize == 0 ? 0 : Square(mSampleCount - 1) * 2);
	}

	/// <summary>
	/// Estimate of sizeof(*this) for GetStats: object header and method table pointer, the fields of Shape (mUserData, mShapeType, mShapeSubType)
	/// and the fields of this class (mOffset, mScale, 5 uint32 sizes, mBitsPerSample, 3 uint16 sample values, 3 buffer pointers, 2 list references, mNumBitsPerMaterialIndex)
	/// </summary>
	internal static int sObjectSizeEstimate()
	{
		return 2 * IntPtr.Size
			+ sizeof(uint64) + sizeof(EShapeType) + sizeof(EShapeSubType)
			+ 2 * sizeof(Vec3)
			+ 5 * sizeof(uint32)
			+ sizeof(uint8)
			+ 3 * sizeof(uint16)
			+ 3 * IntPtr.Size
			+ 2 * IntPtr.Size
			+ sizeof(uint32);
	}

	// See Shape::GetVolume
	public override float GetVolume() => 0;

#if JPH_DEBUG_RENDERER
	// Settings
	public static bool sDrawTriangleOutlines = false;
#endif // JPH_DEBUG_RENDERER

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.HeightField);
		f.mConstruct = () => new HeightFieldShape();
		f.mColor = Color.sPurple;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.HeightField, &sCollideConvexVsHeightField);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.HeightField, &sCastConvexVsHeightField);

			CollisionDispatch.sRegisterCastShape(EShapeSubType.HeightField, s, &CollisionDispatch.sReversedCastShape);
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.HeightField, s, &CollisionDispatch.sReversedCollideShape);
		}

		// Specialized collision functions
		CollisionDispatch.sRegisterCollideShape(EShapeSubType.Sphere, EShapeSubType.HeightField, &sCollideSphereVsHeightField);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.Sphere, EShapeSubType.HeightField, &sCastSphereVsHeightField);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref mOffset);
		stream.Read(ref mScale);
		stream.Read(ref mSampleCount);
		stream.Read(ref mBlockSize);
		stream.Read(ref mBitsPerSample);
		stream.Read(ref mMinSample);
		stream.Read(ref mMaxSample);
		stream.Read(ref mMaterialIndices);
		stream.Read(ref mNumBitsPerMaterialIndex);

		// We don't have the exact number of reserved materials anymore, but ensure that our array is big enough
		// TODO: Next time when we bump the binary serialization format of this class we should store the capacity and allocate the right amount, for now we accept a little bit of waste
		mMaterials.EnsureCapacity((int)((size_t)1 << (int)mNumBitsPerMaterialIndex));

		CacheValues();

		bool hasHeights = false;
		stream.Read(ref hasHeights);
		if (hasHeights)
		{
			AllocateBuffers();
			stream.ReadBytes(new Span<uint8>(mRangeBlocks, (int)(mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + mHeightSamplesSize + mActiveEdgesSize)));
		}
	}

	/// <summary>
	/// Context class for walking through all nodes of a heightfield
	/// </summary>
	private struct DecodingContext
	{
		public DecodingContext()
		{
		}

		// Port: Init instead of a constructor so the caller can leave the property stack uninitialised as the source does
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(HeightFieldShape shape)
		{
			mShape = shape;
			mTop = 0;

			// static_assert(std::size(sGridOffsets) == cNumBitsXY + 1, "Offsets array is not long enough");

			// Construct root stack entry
			mPropertiesStack[0] = 0; // level: 0, x: 0, y: 0
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void WalkHeightField<Visitor>(ref Visitor visitor, scoped Span<Vec3> vertices, scoped Span<bool> noCollision) where Visitor : IHeightFieldVisitor, allows ref struct
		{
			// Early out if there's no collision
			if (mShape.mHeightSamplesSize == 0)
				return;

			// Assert that an inside-out bounding box does not collide
#if JPH_ENABLE_ASSERTS
			UVec4 dummy = UVec4.sReplicate(0);
			JPH.Assert(visitor.VisitRangeBlock(Vec4.sReplicate(-1.0e6f), Vec4.sReplicate(1.0e6f), Vec4.sReplicate(-1.0e6f), Vec4.sReplicate(1.0e6f), Vec4.sReplicate(-1.0e6f), Vec4.sReplicate(1.0e6f), ref dummy, 0) == 0);
#endif

			// Precalculate values relating to sample count
			uint32 sampleCount = mShape.mSampleCount;
			UVec4 sampleCountMin1 = UVec4.sReplicate(sampleCount - 1);

			// Precalculate values relating to block size
			uint32 blockSize = mShape.mBlockSize;
			uint32 blockSizePlus1 = blockSize + 1;
			uint numBlocks = mShape.GetNumBlocks();
			uint numBlocksMin1 = numBlocks - 1;
			uint maxLevel = HeightFieldShape.sGetMaxLevel(numBlocks);
			uint32 maxStride = (numBlocks + 1) >> 1;

			// Precalculate range block offset and stride for GetBlockOffsetAndScale
			uint rangeBlockOffset, rangeBlockStride;
			sGetRangeBlockOffsetAndStride(numBlocks, maxLevel, out rangeBlockOffset, out rangeBlockStride);

			// Port: the space for vertices and 'no collision' flags is allocated by the caller (see GetWalkArraySize), a method with localloc is never inlined

			// Port: the buffers are indexed through references, the bounds were checked once by the caller's GetWalkArraySize and the indices below stay inside it (asserted)
			JPH.Assert(vertices.Length >= (int)(blockSizePlus1 * blockSizePlus1) && noCollision.Length >= (int)(blockSizePlus1 * blockSizePlus1));
			ref Vec3 vertices0 = ref MemoryMarshal.GetReference(vertices);
			ref bool noCollision0 = ref MemoryMarshal.GetReference(noCollision);

			// Splat offsets
			Vec4 ox = mShape.mOffset.SplatX();
			Vec4 oy = mShape.mOffset.SplatY();
			Vec4 oz = mShape.mOffset.SplatZ();

			// Splat scales
			Vec4 sx = mShape.mScale.SplatX();
			Vec4 sy = mShape.mScale.SplatY();
			Vec4 sz = mShape.mScale.SplatZ();

			do
			{
				// Decode properties
				uint32 propertiesTop = mPropertiesStack[mTop];
				uint32 x = propertiesTop & cMaskBitsXY;
				uint32 y = (propertiesTop >> (int)cNumBitsXY) & cMaskBitsXY;
				uint32 level = propertiesTop >> (int)cLevelShift;

				if (level >= maxLevel)
				{
					// Determine actual range of samples (minus one because we eventually want to iterate over the triangles, not the samples)
					uint32 minX = x * blockSize;
					uint32 maxX = minX + blockSize;
					uint32 minY = y * blockSize;
					uint32 maxY = minY + blockSize;

					// Decompress vertices of block at (x, y)
					int dstVertex = 0;
					int dstNoCollision = 0;
					float blockOffset, blockScale;
					mShape.GetBlockOffsetAndScale(x, y, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
					for (uint32 vY = minY; vY < maxY; ++vY)
					{
						for (uint32 vX = minX; vX < maxX; ++vX)
						{
							Unsafe.Add(ref vertices0, dstVertex) = mShape.GetPosition(vX, vY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
							++dstVertex;
							++dstNoCollision;
						}

						// Skip last column, these values come from a different block
						++dstVertex;
						++dstNoCollision;
					}

					// Decompress block (x + 1, y)
					uint32 maxXDecrement = 0;
					if (x < numBlocksMin1)
					{
						dstVertex = (int)blockSize;
						dstNoCollision = (int)blockSize;
						mShape.GetBlockOffsetAndScale(x + 1, y, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
						for (uint32 vY = minY; vY < maxY; ++vY)
						{
							Unsafe.Add(ref vertices0, dstVertex) = mShape.GetPosition(maxX, vY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
							dstVertex += (int)blockSizePlus1;
							dstNoCollision += (int)blockSizePlus1;
						}
					}
					else
						maxXDecrement = 1; // We don't have a next block, one less triangle to test

					// Decompress block (x, y + 1)
					if (y < numBlocksMin1)
					{
						uint start = blockSize * blockSizePlus1;
						dstVertex = (int)start;
						dstNoCollision = (int)start;
						mShape.GetBlockOffsetAndScale(x, y + 1, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
						for (uint32 vX = minX; vX < maxX; ++vX)
						{
							Unsafe.Add(ref vertices0, dstVertex) = mShape.GetPosition(vX, maxY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
							++dstVertex;
							++dstNoCollision;
						}

						// Decompress single sample of block at (x + 1, y + 1)
						if (x < numBlocksMin1)
						{
							mShape.GetBlockOffsetAndScale(x + 1, y + 1, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
							Unsafe.Add(ref vertices0, dstVertex) = mShape.GetPosition(maxX, maxY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
						}
					}
					else
						--maxY; // We don't have a next block, one less triangle to test

					// Update max_x (we've been using it so we couldn't update it earlier)
					maxX -= maxXDecrement;

					// We're going to divide the vertices in 4 blocks to do one more runtime sub-division, calculate the ranges of those blocks
					uint32 halfBlockSize = blockSize >> 1;
					uint32 blockSizeX = maxX - minX - halfBlockSize;
					uint32 blockSizeY = maxY - minY - halfBlockSize;
					// Port: the four ranges are computed from the block index where used instead of held in a stack array (bit 0 selects the right half in x, bit 1 the lower half in y)
					

					// Calculate the min and max of each of the blocks
					Mat44 blockMin, blockMax;
					Unsafe.SkipInit(out blockMin); // Port: every column is written by the loop below, the source leaves them uninitialised
					Unsafe.SkipInit(out blockMax);
					for (int block = 0; block < 4; ++block)
					{
						// Get the range for this block
						bool right = (block & 1) != 0, lower = (block & 2) != 0;
						uint32 start = (right ? halfBlockSize : 0) + (lower ? halfBlockSize : 0) * blockSizePlus1;
						uint32 sizeXPlus1 = (right ? blockSizeX : halfBlockSize) + 1;
						uint32 sizeYPlus1 = (lower ? blockSizeY : halfBlockSize) + 1;

						// Calculate where to start reading
						int srcVertex = (int)start;
						int srcNoCollision = (int)start;
						uint32 stride = blockSizePlus1 - sizeXPlus1;

						// Start range with a very large inside-out box
						Vec3 valueMin = Vec3.sReplicate(cLargeFloat);
						Vec3 valueMax = Vec3.sReplicate(-cLargeFloat);

						// Loop over the samples to determine the min and max of this block
						for (uint32 blockY = 0; blockY < sizeYPlus1; ++blockY)
						{
							for (uint32 blockX = 0; blockX < sizeXPlus1; ++blockX)
							{
								if (!Unsafe.Add(ref noCollision0, srcNoCollision))
								{
									valueMin = Vec3.sMin(valueMin, Unsafe.Add(ref vertices0, srcVertex));
									valueMax = Vec3.sMax(valueMax, Unsafe.Add(ref vertices0, srcVertex));
								}
								++srcVertex;
								++srcNoCollision;
							}
							srcVertex += (int)stride;
							srcNoCollision += (int)stride;
						}
						blockMin.SetColumn4((uint)block, new Vec4(valueMin));
						blockMax.SetColumn4((uint)block, new Vec4(valueMax));
					}


					// Transpose so we have the mins and maxes of each of the blocks in rows instead of columns
					Mat44 transposedMin = blockMin.Transposed();
					Mat44 transposedMax = blockMax.Transposed();

					// Check which blocks collide
					// Note: At this point we don't use our own stack but we do allow the visitor to use its own stack
					// to store collision distances so that we can still early out when no closer hits have been found.
					UVec4 collidingBlocks = new(0, 1, 2, 3);
					int numResults = visitor.VisitRangeBlock(transposedMin.GetColumn4(0), transposedMin.GetColumn4(1), transposedMin.GetColumn4(2), transposedMax.GetColumn4(0), transposedMax.GetColumn4(1), transposedMax.GetColumn4(2), ref collidingBlocks, mTop);

					// Loop through the results backwards (closest first)
					int result = numResults - 1;
					while (result >= 0)
					{
						// Calculate the min and max of this block
						uint32 block = collidingBlocks[(uint)result];
						bool right = (block & 1) != 0, lower = (block & 2) != 0;
						uint32 blockMinX = minX + (right ? halfBlockSize : 0);
						uint32 blockMaxX = blockMinX + (right ? blockSizeX : halfBlockSize);
						uint32 blockMinY = minY + (lower ? halfBlockSize : 0);
						uint32 blockMaxY = blockMinY + (lower ? blockSizeY : halfBlockSize);

						// Loop triangles
						for (uint32 vY = blockMinY; vY < blockMaxY; ++vY)
							for (uint32 vX = blockMinX; vX < blockMaxX; ++vX)
							{
								// Get first vertex
								int offset = (int)((vY - minY) * blockSizePlus1 + (vX - minX));
								ref Vec3 startVertex0 = ref Unsafe.Add(ref vertices0, offset);
								ref bool startNoCollision0 = ref Unsafe.Add(ref noCollision0, offset);

								// Check if vertices shared by both triangles have collision
								if (!startNoCollision0 && !Unsafe.Add(ref startNoCollision0, (int)blockSizePlus1 + 1))
								{
									// Loop 2 triangles
									for (uint t = 0; t < 2; ++t)
									{
										// Determine triangle vertices
										Vec3 v0, v1, v2;
										if (t == 0)
										{
											// Check third vertex
											if (Unsafe.Add(ref startNoCollision0, (int)blockSizePlus1))
												continue;

											// Get vertices for triangle
											v0 = startVertex0;
											v1 = Unsafe.Add(ref startVertex0, (int)blockSizePlus1);
											v2 = Unsafe.Add(ref startVertex0, (int)blockSizePlus1 + 1);
										}
										else
										{
											// Check third vertex
											if (Unsafe.Add(ref startNoCollision0, 1))
												continue;

											// Get vertices for triangle
											v0 = startVertex0;
											v1 = Unsafe.Add(ref startVertex0, (int)blockSizePlus1 + 1);
											v2 = Unsafe.Add(ref startVertex0, 1);
										}


										// Call visitor
										visitor.VisitTriangle(vX, vY, t, v0, v1, v2);

										// Check if we're done
										if (visitor.ShouldAbort())
											return;
									}
								}
							}

						// Fetch next block until we find one that the visitor wants to see
						do
							--result;
						while (result >= 0 && !visitor.ShouldVisitRangeBlock(mTop + result));
					}
				}
				else
				{
					// Visit child grid
					uint32 stride = ((1U << (int)level) < maxStride ? (1U << (int)level) : maxStride); // At the most detailed level we store a non-power of 2 number of blocks
					uint32 offset = sGridOffsets[level] + stride * y + x;

					// Decode min/max height
					JPH.Assert(offset < mShape.mRangeBlocksSize);
					UVec4 block = UVec4.sLoadInt4Aligned(new ReadOnlySpan<uint32>((uint32*)&mShape.mRangeBlocks[offset], 4));
					Vec4 blockMin = block.Expand4Uint16Lo().ToFloat();
					Vec4 blockMax = block.Expand4Uint16Hi().ToFloat();
					Vec4 boundsMiny = oy + sy * blockMin;
					Vec4 boundsMaxy = oy + sy * blockMax;

					// A child without collision has an inside-out range (this includes the padding blocks beyond the edge of the height field
					// that we get because the grid is built as if the number of blocks were a power of 2). On an (almost) flat height field
					// sy is so small that oy + sy * block_min can round to oy, which makes the range look valid. Make sure the visitor rejects these children.
					UVec4 insideOut = Vec4.sGreater(blockMin, blockMax);
					boundsMiny = Vec4.sSelect(boundsMiny, Vec4.sReplicate(cLargeFloat), insideOut);
					boundsMaxy = Vec4.sSelect(boundsMaxy, Vec4.sReplicate(-cLargeFloat), insideOut);

					// Calculate size of one cell at this grid level
					UVec4 internalCellSize = UVec4.sReplicate(blockSize << (int)(maxLevel - level - 1)); // subtract 1 from level because we have an internal grid of 2x2

					// Calculate min/max x and z
					UVec4 twoX = UVec4.sReplicate(2 * x); // multiply by two because we have an internal grid of 2x2
					Vec4 boundsMinx = ox + sx * (internalCellSize * (twoX + new UVec4(0, 1, 0, 1))).ToFloat();
					Vec4 boundsMaxx = ox + sx * UVec4.sMin(internalCellSize * (twoX + new UVec4(1, 2, 1, 2)), sampleCountMin1).ToFloat();

					UVec4 twoY = UVec4.sReplicate(2 * y);
					Vec4 boundsMinz = oz + sz * (internalCellSize * (twoY + new UVec4(0, 0, 1, 1))).ToFloat();
					Vec4 boundsMaxz = oz + sz * UVec4.sMin(internalCellSize * (twoY + new UVec4(1, 1, 2, 2)), sampleCountMin1).ToFloat();

					// Calculate properties of child blocks
					UVec4 properties = UVec4.sReplicate(((level + 1) << (int)cLevelShift) + (y << (int)(cNumBitsXY + 1)) + (x << 1)) + new UVec4(0, 1, 1 << (int)cNumBitsXY, (1 << (int)cNumBitsXY) + 1);


					// Check which sub nodes to visit
					int numResults = visitor.VisitRangeBlock(boundsMinx, boundsMiny, boundsMinz, boundsMaxx, boundsMaxy, boundsMaxz, ref properties, mTop);

					// Push them onto the stack
					JPH.Assert(mTop + 4 < cStackSize);
					properties.StoreInt4(((Span<uint32>)mPropertiesStack).Slice(mTop, 4));
					mTop += numResults;
				}

				// Check if we're done
				if (visitor.ShouldAbort())
					return;

				// Fetch next node until we find one that the visitor wants to see
				do
					--mTop;
				while (mTop >= 0 && !visitor.ShouldVisitRangeBlock(mTop));
			}
			while (mTop >= 0);
		}

		// This can be used to have the visitor early out (ioVisitor.ShouldAbort() returns true) and later continue again (call WalkHeightField() again)
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool IsDoneWalking() => mTop < 0;

		private HeightFieldShape mShape;
		private int mTop = 0;
		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		private struct mPropertiesStack_Array { private uint32 mElement0; }
		private mPropertiesStack_Array mPropertiesStack;
	}

	// Visitor used by GetTrianglesStart/Next
	/// <summary>
	/// Context class for GetTrianglesStart/Next
	/// </summary>
	private sealed class HSGetTrianglesContext : IHeightFieldVisitor
	{
		public HSGetTrianglesContext()
		{
		}

		public HSGetTrianglesContext(HeightFieldShape shape, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale)
		{
			mDecodeCtx = new DecodingContext();
			mDecodeCtx.Init(shape);
			mShape = shape;
			mLocalBox = new OrientedBox(Mat44.sInverseRotationTranslation(rotation, positionCOM), box);
			mHeightFieldScale = scale;
			mLocalToWorld = Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale);
			mIsInsideOut = ScaleHelpers.IsInsideOut(scale);
		}

		public bool ShouldAbort() => mShouldAbort;

		public bool ShouldVisitRangeBlock(int stackTop) => true;

		public int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Start counting triangles again
			mCurrentTriangle = 0;

			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mHeightFieldScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.sAnd(collides, Vec4.sLessOrEqual(boundsMinY, boundsMaxY));

			return CountAndSortTrues(collides, ref properties);
		}

		public void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
		{
			// Index of this triangle within the block that is being visited
			int currentTriangle = mCurrentTriangle++;

			// When continuing an aborted walk, the walk restarts at the block that we aborted in. Skip the triangles of this block that we already returned.
			if (currentTriangle < mFirstTriangle)
				return;
			mFirstTriangle = 0;

			// When the buffer is full and we cannot process the triangles, abort the height field walk. The next time GetTrianglesNext is called we will continue here.
			if (mNumTrianglesFound + 1 > mMaxTrianglesRequested)
			{
				mFirstTriangle = currentTriangle;
				mShouldAbort = true;
				return;
			}

			// Store vertices as Float3
			if (mIsInsideOut)
			{
				// Reverse vertices
				(mLocalToWorld * v0).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * v2).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * v1).StoreFloat3(out *mTriangleVertices++);
			}
			else
			{
				// Normal scale
				(mLocalToWorld * v0).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * v1).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * v2).StoreFloat3(out *mTriangleVertices++);
			}

			// Decode material
			if (!mMaterials.IsEmpty)
			{
				mMaterials.Span[0] = mShape.GetMaterial(x, y);
				mMaterials = mMaterials.Slice(1);
			}

			// Accumulate triangles found
			mNumTrianglesFound++;
		}

		public DecodingContext mDecodeCtx;
		public HeightFieldShape mShape;
		public OrientedBox mLocalBox;
		public Vec3 mHeightFieldScale;
		public Mat44 mLocalToWorld;
		public int mMaxTrianglesRequested;
		/// <summary>
		/// Points into the caller's buffer, which GetTrianglesNext pins while the walk runs
		/// </summary>
		public Float3* mTriangleVertices;
		/// <summary>
		/// Index of the next triangle within the block that is being visited
		/// </summary>
		public int mCurrentTriangle = 0;
		/// <summary>
		/// When continuing an aborted walk: index of the first triangle within the block that has not been returned yet
		/// </summary>
		public int mFirstTriangle = 0;
		public int mNumTrianglesFound;
		/// <summary>
		/// Empty stands for nullptr (no materials requested)
		/// </summary>
		public Memory<PhysicsMaterial> mMaterials;
		public bool mShouldAbort;
		public bool mIsInsideOut;
	}

	/// <summary>
	/// Calculate commonly used values and store them in the shape
	/// </summary>
	private void CacheValues() => mSampleMask = (uint16)(((uint32)1 << mBitsPerSample) - 1);

	/// <summary>
	/// Allocate the mRangeBlocks, mHeightSamples and mActiveEdges buffers as a single data block
	/// </summary>
	private void AllocateBuffers()
	{
		uint numBlocks = GetNumBlocks();
		uint maxStride = (numBlocks + 1) >> 1;
		mRangeBlocksSize = sGridOffsets[sGetMaxLevel(numBlocks) - 1] + Square(maxStride);
		mHeightSamplesSize = (mSampleCount * mSampleCount * mBitsPerSample + 7) / 8 + 2; // Since we read 3 bytes per sample, we need 2 extra bytes of padding
		mActiveEdgesSize = (Square(mSampleCount - 1) * 3 + 7) / 8 + 1; // See explanation at HeightFieldShape::CalculateActiveEdges

		JPH.Assert(mRangeBlocks == null && mHeightSamples == null && mActiveEdges == null);
		void* data = NativeMemory.AlignedAlloc((nuint)(mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + mHeightSamplesSize + mActiveEdgesSize), 16 /* alignof(RangeBlock) */);
		mRangeBlocks = (RangeBlock*)data;
		mHeightSamples = (uint8*)(mRangeBlocks + mRangeBlocksSize);
		mActiveEdges = mHeightSamples + mHeightSamplesSize;
	}

	/// <summary>
	/// Calculate bit mask for all active edges in the heightfield for a specific region
	/// </summary>
	// The source's pointer is inHeights[inHeightsStart]; height_samples is an index into inHeights so that a negative stride can reach the row before it.
	private void CalculateActiveEdges(uint inX, uint inY, uint sizeX, uint sizeY, ReadOnlySpan<float> heights, int heightsStart, uint heightsStartX, uint heightsStartY, nint heightsStride, float heightsScale, float activeEdgeCosThresholdAngle, TempAllocator allocator)
	{
		// Limit the block size so we don't allocate more than 64K memory from the temp allocator
		uint blockSizeX = (44u < sizeX ? 44u : sizeX);
		uint blockSizeY = (44u < sizeY ? 44u : sizeY);

		// Allocate temporary buffer for normals
		uint normalsSize = 2 * (blockSizeX + 1) * (blockSizeY + 1) * (uint)sizeof(Vec3);
		Vec3* normals = (Vec3*)allocator.Allocate(normalsSize);
		try
		{
			// Update the edges in blocks
			for (uint blockY = 0; blockY < sizeY; blockY += blockSizeY)
				for (uint blockX = 0; blockX < sizeX; blockX += blockSizeX)
				{
					// Calculate the bottom right corner of the block
					uint blockXEnd = (sizeX < (blockX + blockSizeX) ? sizeX : (blockX + blockSizeX));
					uint blockYEnd = (sizeY < (blockY + blockSizeY) ? sizeY : (blockY + blockSizeY));

					// If we're not at the first block in x, we need one extra column of normals to the left
					uint normalsXStart, normalsXSkip;
					if (blockX > 0)
					{
						normalsXStart = blockX - 1;
						normalsXSkip = 2; // We need to skip over that extra column
					}
					else
					{
						normalsXStart = 0;
						normalsXSkip = 0;
					}

					// If we're not at the last block in y, we need one extra row of normals at the bottom
					uint normalsYEnd = blockYEnd < sizeY ? blockYEnd + 1 : sizeY;

					// Calculate triangle normals and make normals zero for triangles that are missing
					Vec3* outNormal = normals;
					for (uint y = blockY; y < normalsYEnd; ++y)
					{
						for (uint x = normalsXStart; x < blockXEnd; ++x)
						{
							// Get height on diagonal
							int heightSamples = (int)(heightsStart + (nint)(inY - heightsStartY + y) * heightsStride + (nint)(inX - heightsStartX + x));
							float x1y1H = heights[heightSamples];
							float x2y2H = heights[heightSamples + (int)(heightsStride + 1)];
							if (x1y1H != cNoCollisionValue && x2y2H != cNoCollisionValue)
							{
								// Calculate normal for lower left triangle (e.g. T1A)
								float x1y2H = heights[heightSamples + (int)heightsStride];
								if (x1y2H != cNoCollisionValue)
								{
									Vec3 x2y2MinusX1y2 = new(mScale.GetX(), heightsScale * (x2y2H - x1y2H), 0);
									Vec3 x1y1MinusX1y2 = new(0, heightsScale * (x1y1H - x1y2H), -mScale.GetZ());
									outNormal[0] = x2y2MinusX1y2.Cross(x1y1MinusX1y2).Normalized();
								}
								else
									outNormal[0] = Vec3.sZero();

								// Calculate normal for upper right triangle (e.g. T1B)
								float x2y1H = heights[heightSamples + 1];
								if (x2y1H != cNoCollisionValue)
								{
									Vec3 x1y1MinusX2y1 = new(-mScale.GetX(), heightsScale * (x1y1H - x2y1H), 0);
									Vec3 x2y2MinusX2y1 = new(0, heightsScale * (x2y2H - x2y1H), mScale.GetZ());
									outNormal[1] = x1y1MinusX2y1.Cross(x2y2MinusX2y1).Normalized();
								}
								else
									outNormal[1] = Vec3.sZero();
							}
							else
							{
								outNormal[0] = Vec3.sZero();
								outNormal[1] = Vec3.sZero();
							}

							outNormal += 2;
						}
					}

					// Number of vectors to skip to get to the next row of normals
					uint normalsPitch = 2 * (blockXEnd - normalsXStart);

					// Calculate active edges
					Vec3* inNormal = normals;
					uint globalBitPos = 3 * ((inY + blockY) * (mSampleCount - 1) + (inX + blockX));
					for (uint y = blockY; y < blockYEnd; ++y)
					{
						inNormal += normalsXSkip; // If we have an extra column to the left, skip it here, we'll read it with in_normal[-1] below

						for (uint x = blockX; x < blockXEnd; ++x)
						{
							// Get vertex heights
							int heightSamples = (int)(heightsStart + (nint)(inY - heightsStartY + y) * heightsStride + (nint)(inX - heightsStartX + x));
							float x1y1H = heights[heightSamples];
							float x1y2H = heights[heightSamples + (int)heightsStride];
							float x2y2H = heights[heightSamples + (int)(heightsStride + 1)];
							bool x1y1Valid = x1y1H != cNoCollisionValue;
							bool x1y2Valid = x1y2H != cNoCollisionValue;
							bool x2y2Valid = x2y2H != cNoCollisionValue;

							// Calculate the edge flags (3 bits)
							// See diagram in the next function for the edge numbering
							uint16 edgeMask = 0b111;
							uint16 edgeFlags = 0;

							// Edge 0
							if (x == 0)
								edgeMask &= 0b110; // We need normal x - 1 which we didn't calculate, don't update this edge
							else if (x1y1Valid && x1y2Valid)
							{
								Vec3 edge0Direction = new(0, heightsScale * (x1y2H - x1y1H), mScale.GetZ());
								if (ActiveEdges.IsEdgeActive(inNormal[0], inNormal[-1], edge0Direction, activeEdgeCosThresholdAngle))
									edgeFlags |= 0b001;
							}

							// Edge 1
							if (y == sizeY - 1)
								edgeMask &= 0b101; // We need normal y + 1 which we didn't calculate, don't update this edge
							else if (x1y2Valid && x2y2Valid)
							{
								Vec3 edge1Direction = new(mScale.GetX(), heightsScale * (x2y2H - x1y2H), 0);
								if (ActiveEdges.IsEdgeActive(inNormal[0], inNormal[normalsPitch + 1], edge1Direction, activeEdgeCosThresholdAngle))
									edgeFlags |= 0b010;
							}

							// Edge 2
							if (x1y1Valid && x2y2Valid)
							{
								Vec3 edge2Direction = new(-mScale.GetX(), heightsScale * (x1y1H - x2y2H), -mScale.GetZ());
								if (ActiveEdges.IsEdgeActive(inNormal[0], inNormal[1], edge2Direction, activeEdgeCosThresholdAngle))
									edgeFlags |= 0b100;
							}

							// Store the edge flags in the array
							uint bytePos = globalBitPos >> 3;
							uint bitPos = globalBitPos & 0b111;
							JPH.Assert(bytePos < mActiveEdgesSize);
							uint8* edgeFlagsPtr = &mActiveEdges[bytePos];
							uint16 combinedEdgeFlags = (uint16)((uint16)edgeFlagsPtr[0] | (uint16)((uint16)edgeFlagsPtr[1] << 8));
							combinedEdgeFlags &= (uint16)~(edgeMask << (int)bitPos);
							combinedEdgeFlags |= (uint16)(edgeFlags << (int)bitPos);
							edgeFlagsPtr[0] = (uint8)combinedEdgeFlags;
							edgeFlagsPtr[1] = (uint8)(combinedEdgeFlags >> 8);

							inNormal += 2;
							globalBitPos += 3;
						}

						globalBitPos += 3 * (mSampleCount - 1 - (blockXEnd - blockX));
					}
				}
		}
		finally
		{
			allocator.Free(normals, normalsSize);
		}
	}

	/// <summary>
	/// Calculate bit mask for all active edges in the heightfield
	/// </summary>
	private void CalculateActiveEdges(HeightFieldShapeSettings settings)
	{
		/*
			Store active edges. The triangles are organized like this:
				x --->

		y   +       +
			| \ T1B | \ T2B
		|  e0   e2  |   \
		|   | T1A \ | T2A \
		V   +--e1---+-------+
			| \ T3B | \ T4B
			|   \   |   \
			| T3A \ | T4A \
			+-------+-------+
			We store active edges e0 .. e2 as bits 0 .. 2.
			We store triangles horizontally then vertically (order T1A, T2A, T3A and T4A).
			The top edge and right edge of the heightfield are always active so we do not need to store them,
			therefore we only need to store (mSampleCount - 1)^2 * 3-bit
			The triangles T1B, T2B, T3B and T4B do not need to be stored, their active edges can be constructed from adjacent triangles.
			Add 1 byte padding so we can always read 1 uint16 to get the bits that cross an 8 bit boundary
		*/

		// Make all edges active (if mSampleCount is bigger than inSettings.mSampleCount we need to fill up the padding,
		// also edges at x = 0 and y = inSettings.mSampleCount - 1 are not updated)
		new Span<uint8>(mActiveEdges, (int)mActiveEdgesSize).Fill(0xff);

		// Now clear the edges that are not active
		TempAllocatorMalloc allocator = new();
		CalculateActiveEdges(0, 0, settings.mSampleCount - 1, settings.mSampleCount - 1, CollectionsMarshal.AsSpan(settings.mHeightSamples), 0, 0, 0, (nint)settings.mSampleCount, settings.mScale.GetY(), settings.mActiveEdgeCosThresholdAngle, allocator);
	}

	/// <summary>
	/// Store material indices in the least amount of bits per index possible
	/// </summary>
	private void StoreMaterialIndices(HeightFieldShapeSettings settings)
	{
		// We need to account for any rounding of the sample count to the nearest block size
		uint inCountMin1 = settings.mSampleCount - 1;
		uint outCountMin1 = mSampleCount - 1;

		mNumBitsPerMaterialIndex = 32 - CountLeadingZeros(((uint32)mMaterials.Count < settings.mMaterialsCapacity ? settings.mMaterialsCapacity : (uint32)mMaterials.Count) - 1);
		mMaterialIndices.Resize((int)(((Square(outCountMin1) * mNumBitsPerMaterialIndex + 7) >> 3) + 1), (uint8)0); // Add 1 byte so we don't read out of bounds when reading an uint16

		if (mMaterials.Count > 1)
			for (uint y = 0; y < outCountMin1; ++y)
				for (uint x = 0; x < outCountMin1; ++x)
				{
					// Read material
					uint16 materialIndex = x < inCountMin1 && y < inCountMin1 ? (uint16)settings.mMaterialIndices[(int)(x + y * inCountMin1)] : (uint16)0;

					// Calculate byte and bit position where the material index needs to go
					uint samplePos = x + y * outCountMin1;
					uint bitPos = samplePos * mNumBitsPerMaterialIndex;
					uint bytePos = bitPos >> 3;
					bitPos &= 0b111;

					// Write the material index
					materialIndex <<= (int)bitPos;
					JPH.Assert(bytePos + 1 < mMaterialIndices.Count);
					mMaterialIndices[(int)bytePos] |= (uint8)materialIndex;
					mMaterialIndices[(int)(bytePos + 1)] |= (uint8)(materialIndex >> 8);
				}
	}

	/// <summary>
	/// Get the amount of horizontal/vertical blocks
	/// </summary>
	private uint GetNumBlocks() => mSampleCount / mBlockSize;

	/// <summary>
	/// Get the maximum level (amount of grids) of the tree
	/// </summary>
	private static uint sGetMaxLevel(uint numBlocks) => 32 - CountLeadingZeros(numBlocks - 1);

	/// <summary>
	/// Get the range block offset and stride for GetBlockOffsetAndScale
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void sGetRangeBlockOffsetAndStride(uint numBlocks, uint maxLevel, out uint rangeBlockOffset, out uint rangeBlockStride)
	{
		rangeBlockOffset = sGridOffsets[maxLevel - 1];
		rangeBlockStride = (numBlocks + 1) >> 1;
	}

	/// <summary>
	/// For block (inBlockX, inBlockY) get the offset and scale needed to decode a uint8 height sample to a uint16
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void GetBlockOffsetAndScale(uint blockX, uint blockY, uint rangeBlockOffset, uint rangeBlockStride, out float blockOffset, out float blockScale)
	{
		JPH.Assert(blockX < GetNumBlocks() && blockY < GetNumBlocks());

		// Convert to location of range block
		uint rbx = blockX >> 1;
		uint rby = blockY >> 1;
		uint n = ((blockY & 1) << 1) + (blockX & 1);

		// Calculate offset and scale
		uint offset = rangeBlockOffset + rby * rangeBlockStride + rbx;
		JPH.Assert(offset < mRangeBlocksSize);
		ref readonly RangeBlock block = ref mRangeBlocks[offset];
		blockOffset = (float)block.mMin[(int)n];
		blockScale = (float)(block.mMax[(int)n] - block.mMin[(int)n]) / (float)mSampleMask;
	}

	/// <summary>
	/// Get the height sample at position (inX, inY)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private uint16 GetHeightSample(uint x, uint y)
	{
		JPH.Assert(x < mSampleCount);
		JPH.Assert(y < mSampleCount);

		// Determine bit position of sample
		uint sample = (y * mSampleCount + x) * (uint)mBitsPerSample;
		uint bytePos = sample >> 3;
		uint bitPos = sample & 0b111;

		// Fetch the height sample value
		JPH.Assert(bytePos + 2 < mHeightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
		uint8* heightSamples = mHeightSamples + bytePos;
		uint32 heightSample = (uint32)heightSamples[0] | ((uint32)heightSamples[1] << 8) | ((uint32)heightSamples[2] << 16);
		return (uint16)((uint16)(heightSample >> (int)bitPos) & mSampleMask);
	}

	/// <summary>
	/// Faster version of GetPosition when block offset and scale are already known
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Vec3 GetPosition(uint x, uint y, float blockOffset, float blockScale, out bool noCollision)
	{
		// Get quantized value
		uint16 heightSample = GetHeightSample(x, y);
		noCollision = heightSample == mSampleMask;

		// Add 0.5 to the quantized value to minimize the error (see constructor)
		return mOffset + mScale * new Vec3((float)x, blockOffset + (0.5f + heightSample) * blockScale, (float)y);
	}

	/// <summary>
	/// Determine amount of bits needed to encode sub shape id
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private uint GetSubShapeIDBits() =>
		// Need to store X, Y and 1 extra bit to specify the triangle number in the quad
		2 * (32 - CountLeadingZeros(mSampleCount - 1)) + 1;

	/// <summary>
	/// En/decode a sub shape ID. inX and inY specify the coordinate of the triangle. inTriangle == 0 is the lower triangle, inTriangle == 1 is the upper triangle.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private SubShapeID EncodeSubShapeID(in SubShapeIDCreator creator, uint x, uint y, uint triangle) => creator.PushID((x + y * mSampleCount) * 2 + triangle, GetSubShapeIDBits()).GetID();

	private void DecodeSubShapeID(in SubShapeID subShapeID, out uint x, out uint y, out uint triangle)
	{
		// Decode sub shape id
		SubShapeID remainder;
		uint32 id = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty(), "Invalid subshape ID");

		// Get triangle index
		triangle = id & 1;
		id >>= 1;

		// Fetch the x and y coordinate
		x = id % mSampleCount;
		y = id / mSampleCount;
	}

	/// <summary>
	/// Get the edge flags for a triangle
	/// </summary>
	private uint8 GetEdgeFlags(uint x, uint y, uint triangle)
	{
		JPH.Assert(x < mSampleCount - 1 && y < mSampleCount - 1);

		if (triangle == 0)
		{
			// The edge flags for this triangle are directly stored, find the right 3 bits
			uint bitPos = 3 * (x + y * (mSampleCount - 1));
			uint bytePos = bitPos >> 3;
			bitPos &= 0b111;
			JPH.Assert(bytePos + 1 < mActiveEdgesSize);
			uint8* activeEdges = mActiveEdges + bytePos;
			uint16 edgeFlags = (uint16)((uint16)activeEdges[0] + (uint16)((uint16)activeEdges[1] << 8));
			return (uint8)((uint8)(edgeFlags >> (int)bitPos) & 0b111);
		}
		else
		{
			// We don't store this triangle directly, we need to look at our three neighbours to construct the edge flags
			uint8 edge0 = (uint8)((GetEdgeFlags(x, y, 0) & 0b100) != 0 ? 0b001 : 0); // Diagonal edge
			uint8 edge1 = (uint8)(x == mSampleCount - 2 || (GetEdgeFlags(x + 1, y, 0) & 0b001) != 0 ? 0b010 : 0); // Vertical edge
			uint8 edge2 = (uint8)(y == 0 || (GetEdgeFlags(x, y - 1, 0) & 0b010) != 0 ? 0b100 : 0); // Horizontal edge
			return (uint8)(edge0 | edge1 | edge2);
		}
	}

	// Helper functions called by CollisionDispatch
	// Visitor used by sCollideConvexVsHeightField
	private ref struct sCollideConvexVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members of CollideConvexVsTriangles
		/// <summary>
		/// Constructor
		/// @param inShape1 The convex shape to collide against triangles
		/// @param inScale1 Local space scale for the convex object (scales relative to its center of mass)
		/// @param inScale2 Local space scale for the triangles
		/// @param inCenterOfMassTransform1 Transform that takes the center of mass of 1 into world space
		/// @param inCenterOfMassTransform2 Transform that takes the center of mass of 2 into world space
		/// @param inSubShapeID1 Sub shape ID of the convex object
		/// @param inCollideShapeSettings Settings for the collide shape query
		/// @param ioCollector The collector that will receive the results
		/// </summary>
		// Perf: struct parameters by value, not `in`, so the visitor local is constructed in place instead of in a temporary that is copied
		// Port: Init instead of a constructor (the caller sets mCollideShapeSettings first): a constructor call leaves a copy of the visitor in the caller
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(ConvexShape shape1, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, SubShapeID subShapeID1, CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
		{
			mBufferExCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: storage from this thread's pool, released in Dispose
			mBufferIncCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool();
			mCollector = collector;
			mShape1 = shape1;
			mScale1 = scale1;
			mScale2 = scale2;
			mTransform1 = centerOfMassTransform1;
			mSubShapeID1 = subShapeID1;

			// Get transforms
			Mat44 inverseTransform2 = centerOfMassTransform2.InversedRotationTranslation();
			Mat44 transform1To2 = inverseTransform2 * centerOfMassTransform1;
			mTransform2To1 = transform1To2.InversedRotationTranslation();

			// Calculate bounds
			mBoundsOf1 = shape1.GetLocalBounds().Scaled(scale1);
			mBoundsOf1.ExpandBy(Vec3.sReplicate(collideShapeSettings.mMaxSeparationDistance));
			mBoundsOf1InSpaceOf2 = mBoundsOf1.Transformed(transform1To2);	// Convert bounding box of 1 into space of 2

			// Determine if shape 2 is inside out or not
			mScaleSign2 = ScaleHelpers.IsInsideOut(scale2) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Collide convex object with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Port: only the early outs (transform, back face, bounds) are inlined into the caller's triangle loop, the narrow phase is CollideTriangle
		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle and transform it to the space of 1
			Vec3 v0 = mTransform2To1 * (mScale2 * inV0);
			Vec3 v1 = mTransform2To1 * (mScale2 * inV1);
			Vec3 v2 = mTransform2To1 * (mScale2 * inV2);

			// Calculate triangle normal
			Vec3 triangleNormal = mScaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool backFacing = triangleNormal.Dot(v0) > 0.0f;
			if (mCollideShapeSettings.mBackFaceMode == EBackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Get bounding box for triangle
			AABox triangleBbox = AABox.sFromTwoPoints(v0, v1);
			triangleBbox.Encapsulate(v2);

			// Get intersection between triangle and shape box, if there is none, we're done
			if (!triangleBbox.Overlaps(mBoundsOf1))
				return;

			CollideTriangle(v0, v1, v2, triangleNormal, backFacing, activeEdges, subShapeID2);
		}

		/// <summary>Port: the part of Collide after the early outs, split out so that the early outs are inlined into the triangle loop and this part is called only for triangles that pass them</summary>
		[MethodImpl(MethodImplOptions.NoInlining)]
		[System.Runtime.CompilerServices.SkipLocalsInit]
		private void CollideTriangle(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, Vec3Arg triangleNormal, bool backFacing, uint8 activeEdges, in SubShapeID subShapeID2)
		{
			// Create triangle support function
			TriangleConvexSupport triangle = new(v0, v1, v2);

			// Perform collision detection
			// Note: As we don't remember the penetration axis from the last iteration, and it is likely that the shape (A) we're colliding the triangle (B) against is in front of the triangle,
			// and the penetration axis is the shortest distance along to push B out of collision, we use the inverse of the triangle normal as an initial penetration axis. This has been seen
			// to improve performance by approx. 5% over using a fixed axis like (1, 0, 0).
			bool triangleDegenerate = triangleNormal.IsNearZero();
			Vec3 penetrationAxis = triangleDegenerate ? Vec3.sAxisY() : -triangleNormal;
			Vec3 point1, point2;
			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth penDepth); penDepth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			EPAPenetrationDepth.EStatus status;

			// Get the support function
			mShape1ExCvxRadius ??= mShape1.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref mBufferExCvxRadius, mScale1);

			// Perform GJK step
			float maxSeparationDistance = mCollideShapeSettings.mMaxSeparationDistance;
			status = penDepth.GetPenetrationDepthStepGJK(mShape1ExCvxRadius, mShape1ExCvxRadius.GetConvexRadius() + maxSeparationDistance, ref triangle, 0.0f, mCollideShapeSettings.mCollisionTolerance, ref penetrationAxis, out point1, out point2);

			// Check result of collision detection
			if (status == EPAPenetrationDepth.EStatus.NotColliding)
				return;
			else if (status == EPAPenetrationDepth.EStatus.Indeterminate)
			{
				// Need to run expensive EPA algorithm

				// We know we're overlapping at this point, so we can set the max separation distance to 0.
				// Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're separated.
				// In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively inflate the shape,
				// but we still inflate it enough to avoid the case where EPA misses the collision.
				maxSeparationDistance = (1.0f < maxSeparationDistance ? 1.0f : maxSeparationDistance);

				// Get the support function
				mShape1IncCvxRadius ??= mShape1.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref mBufferIncCvxRadius, mScale1);

				// Add convex radius
				AddConvexRadius<ConvexShape.Support> shape1AddMaxSeparationDistance = new(mShape1IncCvxRadius, maxSeparationDistance);

				// Perform EPA step
				if (!penDepth.GetPenetrationDepthStepEPA(ref shape1AddMaxSeparationDistance, ref triangle, mCollideShapeSettings.mPenetrationTolerance, out penetrationAxis, out point1, out point2))
					return;
			}

			// Check if the penetration is bigger than the early out fraction
			float penetrationDepth = (point2 - point1).Length() - maxSeparationDistance;
			if (-penetrationDepth >= mCollector.GetEarlyOutFraction())
				return;

			// Correct point1 for the added separation distance
			float penetrationAxisLen = penetrationAxis.Length();
			if (penetrationAxisLen > 0.0f)
				point1 -= penetrationAxis * (maxSeparationDistance / penetrationAxisLen);

			// Check if we have enabled active edge detection
			if (mCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& activeEdges != 0b111
				&& !triangleDegenerate) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = mTransform1.Multiply3x3Transposed(mCollideShapeSettings.mActiveEdgeMovementDirection);

				// Update the penetration axis to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				penetrationAxis = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, point2, penetrationAxis, activeEdgeMovementDirection);
			}

			// Convert to world space
			point1 = mTransform1 * point1;
			point2 = mTransform1 * point2;
			Vec3 penetrationAxisWorld = mTransform1.Multiply3x3(penetrationAxis);

			// Create collision result
			CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, mSubShapeID1, subShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Gather faces
			if (mCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				mShape1.GetSupportingFace(new SubShapeID(), -penetrationAxis, mScale1, mTransform1, ref result.mShape1Face);

				// Get face of the triangle
				result.mShape2Face.resize(3);
				result.mShape2Face[0] = mTransform1 * v0;
				result.mShape2Face[1] = mTransform1 * v1;
				result.mShape2Face[2] = mTransform1 * v2;

				// When inside out, we need to swap the triangle winding
				if (mScaleSign2 < 0.0f)
					(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
			}

			// Notify the collector
			mCollector.AddHit(result);
		}

		public ref readonly CollideShapeSettings mCollideShapeSettings;

		private CollideShapeCollector mCollector;

		/// <summary>
		/// The shape that we're colliding with
		/// </summary>
		private ConvexShape mShape1;

		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding with
		/// </summary>
		private Vec3 mScale1;

		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding against
		/// </summary>
		private Vec3 mScale2;

		/// <summary>
		/// Transform of the shape we're colliding with
		/// </summary>
		private Mat44 mTransform1;

		/// <summary>
		/// Transform that takes a point in space of the colliding shape to the shape we're colliding with
		/// </summary>
		private Mat44 mTransform2To1;

		/// <summary>
		/// Bounds of the colliding shape in local space
		/// </summary>
		private AABox mBoundsOf1;

		/// <summary>
		/// Bounds of the colliding shape in space of shape we're colliding with
		/// </summary>
		private AABox mBoundsOf1InSpaceOf2;

		/// <summary>
		/// Sub shape ID of colliding shape
		/// </summary>
		private SubShapeID mSubShapeID1;

		/// <summary>
		/// Sign of the scale of object 2, -1 if object is inside out, 1 if not
		/// </summary>
		private float mScaleSign2;

		/// <summary>
		/// Buffer that holds the support function data excluding convex radius
		/// </summary>
		private ConvexShape.SupportBuffer mBufferExCvxRadius;

		/// <summary>
		/// Buffer that holds the support function data including convex radius
		/// </summary>
		private ConvexShape.SupportBuffer mBufferIncCvxRadius;

		/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
		public void Dispose()
		{
			mBufferIncCvxRadius.Release();
			mBufferExCvxRadius.Release();
		}

		/// <summary>
		/// Actual support function object excluding convex radius
		/// </summary>
		private ConvexShape.Support? mShape1ExCvxRadius;

		/// <summary>
		/// Actual support function object including convex radius
		/// </summary>
		private ConvexShape.Support? mShape1IncCvxRadius;

		// Members of sCollideConvexVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => true;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.sAnd(collides, Vec4.sLessOrEqual(boundsMinY, boundsMaxY));

			return CountAndSortTrues(collides, ref properties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
		{
			// Create ID for triangle
			SubShapeID triangleSubShapeId = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			uint8 activeEdges = mShape2.GetEdgeFlags(x, y, triangle);

			Collide(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape mShape2;
		public SubShapeIDCreator mSubShapeIDCreator2;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void sCollideConvexVsHeightField(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.HeightField);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		HeightFieldShape shape2 = JPH.sStaticCast<HeightFieldShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		scoped sCollideConvexVsHeightField_Visitor visitor = default;
		visitor.mCollideShapeSettings = ref collideShapeSettings;
		visitor.Init(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), collideShapeSettings, collector);
		try
		{
			visitor.mShape2 = shape2;
			visitor.mSubShapeIDCreator2 = subShapeIDCreator2;

			// Port: the walk's vertex and flag buffers are allocated here, uninitialised, because a method with localloc is never inlined
			int arraySize = shape2.GetWalkArraySize();
			Span<Vec3> vertices = stackalloc Vec3[arraySize];
			Span<bool> noCollision = stackalloc bool[arraySize];
			DecodingContext ctx;
			Unsafe.SkipInit(out ctx); // Port: the source leaves the property stack uninitialised, Init sets the other members
			ctx.Init(shape2);
			ctx.WalkHeightField(ref visitor, vertices, noCollision);
		}
		finally
		{
			visitor.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	// Visitor used by sCollideSphereVsHeightField
	private ref struct sCollideSphereVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members from CollideSphereVsTriangles.cpp
		private static readonly uint8[] sClosestFeatureToActiveEdgesMask = {
			0b000,		// 0b000: Invalid, guarded by an assert
			0b101,		// 0b001: Vertex 1 -> edge 1 or 3
			0b011,		// 0b010: Vertex 2 -> edge 1 or 2
			0b001,		// 0b011: Vertex 1 & 2 -> edge 1
			0b110,		// 0b100: Vertex 3 -> edge 2 or 3
			0b100,		// 0b101: Vertex 1 & 3 -> edge 3
			0b010,		// 0b110: Vertex 2 & 3 -> edge 2
			// 0b111: Vertex 1, 2 & 3 -> interior, guarded by an if
		};

		// Members of CollideSphereVsTriangles
		// Perf: struct parameters by value, not `in`, so the visitor local is constructed in place instead of in a temporary that is copied
		public sCollideSphereVsHeightField_Visitor(SphereShape shape1, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, SubShapeID subShapeID1, CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
		{
			mCollideShapeSettings = ref collideShapeSettings;
			mCollector = collector;
			mShape1 = shape1;
			mScale2 = scale2;
			mTransform2 = centerOfMassTransform2;
			mSubShapeID1 = subShapeID1;

			// Calculate the center of the sphere in the space of 2
			mSphereCenterIn2 = centerOfMassTransform2.Multiply3x3Transposed(centerOfMassTransform1.GetTranslation() - centerOfMassTransform2.GetTranslation());

			// Determine if shape 2 is inside out or not
			mScaleSign2 = ScaleHelpers.IsInsideOut(scale2) ? -1.0f : 1.0f;

			// Check that the sphere is uniformly scaled
			JPH.Assert(ScaleHelpers.IsUniformScale(scale1.Abs()));
			mRadius = MathF.Abs(scale1.GetX()) * shape1.GetRadius();
			mRadiusPlusMaxSeparationSq = Square(mRadius + collideShapeSettings.mMaxSeparationDistance);
		}

		/// <summary>
		/// Collide sphere with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public readonly void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle and make it relative to the center of the sphere
			Vec3 v0 = mScale2 * inV0 - mSphereCenterIn2;
			Vec3 v1 = mScale2 * inV1 - mSphereCenterIn2;
			Vec3 v2 = mScale2 * inV2 - mSphereCenterIn2;

			// Calculate triangle normal
			Vec3 triangleNormal = mScaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool backFacing = triangleNormal.Dot(v0) > 0.0f;
			if (mCollideShapeSettings.mBackFaceMode == EBackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Check if we collide with the sphere
			uint32 closestFeature;
			Vec3 point2 = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closestFeature);
			float point2LenSq = point2.LengthSq();
			if (point2LenSq > mRadiusPlusMaxSeparationSq)
				return;

			// Calculate penetration depth
			float penetrationDepth = mRadius - Sqrt(point2LenSq);
			if (-penetrationDepth >= mCollector.GetEarlyOutFraction())
				return;

			// Calculate penetration axis, direction along which to push 2 to move it out of collision (this is always away from the sphere center)
			Vec3 penetrationAxis = point2.NormalizedOr(Vec3.sAxisY());

			// Calculate the point on the sphere
			Vec3 point1 = mRadius * penetrationAxis;

			// Check if we have enabled active edge detection
			JPH.Assert(closestFeature != 0);
			if (mCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& closestFeature != 0b111 // For an interior hit we should already have the right normal
				&& (activeEdges & sClosestFeatureToActiveEdgesMask[closestFeature]) == 0 // If we didn't hit an active edge we should take the triangle normal
				&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = mTransform2.Multiply3x3Transposed(mCollideShapeSettings.mActiveEdgeMovementDirection);

				// See ActiveEdges::FixNormal. If penetration_axis affects the movement less than the triangle normal we keep penetration_axis.
				Vec3 newPenetrationAxis = backFacing ? triangleNormal : -triangleNormal;
				if (activeEdgeMovementDirection.Dot(penetrationAxis) * newPenetrationAxis.Length() >= activeEdgeMovementDirection.Dot(newPenetrationAxis))
					penetrationAxis = newPenetrationAxis;
			}

			// Convert to world space
			point1 = mTransform2 * (mSphereCenterIn2 + point1);
			point2 = mTransform2 * (mSphereCenterIn2 + point2);
			Vec3 penetrationAxisWorld = mTransform2.Multiply3x3(penetrationAxis);

			// Create collision result
			CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, mSubShapeID1, subShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Gather faces
			if (mCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// The sphere doesn't have a supporting face

				// Get face of triangle 2
				result.mShape2Face.resize(3);
				result.mShape2Face[0] = mTransform2 * (mSphereCenterIn2 + v0);
				result.mShape2Face[1] = mTransform2 * (mSphereCenterIn2 + v1);
				result.mShape2Face[2] = mTransform2 * (mSphereCenterIn2 + v2);

				// When inside out, we need to swap the triangle winding
				if (mScaleSign2 < 0.0f)
					(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
			}

			// Notify the collector
			mCollector.AddHit(result);
		}

		/// <summary>
		/// Settings for this collision operation
		/// </summary>
		private ref readonly CollideShapeSettings mCollideShapeSettings;
		/// <summary>
		/// The collector that will receive the results
		/// </summary>
		private readonly CollideShapeCollector mCollector;
		/// <summary>
		/// The shape that we're colliding with
		/// </summary>
		private readonly SphereShape mShape1;
		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding against
		/// </summary>
		private Vec3 mScale2;
		/// <summary>
		/// Transform of the shape we're colliding against
		/// </summary>
		private Mat44 mTransform2;
		/// <summary>
		/// The center of the sphere in the space of 2
		/// </summary>
		private Vec3 mSphereCenterIn2;
		/// <summary>
		/// Sub shape ID of colliding shape
		/// </summary>
		private SubShapeID mSubShapeID1;
		/// <summary>
		/// Sign of the scale of object 2, -1 if object is inside out, 1 if not
		/// </summary>
		private readonly float mScaleSign2;
		/// <summary>
		/// Radius of the sphere
		/// </summary>
		private readonly float mRadius;
		/// <summary>
		/// (Radius + Max SeparationDistance)^2
		/// </summary>
		private readonly float mRadiusPlusMaxSeparationSq;

		// Members of sCollideSphereVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => true;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsSphere(mSphereCenterIn2, mRadiusPlusMaxSeparationSq, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.sAnd(collides, Vec4.sLessOrEqual(boundsMinY, boundsMaxY));

			return CountAndSortTrues(collides, ref properties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
		{
			// Create ID for triangle
			SubShapeID triangleSubShapeId = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			uint8 activeEdges = mShape2.GetEdgeFlags(x, y, triangle);

			Collide(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape mShape2;
		public SubShapeIDCreator mSubShapeIDCreator2;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void sCollideSphereVsHeightField(Shape inShape1, Shape inShape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		JPH.Assert(inShape2.GetType() == EShapeType.HeightField);
		SphereShape shape1 = JPH.sStaticCast<SphereShape>(inShape1);
		HeightFieldShape shape2 = JPH.sStaticCast<HeightFieldShape>(inShape2);

		sCollideSphereVsHeightField_Visitor visitor = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.GetID(), collideShapeSettings, collector);
		visitor.mShape2 = shape2;
		visitor.mSubShapeIDCreator2 = subShapeIDCreator2;
		shape2.WalkHeightField(ref visitor);
	}

	// Visitor used by sCastConvexVsHeightField
	private ref struct sCastConvexVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members of CastConvexVsTriangles
		/// <summary>
		/// Constructor
		/// @param inShapeCast The shape to cast against the triangles and its start and direction
		/// @param inShapeCastSettings Settings for performing the cast
		/// @param inScale Local space scale for the shape to cast against (scales relative to its center of mass).
		/// @param inCenterOfMassTransform2 Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.
		/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for the casting shape
		/// @param ioCollector The collector that receives the results.
		/// </summary>
		public sCastConvexVsHeightField_Visitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Vec3Arg scale, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, CastShapeCollector collector)
		{
			mShapeCast = ref shapeCast;
			mShapeCastSettings = ref shapeCastSettings;
			mCenterOfMassTransform2 = centerOfMassTransform2;
			mScale = scale;
			mSubShapeIDCreator1 = subShapeIDCreator1;
			mCollector = collector;

			JPH.Assert(shapeCast.mShape.GetType() == EShapeType.Convex);

			// Determine if shape is inside out or not
			mScaleSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast convex object with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle
			Vec3 v0 = mScale * inV0;
			Vec3 v1 = mScale * inV1;
			Vec3 v2 = mScale * inV2;

			// Calculate triangle normal
			Vec3 triangleNormal = mScaleSign * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool backFacing = triangleNormal.Dot(mShapeCast.mDirection) > 0.0f;
			if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Create triangle support function
			TriangleConvexSupport triangle = new(v0, v1, v2);

			// Check if we already created the cast shape support function
			if (mSupport == null)
			{
				// Determine if we want to use the actual shape or a shrunken shape with convex radius
				ConvexShape.ESupportMode supportMode = mShapeCastSettings.mUseShrunkenShapeAndConvexRadius ? ConvexShape.ESupportMode.ExcludeConvexRadius : ConvexShape.ESupportMode.Default;

				// Create support function
				mSupport = (JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportFunction(supportMode, ref mSupportBuffer, mShapeCast.mScale);
			}

			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			float fraction = mCollector.GetEarlyOutFraction();
			Vec3 contactPointA = new(), contactPointB = new(), contactNormal = new();
			// Port: the support is passed by value so this resolves to EPAPenetrationDepth's overload specialised for a convex shape against a triangle, as CastConvexVsTriangles.Cast does (the source's visitor derives from CastConvexVsTriangles)
			if (epa.CastShape(mShapeCast.mCenterOfMassStart, mShapeCast.mDirection, mShapeCastSettings.mCollisionTolerance, mShapeCastSettings.mPenetrationTolerance, mSupport, ref triangle, mSupport.GetConvexRadius() + mShapeCastSettings.mExtraConvexRadius, 0.0f, mShapeCastSettings.mReturnDeepestPoint, ref fraction, ref contactPointA, ref contactPointB, ref contactNormal))
			{
				// Check if we have enabled active edge detection
				if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
					&& activeEdges != 0b111
					&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
				{
					// Convert the active edge velocity hint to local space
					Vec3 activeEdgeMovementDirection = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

					// Update the contact normal to account for active edges
					// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
					contactNormal = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, contactPointB, contactNormal, activeEdgeMovementDirection);
				}

				// Convert to world space
				contactPointA = mCenterOfMassTransform2 * contactPointA;
				contactPointB = mCenterOfMassTransform2 * contactPointB;
				Vec3 contactNormalWorld = mCenterOfMassTransform2.Multiply3x3(contactNormal);

				// Its a hit, store the sub shape id's
				ShapeCastResult result = new(fraction, contactPointA, contactPointB, contactNormalWorld, backFacing, mSubShapeIDCreator1.GetID(), subShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

				// Early out if this hit is deeper than the collector's early out value
				if (fraction == 0.0f && -result.mPenetrationDepth >= mCollector.GetEarlyOutFraction())
					return;

				// Gather faces
				if (mShapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
				{
					// Get supporting face of shape 1
					Mat44 transform1To2 = mShapeCast.mCenterOfMassStart;
					transform1To2.SetTranslation(transform1To2.GetTranslation() + fraction * mShapeCast.mDirection);
					(JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportingFace(new SubShapeID(), transform1To2.Multiply3x3Transposed(-contactNormal), mShapeCast.mScale, mCenterOfMassTransform2 * transform1To2, ref result.mShape1Face);

					// Get face of the triangle
					result.mShape2Face.resize(3);
					result.mShape2Face[0] = mCenterOfMassTransform2 * v0;
					result.mShape2Face[1] = mCenterOfMassTransform2 * v1;
					result.mShape2Face[2] = mCenterOfMassTransform2 * v2;

					// When inside out, we need to swap the triangle winding
					if (mScaleSign < 0.0f)
						(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
				}

				mCollector.AddHit(result);
			}
		}

		private readonly ref readonly ShapeCast mShapeCast;

		private ref readonly ShapeCastSettings mShapeCastSettings;

		private Mat44 mCenterOfMassTransform2;

		private Vec3 mScale;

		private SubShapeIDCreator mSubShapeIDCreator1;

		private readonly CastShapeCollector mCollector;

		/// <summary>
		/// Buffer that holds the support function of the cast shape
		/// </summary>
		private ConvexShape.SupportBuffer mSupportBuffer = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: storage from this thread's pool, released in Dispose

		/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
		public void Dispose() => mSupportBuffer.Release();

		/// <summary>
		/// Support function of the cast shape
		/// </summary>
		private ConvexShape.Support mSupport = null;

		/// <summary>
		/// Sign of the scale, -1 if object is inside out, 1 if not
		/// </summary>
		private readonly float mScaleSign;

		// Members of sCastConvexVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => mDistanceStack[stackTop] < mCollector.GetPositiveEarlyOutFraction();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(mBoxExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mBoxCenter, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distance = Vec4.sSelect(Vec4.sReplicate(FLT_MAX), distance, Vec4.sLessOrEqual(boundsMinY, boundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ref properties, ((Span<float>)mDistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
		{
			// Create sub shape id for this part
			SubShapeID triangleSubShapeId = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			uint8 activeEdges = mShape2.GetEdgeFlags(x, y, triangle);

			Cast(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape mShape2;
		public RayInvDirection mInvDirection;
		public Vec3 mBoxCenter;
		public Vec3 mBoxExtent;
		public SubShapeIDCreator mSubShapeIDCreator2;
		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void sCastConvexVsHeightField(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.HeightField);
		HeightFieldShape shape = JPH.sStaticCast<HeightFieldShape>(inShape);

		sCastConvexVsHeightField_Visitor visitor = new(shapeCast, shapeCastSettings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		try
		{
			visitor.mShape2 = shape;
			visitor.mInvDirection.Set(shapeCast.mDirection);
			visitor.mBoxCenter = shapeCast.mShapeWorldBounds.GetCenter();
			visitor.mBoxExtent = shapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(shapeCastSettings.mExtraConvexRadius);
			visitor.mSubShapeIDCreator2 = subShapeIDCreator2;
			shape.WalkHeightField(ref visitor);
		}
		finally
		{
			visitor.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	// Visitor used by sCastSphereVsHeightField
	private ref struct sCastSphereVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members of CastSphereVsTriangles
		/// <summary>
		/// Constructor
		/// @param inShapeCast The sphere to cast against the triangles and its start and direction
		/// @param inShapeCastSettings Settings for performing the cast
		/// @param inScale Local space scale for the shape to cast against (scales relative to its center of mass).
		/// @param inCenterOfMassTransform2 Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.
		/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for the casting shape
		/// @param ioCollector The collector that receives the results.
		/// </summary>
		public sCastSphereVsHeightField_Visitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Vec3Arg scale, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, CastShapeCollector collector)
		{
			mStart = shapeCast.mCenterOfMassStart.GetTranslation();
			mDirection = shapeCast.mDirection;
			mShapeCastSettings = ref shapeCastSettings;
			mCenterOfMassTransform2 = centerOfMassTransform2;
			mScale = scale;
			mSubShapeIDCreator1 = subShapeIDCreator1;
			mCollector = collector;

			// Cast to sphere shape
			JPH.Assert(shapeCast.mShape.GetSubType() == EShapeSubType.Sphere);
			SphereShape sphere = JPH.sStaticCast<SphereShape>(shapeCast.mShape);

			// Scale the radius
			mRadius = sphere.GetRadius() * MathF.Abs(shapeCast.mScale.GetX()) + shapeCastSettings.mExtraConvexRadius;

			// Determine if shape is inside out or not
			mScaleSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast sphere with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle and make it relative to the start of the cast
			Vec3 v0 = mScale * inV0 - mStart;
			Vec3 v1 = mScale * inV1 - mStart;
			Vec3 v2 = mScale * inV2 - mStart;

			// Calculate triangle normal
			Vec3 triangleNormal = mScaleSign * (v1 - v0).Cross(v2 - v0);
			float triangleNormalLen = triangleNormal.Length();
			bool triangleDegenerate = triangleNormalLen < 1.0e-6f;
			if (!triangleDegenerate)
				triangleNormal /= triangleNormalLen;

			// Backface check
			float normalDotDirection = triangleNormal.Dot(mDirection);
			bool backFacing = normalDotDirection > 0.0f;
			if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Test if distance between the sphere and plane of triangle is smaller or equal than the radius.
			// For a degenerate triangle, we cannot test a hit against the triangle plane, so we check only if there is an initial collision
			if (MathF.Abs(v0.Dot(triangleNormal)) <= mRadius || triangleDegenerate)
			{
				// Check if the sphere intersects at the start of the cast
				uint32 closestFeature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closestFeature);
				float qLenSq = q.LengthSq();
				if (qLenSq <= Square(mRadius))
				{
					// Early out if this hit is deeper than the collector's early out value
					float qLen = Sqrt(qLenSq);
					float penetrationDepth = mRadius - qLen;
					if (-penetrationDepth >= mCollector.GetEarlyOutFraction())
						return;

					// Generate contact point
					Vec3 contactNormal = qLen > 0.0f ? q / qLen : Vec3.sAxisY();
					Vec3 contactPointA = q + contactNormal * penetrationDepth;
					Vec3 contactPointB = q;
					AddHitWithActiveEdgeDetection(v0, v1, v2, backFacing, triangleNormal, activeEdges, subShapeID2, 0.0f, contactPointA, contactPointB, contactNormal);
					return;
				}
			}
			else
			{
				// Check if cast is not parallel to the plane of the triangle
				float absNormalDotDirection = MathF.Abs(normalDotDirection);
				if (absNormalDotDirection > 1.0e-6f)
				{
					// Calculate the point on the sphere that will hit the triangle's plane first and calculate a fraction where it will do so
					Vec3 d = Sign(normalDotDirection) * mRadius * triangleNormal;
					float planeIntersection = (v0 - d).Dot(triangleNormal) / normalDotDirection;

					// Check if sphere will hit in the interval that we're interested in
					if (planeIntersection * absNormalDotDirection < -mRadius	// Sphere hits the plane before the sweep, cannot intersect
						|| planeIntersection >= mCollector.GetEarlyOutFraction())	// Sphere hits the plane after the sweep / early out fraction, cannot intersect
						return;

					// We can only report an interior hit if we're hitting the plane during our sweep and not before
					if (planeIntersection >= 0.0f)
					{
						// Calculate the point of contact on the plane
						Vec3 p = d + planeIntersection * mDirection;

						// Check if this is an interior point
						float u, v, w;
						if (ClosestPoint.GetBaryCentricCoordinates(v0 - p, v1 - p, v2 - p, out u, out v, out w)
							&& u >= 0.0f && v >= 0.0f && w >= 0.0f)
						{
							// Interior point, we found the collision point. We don't need to check active edges.
							AddHit(backFacing, subShapeID2, planeIntersection, p, p, backFacing ? triangleNormal : -triangleNormal);
							return;
						}
					}
				}
			}

			// Test 3 edges
			float fraction = RayCylinder(mDirection, v0, v1, mRadius);
			fraction = RayCylinder(mDirection, v1, v2, mRadius) < fraction ? RayCylinder(mDirection, v1, v2, mRadius) : fraction;
			fraction = RayCylinder(mDirection, v2, v0, mRadius) < fraction ? RayCylinder(mDirection, v2, v0, mRadius) : fraction;

			// Test 3 vertices
			fraction = RaySphere(Vec3.sZero(), mDirection, v0, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v0, mRadius) : fraction;
			fraction = RaySphere(Vec3.sZero(), mDirection, v1, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v1, mRadius) : fraction;
			fraction = RaySphere(Vec3.sZero(), mDirection, v2, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v2, mRadius) : fraction;

			// Check if we have a collision
			JPH.Assert(fraction >= 0.0f);
			if (fraction < mCollector.GetEarlyOutFraction())
			{
				// Calculate the center of the sphere at the point of contact
				Vec3 p = fraction * mDirection;

				// Get contact point and normal
				uint32 closestFeature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0 - p, v1 - p, v2 - p, out closestFeature);
				// The distance between p and the triangle should be mRadius, but for very long casts,
				// floating point accuracy can become low enough so that p is on the plane and q is zero.
				// For a degenerate triangle we don't have a triangle normal, so we fall back to the cast direction
				Vec3 contactNormal = q.NormalizedOr(triangleDegenerate ? mDirection : (backFacing ? triangleNormal : -triangleNormal));
				Vec3 contactPointAb = p + q;
				AddHitWithActiveEdgeDetection(v0, v1, v2, backFacing, triangleNormal, activeEdges, subShapeID2, fraction, contactPointAb, contactPointAb, contactNormal);
			}
		}

		/// <summary>
		/// Starting location of the sphere
		/// </summary>
		private Vec3 mStart;

		/// <summary>
		/// Direction and length of movement of sphere
		/// </summary>
		private Vec3 mDirection;

		/// <summary>
		/// Scaled radius of sphere
		/// </summary>
		private readonly float mRadius;

		private ref readonly ShapeCastSettings mShapeCastSettings;

		private Mat44 mCenterOfMassTransform2;

		private Vec3 mScale;

		private SubShapeIDCreator mSubShapeIDCreator1;

		private readonly CastShapeCollector mCollector;

		private readonly void AddHit(bool backFacing, in SubShapeID subShapeID2, float fraction, Vec3Arg contactPointA, Vec3Arg contactPointB, Vec3Arg contactNormal)
		{
			// Convert to world space
			Vec3 contact_point_a = mCenterOfMassTransform2 * (mStart + contactPointA);
			Vec3 contact_point_b = mCenterOfMassTransform2 * (mStart + contactPointB);
			Vec3 contactNormalWorld = mCenterOfMassTransform2.Multiply3x3(contactNormal);

			// Its a hit, store the sub shape id's
			ShapeCastResult result = new(fraction, contact_point_a, contact_point_b, contactNormalWorld, backFacing, mSubShapeIDCreator1.GetID(), subShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Note: We don't gather faces here because that's only useful if both shapes have a face. Since the sphere always has only 1 contact point, the manifold is always a point.

			mCollector.AddHit(result);
		}

		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		private void AddHitWithActiveEdgeDetection(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, bool backFacing, Vec3Arg triangleNormal, uint8 activeEdges, in SubShapeID subShapeID2, float fraction, Vec3Arg contactPointA, Vec3Arg contactPointB, Vec3Arg contactNormal)
		{
			// Check if we have enabled active edge detection
			Vec3 contact_normal = contactNormal;
			if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& activeEdges != 0b111
				&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

				// Update the contact normal to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				contact_normal = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, contactPointB, contactNormal, activeEdgeMovementDirection);
			}

			AddHit(backFacing, subShapeID2, fraction, contactPointA, contactPointB, contact_normal);
		}

		// This is a simplified version of the ray cylinder test from: Real Time Collision Detection - Christer Ericson
		// Chapter 5.3.7, page 194-197. Some conditions have been removed as we're not interested in hitting the caps of the cylinder.
		// Note that the ray origin is assumed to be the origin here.
		private readonly float RayCylinder(Vec3Arg rayDirection, Vec3Arg cylinderA, Vec3Arg cylinderB, float radius)
		{
			// Calculate cylinder axis
			Vec3 axis = cylinderB - cylinderA;

			// Make ray start relative to cylinder side A (moving cylinder A to the origin)
			Vec3 start = -cylinderA;

			// Test if segment is fully on the A side of the cylinder
			float startDotAxis = start.Dot(axis);
			float directionDotAxis = rayDirection.Dot(axis);
			float endDotAxis = startDotAxis + directionDotAxis;
			if (startDotAxis < 0.0f && endDotAxis < 0.0f)
				return FLT_MAX;

			// Test if segment is fully on the B side of the cylinder
			float axisLenSq = axis.LengthSq();
			if (startDotAxis > axisLenSq && endDotAxis > axisLenSq)
				return FLT_MAX;

			// Calculate a, b and c, the factors for quadratic equation
			// We're basically solving the ray: x = start + direction * t
			// The closest point to x on the segment A B is: w = (x . axis) * axis / (axis . axis)
			// The distance between x and w should be radius: (x - w) . (x - w) = radius^2
			// Solving this gives the following:
			float a = axisLenSq * rayDirection.LengthSq() - Square(directionDotAxis);
			if (MathF.Abs(a) < 1.0e-6f)
				return FLT_MAX; // Segment runs parallel to cylinder axis, stop processing, we will either hit at fraction = 0 or we'll hit a vertex
			float b = axisLenSq * start.Dot(rayDirection) - directionDotAxis * startDotAxis; // should be multiplied by 2, instead we'll divide a and c by 2 when we solve the quadratic equation
			float c = axisLenSq * (start.LengthSq() - Square(radius)) - Square(startDotAxis);
			float det = DifferenceOfProducts(b, b, a, c); // normally 4 * a * c but since both a and c need to be divided by 2 we lose the 4
			if (det < 0.0f)
				return FLT_MAX; // No solution to quadratic equation

			// Solve fraction t where the ray hits the cylinder
			float t = -(b + Sqrt(det)) / a; // normally divided by 2 * a but since a should be divided by 2 we lose the 2
			if (t < 0.0f || t > 1.0f)
				return FLT_MAX; // Intersection lies outside segment
			if (startDotAxis + t * directionDotAxis < 0.0f || startDotAxis + t * directionDotAxis > axisLenSq)
				return FLT_MAX; // Intersection outside the end point of the cylinder, stop processing, we will possibly hit a vertex
			return t;
		}

		/// <summary>
		/// Sign of the scale, -1 if object is inside out, 1 if not
		/// </summary>
		private readonly float mScaleSign;

		// Members of sCastSphereVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => mCollector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => mDistanceStack[stackTop] < mCollector.GetPositiveEarlyOutFraction();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg boundsMinX, Vec4Arg boundsMinY, Vec4Arg boundsMinZ, Vec4Arg boundsMaxX, Vec4Arg boundsMaxY, Vec4Arg boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the radius of the sphere
			AABox4EnlargeWithExtent(Vec3.sReplicate(mRadius), ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mStart, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distance = Vec4.sSelect(Vec4.sReplicate(FLT_MAX), distance, Vec4.sLessOrEqual(boundsMinY, boundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ref properties, ((Span<float>)mDistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3Arg v0, Vec3Arg v1, Vec3Arg v2)
		{
			// Create sub shape id for this part
			SubShapeID triangleSubShapeId = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			uint8 activeEdges = mShape2.GetEdgeFlags(x, y, triangle);

			Cast(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape mShape2;
		public RayInvDirection mInvDirection;
		public SubShapeIDCreator mSubShapeIDCreator2;
		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void sCastSphereVsHeightField(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.HeightField);
		HeightFieldShape shape = JPH.sStaticCast<HeightFieldShape>(inShape);

		sCastSphereVsHeightField_Visitor visitor = new(shapeCast, shapeCastSettings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		visitor.mShape2 = shape;
		visitor.mInvDirection.Set(shapeCast.mDirection);
		visitor.mSubShapeIDCreator2 = subShapeIDCreator2;
		shape.WalkHeightField(ref visitor);
	}

	/// <summary>
	/// Port: number of entries of the vertex and 'no collision' buffers that DecodingContext.WalkHeightField needs
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private int GetWalkArraySize() => (int)Square(mBlockSize + 1);

	/// <summary>
	/// Visit the entire height field using a visitor pattern
	/// Note: Used to be inlined but this triggers a bug in MSVC where it will not free the memory allocated by alloca which causes a stack overflow when WalkHeightField is called in a loop (clang does it correct)
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private void WalkHeightField<Visitor>(ref Visitor visitor) where Visitor : IHeightFieldVisitor, allows ref struct
	{
		DecodingContext ctx;
		Unsafe.SkipInit(out ctx);
		ctx.Init(this);
		int arraySize = GetWalkArraySize();
		Span<Vec3> vertices = stackalloc Vec3[arraySize];
		Span<bool> noCollision = stackalloc bool[arraySize];
		ctx.WalkHeightField(ref visitor, vertices, noCollision);
	}

	/// <summary>
	/// A block of 2x2 ranges used to form a hierarchical grid, ordered left top, right top, left bottom, right bottom
	/// </summary>
	private struct RangeBlock
	{
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mMin_Array { private uint16 mElement0; }
		public mMin_Array mMin;
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mMax_Array { private uint16 mElement0; }
		public mMax_Array mMax;
	}

	/// <summary>
	/// For block (inBlockX, inBlockY) get the range block and the entry in the range block
	/// </summary>
	private void GetRangeBlock(uint blockX, uint blockY, uint rangeBlockOffset, uint rangeBlockStride, out RangeBlock* block, out uint indexInBlock)
	{
		JPH.Assert(blockX < GetNumBlocks() && blockY < GetNumBlocks());

		// Convert to location of range block
		uint rbx = blockX >> 1;
		uint rby = blockY >> 1;
		indexInBlock = ((blockY & 1) << 1) + (blockX & 1);

		uint offset = rangeBlockOffset + rby * rangeBlockStride + rbx;
		JPH.Assert(offset < mRangeBlocksSize);
		block = mRangeBlocks + offset;
	}

	/// <summary>
	/// Offset of first RangedBlock in grid per level
	/// </summary>
	private static readonly uint[] sGridOffsets =
	[
		0,			// level:  0, max x/y:     0, offset: 0
		1,			// level:  1, max x/y:     1, offset: 1
		5,			// level:  2, max x/y:     3, offset: 1 + 4
		21,			// level:  3, max x/y:     7, offset: 1 + 4 + 16
		85,			// level:  4, max x/y:    15, offset: 1 + 4 + 16 + 64
		341,		// level:  5, max x/y:    31, offset: 1 + 4 + 16 + 64 + 256
		1365,		// level:  6, max x/y:    63, offset: 1 + 4 + 16 + 64 + 256 + 1024
		5461,		// level:  7, max x/y:   127, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096
		21845,		// level:  8, max x/y:   255, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096 + ...
		87381,		// level:  9, max x/y:   511, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096 + ...
		349525,		// level: 10, max x/y:  1023, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096 + ...
		1398101,	// level: 11, max x/y:  2047, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096 + ...
		5592405,	// level: 12, max x/y:  4095, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096 + ...
		22369621,	// level: 13, max x/y:  8191, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096 + ...
		89478485,	// level: 14, max x/y: 16383, offset: 1 + 4 + 16 + 64 + 256 + 1024 + 4096 + ...
	];

	/// <summary>
	/// The height field is a surface defined by: mOffset + mScale * (x, mHeightSamples[y * mSampleCount + x], y).
	/// where x and y are integers in the range x and y e [0, mSampleCount - 1].
	/// </summary>
	private Vec3 mOffset = Vec3.sZero();
	private Vec3 mScale = Vec3.sOne();

	// Height data
	/// <summary>
	/// See HeightFieldShapeSettings::mSampleCount
	/// </summary>
	private uint32 mSampleCount = 0;
	/// <summary>
	/// See HeightFieldShapeSettings::mBlockSize
	/// </summary>
	private uint32 mBlockSize = 2;
	/// <summary>
	/// Size of mHeightSamples in bytes
	/// </summary>
	private uint32 mHeightSamplesSize = 0;
	/// <summary>
	/// Size of mRangeBlocks in elements
	/// </summary>
	private uint32 mRangeBlocksSize = 0;
	/// <summary>
	/// Size of mActiveEdges in bytes
	/// </summary>
	private uint32 mActiveEdgesSize = 0;
	/// <summary>
	/// See HeightFieldShapeSettings::mBitsPerSample
	/// </summary>
	private uint8 mBitsPerSample = 8;
	/// <summary>
	/// All bits set for a sample: (1 << mBitsPerSample) - 1, used to indicate that there's no collision
	/// </summary>
	private uint16 mSampleMask = 0xff;
	/// <summary>
	/// Min and max value in mHeightSamples quantized to 16 bit, for calculating bounding box
	/// </summary>
	private uint16 mMinSample = HeightFieldShapeConstants.cNoCollisionValue16;
	private uint16 mMaxSample = HeightFieldShapeConstants.cNoCollisionValue16;
	/// <summary>
	/// Hierarchical grid of range data describing the height variations within 1 block. The grid for level &lt;level&gt; starts at offset sGridOffsets[&lt;level&gt;]
	/// </summary>
	private RangeBlock* mRangeBlocks = null;
	/// <summary>
	/// mBitsPerSample-bit height samples. Value [0, mMaxHeightValue] maps to highest detail grid in mRangeBlocks [mMin, mMax]. mNoCollisionValue is reserved to indicate no collision.
	/// </summary>
	private uint8* mHeightSamples = null;
	/// <summary>
	/// (mSampleCount - 1)^2 * 3-bit active edge flags.
	/// </summary>
	private uint8* mActiveEdges = null;

	// Materials
	/// <summary>
	/// The materials of square at (x, y) is: mMaterials[mMaterialIndices[x + y * (mSampleCount - 1)]]
	/// </summary>
	private PhysicsMaterialList mMaterials = new();
	/// <summary>
	/// Compressed to the minimum amount of bits per material index (mSampleCount - 1) * (mSampleCount - 1) * mNumBitsPerMaterialIndex bits of data
	/// </summary>
	private List<uint8> mMaterialIndices = new();
	/// <summary>
	/// Number of bits per material index
	/// </summary>
	private uint32 mNumBitsPerMaterialIndex = 0;

#if JPH_DEBUG_RENDERER
	// Temporary rendering data
	private List<DebugRenderer.Geometry> mGeometry = new List<DebugRenderer.Geometry>();
	/// <summary>
	/// This is used to regenerate the triangle batch if the drawing settings change
	/// </summary>
	private bool mCachedUseMaterialColors = false;
#endif // JPH_DEBUG_RENDERER
}

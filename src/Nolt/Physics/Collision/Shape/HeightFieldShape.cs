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
	public HeightFieldShapeSettings(ReadOnlySpan<float> inSamples, Vec3Arg inOffset, Vec3Arg inScale, uint32 inSampleCount, ReadOnlySpan<uint8> inMaterialIndices = default, PhysicsMaterialList inMaterialList = null)
	{
		mOffset = inOffset;
		mScale = inScale;
		mSampleCount = inSampleCount;

		inMaterialList ??= new PhysicsMaterialList();

		mHeightSamples.Assign(inSamples.Slice(0, (int)Square(inSampleCount)));

		if (!(inMaterialList.Count == 0) && !inMaterialIndices.IsEmpty)
		{
			mMaterialIndices.Assign(inMaterialIndices.Slice(0, (int)Square(inSampleCount - 1)));
			mMaterials = new PhysicsMaterialList(inMaterialList);
		}
		else
		{
			JPH.Assert(inMaterialList.Count == 0);
			JPH.Assert(inMaterialIndices.IsEmpty);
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
	public void DetermineMinAndMaxSample(out float outMinValue, out float outMaxValue, out float outQuantizationScale)
	{
		// Determine min and max value
		outMinValue = mMinHeightValue;
		outMaxValue = mMaxHeightValue;
		foreach (float h in mHeightSamples)
			if (h != cNoCollisionValue)
			{
				outMinValue = (h < outMinValue ? h : outMinValue);
				outMaxValue = (outMaxValue < h ? h : outMaxValue);
			}

		// Prevent dividing by zero by setting a minimal height difference
		float height_diff = ((outMaxValue - outMinValue) < 1.0e-6f ? 1.0e-6f : (outMaxValue - outMinValue));

		// Calculate the scale factor to quantize to 16 bits
		outQuantizationScale = (float)cMaxHeightValue16 / height_diff;
	}

	/// <summary>
	/// Given mBlockSize, mSampleCount and mHeightSamples, calculate the amount of bits needed to stay below absolute error inMaxError
	/// @param inMaxError Maximum allowed error in mHeightSamples after compression (note that this does not take mScale.Y into account)
	/// @return Needed bits per sample in the range [1, 16].
	/// </summary>
	public uint32 CalculateBitsPerSampleForError(float inMaxError)
	{
		// Start with 1 bit per sample
		uint32 bits_per_sample = 1;

		// Determine total range
		float min_value, max_value, scale;
		DetermineMinAndMaxSample(out min_value, out max_value, out scale);
		if (min_value < max_value)
		{
			// Loop over all blocks
			for (uint y = 0; y < mSampleCount; y += mBlockSize)
				for (uint x = 0; x < mSampleCount; x += mBlockSize)
				{
					// Determine min and max block value + take 1 sample border just like we do while building the hierarchical grids
					float block_min_value = FLT_MAX, block_max_value = -FLT_MAX;
					for (uint bx = x; bx < (mSampleCount < (x + mBlockSize + 1) ? mSampleCount : (x + mBlockSize + 1)); ++bx)
						for (uint by = y; by < (mSampleCount < (y + mBlockSize + 1) ? mSampleCount : (y + mBlockSize + 1)); ++by)
						{
							float h = mHeightSamples[(int)(by * mSampleCount + bx)];
							if (h != cNoCollisionValue)
							{
								block_min_value = (h < block_min_value ? h : block_min_value);
								block_max_value = (block_max_value < h ? h : block_max_value);
							}
						}

					if (block_min_value < block_max_value)
					{
						// Quantize then dequantize block min/max value
						block_min_value = min_value + MathF.Floor((block_min_value - min_value) * scale) / scale;
						block_max_value = min_value + MathF.Ceiling((block_max_value - min_value) * scale) / scale;
						float block_height = block_max_value - block_min_value;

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
										uint32 sample_mask = (uint32)((1 << (int)bits_per_sample) - 1);

										// Quantize
										float quantized_height = MathF.Floor((height - block_min_value) * (float)sample_mask / block_height);
										quantized_height = Clamp(quantized_height, 0.0f, (float)(sample_mask - 1));

										// Dequantize and check error
										float dequantized_height = block_min_value + (quantized_height + 0.5f) * block_height / (float)sample_mask;
										if (MathF.Abs(dequantized_height - height) <= inMaxError)
											break;

										// Not accurate enough, increase bits per sample
										bits_per_sample++;

										// Don't go above cMaxBitsPerSample bits per sample
										if (bits_per_sample == cMaxBitsPerSample)
											return cMaxBitsPerSample;
									}
								}
							}
					}
				}

		}

		return bits_per_sample;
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
	public List<float> mHeightSamples = new List<float>();

	/// <summary>
	/// An array of (mSampleCount - 1)^2 material indices.
	/// </summary>
	[Serialize(9)]
	public List<uint8> mMaterialIndices = new List<uint8>();

	/// <summary>
	/// The materials of square at (x, y) is: mMaterials[mMaterialIndices[x + y * (mSampleCount - 1)]]
	/// </summary>
	[Serialize(10)]
	public PhysicsMaterialList mMaterials = new PhysicsMaterialList();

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

	public HeightFieldShape(HeightFieldShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeType.HeightField, EShapeSubType.HeightField, inSettings, out outResult)
	{
		mOffset = inSettings.mOffset;
		mScale = inSettings.mScale;
		mSampleCount = inSettings.mBlockSize > 0 ? ((inSettings.mSampleCount + inSettings.mBlockSize - 1) / inSettings.mBlockSize) * inSettings.mBlockSize : 0; // Round sample count to nearest block size (block size is validated below)
		mBlockSize = inSettings.mBlockSize;
		mBitsPerSample = (uint8)inSettings.mBitsPerSample;

		CacheValues();

		// Reserve a bigger materials list if requested
		if (inSettings.mMaterialsCapacity > 0)
			mMaterials.EnsureCapacity((int)inSettings.mMaterialsCapacity);
		mMaterials = new PhysicsMaterialList(inSettings.mMaterials);

		// Check block size
		if (mBlockSize < 2 || mBlockSize > 8)
		{
			outResult.SetError("HeightFieldShape: Block size must be in the range [2, 8]!");
			return;
		}

		// Check bits per sample
		if (inSettings.mBitsPerSample < 1 || inSettings.mBitsPerSample > HeightFieldShapeConstants.cMaxBitsPerSample)
		{
			outResult.SetError("HeightFieldShape: Bits per sample must be in the range [1, 16]!");
			return;
		}

		// We stop at mBlockSize x mBlockSize height sample blocks
		uint num_blocks = GetNumBlocks();

		// We want at least 1 grid layer
		if (num_blocks < 2)
		{
			outResult.SetError("HeightFieldShape: Sample count too low!");
			return;
		}

		// Check that we don't overflow our 32 bit 'properties'
		if (num_blocks > (1 << (int)cNumBitsXY))
		{
			outResult.SetError("HeightFieldShape: Sample count too high!");
			return;
		}

		// Check if we're not exceeding the amount of sub shape id bits
		if (GetSubShapeIDBitsRecursive() > SubShapeID.MaxBits)
		{
			outResult.SetError("HeightFieldShape: Size exceeds the amount of available sub shape ID bits!");
			return;
		}

		if (!(mMaterials.Count == 0))
		{
			// Validate materials
			if (mMaterials.Count > 256)
			{
				outResult.SetError("Supporting max 256 materials per height field");
				return;
			}
			foreach (uint8 s in inSettings.mMaterialIndices)
				if (s >= mMaterials.Count)
				{
					outResult.SetError($"Material {s} is beyond material list (size: {(uint)mMaterials.Count})");
					return;
				}
		}
		else
		{
			// No materials assigned, validate that no materials have been specified
			if (!(inSettings.mMaterialIndices.Count == 0))
			{
				outResult.SetError("No materials present, mMaterialIndices should be empty");
				return;
			}
		}

		// Determine range
		float min_value, max_value, scale;
		inSettings.DetermineMinAndMaxSample(out min_value, out max_value, out scale);
		if (min_value > max_value)
		{
			// If there is no collision with this heightmap, leave everything empty
			mMaterials.Clear();
			outResult.Set(this);
			return;
		}

		// Allocate space for this shape
		AllocateBuffers();

		// Quantize to uint16
		List<uint16> quantized_samples = new List<uint16>();
		quantized_samples.EnsureCapacity((int)(mSampleCount * mSampleCount));
		for (uint y = 0; y < inSettings.mSampleCount; ++y)
		{
			for (uint x = 0; x < inSettings.mSampleCount; ++x)
			{
				float h = inSettings.mHeightSamples[(int)(x + y * inSettings.mSampleCount)];
				if (h == cNoCollisionValue)
				{
					quantized_samples.Add(cNoCollisionValue16);
				}
				else
				{
					// Floor the quantized height to get a lower bound for the quantized value
					int quantized_height = (int)MathF.Floor(scale * (h - min_value));

					// Ensure that the height says below the max height value so we can safely add 1 to get the upper bound for the quantized value
					quantized_height = Clamp(quantized_height, 0, (int)(cMaxHeightValue16 - 1));

					quantized_samples.Add((uint16)quantized_height);
				}
			}
			// Pad remaining columns with no collision
			for (uint x = inSettings.mSampleCount; x < mSampleCount; ++x)
				quantized_samples.Add(cNoCollisionValue16);
		}
		// Pad remaining rows with no collision
		for (uint y = inSettings.mSampleCount; y < mSampleCount; ++y)
			for (uint x = 0; x < mSampleCount; ++x)
				quantized_samples.Add(cNoCollisionValue16);

		// Update offset and scale to account for the compression to uint16
		if (min_value <= max_value) // Only when there was collision
		{
			// In GetPosition we always add 0.5 to the quantized sample in order to reduce the average error.
			// We want to be able to exactly quantize min_value (this is important in case the heightfield is entirely flat) so we subtract that value from min_value.
			min_value -= 0.5f / (scale * mSampleMask);

			mOffset.SetY(mOffset.GetY() + mScale.GetY() * min_value);
		}
		mScale.SetY(mScale.GetY() / scale);

		// Calculate amount of grids
		uint max_level = sGetMaxLevel(num_blocks);

		// Reserve size for temporary range data + reserve 1 extra for a 1x1 grid that we won't store but use for calculating the bounding box
		List<List<HeightFieldShape_Range>> ranges = new List<List<HeightFieldShape_Range>>();
		ranges.Resize((int)(max_level + 1));
		for (int i = 0; i < ranges.Count; ++i)
			ranges[i] = new List<HeightFieldShape_Range>();

		// Calculate highest detail grid by combining mBlockSize x mBlockSize height samples
		int cur_range_vector = ranges.Count - 1;
		uint num_blocks_pow2 = GetNextPowerOf2(num_blocks); // We calculate the range blocks as if the heightfield was a power of 2, when we save the range blocks we'll ignore the extra samples (this makes downsampling easier)
		ranges[cur_range_vector].Resize((int)(num_blocks_pow2 * num_blocks_pow2));
		Span<HeightFieldShape_Range> range_dst = CollectionsMarshal.AsSpan(ranges[cur_range_vector]);
		for (uint y = 0; y < num_blocks_pow2; ++y)
			for (uint x = 0; x < num_blocks_pow2; ++x)
			{
				range_dst[0].mMin = 0xffff;
				range_dst[0].mMax = 0;
				uint max_bx = x == num_blocks_pow2 - 1 ? mBlockSize : mBlockSize + 1; // for interior blocks take 1 more because the triangles connect to the next block so we must include their height too
				uint max_by = y == num_blocks_pow2 - 1 ? mBlockSize : mBlockSize + 1;
				for (uint by = 0; by < max_by; ++by)
					for (uint bx = 0; bx < max_bx; ++bx)
					{
						uint sx = x * mBlockSize + bx;
						uint sy = y * mBlockSize + by;
						if (sx < mSampleCount && sy < mSampleCount)
						{
							uint16 h = quantized_samples[(int)(sy * mSampleCount + sx)];
							if (h != cNoCollisionValue16)
							{
								range_dst[0].mMin = (h < range_dst[0].mMin ? h : range_dst[0].mMin);
								range_dst[0].mMax = (range_dst[0].mMax < (uint16)(h + 1) ? (uint16)(h + 1) : range_dst[0].mMax); // Add 1 to the max so we know the real value is between mMin and mMax
							}
						}
					}
				range_dst = range_dst.Slice(1);
			}

		// Calculate remaining grids
		for (uint n = num_blocks_pow2 >> 1; n >= 1; n >>= 1)
		{
			// Get source buffer
			ReadOnlySpan<HeightFieldShape_Range> range_src = CollectionsMarshal.AsSpan(ranges[cur_range_vector]);

			// Previous array element
			--cur_range_vector;

			// Make space for this grid
			ranges[cur_range_vector].Resize((int)(n * n));

			// Get target buffer
			range_dst = CollectionsMarshal.AsSpan(ranges[cur_range_vector]);

			// Combine the results of 2x2 ranges
			for (uint y = 0; y < n; ++y)
				for (uint x = 0; x < n; ++x)
				{
					range_dst[0].mMin = 0xffff;
					range_dst[0].mMax = 0;
					for (uint by = 0; by < 2; ++by)
						for (uint bx = 0; bx < 2; ++bx)
						{
							ref readonly HeightFieldShape_Range r = ref range_src[(int)((y * 2 + by) * n * 2 + x * 2 + bx)];
							range_dst[0].mMin = (r.mMin < range_dst[0].mMin ? r.mMin : range_dst[0].mMin);
							range_dst[0].mMax = (range_dst[0].mMax < r.mMax ? r.mMax : range_dst[0].mMax);
						}
					range_dst = range_dst.Slice(1);
				}
		}
		JPH.Assert(cur_range_vector == 0);

		// Store global range for bounding box calculation
		mMinSample = ranges[0][0].mMin;
		mMaxSample = ranges[0][0].mMax;

#if JPH_ENABLE_ASSERTS
		// Validate that we did not lose range along the way
		uint16 minv = 0xffff, maxv = 0;
		foreach (uint16 v in quantized_samples)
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
		uint max_stride = (num_blocks + 1) >> 1;
		RangeBlock* current_block = mRangeBlocks;
		for (uint level = 0; level < ranges.Count; ++level)
		{
			JPH.Assert((uint)(current_block - mRangeBlocks) == sGridOffsets[level]);

			uint in_n = (uint)(1 << (int)level);
			uint out_n = (max_stride < in_n ? max_stride : in_n); // At the most detailed level we store a non-power of 2 number of blocks

			for (uint y = 0; y < out_n; ++y)
				for (uint x = 0; x < out_n; ++x)
				{
					// Convert from 2x2 Range structure to 1 RangeBlock structure
					ref RangeBlock rb = ref *current_block++;
					for (uint by = 0; by < 2; ++by)
						for (uint bx = 0; bx < 2; ++bx)
						{
							uint src_pos = (y * 2 + by) * 2 * in_n + (x * 2 + bx);
							uint dst_pos = by * 2 + bx;
							rb.mMin[(int)dst_pos] = ranges[(int)level][(int)src_pos].mMin;
							rb.mMax[(int)dst_pos] = ranges[(int)level][(int)src_pos].mMax;
						}
				}
		}
		JPH.Assert((uint32)(current_block - mRangeBlocks) == mRangeBlocksSize);

		// Quantize height samples
		new Span<uint8>(mHeightSamples, (int)mHeightSamplesSize).Clear();
		int sample = 0;
		for (uint y = 0; y < mSampleCount; ++y)
			for (uint x = 0; x < mSampleCount; ++x)
			{
				uint32 output_value;

				float h = x < inSettings.mSampleCount && y < inSettings.mSampleCount ? inSettings.mHeightSamples[(int)(x + y * inSettings.mSampleCount)] : cNoCollisionValue;
				if (h == cNoCollisionValue)
				{
					// No collision
					output_value = mSampleMask;
				}
				else
				{
					// Get range of block so we know what range to compress to
					uint bx = x / mBlockSize;
					uint by = y / mBlockSize;
					ref readonly HeightFieldShape_Range range = ref CollectionsMarshal.AsSpan(ranges[^1])[(int)(by * num_blocks_pow2 + bx)];
					JPH.Assert(range.mMin < range.mMax);

					// Quantize to mBitsPerSample bits, note that mSampleMask is reserved for indicating that there's no collision.
					// We divide the range into mSampleMask segments and use the mid points of these segments as the quantized values.
					// This results in a lower error than if we had quantized our data using the lowest point of all these segments.
					float h_min = min_value + range.mMin / scale;
					float h_delta = (float)(range.mMax - range.mMin) / scale;
					float quantized_height = MathF.Floor((h - h_min) * (float)mSampleMask / h_delta);
					output_value = (uint32)Clamp((int)quantized_height, 0, (int)mSampleMask - 1); // mSampleMask is reserved as 'no collision value'
				}

				// Store the sample
				uint byte_pos = (uint)(sample >> 3);
				uint bit_pos = (uint)(sample & 0b111);
				output_value <<= (int)bit_pos;
				JPH.Assert(byte_pos + 2 < mHeightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
				mHeightSamples[byte_pos] |= (uint8)output_value;
				mHeightSamples[byte_pos + 1] |= (uint8)(output_value >> 8);
				mHeightSamples[byte_pos + 2] |= (uint8)(output_value >> 16);
				sample += (int)inSettings.mBitsPerSample;
			}

		// Calculate the active edges
		CalculateActiveEdges(inSettings);

		// Compress material indices
		if (mMaterials.Count > 1 || inSettings.mMaterialsCapacity > 1)
			StoreMaterialIndices(inSettings);

		outResult.Set(this);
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
		HeightFieldShape clone = new HeightFieldShape();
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
	public override bool MustBeStatic() { return true; }

	/// <summary>
	/// Get the size of the height field. Note that this will always be rounded up to the nearest multiple of GetBlockSize().
	/// </summary>
	public uint GetSampleCount() { return mSampleCount; }

	/// <summary>
	/// Get the size of a block
	/// </summary>
	public uint GetBlockSize() { return mBlockSize; }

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
	public override uint GetSubShapeIDBitsRecursive() { return GetSubShapeIDBits(); }

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return 0.0f; }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		// Object should always be static, return default mass properties
		return new MassProperties();
	}

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID)
	{
		// Decode ID
		uint x, y, triangle;
		DecodeSubShapeID(inSubShapeID, out x, out y, out triangle);

		// Fetch the material
		return GetMaterial(x, y);
	}

	/// <summary>
	/// Overload to get the material at a particular location
	/// </summary>
	public PhysicsMaterial GetMaterial(uint inX, uint inY)
	{
		if (mMaterials.Count == 0)
			return PhysicsMaterial.sDefault;
		if (mMaterials.Count == 1)
			return mMaterials[0];

		uint count_min_1 = mSampleCount - 1;
		JPH.Assert(inX < count_min_1);
		JPH.Assert(inY < count_min_1);

		// Calculate at which bit the material index starts
		uint bit_pos = (inX + inY * count_min_1) * mNumBitsPerMaterialIndex;
		uint byte_pos = bit_pos >> 3;
		bit_pos &= 0b111;

		// Read the material index
		JPH.Assert(byte_pos + 1 < mMaterialIndices.Count);
		ReadOnlySpan<uint8> material_indices = CollectionsMarshal.AsSpan(mMaterialIndices).Slice((int)byte_pos);
		uint16 material_index = (uint16)((uint16)material_indices[0] + (uint16)((uint16)material_indices[1] << 8));
		material_index >>= (int)bit_pos;
		material_index &= (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);

		// Return the material
		return mMaterials[material_index];
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		// Decode ID
		uint x, y, triangle;
		DecodeSubShapeID(inSubShapeID, out x, out y, out triangle);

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
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		// Decode ID
		uint x, y, triangle;
		DecodeSubShapeID(inSubShapeID, out x, out y, out triangle);

		// Fetch the triangle
		outVertices.resize(3);
		outVertices[0] = GetPosition(x, y);
		Vec3 v2 = GetPosition(x + 1, y + 1);
		if (triangle == 0)
		{
			outVertices[1] = GetPosition(x, y + 1);
			outVertices[2] = v2;
		}
		else
		{
			outVertices[1] = v2;
			outVertices[2] = GetPosition(x + 1, y);
		}

		// Flip triangle if scaled inside out
		if (ScaleHelpers.IsInsideOut(inScale))
			(outVertices[1], outVertices[2]) = (outVertices[2], outVertices[1]);

		// Transform to world space
		Mat44 transform = inCenterOfMassTransform.PreScaled(inScale);
		for (int i = 0; i < outVertices.Count; ++i)
			outVertices[i] = transform * outVertices[i];
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
		)
	{
		outTotalVolume = default;
		outSubmergedVolume = default;
		outCenterOfBuoyancy = default;
		JPH.Assert(false, "Not supported");
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	// Visitor used to draw the triangle outlines
	private struct Draw_Visitor : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public Draw_Visitor(HeightFieldShape inShape, DebugRenderer inRenderer, RMat44Arg inTransform)
		{
			mShape = inShape;
			mRenderer = inRenderer;
			mTransform = inTransform;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			UVec4 valid = Vec4.sLessOrEqual(inBoundsMinY, inBoundsMaxY);
			return CountAndSortTrues(valid, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Determine active edges
			uint8 active_edges = mShape.GetEdgeFlags(inX, inY, inTriangle);

			// Loop through edges
			Span<Vec3> v = [inV0, inV1, inV2];
			for (uint edge_idx = 0; edge_idx < 3; ++edge_idx)
			{
				RVec3 v1 = mTransform * v[(int)edge_idx];
				RVec3 v2 = mTransform * v[(int)((edge_idx + 1) % 3)];

				// Draw active edge as a green arrow, other edges as grey
				if ((active_edges & (1 << (int)edge_idx)) != 0)
					mRenderer.DrawArrow(v1, v2, Color.sGreen, 0.01f);
				else
					mRenderer.DrawLine(v1, v2, Color.sGrey);
			}
		}

		public HeightFieldShape mShape;
		public DebugRenderer mRenderer;
		public RMat44 mTransform;
	}

	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		// Don't draw anything if we don't have any collision
		if (mHeightSamplesSize == 0)
			return;

		// Reset the batch if we switch coloring mode
		if (mCachedUseMaterialColors != inUseMaterialColors)
		{
			mGeometry.Clear();
			mCachedUseMaterialColors = inUseMaterialColors;
		}

		if (mGeometry.Count == 0)
		{
			// Divide terrain in triangle batches of max 64x64x2 triangles to allow better culling of the terrain
			uint32 block_size = (64u < mSampleCount ? 64u : mSampleCount);
			for (uint32 by = 0; by < mSampleCount; by += block_size)
				for (uint32 bx = 0; bx < mSampleCount; bx += block_size)
				{
					// Create vertices for a block
					List<DebugRenderer.Triangle> triangles = new List<DebugRenderer.Triangle>();
					triangles.Resize((int)(block_size * block_size * 2));
					Span<DebugRenderer.Triangle> triangles_span = CollectionsMarshal.AsSpan(triangles);
					int out_tri = 0;
					for (uint32 y = by, max_y = ((mSampleCount - 1) < (by + block_size) ? (mSampleCount - 1) : (by + block_size)); y < max_y; ++y)
						for (uint32 x = bx, max_x = ((mSampleCount - 1) < (bx + block_size) ? (mSampleCount - 1) : (bx + block_size)); x < max_x; ++x)
							if (!IsNoCollision(x, y) && !IsNoCollision(x + 1, y + 1))
							{
								Vec3 x1y1 = GetPosition(x, y);
								Vec3 x2y2 = GetPosition(x + 1, y + 1);
								Color color = inUseMaterialColors ? GetMaterial(x, y).GetDebugColor() : Color.sWhite;

								if (!IsNoCollision(x, y + 1))
								{
									Vec3 x1y2 = GetPosition(x, y + 1);

									x1y1.StoreFloat3(out triangles_span[out_tri].mV[0].mPosition);
									x1y2.StoreFloat3(out triangles_span[out_tri].mV[1].mPosition);
									x2y2.StoreFloat3(out triangles_span[out_tri].mV[2].mPosition);

									Vec3 normal = (x2y2 - x1y2).Cross(x1y1 - x1y2).Normalized();
									foreach (ref DebugRenderer.Vertex v in (Span<DebugRenderer.Vertex>)triangles_span[out_tri].mV)
									{
										v.mColor = color;
										v.mUV = new Float2(0, 0);
										normal.StoreFloat3(out v.mNormal);
									}

									++out_tri;
								}

								if (!IsNoCollision(x + 1, y))
								{
									Vec3 x2y1 = GetPosition(x + 1, y);

									x1y1.StoreFloat3(out triangles_span[out_tri].mV[0].mPosition);
									x2y2.StoreFloat3(out triangles_span[out_tri].mV[1].mPosition);
									x2y1.StoreFloat3(out triangles_span[out_tri].mV[2].mPosition);

									Vec3 normal = (x1y1 - x2y1).Cross(x2y2 - x2y1).Normalized();
									foreach (ref DebugRenderer.Vertex v in (Span<DebugRenderer.Vertex>)triangles_span[out_tri].mV)
									{
										v.mColor = color;
										v.mUV = new Float2(0, 0);
										normal.StoreFloat3(out v.mNormal);
									}

									++out_tri;
								}
							}

					// Resize triangles array to actual amount of triangles written
					size_t num_triangles = (size_t)out_tri;
					triangles.Resize((int)num_triangles);

					// Create batch
					if (num_triangles > 0)
						mGeometry.Add(new DebugRenderer.Geometry(inRenderer.CreateTriangleBatch(triangles), DebugRenderer.sCalculateBounds(MemoryMarshal.Cast<DebugRenderer.Triangle, DebugRenderer.Vertex>(CollectionsMarshal.AsSpan(triangles)).Slice(0, (int)(3 * num_triangles)))));
				}
		}

		// Get transform including scale
		RMat44 transform = inCenterOfMassTransform.PreScaled(inScale);

		// Test if the shape is scaled inside out
		DebugRenderer.ECullMode cull_mode = ScaleHelpers.IsInsideOut(inScale) ? DebugRenderer.ECullMode.CullFrontFace : DebugRenderer.ECullMode.CullBackFace;

		// Determine the draw mode
		DebugRenderer.EDrawMode draw_mode = inDrawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;

		// Draw the geometry
		foreach (DebugRenderer.Geometry b in mGeometry)
			inRenderer.DrawGeometry(transform, inColor, b, cull_mode, DebugRenderer.ECastShadow.On, draw_mode);

		if (sDrawTriangleOutlines)
		{
			Draw_Visitor visitor = new Draw_Visitor(this, inRenderer, inCenterOfMassTransform.PreScaled(inScale));
			WalkHeightField(ref visitor);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	// Visitor used by CastRay
	private ref struct CastRay_Visitor : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor(HeightFieldShape inShape, in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
		{
			mHit = ref ioHit;
			mRayOrigin = inRay.mOrigin;
			mRayDirection = inRay.mDirection;
			mRayInvDirection = new RayInvDirection(inRay.mDirection);
			mShape = inShape;
			mSubShapeIDCreator = inSubShapeIDCreator;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mHit.mFraction <= 0.0f;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mHit.mFraction;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mRayOrigin, mRayInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mHit.mFraction, ref ioProperties, ((Span<float>)mDistanceStack).Slice(inStackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			float fraction = RayTriangle(mRayOrigin, mRayDirection, inV0, inV1, inV2);
			if (fraction < mHit.mFraction)
			{
				// It's a closer hit
				mHit.mFraction = fraction;
				mHit.mSubShapeID2 = mShape.EncodeSubShapeID(mSubShapeIDCreator, inX, inY, inTriangle);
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

	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		CastRay_Visitor visitor = new CastRay_Visitor(this, inRay, inSubShapeIDCreator, ref ioHit);
		WalkHeightField(ref visitor);

		return visitor.mReturnValue;
	}

	// Visitor used by CastRay
	private struct CastRay_Visitor_2 : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor_2(HeightFieldShape inShape, in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector)
		{
			mCollector = ioCollector;
			mRayOrigin = inRay.mOrigin;
			mRayDirection = inRay.mDirection;
			mRayInvDirection = new RayInvDirection(inRay.mDirection);
			mBackFaceMode = inRayCastSettings.mBackFaceModeTriangles;
			mShape = inShape;
			mSubShapeIDCreator = inSubShapeIDCreator;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mCollector.GetEarlyOutFraction();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mRayOrigin, mRayInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetEarlyOutFraction(), ref ioProperties, ((Span<float>)mDistanceStack).Slice(inStackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Back facing check
			if (mBackFaceMode == EBackFaceMode.IgnoreBackFaces && (inV2 - inV0).Cross(inV1 - inV0).Dot(mRayDirection) < 0)
				return;

			// Check the triangle
			float fraction = RayTriangle(mRayOrigin, mRayDirection, inV0, inV1, inV2);
			if (fraction < mCollector.GetEarlyOutFraction())
			{
				RayCastResult hit = new RayCastResult();
				hit.mBodyID = TransformedShape.sGetBodyID(mCollector.GetContext());
				hit.mFraction = fraction;
				hit.mSubShapeID2 = mShape.EncodeSubShapeID(mSubShapeIDCreator, inX, inY, inTriangle);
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
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Test shape filter
		inShapeFilter ??= new ShapeFilter();
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		CastRay_Visitor_2 visitor = new CastRay_Visitor_2(this, inRay, inRayCastSettings, inSubShapeIDCreator, ioCollector);
		WalkHeightField(ref visitor);
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// A height field doesn't have volume, so we can't test insideness
	}

	// See: Shape::CollideSoftBodyVertices
	// Visitor used by CollideSoftBodyVertices
	private struct CollideSoftBodyVertices_Visitor : IHeightFieldVisitor
	{
		// Members of CollideSoftBodyVerticesVsTriangles
		public CollideSoftBodyVertices_Visitor(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
		{
			mTransform = inCenterOfMassTransform;
			mInvTransform = mTransform.InversedRotationTranslation();
			mScale = inScale;
			mNormalSign = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void StartVertex(in CollideSoftBodyVertexIterator inVertex)
		{
			mLocalPosition = mInvTransform * inVertex.GetPosition();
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
			Vec3 closest_point = ClosestPoint.GetClosestPointOnTriangle(v0 - mLocalPosition, v1 - mLocalPosition, v2 - mLocalPosition, out set);
			float dist_sq = closest_point.LengthSq();
			if (dist_sq < mClosestDistanceSq)
			{
				mV0 = v0;
				mV1 = v1;
				mV2 = v2;
				mClosestPoint = closest_point;
				mClosestDistanceSq = dist_sq;
				mSet = set;
			}
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void FinishVertex(in CollideSoftBodyVertexIterator ioVertex, int inCollidingShapeIndex)
		{
			if (mClosestDistanceSq < FLT_MAX)
			{
				// Convert triangle to world space
				Vec3 v0 = mTransform * mV0;
				Vec3 v1 = mTransform * mV1;
				Vec3 v2 = mTransform * mV2;
				Vec3 triangle_normal = mNormalSign * (v1 - v0).Cross(v2 - v0).NormalizedOr(Vec3.sAxisY());

				if (mSet == 0b111)
				{
					// Closest is interior to the triangle, use plane as collision plane but don't allow more than sTriangleThickness penetration
					// because otherwise a triangle half a level a way will have a huge penetration if it is back facing
					float penetration = triangle_normal.Dot(v0 - ioVertex.GetPosition());
					if (penetration < sTriangleThickness && ioVertex.UpdatePenetration(penetration))
						ioVertex.SetCollision(Plane.sFromPointAndNormal(v0, triangle_normal), inCollidingShapeIndex);
				}
				else
				{
					// Closest point is on an edge or vertex, use closest point as collision plane
					Vec3 closest_point = mTransform * (mLocalPosition + mClosestPoint);
					Vec3 normal = ioVertex.GetPosition() - closest_point;
					if (normal.Dot(triangle_normal) > 0.0f) // Ignore back facing edges
					{
						float normal_length = normal.Length();
						float penetration = -normal_length;
						if (ioVertex.UpdatePenetration(penetration))
							ioVertex.SetCollision(Plane.sFromPointAndNormal(closest_point, normal_length > 0.0f ? normal / normal_length : triangle_normal), inCollidingShapeIndex);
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

		public static implicit operator CollideSoftBodyVerticesVsTriangles(in CollideSoftBodyVertices_Visitor inValue)
		{
			CollideSoftBodyVerticesVsTriangles result = new CollideSoftBodyVerticesVsTriangles();
			result.mTransform = inValue.mTransform;
			result.mInvTransform = inValue.mInvTransform;
			result.mScale = inValue.mScale;
			result.mLocalPosition = inValue.mLocalPosition;
			result.mV0 = inValue.mV0;
			result.mV1 = inValue.mV1;
			result.mV2 = inValue.mV2;
			result.mClosestPoint = inValue.mClosestPoint;
			result.mNormalSign = inValue.mNormalSign;
			result.mClosestDistanceSq = inValue.mClosestDistanceSq;
			result.mSet = inValue.mSet;
			return result;
		}

		// Members of CollideSoftBodyVertices_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mClosestDistanceSq;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Get distance to vertex
			Vec4 dist_sq = AABox4DistanceSqToPoint(mLocalPosition, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			dist_sq = Vec4.sSelect(Vec4.sReplicate(FLT_MAX), dist_sq, Vec4.sLessOrEqual(inBoundsMinY, inBoundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(dist_sq, mClosestDistanceSq, ref ioProperties, ((Span<float>)mDistanceStack).Slice(inStackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			ProcessTriangle(inV0, inV1, inV2);
		}

		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		CollideSoftBodyVertices_Visitor visitor = new CollideSoftBodyVertices_Visitor(inCenterOfMassTransform, inScale);

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + (int)inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				visitor.StartVertex(v);
				WalkHeightField(ref visitor);
				visitor.FinishVertex(v, inCollidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// static_assert(sizeof(HSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH_ASSERT(IsAligned(&ioContext, alignof(HSGetTrianglesContext)));

		ioContext.mData = new HSGetTrianglesContext(this, inBox, inPositionCOM, inRotation, inScale);
	}

	// See Shape::GetTrianglesNext
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 1, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// Check if we're done
		HSGetTrianglesContext context = (HSGetTrianglesContext)ioContext.mData;
		if (context.mDecodeCtx.IsDoneWalking())
			return 0;

		// The visitor writes through a pointer like the source; the span is pinned for the duration of the walk
		JPH.Assert(outTriangleVertices.Length >= 3 * inMaxTrianglesRequested);
		fixed (Float3* triangle_vertices = outTriangleVertices)
		{
			// Store parameters on context
			context.mMaxTrianglesRequested = inMaxTrianglesRequested;
			context.mTriangleVertices = triangle_vertices;
			// The context outlives this call and cannot hold a span, so the visitor fills a temporary that is copied out below
			PhysicsMaterial[] materials_buffer = outMaterials.IsEmpty ? null : new PhysicsMaterial[outMaterials.Length];
			context.mMaterials = materials_buffer;
			context.mShouldAbort = false; // Reset the abort flag
			context.mNumTrianglesFound = 0;

			// Continue (or start) walking the height field
			int array_size = GetWalkArraySize();
			Span<Vec3> vertices = stackalloc Vec3[array_size];
			Span<bool> no_collision = stackalloc bool[array_size];
			context.mDecodeCtx.WalkHeightField(ref context, vertices, no_collision);

			if (materials_buffer != null)
				materials_buffer.AsSpan(0, context.mNumTrianglesFound).CopyTo(outMaterials);
		}
		return context.mNumTrianglesFound;
	}

	/// <summary>
	/// Get height field position at sampled location (inX, inY).
	/// where inX and inY are integers in the range inX e [0, mSampleCount - 1] and inY e [0, mSampleCount - 1].
	/// </summary>
	public Vec3 GetPosition(uint inX, uint inY)
	{
		// Test if there are any samples
		if (mHeightSamplesSize == 0)
			return mOffset + mScale * new Vec3((float)inX, 0.0f, (float)inY);

		// Get block location
		uint bx = inX / mBlockSize;
		uint by = inY / mBlockSize;

		// Calculate offset and stride
		uint num_blocks = GetNumBlocks();
		uint range_block_offset, range_block_stride;
		sGetRangeBlockOffsetAndStride(num_blocks, sGetMaxLevel(num_blocks), out range_block_offset, out range_block_stride);

		float offset, scale;
		GetBlockOffsetAndScale(bx, by, range_block_offset, range_block_stride, out offset, out scale);

		bool no_collision;
		return GetPosition(inX, inY, offset, scale, out no_collision);
	}

	/// <summary>
	/// Check if height field at sampled location (inX, inY) has collision (has a hole or not)
	/// </summary>
	public bool IsNoCollision(uint inX, uint inY)
	{
		return mHeightSamplesSize == 0 || GetHeightSample(inX, inY) == mSampleMask;
	}

	/// <summary>
	/// Projects inLocalPosition (a point in the space of the shape) along the Y axis onto the surface and returns it in outSurfacePosition.
	/// When there is no surface position (because of a hole or because the point is outside the heightfield) the function will return false.
	/// </summary>
	public bool ProjectOntoSurface(Vec3Arg inLocalPosition, out Vec3 outSurfacePosition, out SubShapeID outSubShapeID)
	{
		outSurfacePosition = default;
		outSubShapeID = default;

		// Check if we have collision
		if (mHeightSamplesSize == 0)
			return false;

		// Convert coordinate to integer space
		Vec3 integer_space = (inLocalPosition - mOffset) / mScale;

		// Get x coordinate and fraction
		float x_frac = integer_space.GetX();
		if (x_frac < 0.0f || x_frac >= mSampleCount - 1)
			return false;
		uint x = (uint)MathF.Floor(x_frac);
		x_frac -= x;

		// Get y coordinate and fraction
		float y_frac = integer_space.GetZ();
		if (y_frac < 0.0f || y_frac >= mSampleCount - 1)
			return false;
		uint y = (uint)MathF.Floor(y_frac);
		y_frac -= y;

		// If one of the diagonal points doesn't have collision, we don't have a height at this location
		if (IsNoCollision(x, y) || IsNoCollision(x + 1, y + 1))
			return false;

		if (y_frac >= x_frac)
		{
			// Left bottom triangle, test the 3rd point
			if (IsNoCollision(x, y + 1))
				return false;

			// Interpolate height value
			Vec3 v1 = GetPosition(x, y);
			Vec3 v2 = GetPosition(x, y + 1);
			Vec3 v3 = GetPosition(x + 1, y + 1);
			outSurfacePosition = v1 + y_frac * (v2 - v1) + x_frac * (v3 - v2);
			SubShapeIDCreator creator = new SubShapeIDCreator();
			outSubShapeID = EncodeSubShapeID(creator, x, y, 0);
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
			outSurfacePosition = v1 + y_frac * (v2 - v3) + x_frac * (v3 - v1);
			SubShapeIDCreator creator = new SubShapeIDCreator();
			outSubShapeID = EncodeSubShapeID(creator, x, y, 1);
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
	public void GetSubShapeCoordinates(in SubShapeID inSubShapeID, out uint outX, out uint outY, out uint outTriangleIndex)
	{
		DecodeSubShapeID(inSubShapeID, out outX, out outY, out outTriangleIndex);
	}

	/// <summary>
	/// Get the range of height values that this height field can encode. Can be used to determine the allowed range when setting the height values with SetHeights.
	/// </summary>
	public float GetMinHeightValue() { return mOffset.GetY(); }
	public float GetMaxHeightValue() { return mOffset.GetY() + mScale.GetY() * HeightFieldShapeConstants.cMaxHeightValue16; }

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
	public void GetHeights(uint inX, uint inY, uint inSizeX, uint inSizeY, Span<float> outHeights, int inHeightsStart, nint inHeightsStride)
	{
		if (inSizeX == 0 || inSizeY == 0)
			return;

		JPH.Assert(inX % mBlockSize == 0 && inY % mBlockSize == 0);
		JPH.Assert(inX < mSampleCount && inY < mSampleCount);
		JPH.Assert(inX + inSizeX <= mSampleCount && inY + inSizeY <= mSampleCount);

		// Test if there are any samples
		if (mHeightSamplesSize == 0)
		{
			// No samples, return the offset
			float offset = mOffset.GetY();
			int outHeights_start = inHeightsStart;
			for (uint y = 0; y < inSizeY; ++y, outHeights_start += (int)inHeightsStride)
				for (uint x = 0; x < inSizeX; ++x)
					outHeights[outHeights_start + (int)x] = offset;
		}
		else
		{
			// Calculate offset and stride
			uint num_blocks = GetNumBlocks();
			uint range_block_offset, range_block_stride;
			sGetRangeBlockOffsetAndStride(num_blocks, sGetMaxLevel(num_blocks), out range_block_offset, out range_block_stride);

			// Loop over blocks
			uint block_start_x = inX / mBlockSize;
			uint block_start_y = inY / mBlockSize;
			uint num_blocks_x = inSizeX / mBlockSize;
			uint num_blocks_y = inSizeY / mBlockSize;
			for (uint block_y = 0; block_y < num_blocks_y; ++block_y)
				for (uint block_x = 0; block_x < num_blocks_x; ++block_x)
				{
					// Get offset and scale for block
					float offset, scale;
					GetBlockOffsetAndScale(block_start_x + block_x, block_start_y + block_y, range_block_offset, range_block_stride, out offset, out scale);

					// Adjust by global offset and scale
					// Note: This is the math applied in GetPosition() written out to reduce calculations in the inner loop
					scale *= mScale.GetY();
					offset = mOffset.GetY() + mScale.GetY() * offset + 0.5f * scale;

					// Loop over samples in block
					for (uint sample_y = 0; sample_y < mBlockSize; ++sample_y)
						for (uint sample_x = 0; sample_x < mBlockSize; ++sample_x)
						{
							// Calculate output coordinate
							uint output_x = block_x * mBlockSize + sample_x;
							uint output_y = block_y * mBlockSize + sample_y;

							// Get quantized value
							uint16 height_sample = GetHeightSample(inX + output_x, inY + output_y);

							// Dequantize
							float h = height_sample != mSampleMask ? offset + height_sample * scale : cNoCollisionValue;
							outHeights[(int)(inHeightsStart + (nint)output_y * inHeightsStride + (nint)output_x)] = h;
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
	public void SetHeights(uint inX, uint inY, uint inSizeX, uint inSizeY, ReadOnlySpan<float> inHeights, int inHeightsStart, nint inHeightsStride, TempAllocator inAllocator, float inActiveEdgeCosThresholdAngle = 0.996195f)
	{
		if (inSizeX == 0 || inSizeY == 0)
			return;

		JPH.Assert(mHeightSamplesSize > 0);
		JPH.Assert(inX % mBlockSize == 0 && inY % mBlockSize == 0);
		JPH.Assert(inX < mSampleCount && inY < mSampleCount);
		JPH.Assert(inX + inSizeX <= mSampleCount && inY + inSizeY <= mSampleCount);

		// If we have a block in negative x/y direction, we will affect its range so we need to take it into account
		bool need_temp_heights = false;
		uint affected_x = inX;
		uint affected_y = inY;
		uint affected_size_x = inSizeX;
		uint affected_size_y = inSizeY;
		if (inX > 0) { affected_x -= mBlockSize; affected_size_x += mBlockSize; need_temp_heights = true; }
		if (inY > 0) { affected_y -= mBlockSize; affected_size_y += mBlockSize; need_temp_heights = true; }

		// If we have a block in positive x/y direction, our ranges are affected by it so we need to take it into account
		uint heights_size_x = affected_size_x;
		uint heights_size_y = affected_size_y;
		if (inX + inSizeX < mSampleCount) { heights_size_x += mBlockSize; need_temp_heights = true; }
		if (inY + inSizeY < mSampleCount) { heights_size_y += mBlockSize; need_temp_heights = true; }

		// Get heights for affected area
		ReadOnlySpan<float> heights;
		int heights_start;
		nint heights_stride;
		Span<float> temp_heights;
		if (need_temp_heights)
		{
			// Fetch the surrounding height data (note we're forced to recompress this data with a potentially different range so there will be some precision loss here)
			temp_heights = new Span<float>((float*)inAllocator.Allocate(heights_size_x * heights_size_y * (uint)sizeof(float)), (int)(heights_size_x * heights_size_y));
			heights = temp_heights;
			heights_start = 0;
			heights_stride = (nint)heights_size_x;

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
			uint offset_x = inX - affected_x;
			uint offset_y = inY - affected_y;

			// Area 2
			GetHeights(affected_x, affected_y, heights_size_x, offset_y, temp_heights, 0, (nint)heights_size_x);
			int area3_start = (int)(offset_y * heights_size_x);

			// Area 3
			GetHeights(affected_x, inY, offset_x, inSizeY, temp_heights, area3_start, (nint)heights_size_x);

			// Area 1
			int area1_start = area3_start + (int)offset_x;
			int inHeights_start = inHeightsStart;
			for (uint y = 0; y < inSizeY; ++y, area1_start += (int)heights_size_x, inHeights_start += (int)inHeightsStride)
				inHeights.Slice(inHeights_start, (int)inSizeX).CopyTo(temp_heights.Slice(area1_start));

			// Area 4
			uint area4_x = inX + inSizeX;
			GetHeights(area4_x, inY, affected_x + heights_size_x - area4_x, inSizeY, temp_heights, area3_start + (int)(area4_x - affected_x), (nint)heights_size_x);

			// Area 5
			uint area5_y = inY + inSizeY;
			int area5_start = (int)((area5_y - affected_y) * heights_size_x);
			GetHeights(affected_x, area5_y, heights_size_x, affected_y + heights_size_y - area5_y, temp_heights, area5_start, (nint)heights_size_x);
		}
		else
		{
			// We can directly use the input buffer because there are no extra edges to take into account
			heights = inHeights;
			heights_start = inHeightsStart;
			heights_stride = inHeightsStride;
			temp_heights = default;
		}

		// Calculate offset and stride
		uint num_blocks = GetNumBlocks();
		uint range_block_offset, range_block_stride;
		uint max_level = sGetMaxLevel(num_blocks);
		sGetRangeBlockOffsetAndStride(num_blocks, max_level, out range_block_offset, out range_block_stride);

		// Loop over blocks
		uint block_start_x = affected_x / mBlockSize;
		uint block_start_y = affected_y / mBlockSize;
		uint num_blocks_x = affected_size_x / mBlockSize;
		uint num_blocks_y = affected_size_y / mBlockSize;
		for (uint block_y = 0, sample_start_y = 0; block_y < num_blocks_y; ++block_y, sample_start_y += mBlockSize)
			for (uint block_x = 0, sample_start_x = 0; block_x < num_blocks_x; ++block_x, sample_start_x += mBlockSize)
			{
				// Determine quantized min and max value for block
				// Note that we need to include 1 extra row in the positive x/y direction to account for connecting triangles
				int min_value = 0xffff;
				int max_value = 0;
				uint sample_x_end = ((mSampleCount - affected_x) < (sample_start_x + mBlockSize + 1) ? (mSampleCount - affected_x) : (sample_start_x + mBlockSize + 1));
				uint sample_y_end = ((mSampleCount - affected_y) < (sample_start_y + mBlockSize + 1) ? (mSampleCount - affected_y) : (sample_start_y + mBlockSize + 1));
				for (uint sample_y = sample_start_y; sample_y < sample_y_end; ++sample_y)
					for (uint sample_x = sample_start_x; sample_x < sample_x_end; ++sample_x)
					{
						float h = heights[(int)(heights_start + (nint)sample_y * heights_stride + (nint)sample_x)];
						if (h != cNoCollisionValue)
						{
							int quantized_height = Clamp((int)MathF.Floor((h - mOffset.GetY()) / mScale.GetY()), 0, (int)(cMaxHeightValue16 - 1));
							min_value = (quantized_height < min_value ? quantized_height : min_value);
							max_value = (max_value < (quantized_height + 1) ? (quantized_height + 1) : max_value);
						}
					}
				if (min_value > max_value)
					min_value = max_value = cNoCollisionValue16;

				// Update range for block
				RangeBlock* range_block;
				uint index_in_block;
				GetRangeBlock(block_start_x + block_x, block_start_y + block_y, range_block_offset, range_block_stride, out range_block, out index_in_block);
				range_block->mMin[(int)index_in_block] = (uint16)min_value;
				range_block->mMax[(int)index_in_block] = (uint16)max_value;

				// Get offset and scale for block
				float offset_block = (float)min_value;
				float scale_block = (float)(max_value - min_value) / (float)mSampleMask;

				// Calculate scale and offset using the formula used in GetPosition() solved for the quantized height (excluding 0.5 because we round down while quantizing)
				float scale = scale_block * mScale.GetY();
				float offset = mOffset.GetY() + offset_block * mScale.GetY();

				// Loop over samples in block
				sample_x_end = sample_start_x + mBlockSize;
				sample_y_end = sample_start_y + mBlockSize;
				for (uint sample_y = sample_start_y; sample_y < sample_y_end; ++sample_y)
					for (uint sample_x = sample_start_x; sample_x < sample_x_end; ++sample_x)
					{
						// Quantize height
						float h = heights[(int)(heights_start + (nint)sample_y * heights_stride + (nint)sample_x)];
						uint16 quantized_height = h != cNoCollisionValue ? (uint16)Clamp((int)MathF.Floor((h - offset) / scale), 0, (int)mSampleMask - 1) : mSampleMask;

						// Determine bit position of sample
						uint sample = ((affected_y + sample_y) * mSampleCount + affected_x + sample_x) * (uint)mBitsPerSample;
						uint byte_pos = sample >> 3;
						uint bit_pos = sample & 0b111;

						// Update the height value sample
						JPH.Assert(byte_pos + 2 < mHeightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
						uint8* height_samples = mHeightSamples + byte_pos;
						uint32 height_sample = (uint32)height_samples[0] | ((uint32)height_samples[1] << 8) | ((uint32)height_samples[2] << 16);
						height_sample &= ~((uint32)mSampleMask << (int)bit_pos);
						height_sample |= (uint32)quantized_height << (int)bit_pos;
						height_samples[0] = (uint8)height_sample;
						height_samples[1] = (uint8)(height_sample >> 8);
						height_samples[2] = (uint8)(height_sample >> 16);
					}
			}

		// Update active edges
		// Note that we must take an extra row on all sides to account for connecting triangles
		uint ae_x = inX > 1 ? inX - 2 : 0;
		uint ae_y = inY > 1 ? inY - 2 : 0;
		uint ae_sx = ((mSampleCount - 1) < (inX + inSizeX + 1) ? (mSampleCount - 1) : (inX + inSizeX + 1)) - ae_x;
		uint ae_sy = ((mSampleCount - 1) < (inY + inSizeY + 1) ? (mSampleCount - 1) : (inY + inSizeY + 1)) - ae_y;
		CalculateActiveEdges(ae_x, ae_y, ae_sx, ae_sy, heights, heights_start, affected_x, affected_y, heights_stride, 1.0f, inActiveEdgeCosThresholdAngle, inAllocator);

		// Free temporary buffer
		if (!temp_heights.IsEmpty)
			inAllocator.Free(Unsafe.AsPointer(ref MemoryMarshal.GetReference(temp_heights)), heights_size_x * heights_size_y * (uint)sizeof(float));

		// Update hierarchy of range blocks
		while (max_level > 1)
		{
			// Get offset and stride for destination blocks. Only the most detailed level is stored with a stride of
			// (num_blocks + 1) / 2, all coarser levels are stored with a stride of 1 << level (see the constructor and
			// WalkHeightField)
			uint dst_range_block_offset = sGridOffsets[max_level - 2];
			uint dst_range_block_stride = 1u << (int)(max_level - 2);

			// We'll be processing 2x2 blocks below so we need the start coordinates to be even and we extend the number of blocks to correct for that
			if ((block_start_x & 1) != 0) { --block_start_x; ++num_blocks_x; }
			if ((block_start_y & 1) != 0) { --block_start_y; ++num_blocks_y; }

			// Loop over all affected blocks
			uint block_end_x = block_start_x + num_blocks_x;
			uint block_end_y = block_start_y + num_blocks_y;
			for (uint block_y = block_start_y; block_y < block_end_y; block_y += 2)
				for (uint block_x = block_start_x; block_x < block_end_x; block_x += 2)
				{
					// Get source range block
					RangeBlock* src_range_block;
					uint index_in_src_block;
					GetRangeBlock(block_x, block_y, range_block_offset, range_block_stride, out src_range_block, out index_in_src_block);

					// Determine quantized min and max value for the entire 2x2 block
					uint16 min_value = 0xffff;
					uint16 max_value = 0;
					for (uint i = 0; i < 4; ++i)
						if (src_range_block->mMin[(int)i] != cNoCollisionValue16)
						{
							min_value = (src_range_block->mMin[(int)i] < min_value ? src_range_block->mMin[(int)i] : min_value);
							max_value = (max_value < src_range_block->mMax[(int)i] ? src_range_block->mMax[(int)i] : max_value);
						}

					// Write to destination block
					RangeBlock* dst_range_block;
					uint index_in_dst_block;
					GetRangeBlock(block_x >> 1, block_y >> 1, dst_range_block_offset, dst_range_block_stride, out dst_range_block, out index_in_dst_block);
					dst_range_block->mMin[(int)index_in_dst_block] = (uint16)min_value;
					dst_range_block->mMax[(int)index_in_dst_block] = (uint16)max_value;
				}

			// Go up one level
			--max_level;
			num_blocks = (num_blocks + 1) >> 1;
			block_start_x >>= 1;
			block_start_y >>= 1;
			num_blocks_x = (num_blocks < ((num_blocks_x + 1) >> 1) ? num_blocks : ((num_blocks_x + 1) >> 1));
			num_blocks_y = (num_blocks < ((num_blocks_y + 1) >> 1) ? num_blocks : ((num_blocks_y + 1) >> 1));

			// Update stride and offset for source to old destination
			range_block_offset = dst_range_block_offset;
			range_block_stride = dst_range_block_stride;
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
	public PhysicsMaterialList GetMaterialList() { return mMaterials; }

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
	public void GetMaterials(uint inX, uint inY, uint inSizeX, uint inSizeY, Span<uint8> outMaterials, int inMaterialsStart, nint inMaterialsStride)
	{
		if (inSizeX == 0 || inSizeY == 0)
			return;

		if (mMaterialIndices.Count == 0)
		{
			// Return all 0's
			for (uint y = 0; y < inSizeY; ++y)
			{
				Span<uint8> out_indices = outMaterials.Slice((int)(inMaterialsStart + (nint)y * inMaterialsStride));
				for (uint x = 0; x < inSizeX; ++x)
				{
					out_indices[0] = 0;
					out_indices = out_indices.Slice(1);
				}
			}
			return;
		}

		JPH.Assert(inX < mSampleCount && inY < mSampleCount);
		JPH.Assert(inX + inSizeX < mSampleCount && inY + inSizeY < mSampleCount);

		uint count_min_1 = mSampleCount - 1;
		uint16 material_index_mask = (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);

		for (uint y = 0; y < inSizeY; ++y)
		{
			// Calculate input position
			uint bit_pos = (inX + (inY + y) * count_min_1) * mNumBitsPerMaterialIndex;
			ReadOnlySpan<uint8> in_indices = CollectionsMarshal.AsSpan(mMaterialIndices).Slice((int)(bit_pos >> 3));
			bit_pos &= 0b111;

			// Calculate output position
			Span<uint8> out_indices = outMaterials.Slice((int)(inMaterialsStart + (nint)y * inMaterialsStride));

			for (uint x = 0; x < inSizeX; ++x)
			{
				// Get material index
				uint16 material_index = (uint16)((uint16)in_indices[0] + (uint16)((uint16)in_indices[1] << 8));
				material_index >>= (int)bit_pos;
				material_index &= material_index_mask;
				out_indices[0] = (uint8)material_index;

				// Go to the next index
				bit_pos += mNumBitsPerMaterialIndex;
				in_indices = in_indices.Slice((int)(bit_pos >> 3));
				bit_pos &= 0b111;
				out_indices = out_indices.Slice(1);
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
	public bool SetMaterials(uint inX, uint inY, uint inSizeX, uint inSizeY, ReadOnlySpan<uint8> inMaterials, int inMaterialsStart, nint inMaterialsStride, PhysicsMaterialList inMaterialList, TempAllocator inAllocator)
	{
		if (inSizeX == 0 || inSizeY == 0)
			return true;

		JPH.Assert(inX < mSampleCount && inY < mSampleCount);
		JPH.Assert(inX + inSizeX < mSampleCount && inY + inSizeY < mSampleCount);

		// Remap materials
		uint material_remap_table_size = (uint)(inMaterialList != null ? inMaterialList.Count : mMaterials.Count);
		uint8* material_remap_table = (uint8*)inAllocator.Allocate(material_remap_table_size);
		try
		{
			if (inMaterialList != null)
			{
				// Conservatively reserve more space if the incoming material list is bigger
				if (inMaterialList.Count > mMaterials.Count)
					mMaterials.EnsureCapacity(inMaterialList.Count);

				// Create a remap table
				uint8* remap_entry = material_remap_table;
				foreach (PhysicsMaterial material in inMaterialList)
				{
					// Try to find it in the existing list
					int it = mMaterials.IndexOf(material);
					if (it != -1)
					{
						// Found it, calculate index
						*remap_entry = (uint8)it;
					}
					else
					{
						// Not found, add it
						if (mMaterials.Count >= 256)
						{
							// We can't have more than 256 materials since we use uint8 as indices
							return false;
						}
						*remap_entry = (uint8)mMaterials.Count;
						mMaterials.Add(material);
					}
					++remap_entry;
				}
			}
			else
			{
				// No remapping
				for (uint i = 0; i < material_remap_table_size; ++i)
					material_remap_table[i] = (uint8)i;
			}

			if (mMaterials.Count == 1)
			{
				// Only 1 material, we don't need to store the material indices
				return true;
			}

			// Check if we need to resize the material indices array
			uint count_min_1 = mSampleCount - 1;
			uint32 new_bits_per_material_index = 32 - CountLeadingZeros((uint32)mMaterials.Count - 1);
			JPH.Assert(mNumBitsPerMaterialIndex <= 8 && new_bits_per_material_index <= 8);
			if (new_bits_per_material_index > mNumBitsPerMaterialIndex)
			{
				// Resize the material indices array
				mMaterialIndices.Resize((int)(((Square(count_min_1) * new_bits_per_material_index + 7) >> 3) + 1), (uint8)0); // Add 1 byte so we don't read out of bounds when reading an uint16

				// Calculate old and new mask
				uint16 old_material_index_mask = (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);
				uint16 new_material_index_mask = (uint16)((1 << (int)new_bits_per_material_index) - 1);

				// Loop through the array backwards to avoid overwriting data
				Span<uint8> material_indices = CollectionsMarshal.AsSpan(mMaterialIndices);
				int in_bit_pos = (int)((count_min_1 * count_min_1 - 1) * mNumBitsPerMaterialIndex);
				int in_indices = in_bit_pos >> 3;
				in_bit_pos &= 0b111;
				int out_bit_pos = (int)((count_min_1 * count_min_1 - 1) * new_bits_per_material_index);
				int out_indices = out_bit_pos >> 3;
				out_bit_pos &= 0b111;

				while (out_indices >= 0)
				{
					// Read the material index
					uint16 material_index = (uint16)((uint16)material_indices[in_indices] + (uint16)((uint16)material_indices[in_indices + 1] << 8));
					material_index >>= in_bit_pos;
					material_index &= old_material_index_mask;

					// Write the material index
					uint16 output_data = (uint16)((uint16)material_indices[out_indices] + (uint16)((uint16)material_indices[out_indices + 1] << 8));
					output_data &= (uint16)~(new_material_index_mask << out_bit_pos);
					output_data |= (uint16)(material_index << out_bit_pos);
					material_indices[out_indices] = (uint8)output_data;
					material_indices[out_indices + 1] = (uint8)(output_data >> 8);

					// Go to the previous index
					in_bit_pos -= (int)mNumBitsPerMaterialIndex;
					in_indices += in_bit_pos >> 3;
					in_bit_pos &= 0b111;
					out_bit_pos -= (int)new_bits_per_material_index;
					out_indices += out_bit_pos >> 3;
					out_bit_pos &= 0b111;
				}

				// Accept the new bits per material index
				mNumBitsPerMaterialIndex = new_bits_per_material_index;
			}

			uint16 material_index_mask = (uint16)((1 << (int)mNumBitsPerMaterialIndex) - 1);
			for (uint y = 0; y < inSizeY; ++y)
			{
				// Calculate input position
				ReadOnlySpan<uint8> in_indices = inMaterials.Slice((int)(inMaterialsStart + (nint)y * inMaterialsStride));

				// Calculate output position
				uint bit_pos = (inX + (inY + y) * count_min_1) * mNumBitsPerMaterialIndex;
				Span<uint8> out_indices = CollectionsMarshal.AsSpan(mMaterialIndices).Slice((int)(bit_pos >> 3));
				bit_pos &= 0b111;

				for (uint x = 0; x < inSizeX; ++x)
				{
					// Update material
					uint16 output_data = (uint16)((uint16)out_indices[0] + (uint16)((uint16)out_indices[1] << 8));
					output_data &= (uint16)~(material_index_mask << (int)bit_pos);
					output_data |= (uint16)(material_remap_table[in_indices[0]] << (int)bit_pos);
					out_indices[0] = (uint8)output_data;
					out_indices[1] = (uint8)(output_data >> 8);

					// Go to the next index
					in_indices = in_indices.Slice(1);
					bit_pos += mNumBitsPerMaterialIndex;
					out_indices = out_indices.Slice((int)(bit_pos >> 3));
					bit_pos &= 0b111;
				}
			}

			return true;
		}
		finally
		{
			inAllocator.Free(material_remap_table, material_remap_table_size);
		}
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mOffset);
		inStream.Write(mScale);
		inStream.Write(mSampleCount);
		inStream.Write(mBlockSize);
		inStream.Write(mBitsPerSample);
		inStream.Write(mMinSample);
		inStream.Write(mMaxSample);
		inStream.Write(mMaterialIndices);
		inStream.Write(mNumBitsPerMaterialIndex);

		if (mRangeBlocks != null)
		{
			inStream.Write(true);
			inStream.WriteBytes(new ReadOnlySpan<uint8>(mRangeBlocks, (int)(mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + mHeightSamplesSize + mActiveEdgesSize)));
		}
		else
		{
			inStream.Write(false);
		}
	}

	public override void SaveMaterialState(PhysicsMaterialList outMaterials)
	{
		outMaterials.Clear();
		outMaterials.AddRange(mMaterials);
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> inMaterials)
	{
		mMaterials.Assign(inMaterials);
	}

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
	public override float GetVolume() { return 0; }

#if JPH_DEBUG_RENDERER
	// Settings
	public static bool sDrawTriangleOutlines = false;
#endif // JPH_DEBUG_RENDERER

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.HeightField);
		f.mConstruct = () => { return new HeightFieldShape(); };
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
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mOffset);
		inStream.Read(ref mScale);
		inStream.Read(ref mSampleCount);
		inStream.Read(ref mBlockSize);
		inStream.Read(ref mBitsPerSample);
		inStream.Read(ref mMinSample);
		inStream.Read(ref mMaxSample);
		inStream.Read(ref mMaterialIndices);
		inStream.Read(ref mNumBitsPerMaterialIndex);

		// We don't have the exact number of reserved materials anymore, but ensure that our array is big enough
		// TODO: Next time when we bump the binary serialization format of this class we should store the capacity and allocate the right amount, for now we accept a little bit of waste
		mMaterials.EnsureCapacity((int)((size_t)1 << (int)mNumBitsPerMaterialIndex));

		CacheValues();

		bool has_heights = false;
		inStream.Read(ref has_heights);
		if (has_heights)
		{
			AllocateBuffers();
			inStream.ReadBytes(new Span<uint8>(mRangeBlocks, (int)(mRangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + mHeightSamplesSize + mActiveEdgesSize)));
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
		public void Init(HeightFieldShape inShape)
		{
			mShape = inShape;
			mTop = 0;

			// static_assert(std::size(sGridOffsets) == cNumBitsXY + 1, "Offsets array is not long enough");

			// Construct root stack entry
			mPropertiesStack[0] = 0; // level: 0, x: 0, y: 0
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void WalkHeightField<Visitor>(ref Visitor ioVisitor, scoped Span<Vec3> vertices, scoped Span<bool> no_collision) where Visitor : IHeightFieldVisitor, allows ref struct
		{
			// Early out if there's no collision
			if (mShape.mHeightSamplesSize == 0)
				return;

			// Assert that an inside-out bounding box does not collide
#if JPH_ENABLE_ASSERTS
			UVec4 dummy = UVec4.sReplicate(0);
			JPH.Assert(ioVisitor.VisitRangeBlock(Vec4.sReplicate(-1.0e6f), Vec4.sReplicate(1.0e6f), Vec4.sReplicate(-1.0e6f), Vec4.sReplicate(1.0e6f), Vec4.sReplicate(-1.0e6f), Vec4.sReplicate(1.0e6f), ref dummy, 0) == 0);
#endif

			// Precalculate values relating to sample count
			uint32 sample_count = mShape.mSampleCount;
			UVec4 sample_count_min_1 = UVec4.sReplicate(sample_count - 1);

			// Precalculate values relating to block size
			uint32 block_size = mShape.mBlockSize;
			uint32 block_size_plus_1 = block_size + 1;
			uint num_blocks = mShape.GetNumBlocks();
			uint num_blocks_min_1 = num_blocks - 1;
			uint max_level = HeightFieldShape.sGetMaxLevel(num_blocks);
			uint32 max_stride = (num_blocks + 1) >> 1;

			// Precalculate range block offset and stride for GetBlockOffsetAndScale
			uint range_block_offset, range_block_stride;
			sGetRangeBlockOffsetAndStride(num_blocks, max_level, out range_block_offset, out range_block_stride);

			// Port: the space for vertices and 'no collision' flags is allocated by the caller (see GetWalkArraySize), a method with localloc is never inlined

			// Port: the buffers are indexed through references, the bounds were checked once by the caller's GetWalkArraySize and the indices below stay inside it (asserted)
			JPH.Assert(vertices.Length >= (int)(block_size_plus_1 * block_size_plus_1) && no_collision.Length >= (int)(block_size_plus_1 * block_size_plus_1));
			ref Vec3 vertices0 = ref MemoryMarshal.GetReference(vertices);
			ref bool no_collision0 = ref MemoryMarshal.GetReference(no_collision);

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
				uint32 properties_top = mPropertiesStack[mTop];
				uint32 x = properties_top & cMaskBitsXY;
				uint32 y = (properties_top >> (int)cNumBitsXY) & cMaskBitsXY;
				uint32 level = properties_top >> (int)cLevelShift;

				if (level >= max_level)
				{
					// Determine actual range of samples (minus one because we eventually want to iterate over the triangles, not the samples)
					uint32 min_x = x * block_size;
					uint32 max_x = min_x + block_size;
					uint32 min_y = y * block_size;
					uint32 max_y = min_y + block_size;

					// Decompress vertices of block at (x, y)
					int dst_vertex = 0;
					int dst_no_collision = 0;
					float block_offset, block_scale;
					mShape.GetBlockOffsetAndScale(x, y, range_block_offset, range_block_stride, out block_offset, out block_scale);
					for (uint32 v_y = min_y; v_y < max_y; ++v_y)
					{
						for (uint32 v_x = min_x; v_x < max_x; ++v_x)
						{
							Unsafe.Add(ref vertices0, dst_vertex) = mShape.GetPosition(v_x, v_y, block_offset, block_scale, out Unsafe.Add(ref no_collision0, dst_no_collision));
							++dst_vertex;
							++dst_no_collision;
						}

						// Skip last column, these values come from a different block
						++dst_vertex;
						++dst_no_collision;
					}

					// Decompress block (x + 1, y)
					uint32 max_x_decrement = 0;
					if (x < num_blocks_min_1)
					{
						dst_vertex = (int)block_size;
						dst_no_collision = (int)block_size;
						mShape.GetBlockOffsetAndScale(x + 1, y, range_block_offset, range_block_stride, out block_offset, out block_scale);
						for (uint32 v_y = min_y; v_y < max_y; ++v_y)
						{
							Unsafe.Add(ref vertices0, dst_vertex) = mShape.GetPosition(max_x, v_y, block_offset, block_scale, out Unsafe.Add(ref no_collision0, dst_no_collision));
							dst_vertex += (int)block_size_plus_1;
							dst_no_collision += (int)block_size_plus_1;
						}
					}
					else
						max_x_decrement = 1; // We don't have a next block, one less triangle to test

					// Decompress block (x, y + 1)
					if (y < num_blocks_min_1)
					{
						uint start = block_size * block_size_plus_1;
						dst_vertex = (int)start;
						dst_no_collision = (int)start;
						mShape.GetBlockOffsetAndScale(x, y + 1, range_block_offset, range_block_stride, out block_offset, out block_scale);
						for (uint32 v_x = min_x; v_x < max_x; ++v_x)
						{
							Unsafe.Add(ref vertices0, dst_vertex) = mShape.GetPosition(v_x, max_y, block_offset, block_scale, out Unsafe.Add(ref no_collision0, dst_no_collision));
							++dst_vertex;
							++dst_no_collision;
						}

						// Decompress single sample of block at (x + 1, y + 1)
						if (x < num_blocks_min_1)
						{
							mShape.GetBlockOffsetAndScale(x + 1, y + 1, range_block_offset, range_block_stride, out block_offset, out block_scale);
							Unsafe.Add(ref vertices0, dst_vertex) = mShape.GetPosition(max_x, max_y, block_offset, block_scale, out Unsafe.Add(ref no_collision0, dst_no_collision));
						}
					}
					else
						--max_y; // We don't have a next block, one less triangle to test

					// Update max_x (we've been using it so we couldn't update it earlier)
					max_x -= max_x_decrement;

					// We're going to divide the vertices in 4 blocks to do one more runtime sub-division, calculate the ranges of those blocks
					uint32 half_block_size = block_size >> 1;
					uint32 block_size_x = max_x - min_x - half_block_size;
					uint32 block_size_y = max_y - min_y - half_block_size;
					// Port: the four ranges are computed from the block index where used instead of held in a stack array (bit 0 selects the right half in x, bit 1 the lower half in y)
					

					// Calculate the min and max of each of the blocks
					Mat44 block_min, block_max;
					Unsafe.SkipInit(out block_min); // Port: every column is written by the loop below, the source leaves them uninitialised
					Unsafe.SkipInit(out block_max);
					for (int block = 0; block < 4; ++block)
					{
						// Get the range for this block
						bool right = (block & 1) != 0, lower = (block & 2) != 0;
						uint32 start = (right ? half_block_size : 0) + (lower ? half_block_size : 0) * block_size_plus_1;
						uint32 size_x_plus_1 = (right ? block_size_x : half_block_size) + 1;
						uint32 size_y_plus_1 = (lower ? block_size_y : half_block_size) + 1;

						// Calculate where to start reading
						int src_vertex = (int)start;
						int src_no_collision = (int)start;
						uint32 stride = block_size_plus_1 - size_x_plus_1;

						// Start range with a very large inside-out box
						Vec3 value_min = Vec3.sReplicate(cLargeFloat);
						Vec3 value_max = Vec3.sReplicate(-cLargeFloat);

						// Loop over the samples to determine the min and max of this block
						for (uint32 block_y = 0; block_y < size_y_plus_1; ++block_y)
						{
							for (uint32 block_x = 0; block_x < size_x_plus_1; ++block_x)
							{
								if (!Unsafe.Add(ref no_collision0, src_no_collision))
								{
									value_min = Vec3.sMin(value_min, Unsafe.Add(ref vertices0, src_vertex));
									value_max = Vec3.sMax(value_max, Unsafe.Add(ref vertices0, src_vertex));
								}
								++src_vertex;
								++src_no_collision;
							}
							src_vertex += (int)stride;
							src_no_collision += (int)stride;
						}
						block_min.SetColumn4((uint)block, new Vec4(value_min));
						block_max.SetColumn4((uint)block, new Vec4(value_max));
					}


					// Transpose so we have the mins and maxes of each of the blocks in rows instead of columns
					Mat44 transposed_min = block_min.Transposed();
					Mat44 transposed_max = block_max.Transposed();

					// Check which blocks collide
					// Note: At this point we don't use our own stack but we do allow the visitor to use its own stack
					// to store collision distances so that we can still early out when no closer hits have been found.
					UVec4 colliding_blocks = new UVec4(0, 1, 2, 3);
					int num_results = ioVisitor.VisitRangeBlock(transposed_min.GetColumn4(0), transposed_min.GetColumn4(1), transposed_min.GetColumn4(2), transposed_max.GetColumn4(0), transposed_max.GetColumn4(1), transposed_max.GetColumn4(2), ref colliding_blocks, mTop);

					// Loop through the results backwards (closest first)
					int result = num_results - 1;
					while (result >= 0)
					{
						// Calculate the min and max of this block
						uint32 block = colliding_blocks[(uint)result];
						bool right = (block & 1) != 0, lower = (block & 2) != 0;
						uint32 block_min_x = min_x + (right ? half_block_size : 0);
						uint32 block_max_x = block_min_x + (right ? block_size_x : half_block_size);
						uint32 block_min_y = min_y + (lower ? half_block_size : 0);
						uint32 block_max_y = block_min_y + (lower ? block_size_y : half_block_size);

						// Loop triangles
						for (uint32 v_y = block_min_y; v_y < block_max_y; ++v_y)
							for (uint32 v_x = block_min_x; v_x < block_max_x; ++v_x)
							{
								// Get first vertex
								int offset = (int)((v_y - min_y) * block_size_plus_1 + (v_x - min_x));
								ref Vec3 start_vertex0 = ref Unsafe.Add(ref vertices0, offset);
								ref bool start_no_collision0 = ref Unsafe.Add(ref no_collision0, offset);

								// Check if vertices shared by both triangles have collision
								if (!start_no_collision0 && !Unsafe.Add(ref start_no_collision0, (int)block_size_plus_1 + 1))
								{
									// Loop 2 triangles
									for (uint t = 0; t < 2; ++t)
									{
										// Determine triangle vertices
										Vec3 v0, v1, v2;
										if (t == 0)
										{
											// Check third vertex
											if (Unsafe.Add(ref start_no_collision0, (int)block_size_plus_1))
												continue;

											// Get vertices for triangle
											v0 = start_vertex0;
											v1 = Unsafe.Add(ref start_vertex0, (int)block_size_plus_1);
											v2 = Unsafe.Add(ref start_vertex0, (int)block_size_plus_1 + 1);
										}
										else
										{
											// Check third vertex
											if (Unsafe.Add(ref start_no_collision0, 1))
												continue;

											// Get vertices for triangle
											v0 = start_vertex0;
											v1 = Unsafe.Add(ref start_vertex0, (int)block_size_plus_1 + 1);
											v2 = Unsafe.Add(ref start_vertex0, 1);
										}


										// Call visitor
										ioVisitor.VisitTriangle(v_x, v_y, t, v0, v1, v2);

										// Check if we're done
										if (ioVisitor.ShouldAbort())
											return;
									}
								}
							}

						// Fetch next block until we find one that the visitor wants to see
						do
							--result;
						while (result >= 0 && !ioVisitor.ShouldVisitRangeBlock(mTop + result));
					}
				}
				else
				{
					// Visit child grid
					uint32 stride = ((1U << (int)level) < max_stride ? (1U << (int)level) : max_stride); // At the most detailed level we store a non-power of 2 number of blocks
					uint32 offset = sGridOffsets[level] + stride * y + x;

					// Decode min/max height
					JPH.Assert(offset < mShape.mRangeBlocksSize);
					UVec4 block = UVec4.sLoadInt4Aligned(new ReadOnlySpan<uint32>((uint32*)&mShape.mRangeBlocks[offset], 4));
					Vec4 block_min = block.Expand4Uint16Lo().ToFloat();
					Vec4 block_max = block.Expand4Uint16Hi().ToFloat();
					Vec4 bounds_miny = oy + sy * block_min;
					Vec4 bounds_maxy = oy + sy * block_max;

					// A child without collision has an inside-out range (this includes the padding blocks beyond the edge of the height field
					// that we get because the grid is built as if the number of blocks were a power of 2). On an (almost) flat height field
					// sy is so small that oy + sy * block_min can round to oy, which makes the range look valid. Make sure the visitor rejects these children.
					UVec4 inside_out = Vec4.sGreater(block_min, block_max);
					bounds_miny = Vec4.sSelect(bounds_miny, Vec4.sReplicate(cLargeFloat), inside_out);
					bounds_maxy = Vec4.sSelect(bounds_maxy, Vec4.sReplicate(-cLargeFloat), inside_out);

					// Calculate size of one cell at this grid level
					UVec4 internal_cell_size = UVec4.sReplicate(block_size << (int)(max_level - level - 1)); // subtract 1 from level because we have an internal grid of 2x2

					// Calculate min/max x and z
					UVec4 two_x = UVec4.sReplicate(2 * x); // multiply by two because we have an internal grid of 2x2
					Vec4 bounds_minx = ox + sx * (internal_cell_size * (two_x + new UVec4(0, 1, 0, 1))).ToFloat();
					Vec4 bounds_maxx = ox + sx * UVec4.sMin(internal_cell_size * (two_x + new UVec4(1, 2, 1, 2)), sample_count_min_1).ToFloat();

					UVec4 two_y = UVec4.sReplicate(2 * y);
					Vec4 bounds_minz = oz + sz * (internal_cell_size * (two_y + new UVec4(0, 0, 1, 1))).ToFloat();
					Vec4 bounds_maxz = oz + sz * UVec4.sMin(internal_cell_size * (two_y + new UVec4(1, 1, 2, 2)), sample_count_min_1).ToFloat();

					// Calculate properties of child blocks
					UVec4 properties = UVec4.sReplicate(((level + 1) << (int)cLevelShift) + (y << (int)(cNumBitsXY + 1)) + (x << 1)) + new UVec4(0, 1, 1 << (int)cNumBitsXY, (1 << (int)cNumBitsXY) + 1);


					// Check which sub nodes to visit
					int num_results = ioVisitor.VisitRangeBlock(bounds_minx, bounds_miny, bounds_minz, bounds_maxx, bounds_maxy, bounds_maxz, ref properties, mTop);

					// Push them onto the stack
					JPH.Assert(mTop + 4 < cStackSize);
					properties.StoreInt4(((Span<uint32>)mPropertiesStack).Slice(mTop, 4));
					mTop += num_results;
				}

				// Check if we're done
				if (ioVisitor.ShouldAbort())
					return;

				// Fetch next node until we find one that the visitor wants to see
				do
					--mTop;
				while (mTop >= 0 && !ioVisitor.ShouldVisitRangeBlock(mTop));
			}
			while (mTop >= 0);
		}

		// This can be used to have the visitor early out (ioVisitor.ShouldAbort() returns true) and later continue again (call WalkHeightField() again)
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool IsDoneWalking()
		{
			return mTop < 0;
		}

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

		public HSGetTrianglesContext(HeightFieldShape inShape, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
		{
			mDecodeCtx = new DecodingContext();
			mDecodeCtx.Init(inShape);
			mShape = inShape;
			mLocalBox = new OrientedBox(Mat44.sInverseRotationTranslation(inRotation, inPositionCOM), inBox);
			mHeightFieldScale = inScale;
			mLocalToWorld = Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(inScale);
			mIsInsideOut = ScaleHelpers.IsInsideOut(inScale);
		}

		public bool ShouldAbort()
		{
			return mShouldAbort;
		}

		public bool ShouldVisitRangeBlock(int inStackTop)
		{
			return true;
		}

		public int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Start counting triangles again
			mCurrentTriangle = 0;

			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mHeightFieldScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.sAnd(collides, Vec4.sLessOrEqual(inBoundsMinY, inBoundsMaxY));

			return CountAndSortTrues(collides, ref ioProperties);
		}

		public void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Index of this triangle within the block that is being visited
			int current_triangle = mCurrentTriangle++;

			// When continuing an aborted walk, the walk restarts at the block that we aborted in. Skip the triangles of this block that we already returned.
			if (current_triangle < mFirstTriangle)
				return;
			mFirstTriangle = 0;

			// When the buffer is full and we cannot process the triangles, abort the height field walk. The next time GetTrianglesNext is called we will continue here.
			if (mNumTrianglesFound + 1 > mMaxTrianglesRequested)
			{
				mFirstTriangle = current_triangle;
				mShouldAbort = true;
				return;
			}

			// Store vertices as Float3
			if (mIsInsideOut)
			{
				// Reverse vertices
				(mLocalToWorld * inV0).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * inV2).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * inV1).StoreFloat3(out *mTriangleVertices++);
			}
			else
			{
				// Normal scale
				(mLocalToWorld * inV0).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * inV1).StoreFloat3(out *mTriangleVertices++);
				(mLocalToWorld * inV2).StoreFloat3(out *mTriangleVertices++);
			}

			// Decode material
			if (!mMaterials.IsEmpty)
			{
				mMaterials.Span[0] = mShape.GetMaterial(inX, inY);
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
	private void CacheValues()
	{
		mSampleMask = (uint16)(((uint32)1 << mBitsPerSample) - 1);
	}

	/// <summary>
	/// Allocate the mRangeBlocks, mHeightSamples and mActiveEdges buffers as a single data block
	/// </summary>
	private void AllocateBuffers()
	{
		uint num_blocks = GetNumBlocks();
		uint max_stride = (num_blocks + 1) >> 1;
		mRangeBlocksSize = sGridOffsets[sGetMaxLevel(num_blocks) - 1] + Square(max_stride);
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
	private void CalculateActiveEdges(uint inX, uint inY, uint inSizeX, uint inSizeY, ReadOnlySpan<float> inHeights, int inHeightsStart, uint inHeightsStartX, uint inHeightsStartY, nint inHeightsStride, float inHeightsScale, float inActiveEdgeCosThresholdAngle, TempAllocator inAllocator)
	{
		// Limit the block size so we don't allocate more than 64K memory from the temp allocator
		uint block_size_x = (44u < inSizeX ? 44u : inSizeX);
		uint block_size_y = (44u < inSizeY ? 44u : inSizeY);

		// Allocate temporary buffer for normals
		uint normals_size = 2 * (block_size_x + 1) * (block_size_y + 1) * (uint)sizeof(Vec3);
		Vec3* normals = (Vec3*)inAllocator.Allocate(normals_size);
		try
		{
			// Update the edges in blocks
			for (uint block_y = 0; block_y < inSizeY; block_y += block_size_y)
				for (uint block_x = 0; block_x < inSizeX; block_x += block_size_x)
				{
					// Calculate the bottom right corner of the block
					uint block_x_end = (inSizeX < (block_x + block_size_x) ? inSizeX : (block_x + block_size_x));
					uint block_y_end = (inSizeY < (block_y + block_size_y) ? inSizeY : (block_y + block_size_y));

					// If we're not at the first block in x, we need one extra column of normals to the left
					uint normals_x_start, normals_x_skip;
					if (block_x > 0)
					{
						normals_x_start = block_x - 1;
						normals_x_skip = 2; // We need to skip over that extra column
					}
					else
					{
						normals_x_start = 0;
						normals_x_skip = 0;
					}

					// If we're not at the last block in y, we need one extra row of normals at the bottom
					uint normals_y_end = block_y_end < inSizeY ? block_y_end + 1 : inSizeY;

					// Calculate triangle normals and make normals zero for triangles that are missing
					Vec3* out_normal = normals;
					for (uint y = block_y; y < normals_y_end; ++y)
					{
						for (uint x = normals_x_start; x < block_x_end; ++x)
						{
							// Get height on diagonal
							int height_samples = (int)(inHeightsStart + (nint)(inY - inHeightsStartY + y) * inHeightsStride + (nint)(inX - inHeightsStartX + x));
							float x1y1_h = inHeights[height_samples];
							float x2y2_h = inHeights[height_samples + (int)(inHeightsStride + 1)];
							if (x1y1_h != cNoCollisionValue && x2y2_h != cNoCollisionValue)
							{
								// Calculate normal for lower left triangle (e.g. T1A)
								float x1y2_h = inHeights[height_samples + (int)inHeightsStride];
								if (x1y2_h != cNoCollisionValue)
								{
									Vec3 x2y2_minus_x1y2 = new Vec3(mScale.GetX(), inHeightsScale * (x2y2_h - x1y2_h), 0);
									Vec3 x1y1_minus_x1y2 = new Vec3(0, inHeightsScale * (x1y1_h - x1y2_h), -mScale.GetZ());
									out_normal[0] = x2y2_minus_x1y2.Cross(x1y1_minus_x1y2).Normalized();
								}
								else
									out_normal[0] = Vec3.sZero();

								// Calculate normal for upper right triangle (e.g. T1B)
								float x2y1_h = inHeights[height_samples + 1];
								if (x2y1_h != cNoCollisionValue)
								{
									Vec3 x1y1_minus_x2y1 = new Vec3(-mScale.GetX(), inHeightsScale * (x1y1_h - x2y1_h), 0);
									Vec3 x2y2_minus_x2y1 = new Vec3(0, inHeightsScale * (x2y2_h - x2y1_h), mScale.GetZ());
									out_normal[1] = x1y1_minus_x2y1.Cross(x2y2_minus_x2y1).Normalized();
								}
								else
									out_normal[1] = Vec3.sZero();
							}
							else
							{
								out_normal[0] = Vec3.sZero();
								out_normal[1] = Vec3.sZero();
							}

							out_normal += 2;
						}
					}

					// Number of vectors to skip to get to the next row of normals
					uint normals_pitch = 2 * (block_x_end - normals_x_start);

					// Calculate active edges
					Vec3* in_normal = normals;
					uint global_bit_pos = 3 * ((inY + block_y) * (mSampleCount - 1) + (inX + block_x));
					for (uint y = block_y; y < block_y_end; ++y)
					{
						in_normal += normals_x_skip; // If we have an extra column to the left, skip it here, we'll read it with in_normal[-1] below

						for (uint x = block_x; x < block_x_end; ++x)
						{
							// Get vertex heights
							int height_samples = (int)(inHeightsStart + (nint)(inY - inHeightsStartY + y) * inHeightsStride + (nint)(inX - inHeightsStartX + x));
							float x1y1_h = inHeights[height_samples];
							float x1y2_h = inHeights[height_samples + (int)inHeightsStride];
							float x2y2_h = inHeights[height_samples + (int)(inHeightsStride + 1)];
							bool x1y1_valid = x1y1_h != cNoCollisionValue;
							bool x1y2_valid = x1y2_h != cNoCollisionValue;
							bool x2y2_valid = x2y2_h != cNoCollisionValue;

							// Calculate the edge flags (3 bits)
							// See diagram in the next function for the edge numbering
							uint16 edge_mask = 0b111;
							uint16 edge_flags = 0;

							// Edge 0
							if (x == 0)
								edge_mask &= 0b110; // We need normal x - 1 which we didn't calculate, don't update this edge
							else if (x1y1_valid && x1y2_valid)
							{
								Vec3 edge0_direction = new Vec3(0, inHeightsScale * (x1y2_h - x1y1_h), mScale.GetZ());
								if (ActiveEdges.IsEdgeActive(in_normal[0], in_normal[-1], edge0_direction, inActiveEdgeCosThresholdAngle))
									edge_flags |= 0b001;
							}

							// Edge 1
							if (y == inSizeY - 1)
								edge_mask &= 0b101; // We need normal y + 1 which we didn't calculate, don't update this edge
							else if (x1y2_valid && x2y2_valid)
							{
								Vec3 edge1_direction = new Vec3(mScale.GetX(), inHeightsScale * (x2y2_h - x1y2_h), 0);
								if (ActiveEdges.IsEdgeActive(in_normal[0], in_normal[normals_pitch + 1], edge1_direction, inActiveEdgeCosThresholdAngle))
									edge_flags |= 0b010;
							}

							// Edge 2
							if (x1y1_valid && x2y2_valid)
							{
								Vec3 edge2_direction = new Vec3(-mScale.GetX(), inHeightsScale * (x1y1_h - x2y2_h), -mScale.GetZ());
								if (ActiveEdges.IsEdgeActive(in_normal[0], in_normal[1], edge2_direction, inActiveEdgeCosThresholdAngle))
									edge_flags |= 0b100;
							}

							// Store the edge flags in the array
							uint byte_pos = global_bit_pos >> 3;
							uint bit_pos = global_bit_pos & 0b111;
							JPH.Assert(byte_pos < mActiveEdgesSize);
							uint8* edge_flags_ptr = &mActiveEdges[byte_pos];
							uint16 combined_edge_flags = (uint16)((uint16)edge_flags_ptr[0] | (uint16)((uint16)edge_flags_ptr[1] << 8));
							combined_edge_flags &= (uint16)~(edge_mask << (int)bit_pos);
							combined_edge_flags |= (uint16)(edge_flags << (int)bit_pos);
							edge_flags_ptr[0] = (uint8)combined_edge_flags;
							edge_flags_ptr[1] = (uint8)(combined_edge_flags >> 8);

							in_normal += 2;
							global_bit_pos += 3;
						}

						global_bit_pos += 3 * (mSampleCount - 1 - (block_x_end - block_x));
					}
				}
		}
		finally
		{
			inAllocator.Free(normals, normals_size);
		}
	}

	/// <summary>
	/// Calculate bit mask for all active edges in the heightfield
	/// </summary>
	private void CalculateActiveEdges(HeightFieldShapeSettings inSettings)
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
		TempAllocatorMalloc allocator = new TempAllocatorMalloc();
		CalculateActiveEdges(0, 0, inSettings.mSampleCount - 1, inSettings.mSampleCount - 1, CollectionsMarshal.AsSpan(inSettings.mHeightSamples), 0, 0, 0, (nint)inSettings.mSampleCount, inSettings.mScale.GetY(), inSettings.mActiveEdgeCosThresholdAngle, allocator);
	}

	/// <summary>
	/// Store material indices in the least amount of bits per index possible
	/// </summary>
	private void StoreMaterialIndices(HeightFieldShapeSettings inSettings)
	{
		// We need to account for any rounding of the sample count to the nearest block size
		uint in_count_min_1 = inSettings.mSampleCount - 1;
		uint out_count_min_1 = mSampleCount - 1;

		mNumBitsPerMaterialIndex = 32 - CountLeadingZeros(((uint32)mMaterials.Count < inSettings.mMaterialsCapacity ? inSettings.mMaterialsCapacity : (uint32)mMaterials.Count) - 1);
		mMaterialIndices.Resize((int)(((Square(out_count_min_1) * mNumBitsPerMaterialIndex + 7) >> 3) + 1), (uint8)0); // Add 1 byte so we don't read out of bounds when reading an uint16

		if (mMaterials.Count > 1)
			for (uint y = 0; y < out_count_min_1; ++y)
				for (uint x = 0; x < out_count_min_1; ++x)
				{
					// Read material
					uint16 material_index = x < in_count_min_1 && y < in_count_min_1 ? (uint16)inSettings.mMaterialIndices[(int)(x + y * in_count_min_1)] : (uint16)0;

					// Calculate byte and bit position where the material index needs to go
					uint sample_pos = x + y * out_count_min_1;
					uint bit_pos = sample_pos * mNumBitsPerMaterialIndex;
					uint byte_pos = bit_pos >> 3;
					bit_pos &= 0b111;

					// Write the material index
					material_index <<= (int)bit_pos;
					JPH.Assert(byte_pos + 1 < mMaterialIndices.Count);
					mMaterialIndices[(int)byte_pos] |= (uint8)material_index;
					mMaterialIndices[(int)(byte_pos + 1)] |= (uint8)(material_index >> 8);
				}
	}

	/// <summary>
	/// Get the amount of horizontal/vertical blocks
	/// </summary>
	private uint GetNumBlocks() { return mSampleCount / mBlockSize; }

	/// <summary>
	/// Get the maximum level (amount of grids) of the tree
	/// </summary>
	private static uint sGetMaxLevel(uint inNumBlocks) { return 32 - CountLeadingZeros(inNumBlocks - 1); }

	/// <summary>
	/// Get the range block offset and stride for GetBlockOffsetAndScale
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void sGetRangeBlockOffsetAndStride(uint inNumBlocks, uint inMaxLevel, out uint outRangeBlockOffset, out uint outRangeBlockStride)
	{
		outRangeBlockOffset = sGridOffsets[inMaxLevel - 1];
		outRangeBlockStride = (inNumBlocks + 1) >> 1;
	}

	/// <summary>
	/// For block (inBlockX, inBlockY) get the offset and scale needed to decode a uint8 height sample to a uint16
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void GetBlockOffsetAndScale(uint inBlockX, uint inBlockY, uint inRangeBlockOffset, uint inRangeBlockStride, out float outBlockOffset, out float outBlockScale)
	{
		JPH.Assert(inBlockX < GetNumBlocks() && inBlockY < GetNumBlocks());

		// Convert to location of range block
		uint rbx = inBlockX >> 1;
		uint rby = inBlockY >> 1;
		uint n = ((inBlockY & 1) << 1) + (inBlockX & 1);

		// Calculate offset and scale
		uint offset = inRangeBlockOffset + rby * inRangeBlockStride + rbx;
		JPH.Assert(offset < mRangeBlocksSize);
		ref readonly RangeBlock block = ref mRangeBlocks[offset];
		outBlockOffset = (float)block.mMin[(int)n];
		outBlockScale = (float)(block.mMax[(int)n] - block.mMin[(int)n]) / (float)mSampleMask;
	}

	/// <summary>
	/// Get the height sample at position (inX, inY)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private uint16 GetHeightSample(uint inX, uint inY)
	{
		JPH.Assert(inX < mSampleCount);
		JPH.Assert(inY < mSampleCount);

		// Determine bit position of sample
		uint sample = (inY * mSampleCount + inX) * (uint)mBitsPerSample;
		uint byte_pos = sample >> 3;
		uint bit_pos = sample & 0b111;

		// Fetch the height sample value
		JPH.Assert(byte_pos + 2 < mHeightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
		uint8* height_samples = mHeightSamples + byte_pos;
		uint32 height_sample = (uint32)height_samples[0] | ((uint32)height_samples[1] << 8) | ((uint32)height_samples[2] << 16);
		return (uint16)((uint16)(height_sample >> (int)bit_pos) & mSampleMask);
	}

	/// <summary>
	/// Faster version of GetPosition when block offset and scale are already known
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Vec3 GetPosition(uint inX, uint inY, float inBlockOffset, float inBlockScale, out bool outNoCollision)
	{
		// Get quantized value
		uint16 height_sample = GetHeightSample(inX, inY);
		outNoCollision = height_sample == mSampleMask;

		// Add 0.5 to the quantized value to minimize the error (see constructor)
		return mOffset + mScale * new Vec3((float)inX, inBlockOffset + (0.5f + height_sample) * inBlockScale, (float)inY);
	}

	/// <summary>
	/// Determine amount of bits needed to encode sub shape id
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private uint GetSubShapeIDBits()
	{
		// Need to store X, Y and 1 extra bit to specify the triangle number in the quad
		return 2 * (32 - CountLeadingZeros(mSampleCount - 1)) + 1;
	}

	/// <summary>
	/// En/decode a sub shape ID. inX and inY specify the coordinate of the triangle. inTriangle == 0 is the lower triangle, inTriangle == 1 is the upper triangle.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private SubShapeID EncodeSubShapeID(in SubShapeIDCreator inCreator, uint inX, uint inY, uint inTriangle)
	{
		return inCreator.PushID((inX + inY * mSampleCount) * 2 + inTriangle, GetSubShapeIDBits()).GetID();
	}

	private void DecodeSubShapeID(in SubShapeID inSubShapeID, out uint outX, out uint outY, out uint outTriangle)
	{
		// Decode sub shape id
		SubShapeID remainder;
		uint32 id = inSubShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty(), "Invalid subshape ID");

		// Get triangle index
		outTriangle = id & 1;
		id >>= 1;

		// Fetch the x and y coordinate
		outX = id % mSampleCount;
		outY = id / mSampleCount;
	}

	/// <summary>
	/// Get the edge flags for a triangle
	/// </summary>
	private uint8 GetEdgeFlags(uint inX, uint inY, uint inTriangle)
	{
		JPH.Assert(inX < mSampleCount - 1 && inY < mSampleCount - 1);

		if (inTriangle == 0)
		{
			// The edge flags for this triangle are directly stored, find the right 3 bits
			uint bit_pos = 3 * (inX + inY * (mSampleCount - 1));
			uint byte_pos = bit_pos >> 3;
			bit_pos &= 0b111;
			JPH.Assert(byte_pos + 1 < mActiveEdgesSize);
			uint8* active_edges = mActiveEdges + byte_pos;
			uint16 edge_flags = (uint16)((uint16)active_edges[0] + (uint16)((uint16)active_edges[1] << 8));
			return (uint8)((uint8)(edge_flags >> (int)bit_pos) & 0b111);
		}
		else
		{
			// We don't store this triangle directly, we need to look at our three neighbours to construct the edge flags
			uint8 edge0 = (uint8)((GetEdgeFlags(inX, inY, 0) & 0b100) != 0 ? 0b001 : 0); // Diagonal edge
			uint8 edge1 = (uint8)(inX == mSampleCount - 2 || (GetEdgeFlags(inX + 1, inY, 0) & 0b001) != 0 ? 0b010 : 0); // Vertical edge
			uint8 edge2 = (uint8)(inY == 0 || (GetEdgeFlags(inX, inY - 1, 0) & 0b010) != 0 ? 0b100 : 0); // Horizontal edge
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
		public void Init(ConvexShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, SubShapeID inSubShapeID1, CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
		{
			mBufferExCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: storage from this thread's pool, released in Dispose
			mBufferIncCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool();
			mCollector = ioCollector;
			mShape1 = inShape1;
			mScale1 = inScale1;
			mScale2 = inScale2;
			mTransform1 = inCenterOfMassTransform1;
			mSubShapeID1 = inSubShapeID1;

			// Get transforms
			Mat44 inverse_transform2 = inCenterOfMassTransform2.InversedRotationTranslation();
			Mat44 transform1_to_2 = inverse_transform2 * inCenterOfMassTransform1;
			mTransform2To1 = transform1_to_2.InversedRotationTranslation();

			// Calculate bounds
			mBoundsOf1 = inShape1.GetLocalBounds().Scaled(inScale1);
			mBoundsOf1.ExpandBy(Vec3.sReplicate(inCollideShapeSettings.mMaxSeparationDistance));
			mBoundsOf1InSpaceOf2 = mBoundsOf1.Transformed(transform1_to_2);	// Convert bounding box of 1 into space of 2

			// Determine if shape 2 is inside out or not
			mScaleSign2 = ScaleHelpers.IsInsideOut(inScale2) ? -1.0f : 1.0f;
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
		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle and transform it to the space of 1
			Vec3 v0 = mTransform2To1 * (mScale2 * inV0);
			Vec3 v1 = mTransform2To1 * (mScale2 * inV1);
			Vec3 v2 = mTransform2To1 * (mScale2 * inV2);

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool back_facing = triangle_normal.Dot(v0) > 0.0f;
			if (mCollideShapeSettings.mBackFaceMode == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Get bounding box for triangle
			AABox triangle_bbox = AABox.sFromTwoPoints(v0, v1);
			triangle_bbox.Encapsulate(v2);

			// Get intersection between triangle and shape box, if there is none, we're done
			if (!triangle_bbox.Overlaps(mBoundsOf1))
				return;

			CollideTriangle(v0, v1, v2, triangle_normal, back_facing, inActiveEdges, inSubShapeID2);
		}

		/// <summary>Port: the part of Collide after the early outs, split out so that the early outs are inlined into the triangle loop and this part is called only for triangles that pass them</summary>
		[MethodImpl(MethodImplOptions.NoInlining)]
		[System.Runtime.CompilerServices.SkipLocalsInit]
		private void CollideTriangle(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, Vec3Arg triangle_normal, bool back_facing, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Create triangle support function
			TriangleConvexSupport triangle = new TriangleConvexSupport(v0, v1, v2);

			// Perform collision detection
			// Note: As we don't remember the penetration axis from the last iteration, and it is likely that the shape (A) we're colliding the triangle (B) against is in front of the triangle,
			// and the penetration axis is the shortest distance along to push B out of collision, we use the inverse of the triangle normal as an initial penetration axis. This has been seen
			// to improve performance by approx. 5% over using a fixed axis like (1, 0, 0).
			bool triangle_degenerate = triangle_normal.IsNearZero();
			Vec3 penetration_axis = triangle_degenerate ? Vec3.sAxisY() : -triangle_normal;
			Vec3 point1, point2;
			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth pen_depth); pen_depth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			EPAPenetrationDepth.EStatus status;

			// Get the support function
			if (mShape1ExCvxRadius == null)
				mShape1ExCvxRadius = mShape1.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref mBufferExCvxRadius, mScale1);

			// Perform GJK step
			float max_separation_distance = mCollideShapeSettings.mMaxSeparationDistance;
			status = pen_depth.GetPenetrationDepthStepGJK(ref mShape1ExCvxRadius, mShape1ExCvxRadius.GetConvexRadius() + max_separation_distance, ref triangle, 0.0f, mCollideShapeSettings.mCollisionTolerance, ref penetration_axis, out point1, out point2);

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
				max_separation_distance = (1.0f < max_separation_distance ? 1.0f : max_separation_distance);

				// Get the support function
				if (mShape1IncCvxRadius == null)
					mShape1IncCvxRadius = mShape1.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref mBufferIncCvxRadius, mScale1);

				// Add convex radius
				AddConvexRadius<ConvexShape.Support> shape1_add_max_separation_distance = new AddConvexRadius<ConvexShape.Support>(mShape1IncCvxRadius, max_separation_distance);

				// Perform EPA step
				if (!pen_depth.GetPenetrationDepthStepEPA(ref shape1_add_max_separation_distance, ref triangle, mCollideShapeSettings.mPenetrationTolerance, out penetration_axis, out point1, out point2))
					return;
			}

			// Check if the penetration is bigger than the early out fraction
			float penetration_depth = (point2 - point1).Length() - max_separation_distance;
			if (-penetration_depth >= mCollector.GetEarlyOutFraction())
				return;

			// Correct point1 for the added separation distance
			float penetration_axis_len = penetration_axis.Length();
			if (penetration_axis_len > 0.0f)
				point1 -= penetration_axis * (max_separation_distance / penetration_axis_len);

			// Check if we have enabled active edge detection
			if (mCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& inActiveEdges != 0b111
				&& !triangle_degenerate) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 active_edge_movement_direction = mTransform1.Multiply3x3Transposed(mCollideShapeSettings.mActiveEdgeMovementDirection);

				// Update the penetration axis to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				penetration_axis = ActiveEdges.FixNormal(v0, v1, v2, back_facing ? triangle_normal : -triangle_normal, inActiveEdges, point2, penetration_axis, active_edge_movement_direction);
			}

			// Convert to world space
			point1 = mTransform1 * point1;
			point2 = mTransform1 * point2;
			Vec3 penetration_axis_world = mTransform1.Multiply3x3(penetration_axis);

			// Create collision result
			CollideShapeResult result = new CollideShapeResult(point1, point2, penetration_axis_world, penetration_depth, mSubShapeID1, inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Gather faces
			if (mCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				mShape1.GetSupportingFace(new SubShapeID(), -penetration_axis, mScale1, mTransform1, ref result.mShape1Face);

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
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.sAnd(collides, Vec4.sLessOrEqual(inBoundsMinY, inBoundsMaxY));

			return CountAndSortTrues(collides, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Create ID for triangle
			SubShapeID triangle_sub_shape_id = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, inX, inY, inTriangle);

			// Determine active edges
			uint8 active_edges = mShape2.GetEdgeFlags(inX, inY, inTriangle);

			Collide(inV0, inV1, inV2, active_edges, triangle_sub_shape_id);
		}

		public HeightFieldShape mShape2;
		public SubShapeIDCreator mSubShapeIDCreator2;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void sCollideConvexVsHeightField(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.HeightField);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		HeightFieldShape shape2 = JPH.sStaticCast<HeightFieldShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		scoped sCollideConvexVsHeightField_Visitor visitor = default;
		visitor.mCollideShapeSettings = ref inCollideShapeSettings;
		visitor.Init(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		try
		{
			visitor.mShape2 = shape2;
			visitor.mSubShapeIDCreator2 = inSubShapeIDCreator2;

			// Port: the walk's vertex and flag buffers are allocated here, uninitialised, because a method with localloc is never inlined
			int array_size = shape2.GetWalkArraySize();
			Span<Vec3> vertices = stackalloc Vec3[array_size];
			Span<bool> no_collision = stackalloc bool[array_size];
			DecodingContext ctx;
			Unsafe.SkipInit(out ctx); // Port: the source leaves the property stack uninitialised, Init sets the other members
			ctx.Init(shape2);
			ctx.WalkHeightField(ref visitor, vertices, no_collision);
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
		public sCollideSphereVsHeightField_Visitor(SphereShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, SubShapeID inSubShapeID1, CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
		{
			mCollideShapeSettings = ref inCollideShapeSettings;
			mCollector = ioCollector;
			mShape1 = inShape1;
			mScale2 = inScale2;
			mTransform2 = inCenterOfMassTransform2;
			mSubShapeID1 = inSubShapeID1;

			// Calculate the center of the sphere in the space of 2
			mSphereCenterIn2 = inCenterOfMassTransform2.Multiply3x3Transposed(inCenterOfMassTransform1.GetTranslation() - inCenterOfMassTransform2.GetTranslation());

			// Determine if shape 2 is inside out or not
			mScaleSign2 = ScaleHelpers.IsInsideOut(inScale2) ? -1.0f : 1.0f;

			// Check that the sphere is uniformly scaled
			JPH.Assert(ScaleHelpers.IsUniformScale(inScale1.Abs()));
			mRadius = MathF.Abs(inScale1.GetX()) * inShape1.GetRadius();
			mRadiusPlusMaxSeparationSq = Square(mRadius + inCollideShapeSettings.mMaxSeparationDistance);
		}

		/// <summary>
		/// Collide sphere with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle and make it relative to the center of the sphere
			Vec3 v0 = mScale2 * inV0 - mSphereCenterIn2;
			Vec3 v1 = mScale2 * inV1 - mSphereCenterIn2;
			Vec3 v2 = mScale2 * inV2 - mSphereCenterIn2;

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool back_facing = triangle_normal.Dot(v0) > 0.0f;
			if (mCollideShapeSettings.mBackFaceMode == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Check if we collide with the sphere
			uint32 closest_feature;
			Vec3 point2 = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closest_feature);
			float point2_len_sq = point2.LengthSq();
			if (point2_len_sq > mRadiusPlusMaxSeparationSq)
				return;

			// Calculate penetration depth
			float penetration_depth = mRadius - Sqrt(point2_len_sq);
			if (-penetration_depth >= mCollector.GetEarlyOutFraction())
				return;

			// Calculate penetration axis, direction along which to push 2 to move it out of collision (this is always away from the sphere center)
			Vec3 penetration_axis = point2.NormalizedOr(Vec3.sAxisY());

			// Calculate the point on the sphere
			Vec3 point1 = mRadius * penetration_axis;

			// Check if we have enabled active edge detection
			JPH.Assert(closest_feature != 0);
			if (mCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& closest_feature != 0b111 // For an interior hit we should already have the right normal
				&& (inActiveEdges & sClosestFeatureToActiveEdgesMask[closest_feature]) == 0 // If we didn't hit an active edge we should take the triangle normal
				&& !triangle_normal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 active_edge_movement_direction = mTransform2.Multiply3x3Transposed(mCollideShapeSettings.mActiveEdgeMovementDirection);

				// See ActiveEdges::FixNormal. If penetration_axis affects the movement less than the triangle normal we keep penetration_axis.
				Vec3 new_penetration_axis = back_facing ? triangle_normal : -triangle_normal;
				if (active_edge_movement_direction.Dot(penetration_axis) * new_penetration_axis.Length() >= active_edge_movement_direction.Dot(new_penetration_axis))
					penetration_axis = new_penetration_axis;
			}

			// Convert to world space
			point1 = mTransform2 * (mSphereCenterIn2 + point1);
			point2 = mTransform2 * (mSphereCenterIn2 + point2);
			Vec3 penetration_axis_world = mTransform2.Multiply3x3(penetration_axis);

			// Create collision result
			CollideShapeResult result = new CollideShapeResult(point1, point2, penetration_axis_world, penetration_depth, mSubShapeID1, inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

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
		private CollideShapeCollector mCollector;
		/// <summary>
		/// The shape that we're colliding with
		/// </summary>
		private SphereShape mShape1;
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
		private float mScaleSign2;
		/// <summary>
		/// Radius of the sphere
		/// </summary>
		private float mRadius;
		/// <summary>
		/// (Radius + Max SeparationDistance)^2
		/// </summary>
		private float mRadiusPlusMaxSeparationSq;

		// Members of sCollideSphereVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsSphere(mSphereCenterIn2, mRadiusPlusMaxSeparationSq, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.sAnd(collides, Vec4.sLessOrEqual(inBoundsMinY, inBoundsMaxY));

			return CountAndSortTrues(collides, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Create ID for triangle
			SubShapeID triangle_sub_shape_id = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, inX, inY, inTriangle);

			// Determine active edges
			uint8 active_edges = mShape2.GetEdgeFlags(inX, inY, inTriangle);

			Collide(inV0, inV1, inV2, active_edges, triangle_sub_shape_id);
		}

		public HeightFieldShape mShape2;
		public SubShapeIDCreator mSubShapeIDCreator2;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void sCollideSphereVsHeightField(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		JPH.Assert(inShape2.GetType() == EShapeType.HeightField);
		SphereShape shape1 = JPH.sStaticCast<SphereShape>(inShape1);
		HeightFieldShape shape2 = JPH.sStaticCast<HeightFieldShape>(inShape2);

		sCollideSphereVsHeightField_Visitor visitor = new sCollideSphereVsHeightField_Visitor(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		visitor.mShape2 = shape2;
		visitor.mSubShapeIDCreator2 = inSubShapeIDCreator2;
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
		public sCastConvexVsHeightField_Visitor(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, CastShapeCollector ioCollector)
		{
			mShapeCast = ref inShapeCast;
			mShapeCastSettings = ref inShapeCastSettings;
			mCenterOfMassTransform2 = inCenterOfMassTransform2;
			mScale = inScale;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mCollector = ioCollector;

			JPH.Assert(inShapeCast.mShape.GetType() == EShapeType.Convex);

			// Determine if shape is inside out or not
			mScaleSign = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast convex object with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle
			Vec3 v0 = mScale * inV0;
			Vec3 v1 = mScale * inV1;
			Vec3 v2 = mScale * inV2;

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool back_facing = triangle_normal.Dot(mShapeCast.mDirection) > 0.0f;
			if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Create triangle support function
			TriangleConvexSupport triangle = new TriangleConvexSupport(v0, v1, v2);

			// Check if we already created the cast shape support function
			if (mSupport == null)
			{
				// Determine if we want to use the actual shape or a shrunken shape with convex radius
				ConvexShape.ESupportMode support_mode = mShapeCastSettings.mUseShrunkenShapeAndConvexRadius ? ConvexShape.ESupportMode.ExcludeConvexRadius : ConvexShape.ESupportMode.Default;

				// Create support function
				mSupport = (JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportFunction(support_mode, ref mSupportBuffer, mShapeCast.mScale);
			}

			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			float fraction = mCollector.GetEarlyOutFraction();
			Vec3 contact_point_a = new Vec3(), contact_point_b = new Vec3(), contact_normal = new Vec3();
			// Port: the support is passed by value so this resolves to EPAPenetrationDepth's overload specialised for a convex shape against a triangle, as CastConvexVsTriangles.Cast does (the source's visitor derives from CastConvexVsTriangles)
			if (epa.CastShape(mShapeCast.mCenterOfMassStart, mShapeCast.mDirection, mShapeCastSettings.mCollisionTolerance, mShapeCastSettings.mPenetrationTolerance, mSupport, ref triangle, mSupport.GetConvexRadius() + mShapeCastSettings.mExtraConvexRadius, 0.0f, mShapeCastSettings.mReturnDeepestPoint, ref fraction, ref contact_point_a, ref contact_point_b, ref contact_normal))
			{
				// Check if we have enabled active edge detection
				if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
					&& inActiveEdges != 0b111
					&& !triangle_normal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
				{
					// Convert the active edge velocity hint to local space
					Vec3 active_edge_movement_direction = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

					// Update the contact normal to account for active edges
					// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
					contact_normal = ActiveEdges.FixNormal(v0, v1, v2, back_facing ? triangle_normal : -triangle_normal, inActiveEdges, contact_point_b, contact_normal, active_edge_movement_direction);
				}

				// Convert to world space
				contact_point_a = mCenterOfMassTransform2 * contact_point_a;
				contact_point_b = mCenterOfMassTransform2 * contact_point_b;
				Vec3 contact_normal_world = mCenterOfMassTransform2.Multiply3x3(contact_normal);

				// Its a hit, store the sub shape id's
				ShapeCastResult result = new ShapeCastResult(fraction, contact_point_a, contact_point_b, contact_normal_world, back_facing, mSubShapeIDCreator1.GetID(), inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

				// Early out if this hit is deeper than the collector's early out value
				if (fraction == 0.0f && -result.mPenetrationDepth >= mCollector.GetEarlyOutFraction())
					return;

				// Gather faces
				if (mShapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
				{
					// Get supporting face of shape 1
					Mat44 transform_1_to_2 = mShapeCast.mCenterOfMassStart;
					transform_1_to_2.SetTranslation(transform_1_to_2.GetTranslation() + fraction * mShapeCast.mDirection);
					(JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportingFace(new SubShapeID(), transform_1_to_2.Multiply3x3Transposed(-contact_normal), mShapeCast.mScale, mCenterOfMassTransform2 * transform_1_to_2, ref result.mShape1Face);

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

		private ref readonly ShapeCast mShapeCast;

		private ref readonly ShapeCastSettings mShapeCastSettings;

		private Mat44 mCenterOfMassTransform2;

		private Vec3 mScale;

		private SubShapeIDCreator mSubShapeIDCreator1;

		private CastShapeCollector mCollector;

		/// <summary>
		/// Buffer that holds the support function of the cast shape
		/// </summary>
		private ConvexShape.SupportBuffer mSupportBuffer = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: storage from this thread's pool, released in Dispose

		/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
		public void Dispose()
		{
			mSupportBuffer.Release();
		}

		/// <summary>
		/// Support function of the cast shape
		/// </summary>
		private ConvexShape.Support mSupport = null;

		/// <summary>
		/// Sign of the scale, -1 if object is inside out, 1 if not
		/// </summary>
		private float mScaleSign;

		// Members of sCastConvexVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mCollector.GetPositiveEarlyOutFraction();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(mBoxExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mBoxCenter, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distance = Vec4.sSelect(Vec4.sReplicate(FLT_MAX), distance, Vec4.sLessOrEqual(inBoundsMinY, inBoundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ref ioProperties, ((Span<float>)mDistanceStack).Slice(inStackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Create sub shape id for this part
			SubShapeID triangle_sub_shape_id = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, inX, inY, inTriangle);

			// Determine active edges
			uint8 active_edges = mShape2.GetEdgeFlags(inX, inY, inTriangle);

			Cast(inV0, inV1, inV2, active_edges, triangle_sub_shape_id);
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
	private static void sCastConvexVsHeightField(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.HeightField);
		HeightFieldShape shape = JPH.sStaticCast<HeightFieldShape>(inShape);

		sCastConvexVsHeightField_Visitor visitor = new sCastConvexVsHeightField_Visitor(inShapeCast, inShapeCastSettings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		try
		{
			visitor.mShape2 = shape;
			visitor.mInvDirection.Set(inShapeCast.mDirection);
			visitor.mBoxCenter = inShapeCast.mShapeWorldBounds.GetCenter();
			visitor.mBoxExtent = inShapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(inShapeCastSettings.mExtraConvexRadius);
			visitor.mSubShapeIDCreator2 = inSubShapeIDCreator2;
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
		public sCastSphereVsHeightField_Visitor(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, CastShapeCollector ioCollector)
		{
			mStart = inShapeCast.mCenterOfMassStart.GetTranslation();
			mDirection = inShapeCast.mDirection;
			mShapeCastSettings = ref inShapeCastSettings;
			mCenterOfMassTransform2 = inCenterOfMassTransform2;
			mScale = inScale;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mCollector = ioCollector;

			// Cast to sphere shape
			JPH.Assert(inShapeCast.mShape.GetSubType() == EShapeSubType.Sphere);
			SphereShape sphere = JPH.sStaticCast<SphereShape>(inShapeCast.mShape);

			// Scale the radius
			mRadius = sphere.GetRadius() * MathF.Abs(inShapeCast.mScale.GetX()) + inShapeCastSettings.mExtraConvexRadius;

			// Determine if shape is inside out or not
			mScaleSign = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast sphere with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle and make it relative to the start of the cast
			Vec3 v0 = mScale * inV0 - mStart;
			Vec3 v1 = mScale * inV1 - mStart;
			Vec3 v2 = mScale * inV2 - mStart;

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign * (v1 - v0).Cross(v2 - v0);
			float triangle_normal_len = triangle_normal.Length();
			bool triangle_degenerate = triangle_normal_len < 1.0e-6f;
			if (!triangle_degenerate)
				triangle_normal /= triangle_normal_len;

			// Backface check
			float normal_dot_direction = triangle_normal.Dot(mDirection);
			bool back_facing = normal_dot_direction > 0.0f;
			if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Test if distance between the sphere and plane of triangle is smaller or equal than the radius.
			// For a degenerate triangle, we cannot test a hit against the triangle plane, so we check only if there is an initial collision
			if (MathF.Abs(v0.Dot(triangle_normal)) <= mRadius || triangle_degenerate)
			{
				// Check if the sphere intersects at the start of the cast
				uint32 closest_feature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closest_feature);
				float q_len_sq = q.LengthSq();
				if (q_len_sq <= Square(mRadius))
				{
					// Early out if this hit is deeper than the collector's early out value
					float q_len = Sqrt(q_len_sq);
					float penetration_depth = mRadius - q_len;
					if (-penetration_depth >= mCollector.GetEarlyOutFraction())
						return;

					// Generate contact point
					Vec3 contact_normal = q_len > 0.0f ? q / q_len : Vec3.sAxisY();
					Vec3 contact_point_a = q + contact_normal * penetration_depth;
					Vec3 contact_point_b = q;
					AddHitWithActiveEdgeDetection(v0, v1, v2, back_facing, triangle_normal, inActiveEdges, inSubShapeID2, 0.0f, contact_point_a, contact_point_b, contact_normal);
					return;
				}
			}
			else
			{
				// Check if cast is not parallel to the plane of the triangle
				float abs_normal_dot_direction = MathF.Abs(normal_dot_direction);
				if (abs_normal_dot_direction > 1.0e-6f)
				{
					// Calculate the point on the sphere that will hit the triangle's plane first and calculate a fraction where it will do so
					Vec3 d = Sign(normal_dot_direction) * mRadius * triangle_normal;
					float plane_intersection = (v0 - d).Dot(triangle_normal) / normal_dot_direction;

					// Check if sphere will hit in the interval that we're interested in
					if (plane_intersection * abs_normal_dot_direction < -mRadius	// Sphere hits the plane before the sweep, cannot intersect
						|| plane_intersection >= mCollector.GetEarlyOutFraction())	// Sphere hits the plane after the sweep / early out fraction, cannot intersect
						return;

					// We can only report an interior hit if we're hitting the plane during our sweep and not before
					if (plane_intersection >= 0.0f)
					{
						// Calculate the point of contact on the plane
						Vec3 p = d + plane_intersection * mDirection;

						// Check if this is an interior point
						float u, v, w;
						if (ClosestPoint.GetBaryCentricCoordinates(v0 - p, v1 - p, v2 - p, out u, out v, out w)
							&& u >= 0.0f && v >= 0.0f && w >= 0.0f)
						{
							// Interior point, we found the collision point. We don't need to check active edges.
							AddHit(back_facing, inSubShapeID2, plane_intersection, p, p, back_facing ? triangle_normal : -triangle_normal);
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
				uint32 closest_feature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0 - p, v1 - p, v2 - p, out closest_feature);
				// The distance between p and the triangle should be mRadius, but for very long casts,
				// floating point accuracy can become low enough so that p is on the plane and q is zero.
				// For a degenerate triangle we don't have a triangle normal, so we fall back to the cast direction
				Vec3 contact_normal = q.NormalizedOr(triangle_degenerate ? mDirection : (back_facing ? triangle_normal : -triangle_normal));
				Vec3 contact_point_ab = p + q;
				AddHitWithActiveEdgeDetection(v0, v1, v2, back_facing, triangle_normal, inActiveEdges, inSubShapeID2, fraction, contact_point_ab, contact_point_ab, contact_normal);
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
		private float mRadius;

		private ref readonly ShapeCastSettings mShapeCastSettings;

		private Mat44 mCenterOfMassTransform2;

		private Vec3 mScale;

		private SubShapeIDCreator mSubShapeIDCreator1;

		private CastShapeCollector mCollector;

		private void AddHit(bool inBackFacing, in SubShapeID inSubShapeID2, float inFraction, Vec3Arg inContactPointA, Vec3Arg inContactPointB, Vec3Arg inContactNormal)
		{
			// Convert to world space
			Vec3 contact_point_a = mCenterOfMassTransform2 * (mStart + inContactPointA);
			Vec3 contact_point_b = mCenterOfMassTransform2 * (mStart + inContactPointB);
			Vec3 contact_normal_world = mCenterOfMassTransform2.Multiply3x3(inContactNormal);

			// Its a hit, store the sub shape id's
			ShapeCastResult result = new ShapeCastResult(inFraction, contact_point_a, contact_point_b, contact_normal_world, inBackFacing, mSubShapeIDCreator1.GetID(), inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Note: We don't gather faces here because that's only useful if both shapes have a face. Since the sphere always has only 1 contact point, the manifold is always a point.

			mCollector.AddHit(result);
		}

		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		private void AddHitWithActiveEdgeDetection(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, bool inBackFacing, Vec3Arg inTriangleNormal, uint8 inActiveEdges, in SubShapeID inSubShapeID2, float inFraction, Vec3Arg inContactPointA, Vec3Arg inContactPointB, Vec3Arg inContactNormal)
		{
			// Check if we have enabled active edge detection
			Vec3 contact_normal = inContactNormal;
			if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& inActiveEdges != 0b111
				&& !inTriangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 active_edge_movement_direction = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

				// Update the contact normal to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				contact_normal = ActiveEdges.FixNormal(inV0, inV1, inV2, inBackFacing ? inTriangleNormal : -inTriangleNormal, inActiveEdges, inContactPointB, inContactNormal, active_edge_movement_direction);
			}

			AddHit(inBackFacing, inSubShapeID2, inFraction, inContactPointA, inContactPointB, contact_normal);
		}

		// This is a simplified version of the ray cylinder test from: Real Time Collision Detection - Christer Ericson
		// Chapter 5.3.7, page 194-197. Some conditions have been removed as we're not interested in hitting the caps of the cylinder.
		// Note that the ray origin is assumed to be the origin here.
		private readonly float RayCylinder(Vec3Arg inRayDirection, Vec3Arg inCylinderA, Vec3Arg inCylinderB, float inRadius)
		{
			// Calculate cylinder axis
			Vec3 axis = inCylinderB - inCylinderA;

			// Make ray start relative to cylinder side A (moving cylinder A to the origin)
			Vec3 start = -inCylinderA;

			// Test if segment is fully on the A side of the cylinder
			float start_dot_axis = start.Dot(axis);
			float direction_dot_axis = inRayDirection.Dot(axis);
			float end_dot_axis = start_dot_axis + direction_dot_axis;
			if (start_dot_axis < 0.0f && end_dot_axis < 0.0f)
				return FLT_MAX;

			// Test if segment is fully on the B side of the cylinder
			float axis_len_sq = axis.LengthSq();
			if (start_dot_axis > axis_len_sq && end_dot_axis > axis_len_sq)
				return FLT_MAX;

			// Calculate a, b and c, the factors for quadratic equation
			// We're basically solving the ray: x = start + direction * t
			// The closest point to x on the segment A B is: w = (x . axis) * axis / (axis . axis)
			// The distance between x and w should be radius: (x - w) . (x - w) = radius^2
			// Solving this gives the following:
			float a = axis_len_sq * inRayDirection.LengthSq() - Square(direction_dot_axis);
			if (MathF.Abs(a) < 1.0e-6f)
				return FLT_MAX; // Segment runs parallel to cylinder axis, stop processing, we will either hit at fraction = 0 or we'll hit a vertex
			float b = axis_len_sq * start.Dot(inRayDirection) - direction_dot_axis * start_dot_axis; // should be multiplied by 2, instead we'll divide a and c by 2 when we solve the quadratic equation
			float c = axis_len_sq * (start.LengthSq() - Square(inRadius)) - Square(start_dot_axis);
			float det = DifferenceOfProducts(b, b, a, c); // normally 4 * a * c but since both a and c need to be divided by 2 we lose the 4
			if (det < 0.0f)
				return FLT_MAX; // No solution to quadratic equation

			// Solve fraction t where the ray hits the cylinder
			float t = -(b + Sqrt(det)) / a; // normally divided by 2 * a but since a should be divided by 2 we lose the 2
			if (t < 0.0f || t > 1.0f)
				return FLT_MAX; // Intersection lies outside segment
			if (start_dot_axis + t * direction_dot_axis < 0.0f || start_dot_axis + t * direction_dot_axis > axis_len_sq)
				return FLT_MAX; // Intersection outside the end point of the cylinder, stop processing, we will possibly hit a vertex
			return t;
		}

		/// <summary>
		/// Sign of the scale, -1 if object is inside out, 1 if not
		/// </summary>
		private float mScaleSign;

		// Members of sCastSphereVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mCollector.GetPositiveEarlyOutFraction();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the radius of the sphere
			AABox4EnlargeWithExtent(Vec3.sReplicate(mRadius), ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mStart, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distance = Vec4.sSelect(Vec4.sReplicate(FLT_MAX), distance, Vec4.sLessOrEqual(inBoundsMinY, inBoundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ref ioProperties, ((Span<float>)mDistanceStack).Slice(inStackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint inX, uint inY, uint inTriangle, Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Create sub shape id for this part
			SubShapeID triangle_sub_shape_id = mShape2.EncodeSubShapeID(mSubShapeIDCreator2, inX, inY, inTriangle);

			// Determine active edges
			uint8 active_edges = mShape2.GetEdgeFlags(inX, inY, inTriangle);

			Cast(inV0, inV1, inV2, active_edges, triangle_sub_shape_id);
		}

		public HeightFieldShape mShape2;
		public RayInvDirection mInvDirection;
		public SubShapeIDCreator mSubShapeIDCreator2;
		[System.Runtime.CompilerServices.InlineArray(cStackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array mDistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void sCastSphereVsHeightField(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.HeightField);
		HeightFieldShape shape = JPH.sStaticCast<HeightFieldShape>(inShape);

		sCastSphereVsHeightField_Visitor visitor = new sCastSphereVsHeightField_Visitor(inShapeCast, inShapeCastSettings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		visitor.mShape2 = shape;
		visitor.mInvDirection.Set(inShapeCast.mDirection);
		visitor.mSubShapeIDCreator2 = inSubShapeIDCreator2;
		shape.WalkHeightField(ref visitor);
	}

	/// <summary>
	/// Port: number of entries of the vertex and 'no collision' buffers that DecodingContext.WalkHeightField needs
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private int GetWalkArraySize()
	{
		return (int)Square(mBlockSize + 1);
	}

	/// <summary>
	/// Visit the entire height field using a visitor pattern
	/// Note: Used to be inlined but this triggers a bug in MSVC where it will not free the memory allocated by alloca which causes a stack overflow when WalkHeightField is called in a loop (clang does it correct)
	/// </summary>
	[System.Runtime.CompilerServices.SkipLocalsInit]
	private void WalkHeightField<Visitor>(ref Visitor ioVisitor) where Visitor : IHeightFieldVisitor, allows ref struct
	{
		DecodingContext ctx;
		Unsafe.SkipInit(out ctx);
		ctx.Init(this);
		int array_size = GetWalkArraySize();
		Span<Vec3> vertices = stackalloc Vec3[array_size];
		Span<bool> no_collision = stackalloc bool[array_size];
		ctx.WalkHeightField(ref ioVisitor, vertices, no_collision);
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
	private void GetRangeBlock(uint inBlockX, uint inBlockY, uint inRangeBlockOffset, uint inRangeBlockStride, out RangeBlock* outBlock, out uint outIndexInBlock)
	{
		JPH.Assert(inBlockX < GetNumBlocks() && inBlockY < GetNumBlocks());

		// Convert to location of range block
		uint rbx = inBlockX >> 1;
		uint rby = inBlockY >> 1;
		outIndexInBlock = ((inBlockY & 1) << 1) + (inBlockX & 1);

		uint offset = inRangeBlockOffset + rby * inRangeBlockStride + rbx;
		JPH.Assert(offset < mRangeBlocksSize);
		outBlock = mRangeBlocks + offset;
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
	private PhysicsMaterialList mMaterials = new PhysicsMaterialList();
	/// <summary>
	/// Compressed to the minimum amount of bits per material index (mSampleCount - 1) * (mSampleCount - 1) * mNumBitsPerMaterialIndex bits of data
	/// </summary>
	private List<uint8> mMaterialIndices = new List<uint8>();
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

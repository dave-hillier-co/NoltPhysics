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
	public const float NoCollisionValue = FLT_MAX;

	/// <summary>
	/// Stack size to use during WalkHeightField
	/// </summary>
	public const int StackSize = 128;

	/// <summary>
	/// A position in the hierarchical grid is defined by a level (which grid), x and y position. We encode this in a single uint32 as: level &lt;&lt; 28 | y &lt;&lt; 14 | x
	/// </summary>
	public const uint NumBitsXY = 14;
	public const uint MaskBitsXY = (1 << (int)NumBitsXY) - 1;
	public const uint LevelShift = 2 * NumBitsXY;

	/// <summary>
	/// When height samples are converted to 16 bit:
	/// </summary>
	/// <summary>
	/// This is the magic value for 'no collision'
	/// </summary>
	public const ushort NoCollisionValue16 = 0xffff;
	/// <summary>
	/// This is the maximum allowed height value
	/// </summary>
	public const ushort MaxHeightValue16 = 0xfffe;

	/// <summary>
	/// Maximum value for HeightFieldShapeSettings.BitsPerSample
	/// </summary>
	public const uint MaxBitsPerSample = 16;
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
	/// Create a height field shape of sampleCount * sampleCount vertices.
	/// The height field is a surface defined by: offset + scale * (x, samples[y * sampleCount + x], y).
	/// where x and y are integers in the range x and y e [0, sampleCount - 1].
	/// sampleCount: sampleCount / BlockSize must be minimally 2 and a power of 2 is the most efficient in terms of performance and storage.
	/// samples: sampleCount^2 vertices.
	/// materialIndices: (sampleCount - 1)^2 indices that index into materialList.
	/// </summary>
	public HeightFieldShapeSettings(ReadOnlySpan<float> samples, Vec3 offset, Vec3 scale, uint sampleCount, ReadOnlySpan<byte> materialIndices = default, PhysicsMaterialList materialList = null)
	{
		Offset = offset;
		Scale = scale;
		SampleCount = sampleCount;

		materialList ??= new PhysicsMaterialList();

		HeightSamples.Assign(samples.Slice(0, (int)Square(sampleCount)));

		if (!(materialList.Count == 0) && !materialIndices.IsEmpty)
		{
			MaterialIndices.Assign(materialIndices.Slice(0, (int)Square(sampleCount - 1)));
			Materials = new PhysicsMaterialList(materialList);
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
		if (CachedResult.IsEmpty)
		{
			Shape shape = new HeightFieldShape(this, ref CachedResult);
		}
		return CachedResult;
	}

	/// <summary>
	/// Determine the minimal and maximal value of HeightSamples (will ignore NoCollisionValue)
	/// </summary>
	/// <param name="minValue">The minimal value of HeightSamples or FLT_MAX if no samples have collision</param>
	/// <param name="maxValue">The maximal value of HeightSamples or -FLT_MAX if no samples have collision</param>
	/// <param name="quantizationScale">(value - minValue) * quantizationScale quantizes a height sample to 16 bits</param>
	public void DetermineMinAndMaxSample(out float minValue, out float maxValue, out float quantizationScale)
	{
		// Determine min and max value
		minValue = MinHeightValue;
		maxValue = MaxHeightValue;
		foreach (float h in HeightSamples)
			if (h != NoCollisionValue)
			{
				minValue = (h < minValue ? h : minValue);
				maxValue = (maxValue < h ? h : maxValue);
			}

		// Prevent dividing by zero by setting a minimal height difference
		float heightDiff = ((maxValue - minValue) < 1.0e-6f ? 1.0e-6f : (maxValue - minValue));

		// Calculate the scale factor to quantize to 16 bits
		quantizationScale = (float)MaxHeightValue16 / heightDiff;
	}

	/// <summary>
	/// Given BlockSize, SampleCount and HeightSamples, calculate the amount of bits needed to stay below absolute error maxError
	/// </summary>
	/// <param name="maxError">Maximum allowed error in HeightSamples after compression (note that this does not take Scale.Y into account)</param>
	/// <returns>Needed bits per sample in the range [1, 16].</returns>
	public uint CalculateBitsPerSampleForError(float maxError)
	{
		// Start with 1 bit per sample
		uint bitsPerSample = 1;

		// Determine total range
		float minValue, maxValue, scale;
		DetermineMinAndMaxSample(out minValue, out maxValue, out scale);
		if (minValue < maxValue)
		{
			// Loop over all blocks
			for (uint y = 0; y < SampleCount; y += BlockSize)
				for (uint x = 0; x < SampleCount; x += BlockSize)
				{
					// Determine min and max block value + take 1 sample border just like we do while building the hierarchical grids
					float blockMinValue = FLT_MAX, blockMaxValue = -FLT_MAX;
					for (uint bx = x; bx < (SampleCount < (x + BlockSize + 1) ? SampleCount : (x + BlockSize + 1)); ++bx)
						for (uint by = y; by < (SampleCount < (y + BlockSize + 1) ? SampleCount : (y + BlockSize + 1)); ++by)
						{
							float h = HeightSamples[(int)(by * SampleCount + bx)];
							if (h != NoCollisionValue)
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
						for (uint bx = x; bx < (SampleCount < (x + BlockSize) ? SampleCount : (x + BlockSize)); ++bx)
							for (uint by = y; by < (SampleCount < (y + BlockSize) ? SampleCount : (y + BlockSize)); ++by)
							{
								// Get the height
								float height = HeightSamples[(int)(by * SampleCount + bx)];
								if (height != NoCollisionValue)
								{
									for (;;)
									{
										// Determine bitmask for sample
										uint sampleMask = (uint)((1 << (int)bitsPerSample) - 1);

										// Quantize
										float quantizedHeight = MathF.Floor((height - blockMinValue) * (float)sampleMask / blockHeight);
										quantizedHeight = Clamp(quantizedHeight, 0.0f, (float)(sampleMask - 1));

										// Dequantize and check error
										float dequantizedHeight = blockMinValue + (quantizedHeight + 0.5f) * blockHeight / (float)sampleMask;
										if (MathF.Abs(dequantizedHeight - height) <= maxError)
											break;

										// Not accurate enough, increase bits per sample
										bitsPerSample++;

										// Don't go above MaxBitsPerSample bits per sample
										if (bitsPerSample == MaxBitsPerSample)
											return MaxBitsPerSample;
									}
								}
							}
					}
				}

		}

		return bitsPerSample;
	}

	/// <summary>
	/// The height field is a surface defined by: Offset + Scale * (x, HeightSamples[y * SampleCount + x], y).
	/// where x and y are integers in the range x and y e [0, SampleCount - 1].
	/// </summary>
	[Serialize(1, "mOffset")]
	public Vec3 Offset = Vec3.Zero();
	[Serialize(2, "mScale")]
	public Vec3 Scale = Vec3.One();
	[Serialize(6, "mSampleCount")]
	public uint SampleCount = 0;

	/// <summary>
	/// Artificial minimal value of HeightSamples, used for compression and can be used to update the terrain after creating with lower height values. If there are any lower values in HeightSamples, this value will be ignored.
	/// </summary>
	[Serialize(3, "mMinHeightValue")]
	public float MinHeightValue = LargeFloat;

	/// <summary>
	/// Artificial maximum value of HeightSamples, used for compression and can be used to update the terrain after creating with higher height values. If there are any higher values in HeightSamples, this value will be ignored.
	/// </summary>
	[Serialize(4, "mMaxHeightValue")]
	public float MaxHeightValue = -LargeFloat;

	/// <summary>
	/// When bigger than Materials.size() the internal material list will be preallocated to support this number of materials.
	/// This avoids reallocations when calling HeightFieldShape.SetMaterials with new materials later.
	/// </summary>
	[Serialize(5, "mMaterialsCapacity")]
	public uint MaterialsCapacity = 0;

	/// <summary>
	/// The heightfield is divided in blocks of BlockSize * BlockSize * 2 triangles and the acceleration structure culls blocks only,
	/// bigger block sizes reduce memory consumption but also reduce query performance. Valid values are [2, 8], does not need to be
	/// a power of 2. Note that at run-time we'll perform one more grid subdivision, so the effective block size is half of what is provided here.
	/// </summary>
	[Serialize(7, "mBlockSize")]
	public uint BlockSize = 2;

	/// <summary>
	/// How many bits per sample to use to compress the height field. Can be in the range [1, 16].
	/// Note that each sample is compressed relative to the min/max value of its block of BlockSize * BlockSize samples so the effective precision is higher.
	/// Also note that increasing BlockSize saves more memory than reducing the amount of bits per sample.
	/// </summary>
	[Serialize(8, "mBitsPerSample")]
	public uint BitsPerSample = 8;

	/// <summary>
	/// An array of SampleCount^2 height samples. Samples are stored in row major order, so the sample at (x, y) is at index y * SampleCount + x.
	/// </summary>
	[Serialize(0, "mHeightSamples")]
	public List<float> HeightSamples = new();

	/// <summary>
	/// An array of (SampleCount - 1)^2 material indices.
	/// </summary>
	[Serialize(9, "mMaterialIndices")]
	public List<byte> MaterialIndices = new();

	/// <summary>
	/// The materials of square at (x, y) is: Materials[MaterialIndices[x + y * (SampleCount - 1)]]
	/// </summary>
	[Serialize(10, "mMaterials")]
	public PhysicsMaterialList Materials = new();

	/// <summary>
	/// Cosine of the threshold angle (if the angle between the two triangles is bigger than this, the edge is active, note that a concave edge is always inactive).
	/// Setting this value too small can cause ghost collisions with edges, setting it too big can cause depenetration artifacts (objects not depenetrating quickly).
	/// Valid ranges are between cos(0 degrees) and cos(90 degrees). The default value is cos(5 degrees).
	/// </summary>
	[Serialize(11, "mActiveEdgeCosThresholdAngle")]
	public float ActiveEdgeCosThresholdAngle = 0.996195f;	// cos(5 degrees)
}

/// <summary>
/// A height field shape. Cannot be used as a dynamic object.
///
/// Note: If you're using HeightFieldShape and are querying data while modifying the shape you'll have a race condition.
/// In this case it is best to create a new HeightFieldShape using the Clone function. You replace the shape on a body using BodyInterface.SetShape.
/// If a query is still working on the old shape, it will have taken a reference and keep the old shape alive until the query finishes.
/// </summary>
public sealed unsafe class HeightFieldShape : Shape, IDisposable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public HeightFieldShape() : base(ShapeType.HeightField, ShapeSubType.HeightField) { }

	// Temporary data structure used during creating of a hierarchy of grids
	private struct HeightFieldShape_Range
	{
		public ushort Min;
		public ushort Max;
	}

	public HeightFieldShape(HeightFieldShapeSettings settings, ref Result<Shape> result) : base(ShapeType.HeightField, ShapeSubType.HeightField, settings, out result)
	{
		_offset = settings.Offset;
		_scale = settings.Scale;
		_sampleCount = settings.BlockSize > 0 ? ((settings.SampleCount + settings.BlockSize - 1) / settings.BlockSize) * settings.BlockSize : 0; // Round sample count to nearest block size (block size is validated below)
		_blockSize = settings.BlockSize;
		_bitsPerSample = (byte)settings.BitsPerSample;

		CacheValues();

		// Reserve a bigger materials list if requested
		if (settings.MaterialsCapacity > 0)
			_materials.EnsureCapacity((int)settings.MaterialsCapacity);
		_materials = new PhysicsMaterialList(settings.Materials);

		// Check block size
		if (_blockSize < 2 || _blockSize > 8)
		{
			result.SetError("HeightFieldShape: Block size must be in the range [2, 8]!");
			return;
		}

		// Check bits per sample
		if (settings.BitsPerSample < 1 || settings.BitsPerSample > HeightFieldShapeConstants.MaxBitsPerSample)
		{
			result.SetError("HeightFieldShape: Bits per sample must be in the range [1, 16]!");
			return;
		}

		// We stop at _blockSize x _blockSize height sample blocks
		uint numBlocks = NumBlocks;

		// We want at least 1 grid layer
		if (numBlocks < 2)
		{
			result.SetError("HeightFieldShape: Sample count too low!");
			return;
		}

		// Check that we don't overflow our 32 bit 'properties'
		if (numBlocks > (1 << (int)NumBitsXY))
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

		if (!(_materials.Count == 0))
		{
			// Validate materials
			if (_materials.Count > 256)
			{
				result.SetError("Supporting max 256 materials per height field");
				return;
			}
			foreach (byte s in settings.MaterialIndices)
				if (s >= _materials.Count)
				{
					result.SetError($"Material {s} is beyond material list (size: {(uint)_materials.Count})");
					return;
				}
		}
		else
		{
			// No materials assigned, validate that no materials have been specified
			if (!(settings.MaterialIndices.Count == 0))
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
			_materials.Clear();
			result.Set(this);
			return;
		}

		// Allocate space for this shape
		AllocateBuffers();

		// Quantize to uint16
		List<ushort> quantizedSamples = new();
		quantizedSamples.EnsureCapacity((int)(_sampleCount * _sampleCount));
		for (uint y = 0; y < settings.SampleCount; ++y)
		{
			for (uint x = 0; x < settings.SampleCount; ++x)
			{
				float h = settings.HeightSamples[(int)(x + y * settings.SampleCount)];
				if (h == NoCollisionValue)
				{
					quantizedSamples.Add(NoCollisionValue16);
				}
				else
				{
					// Floor the quantized height to get a lower bound for the quantized value
					int quantizedHeight = (int)MathF.Floor(scale * (h - minValue));

					// Ensure that the height says below the max height value so we can safely add 1 to get the upper bound for the quantized value
					quantizedHeight = Clamp(quantizedHeight, 0, (int)(MaxHeightValue16 - 1));

					quantizedSamples.Add((ushort)quantizedHeight);
				}
			}
			// Pad remaining columns with no collision
			for (uint x = settings.SampleCount; x < _sampleCount; ++x)
				quantizedSamples.Add(NoCollisionValue16);
		}
		// Pad remaining rows with no collision
		for (uint y = settings.SampleCount; y < _sampleCount; ++y)
			for (uint x = 0; x < _sampleCount; ++x)
				quantizedSamples.Add(NoCollisionValue16);

		// Update offset and scale to account for the compression to uint16
		if (minValue <= maxValue) // Only when there was collision
		{
			// In GetPosition we always add 0.5 to the quantized sample in order to reduce the average error.
			// We want to be able to exactly quantize min_value (this is important in case the heightfield is entirely flat) so we subtract that value from min_value.
			minValue -= 0.5f / (scale * _sampleMask);

			_offset.SetY(_offset.GetY() + _scale.GetY() * minValue);
		}
		_scale.SetY(_scale.GetY() / scale);

		// Calculate amount of grids
		uint maxLevel = GetMaxLevel(numBlocks);

		// Reserve size for temporary range data + reserve 1 extra for a 1x1 grid that we won't store but use for calculating the bounding box
		List<List<HeightFieldShape_Range>> ranges = new();
		ranges.Resize((int)(maxLevel + 1));
		for (int i = 0; i < ranges.Count; ++i)
			ranges[i] = new List<HeightFieldShape_Range>();

		// Calculate highest detail grid by combining _blockSize x _blockSize height samples
		int curRangeVector = ranges.Count - 1;
		uint numBlocksPow2 = GetNextPowerOf2(numBlocks); // We calculate the range blocks as if the heightfield was a power of 2, when we save the range blocks we'll ignore the extra samples (this makes downsampling easier)
		ranges[curRangeVector].Resize((int)(numBlocksPow2 * numBlocksPow2));
		Span<HeightFieldShape_Range> rangeDst = CollectionsMarshal.AsSpan(ranges[curRangeVector]);
		for (uint y = 0; y < numBlocksPow2; ++y)
			for (uint x = 0; x < numBlocksPow2; ++x)
			{
				rangeDst[0].Min = 0xffff;
				rangeDst[0].Max = 0;
				uint maxBx = x == numBlocksPow2 - 1 ? _blockSize : _blockSize + 1; // for interior blocks take 1 more because the triangles connect to the next block so we must include their height too
				uint maxBy = y == numBlocksPow2 - 1 ? _blockSize : _blockSize + 1;
				for (uint by = 0; by < maxBy; ++by)
					for (uint bx = 0; bx < maxBx; ++bx)
					{
						uint sx = x * _blockSize + bx;
						uint sy = y * _blockSize + by;
						if (sx < _sampleCount && sy < _sampleCount)
						{
							ushort h = quantizedSamples[(int)(sy * _sampleCount + sx)];
							if (h != NoCollisionValue16)
							{
								rangeDst[0].Min = (h < rangeDst[0].Min ? h : rangeDst[0].Min);
								rangeDst[0].Max = (rangeDst[0].Max < (ushort)(h + 1) ? (ushort)(h + 1) : rangeDst[0].Max); // Add 1 to the max so we know the real value is between mMin and mMax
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
					rangeDst[0].Min = 0xffff;
					rangeDst[0].Max = 0;
					for (uint by = 0; by < 2; ++by)
						for (uint bx = 0; bx < 2; ++bx)
						{
							ref readonly HeightFieldShape_Range r = ref rangeSrc[(int)((y * 2 + by) * n * 2 + x * 2 + bx)];
							rangeDst[0].Min = (r.Min < rangeDst[0].Min ? r.Min : rangeDst[0].Min);
							rangeDst[0].Max = (rangeDst[0].Max < r.Max ? r.Max : rangeDst[0].Max);
						}
					rangeDst = rangeDst.Slice(1);
				}
		}
		JPH.Assert(curRangeVector == 0);

		// Store global range for bounding box calculation
		_minSample = ranges[0][0].Min;
		_maxSample = ranges[0][0].Max;

#if JPH_ENABLE_ASSERTS
		// Validate that we did not lose range along the way
		ushort minv = 0xffff, maxv = 0;
		foreach (ushort v in quantizedSamples)
			if (v != NoCollisionValue16)
			{
				minv = (v < minv ? v : minv);
				maxv = (maxv < (ushort)(v + 1) ? (ushort)(v + 1) : maxv);
			}
		JPH.Assert(_minSample == minv && _maxSample == maxv);
#endif

		// Now erase the first element, we need a 2x2 grid to start with
		ranges.RemoveAt(0);

		// Create blocks
		uint maxStride = (numBlocks + 1) >> 1;
		RangeBlock* currentBlock = _rangeBlocks;
		for (uint level = 0; level < ranges.Count; ++level)
		{
			JPH.Assert((uint)(currentBlock - _rangeBlocks) == s_gridOffsets[level]);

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
							rb.Min[(int)dstPos] = ranges[(int)level][(int)srcPos].Min;
							rb.Max[(int)dstPos] = ranges[(int)level][(int)srcPos].Max;
						}
				}
		}
		JPH.Assert((uint)(currentBlock - _rangeBlocks) == _rangeBlocksSize);

		// Quantize height samples
		new Span<byte>(_heightSamples, (int)_heightSamplesSize).Clear();
		int sample = 0;
		for (uint y = 0; y < _sampleCount; ++y)
			for (uint x = 0; x < _sampleCount; ++x)
			{
				uint outputValue;

				float h = x < settings.SampleCount && y < settings.SampleCount ? settings.HeightSamples[(int)(x + y * settings.SampleCount)] : NoCollisionValue;
				if (h == NoCollisionValue)
				{
					// No collision
					outputValue = _sampleMask;
				}
				else
				{
					// Get range of block so we know what range to compress to
					uint bx = x / _blockSize;
					uint by = y / _blockSize;
					ref readonly HeightFieldShape_Range range = ref CollectionsMarshal.AsSpan(ranges[^1])[(int)(by * numBlocksPow2 + bx)];
					JPH.Assert(range.Min < range.Max);

					// Quantize to _bitsPerSample bits, note that _sampleMask is reserved for indicating that there's no collision.
					// We divide the range into _sampleMask segments and use the mid points of these segments as the quantized values.
					// This results in a lower error than if we had quantized our data using the lowest point of all these segments.
					float hMin = minValue + range.Min / scale;
					float hDelta = (float)(range.Max - range.Min) / scale;
					float quantizedHeight = MathF.Floor((h - hMin) * (float)_sampleMask / hDelta);
					outputValue = (uint)Clamp((int)quantizedHeight, 0, (int)_sampleMask - 1); // _sampleMask is reserved as 'no collision value'
				}

				// Store the sample
				uint bytePos = (uint)(sample >> 3);
				uint bitPos = (uint)(sample & 0b111);
				outputValue <<= (int)bitPos;
				JPH.Assert(bytePos + 2 < _heightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
				_heightSamples[bytePos] |= (byte)outputValue;
				_heightSamples[bytePos + 1] |= (byte)(outputValue >> 8);
				_heightSamples[bytePos + 2] |= (byte)(outputValue >> 16);
				sample += (int)settings.BitsPerSample;
			}

		// Calculate the active edges
		CalculateActiveEdges(settings);

		// Compress material indices
		if (_materials.Count > 1 || settings.MaterialsCapacity > 1)
			StoreMaterialIndices(settings);

		result.Set(this);
	}

	// The destructor frees _rangeBlocks, a native block that also holds _heightSamples and _activeEdges (see AllocateBuffers).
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
		if (_rangeBlocks != null)
			NativeMemory.AlignedFree(_rangeBlocks);
		_rangeBlocks = null;
		_heightSamples = null;
		_activeEdges = null;
	}

	/// <summary>
	/// Clone this shape. Can be used to avoid race conditions. See the documentation of this class for more information.
	/// </summary>
	public HeightFieldShape Clone()
	{
		HeightFieldShape clone = new();
		clone.UserData = UserData;

		clone._offset = _offset;
		clone._scale = _scale;
		clone._sampleCount = _sampleCount;
		clone._blockSize = _blockSize;
		clone._bitsPerSample = _bitsPerSample;
		clone._sampleMask = _sampleMask;
		clone._minSample = _minSample;
		clone._maxSample = _maxSample;

		if (_rangeBlocks != null) // Height field without collision has no buffers
		{
			clone.AllocateBuffers();
			new ReadOnlySpan<byte>(_rangeBlocks, (int)(_rangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + _heightSamplesSize + _activeEdgesSize)).CopyTo(new Span<byte>(clone._rangeBlocks, (int)(_rangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + _heightSamplesSize + _activeEdgesSize))); // Copy the entire buffer in 1 go
		}

		clone._materials.EnsureCapacity(_materials.Capacity); // Ensure we keep the capacity of the original
		clone._materials = new PhysicsMaterialList(_materials);
		clone._materialIndices = new List<byte>(_materialIndices);
		clone._numBitsPerMaterialIndex = _numBitsPerMaterialIndex;

#if JPH_DEBUG_RENDERER
		clone._geometry = new List<DebugRenderer.Geometry>(_geometry);
		clone._cachedUseMaterialColors = _cachedUseMaterialColors;
#endif // JPH_DEBUG_RENDERER

		return clone;
	}

	// See Shape.MustBeStatic
	public override bool MustBeStatic() => true;

	/// <summary>
	/// Get the size of the height field. Note that this will always be rounded up to the nearest multiple of BlockSize.
	/// </summary>
	public uint SampleCount => _sampleCount;

	/// <summary>
	/// Get the size of a block
	/// </summary>
	public uint BlockSize => _blockSize;

	// See Shape.GetLocalBounds
	public override AABox GetLocalBounds()
	{
		if (_minSample == NoCollisionValue16)
		{
			// This whole height field shape doesn't have any collision, return the center point
			Vec3 center = _offset + 0.5f * _scale * new Vec3((float)(_sampleCount - 1), 0.0f, (float)(_sampleCount - 1));
			return new AABox(center, center);
		}
		else
		{
			// Bounding box based on min and max sample height
			Vec3 bmin = _offset + _scale * new Vec3(0.0f, (float)_minSample, 0.0f);
			Vec3 bmax = _offset + _scale * new Vec3((float)(_sampleCount - 1), (float)_maxSample, (float)(_sampleCount - 1));
			return new AABox(bmin, bmax);
		}
	}

	// See Shape.GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive() => GetSubShapeIDBits();

	// See Shape.GetInnerRadius
	public override float GetInnerRadius() => 0.0f;

	// See Shape.GetMassProperties
	public override MassProperties GetMassProperties() =>
		// Object should always be static, return default mass properties
		new MassProperties();

	// See Shape.GetMaterial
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
		if (_materials.Count == 0)
			return PhysicsMaterial.Default;
		if (_materials.Count == 1)
			return _materials[0];

		uint countMin1 = _sampleCount - 1;
		JPH.Assert(x < countMin1);
		JPH.Assert(y < countMin1);

		// Calculate at which bit the material index starts
		uint bitPos = (x + y * countMin1) * _numBitsPerMaterialIndex;
		uint bytePos = bitPos >> 3;
		bitPos &= 0b111;

		// Read the material index
		JPH.Assert(bytePos + 1 < _materialIndices.Count);
		ReadOnlySpan<byte> materialIndices = CollectionsMarshal.AsSpan(_materialIndices).Slice((int)bytePos);
		ushort materialIndex = (ushort)((ushort)materialIndices[0] + (ushort)((ushort)materialIndices[1] << 8));
		materialIndex >>= (int)bitPos;
		materialIndex &= (ushort)((1 << (int)_numBitsPerMaterialIndex) - 1);

		// Return the material
		return _materials[materialIndex];
	}

	// See Shape.GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3 localSurfacePosition)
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

	// See Shape.GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3 direction, Vec3 scale, Mat44 centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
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

	// See Shape.GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44 centerOfMassTransform, Vec3 scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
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
	// See Shape.Draw
	// Visitor used to draw the triangle outlines
	private struct Draw_Visitor : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public Draw_Visitor(HeightFieldShape shape, DebugRenderer renderer, RMat44Arg transform)
		{
			Shape = shape;
			Renderer = renderer;
			Transform = transform;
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
		public readonly int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			UVec4 valid = Vec4.LessOrEqual(boundsMinY, boundsMaxY);
			return CountAndSortTrues(valid, ref properties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 inV1, Vec3 inV2)
		{
			// Determine active edges
			byte activeEdges = Shape.GetEdgeFlags(x, y, triangle);

			// Loop through edges
			Span<Vec3> v = [v0, inV1, inV2];
			for (uint edgeIdx = 0; edgeIdx < 3; ++edgeIdx)
			{
				RVec3 v1 = Transform * v[(int)edgeIdx];
				RVec3 v2 = Transform * v[(int)((edgeIdx + 1) % 3)];

				// Draw active edge as a green arrow, other edges as grey
				if ((activeEdges & (1 << (int)edgeIdx)) != 0)
					Renderer.DrawArrow(v1, v2, Color.Green, 0.01f);
				else
					Renderer.DrawLine(v1, v2, Color.Grey);
			}
		}

		public HeightFieldShape Shape;
		public DebugRenderer Renderer;
		public RMat44 Transform;
	}

	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3 scale, Color inColor, bool useMaterialColors, bool drawWireframe)
	{
		// Don't draw anything if we don't have any collision
		if (_heightSamplesSize == 0)
			return;

		// Reset the batch if we switch coloring mode
		if (_cachedUseMaterialColors != useMaterialColors)
		{
			_geometry.Clear();
			_cachedUseMaterialColors = useMaterialColors;
		}

		if (_geometry.Count == 0)
		{
			// Divide terrain in triangle batches of max 64x64x2 triangles to allow better culling of the terrain
			uint blockSize = (64u < _sampleCount ? 64u : _sampleCount);
			for (uint by = 0; by < _sampleCount; by += blockSize)
				for (uint bx = 0; bx < _sampleCount; bx += blockSize)
				{
					// Create vertices for a block
					List<DebugRenderer.Triangle> triangles = new List<DebugRenderer.Triangle>();
					triangles.Resize((int)(blockSize * blockSize * 2));
					Span<DebugRenderer.Triangle> trianglesSpan = CollectionsMarshal.AsSpan(triangles);
					int outTri = 0;
					for (uint y = by, maxY = ((_sampleCount - 1) < (by + blockSize) ? (_sampleCount - 1) : (by + blockSize)); y < maxY; ++y)
						for (uint x = bx, maxX = ((_sampleCount - 1) < (bx + blockSize) ? (_sampleCount - 1) : (bx + blockSize)); x < maxX; ++x)
							if (!IsNoCollision(x, y) && !IsNoCollision(x + 1, y + 1))
							{
								Vec3 x1y1 = GetPosition(x, y);
								Vec3 x2y2 = GetPosition(x + 1, y + 1);
								Color color = useMaterialColors ? GetMaterial(x, y).GetDebugColor() : Color.White;

								if (!IsNoCollision(x, y + 1))
								{
									Vec3 x1y2 = GetPosition(x, y + 1);

									x1y1.StoreFloat3(out trianglesSpan[outTri].V[0].Position);
									x1y2.StoreFloat3(out trianglesSpan[outTri].V[1].Position);
									x2y2.StoreFloat3(out trianglesSpan[outTri].V[2].Position);

									Vec3 normal = (x2y2 - x1y2).Cross(x1y1 - x1y2).Normalized();
									foreach (ref DebugRenderer.Vertex v in (Span<DebugRenderer.Vertex>)trianglesSpan[outTri].V)
									{
										v.Color = color;
										v.UV = new Float2(0, 0);
										normal.StoreFloat3(out v.Normal);
									}

									++outTri;
								}

								if (!IsNoCollision(x + 1, y))
								{
									Vec3 x2y1 = GetPosition(x + 1, y);

									x1y1.StoreFloat3(out trianglesSpan[outTri].V[0].Position);
									x2y2.StoreFloat3(out trianglesSpan[outTri].V[1].Position);
									x2y1.StoreFloat3(out trianglesSpan[outTri].V[2].Position);

									Vec3 normal = (x1y1 - x2y1).Cross(x2y2 - x2y1).Normalized();
									foreach (ref DebugRenderer.Vertex v in (Span<DebugRenderer.Vertex>)trianglesSpan[outTri].V)
									{
										v.Color = color;
										v.UV = new Float2(0, 0);
										normal.StoreFloat3(out v.Normal);
									}

									++outTri;
								}
							}

					// Resize triangles array to actual amount of triangles written
					nuint numTriangles = (nuint)outTri;
					triangles.Resize((int)numTriangles);

					// Create batch
					if (numTriangles > 0)
						_geometry.Add(new DebugRenderer.Geometry(renderer.CreateTriangleBatch(triangles), DebugRenderer.CalculateBounds(MemoryMarshal.Cast<DebugRenderer.Triangle, DebugRenderer.Vertex>(CollectionsMarshal.AsSpan(triangles)).Slice(0, (int)(3 * numTriangles)))));
				}
		}

		// Get transform including scale
		RMat44 transform = centerOfMassTransform.PreScaled(scale);

		// Test if the shape is scaled inside out
		DebugRenderer.CullMode cullMode = ScaleHelpers.IsInsideOut(scale) ? DebugRenderer.CullMode.CullFrontFace : DebugRenderer.CullMode.CullBackFace;

		// Determine the draw mode
		DebugRenderer.DrawMode drawMode = drawWireframe ? DebugRenderer.DrawMode.Wireframe : DebugRenderer.DrawMode.Solid;

		// Draw the geometry
		foreach (DebugRenderer.Geometry b in _geometry)
			renderer.DrawGeometry(transform, inColor, b, cullMode, DebugRenderer.CastShadow.On, drawMode);

		if (DrawTriangleOutlines)
		{
			Draw_Visitor visitor = new Draw_Visitor(this, renderer, centerOfMassTransform.PreScaled(scale));
			WalkHeightField(ref visitor);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape.CastRay
	// Visitor used by CastRay
	private ref struct CastRay_Visitor : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor(HeightFieldShape shape, in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
		{
			Hit = ref hit;
			RayOrigin = ray.Origin;
			RayDirection = ray.Direction;
			RayInvDirection = new RayInvDirection(ray.Direction);
			Shape = shape;
			SubShapeIDCreator = subShapeIDCreator;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Hit.Fraction <= 0.0f;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => DistanceStack[stackTop] < Hit.Fraction;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(RayOrigin, RayInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, Hit.Fraction, ref properties, ((Span<float>)DistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2)
		{
			float fraction = RayTriangle(RayOrigin, RayDirection, v0, v1, v2);
			if (fraction < Hit.Fraction)
			{
				// It's a closer hit
				Hit.Fraction = fraction;
				Hit.SubShapeID2 = Shape.EncodeSubShapeID(SubShapeIDCreator, x, y, triangle);
				ReturnValue = true;
			}
		}

		public ref RayCastResult Hit;
		public Vec3 RayOrigin;
		public Vec3 RayDirection;
		public RayInvDirection RayInvDirection;
		public HeightFieldShape Shape;
		public SubShapeIDCreator SubShapeIDCreator;
		public bool ReturnValue = false;
		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
	}

	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		CastRay_Visitor visitor = new(this, ray, subShapeIDCreator, ref hit);
		WalkHeightField(ref visitor);

		return visitor.ReturnValue;
	}

	// Visitor used by CastRay
	private struct CastRay_Visitor_2 : IHeightFieldVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor_2(HeightFieldShape shape, in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector)
		{
			Collector = collector;
			RayOrigin = ray.Origin;
			RayDirection = ray.Direction;
			RayInvDirection = new RayInvDirection(ray.Direction);
			BackFaceMode = rayCastSettings.BackFaceModeTriangles;
			Shape = shape;
			SubShapeIDCreator = subShapeIDCreator;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => Collector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => DistanceStack[stackTop] < Collector.GetEarlyOutFraction();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(RayOrigin, RayInvDirection, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, Collector.GetEarlyOutFraction(), ref properties, ((Span<float>)DistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2)
		{
			// Back facing check
			if (BackFaceMode == BackFaceMode.IgnoreBackFaces && (v2 - v0).Cross(v1 - v0).Dot(RayDirection) < 0)
				return;

			// Check the triangle
			float fraction = RayTriangle(RayOrigin, RayDirection, v0, v1, v2);
			if (fraction < Collector.GetEarlyOutFraction())
			{
				RayCastResult hit = new();
				hit.BodyID = TransformedShape.GetBodyID(Collector.GetContext());
				hit.Fraction = fraction;
				hit.SubShapeID2 = Shape.EncodeSubShapeID(SubShapeIDCreator, x, y, triangle);
				Collector.AddHit(hit);
			}
		}

		public CastRayCollector Collector;
		public Vec3 RayOrigin;
		public Vec3 RayDirection;
		public RayInvDirection RayInvDirection;
		public BackFaceMode BackFaceMode;
		public HeightFieldShape Shape;
		public SubShapeIDCreator SubShapeIDCreator;
		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		// Test shape filter
		shapeFilter ??= new ShapeFilter();
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.ID))
			return;

		CastRay_Visitor_2 visitor = new(this, ray, rayCastSettings, subShapeIDCreator, collector);
		WalkHeightField(ref visitor);
	}

	// See: Shape.CollidePoint
	public override void CollidePoint(Vec3 point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		// A height field doesn't have volume, so we can't test insideness
	}

	// See: Shape.CollideSoftBodyVertices
	// Visitor used by CollideSoftBodyVertices
	private struct CollideSoftBodyVertices_Visitor : IHeightFieldVisitor
	{
		// Members of CollideSoftBodyVerticesVsTriangles
		public CollideSoftBodyVertices_Visitor(Mat44 centerOfMassTransform, Vec3 scale)
		{
			Transform = centerOfMassTransform;
			InvTransform = Transform.InversedRotationTranslation();
			Scale = scale;
			NormalSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void StartVertex(in CollideSoftBodyVertexIterator vertex)
		{
			LocalPosition = InvTransform * vertex.Position;
			ClosestDistanceSq = FLT_MAX;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void ProcessTriangle(Vec3 inV0, Vec3 inV1, Vec3 inV2)
		{
			// Apply the scale to the triangle
			Vec3 v0 = Scale * inV0;
			Vec3 v1 = Scale * inV1;
			Vec3 v2 = Scale * inV2;

			// Get the closest point from the vertex to the triangle
			uint set;
			Vec3 closestPoint = ClosestPoint.GetClosestPointOnTriangle(v0 - LocalPosition, v1 - LocalPosition, v2 - LocalPosition, out set);
			float distSq = closestPoint.LengthSq();
			if (distSq < ClosestDistanceSq)
			{
				V0 = v0;
				V1 = v1;
				V2 = v2;
				mClosestPoint = closestPoint;
				ClosestDistanceSq = distSq;
				Set = set;
			}
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void FinishVertex(in CollideSoftBodyVertexIterator vertex, int collidingShapeIndex)
		{
			if (ClosestDistanceSq < FLT_MAX)
			{
				// Convert triangle to world space
				Vec3 v0 = Transform * V0;
				Vec3 v1 = Transform * V1;
				Vec3 v2 = Transform * V2;
				Vec3 triangleNormal = NormalSign * (v1 - v0).Cross(v2 - v0).NormalizedOr(Vec3.AxisY());

				if (Set == 0b111)
				{
					// Closest is interior to the triangle, use plane as collision plane but don't allow more than TriangleThickness penetration
					// because otherwise a triangle half a level a way will have a huge penetration if it is back facing
					float penetration = triangleNormal.Dot(v0 - vertex.Position);
					if (penetration < TriangleThickness && vertex.UpdatePenetration(penetration))
						vertex.SetCollision(Plane.FromPointAndNormal(v0, triangleNormal), collidingShapeIndex);
				}
				else
				{
					// Closest point is on an edge or vertex, use closest point as collision plane
					Vec3 closestPoint = Transform * (LocalPosition + mClosestPoint);
					Vec3 normal = vertex.Position - closestPoint;
					if (normal.Dot(triangleNormal) > 0.0f) // Ignore back facing edges
					{
						float normalLength = normal.Length();
						float penetration = -normalLength;
						if (vertex.UpdatePenetration(penetration))
							vertex.SetCollision(Plane.FromPointAndNormal(closestPoint, normalLength > 0.0f ? normal / normalLength : triangleNormal), collidingShapeIndex);
					}
				}
			}
		}

		/// <summary>
		/// Triangles are considered to have some thickness. This thickness extends backwards along the negative triangle normal.
		/// Make this value smaller than the smallest 'wall thickness' so that the back side of the triangle doesn't protrude through the other side.
		/// Make this value too small and tunneling is more likely to occur.
		/// </summary>
		public static float TriangleThickness = 0.1f;

		public Mat44 Transform;
		public Mat44 InvTransform;
		public Vec3 Scale;
		public Vec3 LocalPosition;
		public Vec3 V0, V1, V2;
		public Vec3 mClosestPoint;
		public float NormalSign;
		public float ClosestDistanceSq;
		public uint Set;

		public static implicit operator CollideSoftBodyVerticesVsTriangles(in CollideSoftBodyVertices_Visitor value)
		{
			CollideSoftBodyVerticesVsTriangles result = new();
			result.Transform = value.Transform;
			result.InvTransform = value.InvTransform;
			result.Scale = value.Scale;
			result.LocalPosition = value.LocalPosition;
			result.V0 = value.V0;
			result.V1 = value.V1;
			result.V2 = value.V2;
			result.mClosestPoint = value.mClosestPoint;
			result.NormalSign = value.NormalSign;
			result.ClosestDistanceSq = value.ClosestDistanceSq;
			result.Set = value.Set;
			return result;
		}

		// Members of CollideSoftBodyVertices_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => false;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => DistanceStack[stackTop] < ClosestDistanceSq;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(Scale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Get distance to vertex
			Vec4 distSq = AABox4DistanceSqToPoint(LocalPosition, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distSq = Vec4.Select(Vec4.Replicate(FLT_MAX), distSq, Vec4.LessOrEqual(boundsMinY, boundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distSq, ClosestDistanceSq, ref properties, ((Span<float>)DistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2) => ProcessTriangle(v0, v1, v2);

		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
	}

	public override void CollideSoftBodyVertices(Mat44 centerOfMassTransform, Vec3 scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		CollideSoftBodyVertices_Visitor visitor = new(centerOfMassTransform, scale);

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.InvMass > 0.0f)
			{
				visitor.StartVertex(v);
				WalkHeightField(ref visitor);
				visitor.FinishVertex(v, collidingShapeIndex);
			}
	}

	// See Shape.GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale) =>
		// static_assert(sizeof(HSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH_ASSERT(IsAligned(&ioContext, alignof(HSGetTrianglesContext)));

		context.Data = new HSGetTrianglesContext(this, box, positionCOM, rotation, scale);

	// See Shape.GetTrianglesNext
	[System.Runtime.CompilerServices.SkipLocalsInit]
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 1, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(maxTrianglesRequested >= GetTrianglesMinTrianglesRequested);

		// Check if we're done
		HSGetTrianglesContext context = (HSGetTrianglesContext)ioContext.Data;
		if (context.DecodeCtx.IsDoneWalking)
			return 0;

		// The visitor writes through a pointer like the source; the span is pinned for the duration of the walk
		JPH.Assert(triangleVertices.Length >= 3 * maxTrianglesRequested);
		fixed (Float3* triangle_vertices = triangleVertices)
		{
			// Store parameters on context
			context.MaxTrianglesRequested = maxTrianglesRequested;
			context.TriangleVertices = triangle_vertices;
			// The context outlives this call and cannot hold a span, so the visitor fills a temporary that is copied out below
			PhysicsMaterial[] materialsBuffer = materials.IsEmpty ? null : new PhysicsMaterial[materials.Length];
			context.Materials = materialsBuffer;
			context.mShouldAbort = false; // Reset the abort flag
			context.NumTrianglesFound = 0;

			// Continue (or start) walking the height field
			int arraySize = GetWalkArraySize();
			Span<Vec3> vertices = stackalloc Vec3[arraySize];
			Span<bool> noCollision = stackalloc bool[arraySize];
			context.DecodeCtx.WalkHeightField(ref context, vertices, noCollision);

			materialsBuffer?.AsSpan(0, context.NumTrianglesFound).CopyTo(materials);
		}
		return context.NumTrianglesFound;
	}

	/// <summary>
	/// Get height field position at sampled location (x, y).
	/// where x and y are integers in the range x e [0, SampleCount - 1] and y e [0, SampleCount - 1].
	/// </summary>
	public Vec3 GetPosition(uint x, uint y)
	{
		// Test if there are any samples
		if (_heightSamplesSize == 0)
			return _offset + _scale * new Vec3((float)x, 0.0f, (float)y);

		// Get block location
		uint bx = x / _blockSize;
		uint by = y / _blockSize;

		// Calculate offset and stride
		uint numBlocks = NumBlocks;
		uint rangeBlockOffset, rangeBlockStride;
		GetRangeBlockOffsetAndStride(numBlocks, GetMaxLevel(numBlocks), out rangeBlockOffset, out rangeBlockStride);

		float offset, scale;
		GetBlockOffsetAndScale(bx, by, rangeBlockOffset, rangeBlockStride, out offset, out scale);

		bool noCollision;
		return GetPosition(x, y, offset, scale, out noCollision);
	}

	/// <summary>
	/// Check if height field at sampled location (x, y) has collision (has a hole or not)
	/// </summary>
	public bool IsNoCollision(uint x, uint y) => _heightSamplesSize == 0 || GetHeightSample(x, y) == _sampleMask;

	/// <summary>
	/// Projects localPosition (a point in the space of the shape) along the Y axis onto the surface and returns it in surfacePosition.
	/// When there is no surface position (because of a hole or because the point is outside the heightfield) the function will return false.
	/// </summary>
	public bool ProjectOntoSurface(Vec3 localPosition, out Vec3 surfacePosition, out SubShapeID subShapeID)
	{
		surfacePosition = default;
		subShapeID = default;

		// Check if we have collision
		if (_heightSamplesSize == 0)
			return false;

		// Convert coordinate to integer space
		Vec3 integerSpace = (localPosition - _offset) / _scale;

		// Get x coordinate and fraction
		float xFrac = integerSpace.GetX();
		if (xFrac < 0.0f || xFrac >= _sampleCount - 1)
			return false;
		uint x = (uint)MathF.Floor(xFrac);
		xFrac -= x;

		// Get y coordinate and fraction
		float yFrac = integerSpace.GetZ();
		if (yFrac < 0.0f || yFrac >= _sampleCount - 1)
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
	/// </summary>
	/// <param name="subShapeID">The sub shape ID to decode</param>
	/// <param name="x">X coordinate of the triangle (in the range [0, SampleCount - 2])</param>
	/// <param name="y">Y coordinate of the triangle (in the range [0, SampleCount - 2])</param>
	/// <param name="triangleIndex">Triangle within the quad (0 = lower triangle or 1 = upper triangle)</param>
	public void GetSubShapeCoordinates(in SubShapeID subShapeID, out uint x, out uint y, out uint triangleIndex) => DecodeSubShapeID(subShapeID, out x, out y, out triangleIndex);

	/// <summary>
	/// Get the range of height values that this height field can encode. Can be used to determine the allowed range when setting the height values with SetHeights.
	/// </summary>
	public float GetMinHeightValue() => _offset.GetY();
	public float GetMaxHeightValue() => _offset.GetY() + _scale.GetY() * HeightFieldShapeConstants.MaxHeightValue16;

	/// <summary>
	/// Get the height values of a block of data.
	/// Note that the height values are decompressed so will be slightly different from what the shape was originally created with.
	/// </summary>
	/// <param name="inX">Start X position, must be a multiple of BlockSize and in the range [0, SampleCount - 1]</param>
	/// <param name="inY">Start Y position, must be a multiple of BlockSize and in the range [0, SampleCount - 1]</param>
	/// <param name="sizeX">Number of samples in X direction, must be a multiple of BlockSize and in the range [0, SampleCount - inX]</param>
	/// <param name="sizeY">Number of samples in Y direction, must be a multiple of BlockSize and in the range [0, SampleCount - inY]</param>
	/// <param name="heights">Returned height values, must be at least sizeX * sizeY floats. Values are returned in x-major order and can be NoCollisionValue.</param>
	/// <param name="heightsStride">Stride in floats between two consecutive rows of heights (can be negative if the data is upside down).</param>
	// The source's pointer is heights[heightsStart]: the span covers every element the call touches, so with a negative stride heightsStart is the index of the first row, after the rows that follow it.
	public void GetHeights(uint inX, uint inY, uint sizeX, uint sizeY, Span<float> heights, int heightsStart, nint heightsStride)
	{
		if (sizeX == 0 || sizeY == 0)
			return;

		JPH.Assert(inX % _blockSize == 0 && inY % _blockSize == 0);
		JPH.Assert(inX < _sampleCount && inY < _sampleCount);
		JPH.Assert(inX + sizeX <= _sampleCount && inY + sizeY <= _sampleCount);

		// Test if there are any samples
		if (_heightSamplesSize == 0)
		{
			// No samples, return the offset
			float offset = _offset.GetY();
			int outHeightsStart = heightsStart;
			for (uint y = 0; y < sizeY; ++y, outHeightsStart += (int)heightsStride)
				for (uint x = 0; x < sizeX; ++x)
					heights[outHeightsStart + (int)x] = offset;
		}
		else
		{
			// Calculate offset and stride
			uint numBlocks = NumBlocks;
			uint rangeBlockOffset, rangeBlockStride;
			GetRangeBlockOffsetAndStride(numBlocks, GetMaxLevel(numBlocks), out rangeBlockOffset, out rangeBlockStride);

			// Loop over blocks
			uint blockStartX = inX / _blockSize;
			uint blockStartY = inY / _blockSize;
			uint numBlocksX = sizeX / _blockSize;
			uint numBlocksY = sizeY / _blockSize;
			for (uint blockY = 0; blockY < numBlocksY; ++blockY)
				for (uint blockX = 0; blockX < numBlocksX; ++blockX)
				{
					// Get offset and scale for block
					float offset, scale;
					GetBlockOffsetAndScale(blockStartX + blockX, blockStartY + blockY, rangeBlockOffset, rangeBlockStride, out offset, out scale);

					// Adjust by global offset and scale
					// Note: This is the math applied in GetPosition() written out to reduce calculations in the inner loop
					scale *= _scale.GetY();
					offset = _offset.GetY() + _scale.GetY() * offset + 0.5f * scale;

					// Loop over samples in block
					for (uint sampleY = 0; sampleY < _blockSize; ++sampleY)
						for (uint sampleX = 0; sampleX < _blockSize; ++sampleX)
						{
							// Calculate output coordinate
							uint outputX = blockX * _blockSize + sampleX;
							uint outputY = blockY * _blockSize + sampleY;

							// Get quantized value
							ushort heightSample = GetHeightSample(inX + outputX, inY + outputY);

							// Dequantize
							float h = heightSample != _sampleMask ? offset + heightSample * scale : NoCollisionValue;
							heights[(int)(heightsStart + (nint)outputY * heightsStride + (nint)outputX)] = h;
						}
				}
		}
	}

	/// <summary>
	/// Set the height values of a block of data.
	/// Note that this requires decompressing and recompressing a border of size BlockSize in the negative x/y direction so will cause some precision loss.
	/// Beware this can create a race condition if you're running collision queries in parallel. See class documentation for more information.
	/// </summary>
	/// <param name="x">Start X position, must be a multiple of BlockSize and in the range [0, SampleCount - 1]</param>
	/// <param name="inY">Start Y position, must be a multiple of BlockSize and in the range [0, SampleCount - 1]</param>
	/// <param name="sizeX">Number of samples in X direction, must be a multiple of BlockSize and in the range [0, SampleCount - x]</param>
	/// <param name="sizeY">Number of samples in Y direction, must be a multiple of BlockSize and in the range [0, SampleCount - inY]</param>
	/// <param name="inHeights">The new height values to set, must be an array of sizeX * sizeY floats, can be NoCollisionValue. Values outside of the range [GetMinHeightValue(), GetMaxHeightValue()] will be clamped.</param>
	/// <param name="heightsStride">Stride in floats between two consecutive rows of inHeights (can be negative if the data is upside down).</param>
	/// <param name="allocator">Allocator to use for temporary memory</param>
	/// <param name="activeEdgeCosThresholdAngle">Cosine of the threshold angle (if the angle between the two triangles is bigger than this, the edge is active, note that a concave edge is always inactive).</param>
	// The source's pointer is inHeights[heightsStart]: the span covers every element the call touches, so with a negative stride heightsStart is the index of the first row, after the rows that follow it.
	public void SetHeights(uint x, uint inY, uint sizeX, uint sizeY, ReadOnlySpan<float> inHeights, int heightsStart, nint heightsStride, TempAllocator allocator, float activeEdgeCosThresholdAngle = 0.996195f)
	{
		if (sizeX == 0 || sizeY == 0)
			return;

		JPH.Assert(_heightSamplesSize > 0);
		JPH.Assert(x % _blockSize == 0 && inY % _blockSize == 0);
		JPH.Assert(x < _sampleCount && inY < _sampleCount);
		JPH.Assert(x + sizeX <= _sampleCount && inY + sizeY <= _sampleCount);

		// If we have a block in negative x/y direction, we will affect its range so we need to take it into account
		bool needTempHeights = false;
		uint affectedX = x;
		uint affectedY = inY;
		uint affectedSizeX = sizeX;
		uint affectedSizeY = sizeY;
		if (x > 0) { affectedX -= _blockSize; affectedSizeX += _blockSize; needTempHeights = true; }
		if (inY > 0) { affectedY -= _blockSize; affectedSizeY += _blockSize; needTempHeights = true; }

		// If we have a block in positive x/y direction, our ranges are affected by it so we need to take it into account
		uint heightsSizeX = affectedSizeX;
		uint heightsSizeY = affectedSizeY;
		if (x + sizeX < _sampleCount) { heightsSizeX += _blockSize; needTempHeights = true; }
		if (inY + sizeY < _sampleCount) { heightsSizeY += _blockSize; needTempHeights = true; }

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
		uint numBlocks = NumBlocks;
		uint rangeBlockOffset, rangeBlockStride;
		uint maxLevel = GetMaxLevel(numBlocks);
		GetRangeBlockOffsetAndStride(numBlocks, maxLevel, out rangeBlockOffset, out rangeBlockStride);

		// Loop over blocks
		uint blockStartX = affectedX / _blockSize;
		uint blockStartY = affectedY / _blockSize;
		uint numBlocksX = affectedSizeX / _blockSize;
		uint numBlocksY = affectedSizeY / _blockSize;
		for (uint blockY = 0, sampleStartY = 0; blockY < numBlocksY; ++blockY, sampleStartY += _blockSize)
			for (uint blockX = 0, sampleStartX = 0; blockX < numBlocksX; ++blockX, sampleStartX += _blockSize)
			{
				// Determine quantized min and max value for block
				// Note that we need to include 1 extra row in the positive x/y direction to account for connecting triangles
				int minValue = 0xffff;
				int maxValue = 0;
				uint sampleXEnd = ((_sampleCount - affectedX) < (sampleStartX + _blockSize + 1) ? (_sampleCount - affectedX) : (sampleStartX + _blockSize + 1));
				uint sampleYEnd = ((_sampleCount - affectedY) < (sampleStartY + _blockSize + 1) ? (_sampleCount - affectedY) : (sampleStartY + _blockSize + 1));
				for (uint sampleY = sampleStartY; sampleY < sampleYEnd; ++sampleY)
					for (uint sampleX = sampleStartX; sampleX < sampleXEnd; ++sampleX)
					{
						float h = heights[(int)(heights_start + (nint)sampleY * heights_stride + (nint)sampleX)];
						if (h != NoCollisionValue)
						{
							int quantizedHeight = Clamp((int)MathF.Floor((h - _offset.GetY()) / _scale.GetY()), 0, (int)(MaxHeightValue16 - 1));
							minValue = (quantizedHeight < minValue ? quantizedHeight : minValue);
							maxValue = (maxValue < (quantizedHeight + 1) ? (quantizedHeight + 1) : maxValue);
						}
					}
				if (minValue > maxValue)
					minValue = maxValue = NoCollisionValue16;

				// Update range for block
				RangeBlock* rangeBlock;
				uint indexInBlock;
				GetRangeBlock(blockStartX + blockX, blockStartY + blockY, rangeBlockOffset, rangeBlockStride, out rangeBlock, out indexInBlock);
				rangeBlock->Min[(int)indexInBlock] = (ushort)minValue;
				rangeBlock->Max[(int)indexInBlock] = (ushort)maxValue;

				// Get offset and scale for block
				float offsetBlock = (float)minValue;
				float scaleBlock = (float)(maxValue - minValue) / (float)_sampleMask;

				// Calculate scale and offset using the formula used in GetPosition() solved for the quantized height (excluding 0.5 because we round down while quantizing)
				float scale = scaleBlock * _scale.GetY();
				float offset = _offset.GetY() + offsetBlock * _scale.GetY();

				// Loop over samples in block
				sampleXEnd = sampleStartX + _blockSize;
				sampleYEnd = sampleStartY + _blockSize;
				for (uint sampleY = sampleStartY; sampleY < sampleYEnd; ++sampleY)
					for (uint sampleX = sampleStartX; sampleX < sampleXEnd; ++sampleX)
					{
						// Quantize height
						float h = heights[(int)(heights_start + (nint)sampleY * heights_stride + (nint)sampleX)];
						ushort quantizedHeight = h != NoCollisionValue ? (ushort)Clamp((int)MathF.Floor((h - offset) / scale), 0, (int)_sampleMask - 1) : _sampleMask;

						// Determine bit position of sample
						uint sample = ((affectedY + sampleY) * _sampleCount + affectedX + sampleX) * (uint)_bitsPerSample;
						uint bytePos = sample >> 3;
						uint bitPos = sample & 0b111;

						// Update the height value sample
						JPH.Assert(bytePos + 2 < _heightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
						byte* heightSamples = _heightSamples + bytePos;
						uint heightSample = (uint)heightSamples[0] | ((uint)heightSamples[1] << 8) | ((uint)heightSamples[2] << 16);
						heightSample &= ~((uint)_sampleMask << (int)bitPos);
						heightSample |= (uint)quantizedHeight << (int)bitPos;
						heightSamples[0] = (byte)heightSample;
						heightSamples[1] = (byte)(heightSample >> 8);
						heightSamples[2] = (byte)(heightSample >> 16);
					}
			}

		// Update active edges
		// Note that we must take an extra row on all sides to account for connecting triangles
		uint aeX = x > 1 ? x - 2 : 0;
		uint aeY = inY > 1 ? inY - 2 : 0;
		uint aeSx = ((_sampleCount - 1) < (x + sizeX + 1) ? (_sampleCount - 1) : (x + sizeX + 1)) - aeX;
		uint aeSy = ((_sampleCount - 1) < (inY + sizeY + 1) ? (_sampleCount - 1) : (inY + sizeY + 1)) - aeY;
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
			uint dstRangeBlockOffset = s_gridOffsets[maxLevel - 2];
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
					ushort minValue = 0xffff;
					ushort maxValue = 0;
					for (uint i = 0; i < 4; ++i)
						if (srcRangeBlock->Min[(int)i] != NoCollisionValue16)
						{
							minValue = (srcRangeBlock->Min[(int)i] < minValue ? srcRangeBlock->Min[(int)i] : minValue);
							maxValue = (maxValue < srcRangeBlock->Max[(int)i] ? srcRangeBlock->Max[(int)i] : maxValue);
						}

					// Write to destination block
					RangeBlock* dstRangeBlock;
					uint indexInDstBlock;
					GetRangeBlock(blockX >> 1, blockY >> 1, dstRangeBlockOffset, dstRangeBlockStride, out dstRangeBlock, out indexInDstBlock);
					dstRangeBlock->Min[(int)indexInDstBlock] = (ushort)minValue;
					dstRangeBlock->Max[(int)indexInDstBlock] = (ushort)maxValue;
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
		_minSample = 0xffff;
		_maxSample = 0;
		for (uint i = 0; i < 4; ++i)
			if (_rangeBlocks[0].Min[(int)i] != NoCollisionValue16)
			{
				_minSample = (_rangeBlocks[0].Min[(int)i] < _minSample ? _rangeBlocks[0].Min[(int)i] : _minSample);
				_maxSample = (_maxSample < _rangeBlocks[0].Max[(int)i] ? _rangeBlocks[0].Max[(int)i] : _maxSample);
			}

#if JPH_DEBUG_RENDERER
		// Invalidate temporary rendering data
		_geometry.Clear();
#endif
	}

	/// <summary>
	/// Get the current list of materials, the indices returned by GetMaterials() will index into this list.
	/// </summary>
	public PhysicsMaterialList MaterialList => _materials;

	/// <summary>
	/// Get the material indices of a block of data.
	/// </summary>
	/// <param name="inX">Start X position, must in the range [0, SampleCount - 1]</param>
	/// <param name="inY">Start Y position, must in the range [0, SampleCount - 1]</param>
	/// <param name="sizeX">Number of samples in X direction</param>
	/// <param name="sizeY">Number of samples in Y direction</param>
	/// <param name="materials">Returned material indices, must be at least sizeX * sizeY uint8s. Values are returned in x-major order.</param>
	/// <param name="materialsStride">Stride in uint8s between two consecutive rows of materials (can be negative if the data is upside down).</param>
	// The source's pointer is materials[materialsStart]: the span covers every element the call touches, so with a negative stride materialsStart is the index of the first row, after the rows that follow it.
	public void GetMaterials(uint inX, uint inY, uint sizeX, uint sizeY, Span<byte> materials, int materialsStart, nint materialsStride)
	{
		if (sizeX == 0 || sizeY == 0)
			return;

		if (_materialIndices.Count == 0)
		{
			// Return all 0's
			for (uint y = 0; y < sizeY; ++y)
			{
				Span<byte> outIndices = materials.Slice((int)(materialsStart + (nint)y * materialsStride));
				for (uint x = 0; x < sizeX; ++x)
				{
					outIndices[0] = 0;
					outIndices = outIndices.Slice(1);
				}
			}
			return;
		}

		JPH.Assert(inX < _sampleCount && inY < _sampleCount);
		JPH.Assert(inX + sizeX < _sampleCount && inY + sizeY < _sampleCount);

		uint countMin1 = _sampleCount - 1;
		ushort materialIndexMask = (ushort)((1 << (int)_numBitsPerMaterialIndex) - 1);

		for (uint y = 0; y < sizeY; ++y)
		{
			// Calculate input position
			uint bitPos = (inX + (inY + y) * countMin1) * _numBitsPerMaterialIndex;
			ReadOnlySpan<byte> inIndices = CollectionsMarshal.AsSpan(_materialIndices).Slice((int)(bitPos >> 3));
			bitPos &= 0b111;

			// Calculate output position
			Span<byte> outIndices = materials.Slice((int)(materialsStart + (nint)y * materialsStride));

			for (uint x = 0; x < sizeX; ++x)
			{
				// Get material index
				ushort materialIndex = (ushort)((ushort)inIndices[0] + (ushort)((ushort)inIndices[1] << 8));
				materialIndex >>= (int)bitPos;
				materialIndex &= materialIndexMask;
				outIndices[0] = (byte)materialIndex;

				// Go to the next index
				bitPos += _numBitsPerMaterialIndex;
				inIndices = inIndices.Slice((int)(bitPos >> 3));
				bitPos &= 0b111;
				outIndices = outIndices.Slice(1);
			}
		}
	}

	/// <summary>
	/// Set the material indices of a block of data.
	/// Beware this can create a race condition if you're running collision queries in parallel. See class documentation for more information.
	/// </summary>
	/// <param name="inX">Start X position, must in the range [0, SampleCount - 1]</param>
	/// <param name="inY">Start Y position, must in the range [0, SampleCount - 1]</param>
	/// <param name="sizeX">Number of samples in X direction</param>
	/// <param name="sizeY">Number of samples in Y direction</param>
	/// <param name="materials">The new material indices, must be at least sizeX * sizeY uint8s. Values are returned in x-major order.</param>
	/// <param name="materialsStride">Stride in uint8s between two consecutive rows of materials (can be negative if the data is upside down).</param>
	/// <param name="materialList">The material list to use for the new material indices or nullptr if the material list should not be updated</param>
	/// <param name="allocator">Allocator to use for temporary memory</param>
	/// <returns>True if the material indices were set, false if the total number of materials exceeded 256</returns>
	// The source's pointer is materials[materialsStart]: the span covers every element the call touches, so with a negative stride materialsStart is the index of the first row, after the rows that follow it.
	public bool SetMaterials(uint inX, uint inY, uint sizeX, uint sizeY, ReadOnlySpan<byte> materials, int materialsStart, nint materialsStride, PhysicsMaterialList materialList, TempAllocator allocator)
	{
		if (sizeX == 0 || sizeY == 0)
			return true;

		JPH.Assert(inX < _sampleCount && inY < _sampleCount);
		JPH.Assert(inX + sizeX < _sampleCount && inY + sizeY < _sampleCount);

		// Remap materials
		uint materialRemapTableSize = (uint)(materialList != null ? materialList.Count : _materials.Count);
		byte* materialRemapTable = (byte*)allocator.Allocate(materialRemapTableSize);
		try
		{
			if (materialList != null)
			{
				// Conservatively reserve more space if the incoming material list is bigger
				if (materialList.Count > _materials.Count)
					_materials.EnsureCapacity(materialList.Count);

				// Create a remap table
				byte* remapEntry = materialRemapTable;
				foreach (PhysicsMaterial material in materialList)
				{
					// Try to find it in the existing list
					int it = _materials.IndexOf(material);
					if (it != -1)
					{
						// Found it, calculate index
						*remapEntry = (byte)it;
					}
					else
					{
						// Not found, add it
						if (_materials.Count >= 256)
						{
							// We can't have more than 256 materials since we use uint8 as indices
							return false;
						}
						*remapEntry = (byte)_materials.Count;
						_materials.Add(material);
					}
					++remapEntry;
				}
			}
			else
			{
				// No remapping
				for (uint i = 0; i < materialRemapTableSize; ++i)
					materialRemapTable[i] = (byte)i;
			}

			if (_materials.Count == 1)
			{
				// Only 1 material, we don't need to store the material indices
				return true;
			}

			// Check if we need to resize the material indices array
			uint countMin1 = _sampleCount - 1;
			uint newBitsPerMaterialIndex = 32 - CountLeadingZeros((uint)_materials.Count - 1);
			JPH.Assert(_numBitsPerMaterialIndex <= 8 && newBitsPerMaterialIndex <= 8);
			if (newBitsPerMaterialIndex > _numBitsPerMaterialIndex)
			{
				// Resize the material indices array
				_materialIndices.Resize((int)(((Square(countMin1) * newBitsPerMaterialIndex + 7) >> 3) + 1), (byte)0); // Add 1 byte so we don't read out of bounds when reading an uint16

				// Calculate old and new mask
				ushort oldMaterialIndexMask = (ushort)((1 << (int)_numBitsPerMaterialIndex) - 1);
				ushort newMaterialIndexMask = (ushort)((1 << (int)newBitsPerMaterialIndex) - 1);

				// Loop through the array backwards to avoid overwriting data
				Span<byte> materialIndices = CollectionsMarshal.AsSpan(_materialIndices);
				int inBitPos = (int)((countMin1 * countMin1 - 1) * _numBitsPerMaterialIndex);
				int inIndices = inBitPos >> 3;
				inBitPos &= 0b111;
				int outBitPos = (int)((countMin1 * countMin1 - 1) * newBitsPerMaterialIndex);
				int outIndices = outBitPos >> 3;
				outBitPos &= 0b111;

				while (outIndices >= 0)
				{
					// Read the material index
					ushort materialIndex = (ushort)((ushort)materialIndices[inIndices] + (ushort)((ushort)materialIndices[inIndices + 1] << 8));
					materialIndex >>= inBitPos;
					materialIndex &= oldMaterialIndexMask;

					// Write the material index
					ushort outputData = (ushort)((ushort)materialIndices[outIndices] + (ushort)((ushort)materialIndices[outIndices + 1] << 8));
					outputData &= (ushort)~(newMaterialIndexMask << outBitPos);
					outputData |= (ushort)(materialIndex << outBitPos);
					materialIndices[outIndices] = (byte)outputData;
					materialIndices[outIndices + 1] = (byte)(outputData >> 8);

					// Go to the previous index
					inBitPos -= (int)_numBitsPerMaterialIndex;
					inIndices += inBitPos >> 3;
					inBitPos &= 0b111;
					outBitPos -= (int)newBitsPerMaterialIndex;
					outIndices += outBitPos >> 3;
					outBitPos &= 0b111;
				}

				// Accept the new bits per material index
				_numBitsPerMaterialIndex = newBitsPerMaterialIndex;
			}

			ushort materialIndexMask = (ushort)((1 << (int)_numBitsPerMaterialIndex) - 1);
			for (uint y = 0; y < sizeY; ++y)
			{
				// Calculate input position
				ReadOnlySpan<byte> inIndices = materials.Slice((int)(materialsStart + (nint)y * materialsStride));

				// Calculate output position
				uint bitPos = (inX + (inY + y) * countMin1) * _numBitsPerMaterialIndex;
				Span<byte> outIndices = CollectionsMarshal.AsSpan(_materialIndices).Slice((int)(bitPos >> 3));
				bitPos &= 0b111;

				for (uint x = 0; x < sizeX; ++x)
				{
					// Update material
					ushort outputData = (ushort)((ushort)outIndices[0] + (ushort)((ushort)outIndices[1] << 8));
					outputData &= (ushort)~(materialIndexMask << (int)bitPos);
					outputData |= (ushort)(materialRemapTable[inIndices[0]] << (int)bitPos);
					outIndices[0] = (byte)outputData;
					outIndices[1] = (byte)(outputData >> 8);

					// Go to the next index
					inIndices = inIndices.Slice(1);
					bitPos += _numBitsPerMaterialIndex;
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

		stream.Write(_offset);
		stream.Write(_scale);
		stream.Write(_sampleCount);
		stream.Write(_blockSize);
		stream.Write(_bitsPerSample);
		stream.Write(_minSample);
		stream.Write(_maxSample);
		stream.Write(_materialIndices);
		stream.Write(_numBitsPerMaterialIndex);

		if (_rangeBlocks != null)
		{
			stream.Write(true);
			stream.WriteBytes(new ReadOnlySpan<byte>(_rangeBlocks, (int)(_rangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + _heightSamplesSize + _activeEdgesSize)));
		}
		else
		{
			stream.Write(false);
		}
	}

	public override void SaveMaterialState(PhysicsMaterialList materials)
	{
		materials.Clear();
		materials.AddRange(_materials);
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> materials) => _materials.Assign(materials);

	// See Shape.GetStats
	// sizeof(*this) has no C# equivalent for a class (Unsafe.SizeOf gives the size of a reference). The statistic uses
	// ObjectSizeEstimate: the object header plus the fields of Shape and of this class, without padding.
	public override Stats GetStats()
	{
		return new Stats(
			(nuint)(ObjectSizeEstimate()
				+ _materials.Count * Unsafe.SizeOf<PhysicsMaterial>()
				+ _rangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>()
				+ _heightSamplesSize * sizeof(byte)
				+ _activeEdgesSize * sizeof(byte)
				+ _materialIndices.Count * sizeof(byte)),
			_heightSamplesSize == 0 ? 0 : Square(_sampleCount - 1) * 2);
	}

	/// <summary>
	/// Estimate of sizeof(*this) for GetStats: object header and method table pointer, the fields of Shape (UserData, mShapeType, mShapeSubType)
	/// and the fields of this class (_offset, _scale, 5 uint32 sizes, _bitsPerSample, 3 uint16 sample values, 3 buffer pointers, 2 list references, _numBitsPerMaterialIndex)
	/// </summary>
	internal static int ObjectSizeEstimate()
	{
		return 2 * IntPtr.Size
			+ sizeof(ulong) + sizeof(ShapeType) + sizeof(ShapeSubType)
			+ 2 * sizeof(Vec3)
			+ 5 * sizeof(uint)
			+ sizeof(byte)
			+ 3 * sizeof(ushort)
			+ 3 * IntPtr.Size
			+ 2 * IntPtr.Size
			+ sizeof(uint);
	}

	// See Shape.GetVolume
	public override float GetVolume() => 0;

#if JPH_DEBUG_RENDERER
	// Settings
	public static bool DrawTriangleOutlines = false;
#endif // JPH_DEBUG_RENDERER

	// Register shape functions with the registry
	public static void Register()
	{
		ref ShapeFunctions f = ref ShapeFunctions.Get(ShapeSubType.HeightField);
		f.Construct = () => new HeightFieldShape();
		f.Color = Color.Purple;

		foreach (ShapeSubType s in ConvexSubShapeTypes)
		{
			CollisionDispatch.RegisterCollideShape(s, ShapeSubType.HeightField, &CollideConvexVsHeightField);
			CollisionDispatch.RegisterCastShape(s, ShapeSubType.HeightField, &CastConvexVsHeightField);

			CollisionDispatch.RegisterCastShape(ShapeSubType.HeightField, s, &CollisionDispatch.ReversedCastShape);
			CollisionDispatch.RegisterCollideShape(ShapeSubType.HeightField, s, &CollisionDispatch.ReversedCollideShape);
		}

		// Specialized collision functions
		CollisionDispatch.RegisterCollideShape(ShapeSubType.Sphere, ShapeSubType.HeightField, &CollideSphereVsHeightField);
		CollisionDispatch.RegisterCastShape(ShapeSubType.Sphere, ShapeSubType.HeightField, &CastSphereVsHeightField);
	}

	// See: Shape.RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _offset);
		stream.Read(ref _scale);
		stream.Read(ref _sampleCount);
		stream.Read(ref _blockSize);
		stream.Read(ref _bitsPerSample);
		stream.Read(ref _minSample);
		stream.Read(ref _maxSample);
		stream.Read(ref _materialIndices);
		stream.Read(ref _numBitsPerMaterialIndex);

		// We don't have the exact number of reserved materials anymore, but ensure that our array is big enough
		// TODO: Next time when we bump the binary serialization format of this class we should store the capacity and allocate the right amount, for now we accept a little bit of waste
		_materials.EnsureCapacity((int)((nuint)1 << (int)_numBitsPerMaterialIndex));

		CacheValues();

		bool hasHeights = false;
		stream.Read(ref hasHeights);
		if (hasHeights)
		{
			AllocateBuffers();
			stream.ReadBytes(new Span<byte>(_rangeBlocks, (int)(_rangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + _heightSamplesSize + _activeEdgesSize)));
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
			_shape = shape;
			_top = 0;

			// static_assert(std::size(sGridOffsets) == cNumBitsXY + 1, "Offsets array is not long enough");

			// Construct root stack entry
			_propertiesStack[0] = 0; // level: 0, x: 0, y: 0
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void WalkHeightField<Visitor>(ref Visitor visitor, scoped Span<Vec3> vertices, scoped Span<bool> noCollision) where Visitor : IHeightFieldVisitor, allows ref struct
		{
			// Early out if there's no collision
			if (_shape._heightSamplesSize == 0)
				return;

			// Assert that an inside-out bounding box does not collide
#if JPH_ENABLE_ASSERTS
			UVec4 dummy = UVec4.Replicate(0);
			JPH.Assert(visitor.VisitRangeBlock(Vec4.Replicate(-1.0e6f), Vec4.Replicate(1.0e6f), Vec4.Replicate(-1.0e6f), Vec4.Replicate(1.0e6f), Vec4.Replicate(-1.0e6f), Vec4.Replicate(1.0e6f), ref dummy, 0) == 0);
#endif

			// Precalculate values relating to sample count
			uint sampleCount = _shape._sampleCount;
			UVec4 sampleCountMin1 = UVec4.Replicate(sampleCount - 1);

			// Precalculate values relating to block size
			uint blockSize = _shape._blockSize;
			uint blockSizePlus1 = blockSize + 1;
			uint numBlocks = _shape.NumBlocks;
			uint numBlocksMin1 = numBlocks - 1;
			uint maxLevel = HeightFieldShape.GetMaxLevel(numBlocks);
			uint maxStride = (numBlocks + 1) >> 1;

			// Precalculate range block offset and stride for GetBlockOffsetAndScale
			uint rangeBlockOffset, rangeBlockStride;
			GetRangeBlockOffsetAndStride(numBlocks, maxLevel, out rangeBlockOffset, out rangeBlockStride);

			// Port: the space for vertices and 'no collision' flags is allocated by the caller (see GetWalkArraySize), a method with localloc is never inlined

			// Port: the buffers are indexed through references, the bounds were checked once by the caller's GetWalkArraySize and the indices below stay inside it (asserted)
			JPH.Assert(vertices.Length >= (int)(blockSizePlus1 * blockSizePlus1) && noCollision.Length >= (int)(blockSizePlus1 * blockSizePlus1));
			ref Vec3 vertices0 = ref MemoryMarshal.GetReference(vertices);
			ref bool noCollision0 = ref MemoryMarshal.GetReference(noCollision);

			// Splat offsets
			Vec4 ox = _shape._offset.SplatX();
			Vec4 oy = _shape._offset.SplatY();
			Vec4 oz = _shape._offset.SplatZ();

			// Splat scales
			Vec4 sx = _shape._scale.SplatX();
			Vec4 sy = _shape._scale.SplatY();
			Vec4 sz = _shape._scale.SplatZ();

			do
			{
				// Decode properties
				uint propertiesTop = _propertiesStack[_top];
				uint x = propertiesTop & MaskBitsXY;
				uint y = (propertiesTop >> (int)NumBitsXY) & MaskBitsXY;
				uint level = propertiesTop >> (int)LevelShift;

				if (level >= maxLevel)
				{
					// Determine actual range of samples (minus one because we eventually want to iterate over the triangles, not the samples)
					uint minX = x * blockSize;
					uint maxX = minX + blockSize;
					uint minY = y * blockSize;
					uint maxY = minY + blockSize;

					// Decompress vertices of block at (x, y)
					int dstVertex = 0;
					int dstNoCollision = 0;
					float blockOffset, blockScale;
					_shape.GetBlockOffsetAndScale(x, y, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
					for (uint vY = minY; vY < maxY; ++vY)
					{
						for (uint vX = minX; vX < maxX; ++vX)
						{
							Unsafe.Add(ref vertices0, dstVertex) = _shape.GetPosition(vX, vY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
							++dstVertex;
							++dstNoCollision;
						}

						// Skip last column, these values come from a different block
						++dstVertex;
						++dstNoCollision;
					}

					// Decompress block (x + 1, y)
					uint maxXDecrement = 0;
					if (x < numBlocksMin1)
					{
						dstVertex = (int)blockSize;
						dstNoCollision = (int)blockSize;
						_shape.GetBlockOffsetAndScale(x + 1, y, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
						for (uint vY = minY; vY < maxY; ++vY)
						{
							Unsafe.Add(ref vertices0, dstVertex) = _shape.GetPosition(maxX, vY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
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
						_shape.GetBlockOffsetAndScale(x, y + 1, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
						for (uint vX = minX; vX < maxX; ++vX)
						{
							Unsafe.Add(ref vertices0, dstVertex) = _shape.GetPosition(vX, maxY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
							++dstVertex;
							++dstNoCollision;
						}

						// Decompress single sample of block at (x + 1, y + 1)
						if (x < numBlocksMin1)
						{
							_shape.GetBlockOffsetAndScale(x + 1, y + 1, rangeBlockOffset, rangeBlockStride, out blockOffset, out blockScale);
							Unsafe.Add(ref vertices0, dstVertex) = _shape.GetPosition(maxX, maxY, blockOffset, blockScale, out Unsafe.Add(ref noCollision0, dstNoCollision));
						}
					}
					else
						--maxY; // We don't have a next block, one less triangle to test

					// Update max_x (we've been using it so we couldn't update it earlier)
					maxX -= maxXDecrement;

					// We're going to divide the vertices in 4 blocks to do one more runtime sub-division, calculate the ranges of those blocks
					uint halfBlockSize = blockSize >> 1;
					uint blockSizeX = maxX - minX - halfBlockSize;
					uint blockSizeY = maxY - minY - halfBlockSize;
					// Port: the four ranges are computed from the block index where used instead of held in a stack array (bit 0 selects the right half in x, bit 1 the lower half in y)
					

					// Calculate the min and max of each of the blocks
					Mat44 blockMin, blockMax;
					Unsafe.SkipInit(out blockMin); // Port: every column is written by the loop below, the source leaves them uninitialised
					Unsafe.SkipInit(out blockMax);
					for (int block = 0; block < 4; ++block)
					{
						// Get the range for this block
						bool right = (block & 1) != 0, lower = (block & 2) != 0;
						uint start = (right ? halfBlockSize : 0) + (lower ? halfBlockSize : 0) * blockSizePlus1;
						uint sizeXPlus1 = (right ? blockSizeX : halfBlockSize) + 1;
						uint sizeYPlus1 = (lower ? blockSizeY : halfBlockSize) + 1;

						// Calculate where to start reading
						int srcVertex = (int)start;
						int srcNoCollision = (int)start;
						uint stride = blockSizePlus1 - sizeXPlus1;

						// Start range with a very large inside-out box
						Vec3 valueMin = Vec3.Replicate(LargeFloat);
						Vec3 valueMax = Vec3.Replicate(-LargeFloat);

						// Loop over the samples to determine the min and max of this block
						for (uint blockY = 0; blockY < sizeYPlus1; ++blockY)
						{
							for (uint blockX = 0; blockX < sizeXPlus1; ++blockX)
							{
								if (!Unsafe.Add(ref noCollision0, srcNoCollision))
								{
									valueMin = Vec3.Min(valueMin, Unsafe.Add(ref vertices0, srcVertex));
									valueMax = Vec3.Max(valueMax, Unsafe.Add(ref vertices0, srcVertex));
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
					int numResults = visitor.VisitRangeBlock(transposedMin.GetColumn4(0), transposedMin.GetColumn4(1), transposedMin.GetColumn4(2), transposedMax.GetColumn4(0), transposedMax.GetColumn4(1), transposedMax.GetColumn4(2), ref collidingBlocks, _top);

					// Loop through the results backwards (closest first)
					int result = numResults - 1;
					while (result >= 0)
					{
						// Calculate the min and max of this block
						uint block = collidingBlocks[(uint)result];
						bool right = (block & 1) != 0, lower = (block & 2) != 0;
						uint blockMinX = minX + (right ? halfBlockSize : 0);
						uint blockMaxX = blockMinX + (right ? blockSizeX : halfBlockSize);
						uint blockMinY = minY + (lower ? halfBlockSize : 0);
						uint blockMaxY = blockMinY + (lower ? blockSizeY : halfBlockSize);

						// Loop triangles
						for (uint vY = blockMinY; vY < blockMaxY; ++vY)
							for (uint vX = blockMinX; vX < blockMaxX; ++vX)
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
						while (result >= 0 && !visitor.ShouldVisitRangeBlock(_top + result));
					}
				}
				else
				{
					// Visit child grid
					uint stride = ((1U << (int)level) < maxStride ? (1U << (int)level) : maxStride); // At the most detailed level we store a non-power of 2 number of blocks
					uint offset = s_gridOffsets[level] + stride * y + x;

					// Decode min/max height
					JPH.Assert(offset < _shape._rangeBlocksSize);
					UVec4 block = UVec4.LoadInt4Aligned(new ReadOnlySpan<uint>((uint*)&_shape._rangeBlocks[offset], 4));
					Vec4 blockMin = block.Expand4Uint16Lo().ToFloat();
					Vec4 blockMax = block.Expand4Uint16Hi().ToFloat();
					Vec4 boundsMiny = oy + sy * blockMin;
					Vec4 boundsMaxy = oy + sy * blockMax;

					// A child without collision has an inside-out range (this includes the padding blocks beyond the edge of the height field
					// that we get because the grid is built as if the number of blocks were a power of 2). On an (almost) flat height field
					// sy is so small that oy + sy * block_min can round to oy, which makes the range look valid. Make sure the visitor rejects these children.
					UVec4 insideOut = Vec4.Greater(blockMin, blockMax);
					boundsMiny = Vec4.Select(boundsMiny, Vec4.Replicate(LargeFloat), insideOut);
					boundsMaxy = Vec4.Select(boundsMaxy, Vec4.Replicate(-LargeFloat), insideOut);

					// Calculate size of one cell at this grid level
					UVec4 internalCellSize = UVec4.Replicate(blockSize << (int)(maxLevel - level - 1)); // subtract 1 from level because we have an internal grid of 2x2

					// Calculate min/max x and z
					UVec4 twoX = UVec4.Replicate(2 * x); // multiply by two because we have an internal grid of 2x2
					Vec4 boundsMinx = ox + sx * (internalCellSize * (twoX + new UVec4(0, 1, 0, 1))).ToFloat();
					Vec4 boundsMaxx = ox + sx * UVec4.Min(internalCellSize * (twoX + new UVec4(1, 2, 1, 2)), sampleCountMin1).ToFloat();

					UVec4 twoY = UVec4.Replicate(2 * y);
					Vec4 boundsMinz = oz + sz * (internalCellSize * (twoY + new UVec4(0, 0, 1, 1))).ToFloat();
					Vec4 boundsMaxz = oz + sz * UVec4.Min(internalCellSize * (twoY + new UVec4(1, 1, 2, 2)), sampleCountMin1).ToFloat();

					// Calculate properties of child blocks
					UVec4 properties = UVec4.Replicate(((level + 1) << (int)LevelShift) + (y << (int)(NumBitsXY + 1)) + (x << 1)) + new UVec4(0, 1, 1 << (int)NumBitsXY, (1 << (int)NumBitsXY) + 1);


					// Check which sub nodes to visit
					int numResults = visitor.VisitRangeBlock(boundsMinx, boundsMiny, boundsMinz, boundsMaxx, boundsMaxy, boundsMaxz, ref properties, _top);

					// Push them onto the stack
					JPH.Assert(_top + 4 < StackSize);
					properties.StoreInt4(((Span<uint>)_propertiesStack).Slice(_top, 4));
					_top += numResults;
				}

				// Check if we're done
				if (visitor.ShouldAbort())
					return;

				// Fetch next node until we find one that the visitor wants to see
				do
					--_top;
				while (_top >= 0 && !visitor.ShouldVisitRangeBlock(_top));
			}
			while (_top >= 0);
		}

		// This can be used to have the visitor early out (visitor.ShouldAbort() returns true) and later continue again (call WalkHeightField() again)
		public readonly bool IsDoneWalking { [MethodImpl(MethodImplOptions.AggressiveInlining)] get => _top < 0; }

		private HeightFieldShape _shape;
		private int _top = 0;
		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		private struct mPropertiesStack_Array { private uint _element0; }
		private mPropertiesStack_Array _propertiesStack;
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

		public HSGetTrianglesContext(HeightFieldShape shape, in AABox box, Vec3 positionCOM, Quat rotation, Vec3 scale)
		{
			DecodeCtx = new DecodingContext();
			DecodeCtx.Init(shape);
			Shape = shape;
			LocalBox = new OrientedBox(Mat44.InverseRotationTranslation(rotation, positionCOM), box);
			HeightFieldScale = scale;
			LocalToWorld = Mat44.RotationTranslation(rotation, positionCOM) * Mat44.Scale(scale);
			IsInsideOut = ScaleHelpers.IsInsideOut(scale);
		}

		public bool ShouldAbort() => mShouldAbort;

		public bool ShouldVisitRangeBlock(int stackTop) => true;

		public int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Start counting triangles again
			CurrentTriangle = 0;

			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(HeightFieldScale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(LocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.And(collides, Vec4.LessOrEqual(boundsMinY, boundsMaxY));

			return CountAndSortTrues(collides, ref properties);
		}

		public void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2)
		{
			// Index of this triangle within the block that is being visited
			int currentTriangle = CurrentTriangle++;

			// When continuing an aborted walk, the walk restarts at the block that we aborted in. Skip the triangles of this block that we already returned.
			if (currentTriangle < FirstTriangle)
				return;
			FirstTriangle = 0;

			// When the buffer is full and we cannot process the triangles, abort the height field walk. The next time GetTrianglesNext is called we will continue here.
			if (NumTrianglesFound + 1 > MaxTrianglesRequested)
			{
				FirstTriangle = currentTriangle;
				mShouldAbort = true;
				return;
			}

			// Store vertices as Float3
			if (IsInsideOut)
			{
				// Reverse vertices
				(LocalToWorld * v0).StoreFloat3(out *TriangleVertices++);
				(LocalToWorld * v2).StoreFloat3(out *TriangleVertices++);
				(LocalToWorld * v1).StoreFloat3(out *TriangleVertices++);
			}
			else
			{
				// Normal scale
				(LocalToWorld * v0).StoreFloat3(out *TriangleVertices++);
				(LocalToWorld * v1).StoreFloat3(out *TriangleVertices++);
				(LocalToWorld * v2).StoreFloat3(out *TriangleVertices++);
			}

			// Decode material
			if (!Materials.IsEmpty)
			{
				Materials.Span[0] = Shape.GetMaterial(x, y);
				Materials = Materials.Slice(1);
			}

			// Accumulate triangles found
			NumTrianglesFound++;
		}

		public DecodingContext DecodeCtx;
		public HeightFieldShape Shape;
		public OrientedBox LocalBox;
		public Vec3 HeightFieldScale;
		public Mat44 LocalToWorld;
		public int MaxTrianglesRequested;
		/// <summary>
		/// Points into the caller's buffer, which GetTrianglesNext pins while the walk runs
		/// </summary>
		public Float3* TriangleVertices;
		/// <summary>
		/// Index of the next triangle within the block that is being visited
		/// </summary>
		public int CurrentTriangle = 0;
		/// <summary>
		/// When continuing an aborted walk: index of the first triangle within the block that has not been returned yet
		/// </summary>
		public int FirstTriangle = 0;
		public int NumTrianglesFound;
		/// <summary>
		/// Empty stands for nullptr (no materials requested)
		/// </summary>
		public Memory<PhysicsMaterial> Materials;
		public bool mShouldAbort;
		public bool IsInsideOut;
	}

	/// <summary>
	/// Calculate commonly used values and store them in the shape
	/// </summary>
	private void CacheValues() => _sampleMask = (ushort)(((uint)1 << _bitsPerSample) - 1);

	/// <summary>
	/// Allocate the _rangeBlocks, _heightSamples and _activeEdges buffers as a single data block
	/// </summary>
	private void AllocateBuffers()
	{
		uint numBlocks = NumBlocks;
		uint maxStride = (numBlocks + 1) >> 1;
		_rangeBlocksSize = s_gridOffsets[GetMaxLevel(numBlocks) - 1] + Square(maxStride);
		_heightSamplesSize = (_sampleCount * _sampleCount * _bitsPerSample + 7) / 8 + 2; // Since we read 3 bytes per sample, we need 2 extra bytes of padding
		_activeEdgesSize = (Square(_sampleCount - 1) * 3 + 7) / 8 + 1; // See explanation at HeightFieldShape.CalculateActiveEdges

		JPH.Assert(_rangeBlocks == null && _heightSamples == null && _activeEdges == null);
		void* data = NativeMemory.AlignedAlloc((nuint)(_rangeBlocksSize * (uint)Unsafe.SizeOf<RangeBlock>() + _heightSamplesSize + _activeEdgesSize), 16 /* alignof(RangeBlock) */);
		_rangeBlocks = (RangeBlock*)data;
		_heightSamples = (byte*)(_rangeBlocks + _rangeBlocksSize);
		_activeEdges = _heightSamples + _heightSamplesSize;
	}

	/// <summary>
	/// Calculate bit mask for all active edges in the heightfield for a specific region
	/// </summary>
	// The source's pointer is heights[heightsStart]; height_samples is an index into heights so that a negative stride can reach the row before it.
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
							if (x1y1H != NoCollisionValue && x2y2H != NoCollisionValue)
							{
								// Calculate normal for lower left triangle (e.g. T1A)
								float x1y2H = heights[heightSamples + (int)heightsStride];
								if (x1y2H != NoCollisionValue)
								{
									Vec3 x2y2MinusX1y2 = new(_scale.GetX(), heightsScale * (x2y2H - x1y2H), 0);
									Vec3 x1y1MinusX1y2 = new(0, heightsScale * (x1y1H - x1y2H), -_scale.GetZ());
									outNormal[0] = x2y2MinusX1y2.Cross(x1y1MinusX1y2).Normalized();
								}
								else
									outNormal[0] = Vec3.Zero();

								// Calculate normal for upper right triangle (e.g. T1B)
								float x2y1H = heights[heightSamples + 1];
								if (x2y1H != NoCollisionValue)
								{
									Vec3 x1y1MinusX2y1 = new(-_scale.GetX(), heightsScale * (x1y1H - x2y1H), 0);
									Vec3 x2y2MinusX2y1 = new(0, heightsScale * (x2y2H - x2y1H), _scale.GetZ());
									outNormal[1] = x1y1MinusX2y1.Cross(x2y2MinusX2y1).Normalized();
								}
								else
									outNormal[1] = Vec3.Zero();
							}
							else
							{
								outNormal[0] = Vec3.Zero();
								outNormal[1] = Vec3.Zero();
							}

							outNormal += 2;
						}
					}

					// Number of vectors to skip to get to the next row of normals
					uint normalsPitch = 2 * (blockXEnd - normalsXStart);

					// Calculate active edges
					Vec3* inNormal = normals;
					uint globalBitPos = 3 * ((inY + blockY) * (_sampleCount - 1) + (inX + blockX));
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
							bool x1y1Valid = x1y1H != NoCollisionValue;
							bool x1y2Valid = x1y2H != NoCollisionValue;
							bool x2y2Valid = x2y2H != NoCollisionValue;

							// Calculate the edge flags (3 bits)
							// See diagram in the next function for the edge numbering
							ushort edgeMask = 0b111;
							ushort edgeFlags = 0;

							// Edge 0
							if (x == 0)
								edgeMask &= 0b110; // We need normal x - 1 which we didn't calculate, don't update this edge
							else if (x1y1Valid && x1y2Valid)
							{
								Vec3 edge0Direction = new(0, heightsScale * (x1y2H - x1y1H), _scale.GetZ());
								if (ActiveEdges.IsEdgeActive(inNormal[0], inNormal[-1], edge0Direction, activeEdgeCosThresholdAngle))
									edgeFlags |= 0b001;
							}

							// Edge 1
							if (y == sizeY - 1)
								edgeMask &= 0b101; // We need normal y + 1 which we didn't calculate, don't update this edge
							else if (x1y2Valid && x2y2Valid)
							{
								Vec3 edge1Direction = new(_scale.GetX(), heightsScale * (x2y2H - x1y2H), 0);
								if (ActiveEdges.IsEdgeActive(inNormal[0], inNormal[normalsPitch + 1], edge1Direction, activeEdgeCosThresholdAngle))
									edgeFlags |= 0b010;
							}

							// Edge 2
							if (x1y1Valid && x2y2Valid)
							{
								Vec3 edge2Direction = new(-_scale.GetX(), heightsScale * (x1y1H - x2y2H), -_scale.GetZ());
								if (ActiveEdges.IsEdgeActive(inNormal[0], inNormal[1], edge2Direction, activeEdgeCosThresholdAngle))
									edgeFlags |= 0b100;
							}

							// Store the edge flags in the array
							uint bytePos = globalBitPos >> 3;
							uint bitPos = globalBitPos & 0b111;
							JPH.Assert(bytePos < _activeEdgesSize);
							byte* edgeFlagsPtr = &_activeEdges[bytePos];
							ushort combinedEdgeFlags = (ushort)((ushort)edgeFlagsPtr[0] | (ushort)((ushort)edgeFlagsPtr[1] << 8));
							combinedEdgeFlags &= (ushort)~(edgeMask << (int)bitPos);
							combinedEdgeFlags |= (ushort)(edgeFlags << (int)bitPos);
							edgeFlagsPtr[0] = (byte)combinedEdgeFlags;
							edgeFlagsPtr[1] = (byte)(combinedEdgeFlags >> 8);

							inNormal += 2;
							globalBitPos += 3;
						}

						globalBitPos += 3 * (_sampleCount - 1 - (blockXEnd - blockX));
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

		// Make all edges active (if _sampleCount is bigger than settings.SampleCount we need to fill up the padding,
		// also edges at x = 0 and y = settings.SampleCount - 1 are not updated)
		new Span<byte>(_activeEdges, (int)_activeEdgesSize).Fill(0xff);

		// Now clear the edges that are not active
		TempAllocatorMalloc allocator = new();
		CalculateActiveEdges(0, 0, settings.SampleCount - 1, settings.SampleCount - 1, CollectionsMarshal.AsSpan(settings.HeightSamples), 0, 0, 0, (nint)settings.SampleCount, settings.Scale.GetY(), settings.ActiveEdgeCosThresholdAngle, allocator);
	}

	/// <summary>
	/// Store material indices in the least amount of bits per index possible
	/// </summary>
	private void StoreMaterialIndices(HeightFieldShapeSettings settings)
	{
		// We need to account for any rounding of the sample count to the nearest block size
		uint inCountMin1 = settings.SampleCount - 1;
		uint outCountMin1 = _sampleCount - 1;

		_numBitsPerMaterialIndex = 32 - CountLeadingZeros(((uint)_materials.Count < settings.MaterialsCapacity ? settings.MaterialsCapacity : (uint)_materials.Count) - 1);
		_materialIndices.Resize((int)(((Square(outCountMin1) * _numBitsPerMaterialIndex + 7) >> 3) + 1), (byte)0); // Add 1 byte so we don't read out of bounds when reading an uint16

		if (_materials.Count > 1)
			for (uint y = 0; y < outCountMin1; ++y)
				for (uint x = 0; x < outCountMin1; ++x)
				{
					// Read material
					ushort materialIndex = x < inCountMin1 && y < inCountMin1 ? (ushort)settings.MaterialIndices[(int)(x + y * inCountMin1)] : (ushort)0;

					// Calculate byte and bit position where the material index needs to go
					uint samplePos = x + y * outCountMin1;
					uint bitPos = samplePos * _numBitsPerMaterialIndex;
					uint bytePos = bitPos >> 3;
					bitPos &= 0b111;

					// Write the material index
					materialIndex <<= (int)bitPos;
					JPH.Assert(bytePos + 1 < _materialIndices.Count);
					_materialIndices[(int)bytePos] |= (byte)materialIndex;
					_materialIndices[(int)(bytePos + 1)] |= (byte)(materialIndex >> 8);
				}
	}

	/// <summary>
	/// Get the amount of horizontal/vertical blocks
	/// </summary>
	private uint NumBlocks => _sampleCount / _blockSize;

	/// <summary>
	/// Get the maximum level (amount of grids) of the tree
	/// </summary>
	private static uint GetMaxLevel(uint numBlocks) => 32 - CountLeadingZeros(numBlocks - 1);

	/// <summary>
	/// Get the range block offset and stride for GetBlockOffsetAndScale
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static void GetRangeBlockOffsetAndStride(uint numBlocks, uint maxLevel, out uint rangeBlockOffset, out uint rangeBlockStride)
	{
		rangeBlockOffset = s_gridOffsets[maxLevel - 1];
		rangeBlockStride = (numBlocks + 1) >> 1;
	}

	/// <summary>
	/// For block (blockX, blockY) get the offset and scale needed to decode a uint8 height sample to a uint16
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void GetBlockOffsetAndScale(uint blockX, uint blockY, uint rangeBlockOffset, uint rangeBlockStride, out float blockOffset, out float blockScale)
	{
		JPH.Assert(blockX < NumBlocks && blockY < NumBlocks);

		// Convert to location of range block
		uint rbx = blockX >> 1;
		uint rby = blockY >> 1;
		uint n = ((blockY & 1) << 1) + (blockX & 1);

		// Calculate offset and scale
		uint offset = rangeBlockOffset + rby * rangeBlockStride + rbx;
		JPH.Assert(offset < _rangeBlocksSize);
		ref readonly RangeBlock block = ref _rangeBlocks[offset];
		blockOffset = (float)block.Min[(int)n];
		blockScale = (float)(block.Max[(int)n] - block.Min[(int)n]) / (float)_sampleMask;
	}

	/// <summary>
	/// Get the height sample at position (x, y)
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private ushort GetHeightSample(uint x, uint y)
	{
		JPH.Assert(x < _sampleCount);
		JPH.Assert(y < _sampleCount);

		// Determine bit position of sample
		uint sample = (y * _sampleCount + x) * (uint)_bitsPerSample;
		uint bytePos = sample >> 3;
		uint bitPos = sample & 0b111;

		// Fetch the height sample value
		JPH.Assert(bytePos + 2 < _heightSamplesSize); // We read max 16 bits which could be spread out over 3 bytes
		byte* heightSamples = _heightSamples + bytePos;
		uint heightSample = (uint)heightSamples[0] | ((uint)heightSamples[1] << 8) | ((uint)heightSamples[2] << 16);
		return (ushort)((ushort)(heightSample >> (int)bitPos) & _sampleMask);
	}

	/// <summary>
	/// Faster version of GetPosition when block offset and scale are already known
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private Vec3 GetPosition(uint x, uint y, float blockOffset, float blockScale, out bool noCollision)
	{
		// Get quantized value
		ushort heightSample = GetHeightSample(x, y);
		noCollision = heightSample == _sampleMask;

		// Add 0.5 to the quantized value to minimize the error (see constructor)
		return _offset + _scale * new Vec3((float)x, blockOffset + (0.5f + heightSample) * blockScale, (float)y);
	}

	/// <summary>
	/// Determine amount of bits needed to encode sub shape id
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private uint GetSubShapeIDBits() =>
		// Need to store X, Y and 1 extra bit to specify the triangle number in the quad
		2 * (32 - CountLeadingZeros(_sampleCount - 1)) + 1;

	/// <summary>
	/// En/decode a sub shape ID. x and y specify the coordinate of the triangle. triangle == 0 is the lower triangle, triangle == 1 is the upper triangle.
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private SubShapeID EncodeSubShapeID(in SubShapeIDCreator creator, uint x, uint y, uint triangle) => creator.PushID((x + y * _sampleCount) * 2 + triangle, GetSubShapeIDBits()).ID;

	private void DecodeSubShapeID(in SubShapeID subShapeID, out uint x, out uint y, out uint triangle)
	{
		// Decode sub shape id
		SubShapeID remainder;
		uint id = subShapeID.PopID(GetSubShapeIDBits(), out remainder);
		JPH.Assert(remainder.IsEmpty, "Invalid subshape ID");

		// Get triangle index
		triangle = id & 1;
		id >>= 1;

		// Fetch the x and y coordinate
		x = id % _sampleCount;
		y = id / _sampleCount;
	}

	/// <summary>
	/// Get the edge flags for a triangle
	/// </summary>
	private byte GetEdgeFlags(uint x, uint y, uint triangle)
	{
		JPH.Assert(x < _sampleCount - 1 && y < _sampleCount - 1);

		if (triangle == 0)
		{
			// The edge flags for this triangle are directly stored, find the right 3 bits
			uint bitPos = 3 * (x + y * (_sampleCount - 1));
			uint bytePos = bitPos >> 3;
			bitPos &= 0b111;
			JPH.Assert(bytePos + 1 < _activeEdgesSize);
			byte* activeEdges = _activeEdges + bytePos;
			ushort edgeFlags = (ushort)((ushort)activeEdges[0] + (ushort)((ushort)activeEdges[1] << 8));
			return (byte)((byte)(edgeFlags >> (int)bitPos) & 0b111);
		}
		else
		{
			// We don't store this triangle directly, we need to look at our three neighbours to construct the edge flags
			byte edge0 = (byte)((GetEdgeFlags(x, y, 0) & 0b100) != 0 ? 0b001 : 0); // Diagonal edge
			byte edge1 = (byte)(x == _sampleCount - 2 || (GetEdgeFlags(x + 1, y, 0) & 0b001) != 0 ? 0b010 : 0); // Vertical edge
			byte edge2 = (byte)(y == 0 || (GetEdgeFlags(x, y - 1, 0) & 0b010) != 0 ? 0b100 : 0); // Horizontal edge
			return (byte)(edge0 | edge1 | edge2);
		}
	}

	// Helper functions called by CollisionDispatch
	// Visitor used by CollideConvexVsHeightField
	private ref struct sCollideConvexVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members of CollideConvexVsTriangles
		/// <summary>
		/// Constructor
		/// </summary>
		/// <param name="shape1">The convex shape to collide against triangles</param>
		/// <param name="scale1">Local space scale for the convex object (scales relative to its center of mass)</param>
		/// <param name="scale2">Local space scale for the triangles</param>
		/// <param name="centerOfMassTransform1">Transform that takes the center of mass of 1 into world space</param>
		/// <param name="centerOfMassTransform2">Transform that takes the center of mass of 2 into world space</param>
		/// <param name="subShapeID1">Sub shape ID of the convex object</param>
		/// <param name="collideShapeSettings">Settings for the collide shape query</param>
		/// <param name="collector">The collector that will receive the results</param>
		// Perf: struct parameters by value, not `in`, so the visitor local is constructed in place instead of in a temporary that is copied
		// Port: Init instead of a constructor (the caller sets CollideShapeSettings first): a constructor call leaves a copy of the visitor in the caller
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(ConvexShape shape1, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, SubShapeID subShapeID1, CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
		{
			_bufferExCvxRadius = ConvexShape.SupportBuffer.FromThreadPool(); // Port: storage from this thread's pool, released in Dispose
			_bufferIncCvxRadius = ConvexShape.SupportBuffer.FromThreadPool();
			_collector = collector;
			_shape1 = shape1;
			_scale1 = scale1;
			_scale2 = scale2;
			_transform1 = centerOfMassTransform1;
			_subShapeID1 = subShapeID1;

			// Get transforms
			Mat44 inverseTransform2 = centerOfMassTransform2.InversedRotationTranslation();
			Mat44 transform1To2 = inverseTransform2 * centerOfMassTransform1;
			_transform2To1 = transform1To2.InversedRotationTranslation();

			// Calculate bounds
			_boundsOf1 = shape1.GetLocalBounds().Scaled(scale1);
			_boundsOf1.ExpandBy(Vec3.Replicate(collideShapeSettings.MaxSeparationDistance));
			_boundsOf1InSpaceOf2 = _boundsOf1.Transformed(transform1To2);	// Convert bounding box of 1 into space of 2

			// Determine if shape 2 is inside out or not
			_scaleSign2 = ScaleHelpers.IsInsideOut(scale2) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Collide convex object with a single triangle
		/// </summary>
		/// <param name="inV0">, inV1 , inV2: CCW triangle vertices</param>
		/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
		/// <param name="subShapeID2">The sub shape ID for the triangle</param>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Port: only the early outs (transform, back face, bounds) are inlined into the caller's triangle loop, the narrow phase is CollideTriangle
		public void Collide(Vec3 inV0, Vec3 inV1, Vec3 inV2, byte activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle and transform it to the space of 1
			Vec3 v0 = _transform2To1 * (_scale2 * inV0);
			Vec3 v1 = _transform2To1 * (_scale2 * inV1);
			Vec3 v2 = _transform2To1 * (_scale2 * inV2);

			// Calculate triangle normal
			Vec3 triangleNormal = _scaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool backFacing = triangleNormal.Dot(v0) > 0.0f;
			if (CollideShapeSettings.BackFaceMode == BackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Get bounding box for triangle
			AABox triangleBbox = AABox.FromTwoPoints(v0, v1);
			triangleBbox.Encapsulate(v2);

			// Get intersection between triangle and shape box, if there is none, we're done
			if (!triangleBbox.Overlaps(_boundsOf1))
				return;

			CollideTriangle(v0, v1, v2, triangleNormal, backFacing, activeEdges, subShapeID2);
		}

		/// <summary>Port: the part of Collide after the early outs, split out so that the early outs are inlined into the triangle loop and this part is called only for triangles that pass them</summary>
		[MethodImpl(MethodImplOptions.NoInlining)]
		[System.Runtime.CompilerServices.SkipLocalsInit]
		private void CollideTriangle(Vec3 v0, Vec3 v1, Vec3 v2, Vec3 triangleNormal, bool backFacing, byte activeEdges, in SubShapeID subShapeID2)
		{
			// Create triangle support function
			TriangleConvexSupport triangle = new(v0, v1, v2);

			// Perform collision detection
			// Note: As we don't remember the penetration axis from the last iteration, and it is likely that the shape (A) we're colliding the triangle (B) against is in front of the triangle,
			// and the penetration axis is the shortest distance along to push B out of collision, we use the inverse of the triangle normal as an initial penetration axis. This has been seen
			// to improve performance by approx. 5% over using a fixed axis like (1, 0, 0).
			bool triangleDegenerate = triangleNormal.IsNearZero();
			Vec3 penetrationAxis = triangleDegenerate ? Vec3.AxisY() : -triangleNormal;
			Vec3 point1, point2;
			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth penDepth); penDepth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			EPAPenetrationDepth.Status status;

			// Get the support function
			_shape1ExCvxRadius ??= _shape1.GetSupportFunction(ConvexShape.SupportMode.ExcludeConvexRadius, ref _bufferExCvxRadius, _scale1);

			// Perform GJK step
			float maxSeparationDistance = CollideShapeSettings.MaxSeparationDistance;
			status = penDepth.GetPenetrationDepthStepGJK(_shape1ExCvxRadius, _shape1ExCvxRadius.GetConvexRadius() + maxSeparationDistance, ref triangle, 0.0f, CollideShapeSettings.CollisionTolerance, ref penetrationAxis, out point1, out point2);

			// Check result of collision detection
			if (status == EPAPenetrationDepth.Status.NotColliding)
				return;
			else if (status == EPAPenetrationDepth.Status.Indeterminate)
			{
				// Need to run expensive EPA algorithm

				// We know we're overlapping at this point, so we can set the max separation distance to 0.
				// Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're separated.
				// In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively inflate the shape,
				// but we still inflate it enough to avoid the case where EPA misses the collision.
				maxSeparationDistance = (1.0f < maxSeparationDistance ? 1.0f : maxSeparationDistance);

				// Get the support function
				_shape1IncCvxRadius ??= _shape1.GetSupportFunction(ConvexShape.SupportMode.IncludeConvexRadius, ref _bufferIncCvxRadius, _scale1);

				// Add convex radius
				AddConvexRadius<ConvexShape.Support> shape1AddMaxSeparationDistance = new(_shape1IncCvxRadius, maxSeparationDistance);

				// Perform EPA step
				if (!penDepth.GetPenetrationDepthStepEPA(ref shape1AddMaxSeparationDistance, ref triangle, CollideShapeSettings.PenetrationTolerance, out penetrationAxis, out point1, out point2))
					return;
			}

			// Check if the penetration is bigger than the early out fraction
			float penetrationDepth = (point2 - point1).Length() - maxSeparationDistance;
			if (-penetrationDepth >= _collector.GetEarlyOutFraction())
				return;

			// Correct point1 for the added separation distance
			float penetrationAxisLen = penetrationAxis.Length();
			if (penetrationAxisLen > 0.0f)
				point1 -= penetrationAxis * (maxSeparationDistance / penetrationAxisLen);

			// Check if we have enabled active edge detection
			if (CollideShapeSettings.ActiveEdgeMode == ActiveEdgeMode.CollideOnlyWithActive
				&& activeEdges != 0b111
				&& !triangleDegenerate) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = _transform1.Multiply3x3Transposed(CollideShapeSettings.ActiveEdgeMovementDirection);

				// Update the penetration axis to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				penetrationAxis = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, point2, penetrationAxis, activeEdgeMovementDirection);
			}

			// Convert to world space
			point1 = _transform1 * point1;
			point2 = _transform1 * point2;
			Vec3 penetrationAxisWorld = _transform1.Multiply3x3(penetrationAxis);

			// Create collision result
			CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, _subShapeID1, subShapeID2, TransformedShape.GetBodyID(_collector.GetContext()));

			// Gather faces
			if (CollideShapeSettings.CollectFacesMode == CollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				_shape1.GetSupportingFace(new SubShapeID(), -penetrationAxis, _scale1, _transform1, ref result.Shape1Face);

				// Get face of the triangle
				result.Shape2Face.resize(3);
				result.Shape2Face[0] = _transform1 * v0;
				result.Shape2Face[1] = _transform1 * v1;
				result.Shape2Face[2] = _transform1 * v2;

				// When inside out, we need to swap the triangle winding
				if (_scaleSign2 < 0.0f)
					(result.Shape2Face[1], result.Shape2Face[2]) = (result.Shape2Face[2], result.Shape2Face[1]);
			}

			// Notify the collector
			_collector.AddHit(result);
		}

		public ref readonly CollideShapeSettings CollideShapeSettings;

		private CollideShapeCollector _collector;

		/// <summary>
		/// The shape that we're colliding with
		/// </summary>
		private ConvexShape _shape1;

		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding with
		/// </summary>
		private Vec3 _scale1;

		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding against
		/// </summary>
		private Vec3 _scale2;

		/// <summary>
		/// Transform of the shape we're colliding with
		/// </summary>
		private Mat44 _transform1;

		/// <summary>
		/// Transform that takes a point in space of the colliding shape to the shape we're colliding with
		/// </summary>
		private Mat44 _transform2To1;

		/// <summary>
		/// Bounds of the colliding shape in local space
		/// </summary>
		private AABox _boundsOf1;

		/// <summary>
		/// Bounds of the colliding shape in space of shape we're colliding with
		/// </summary>
		private AABox _boundsOf1InSpaceOf2;

		/// <summary>
		/// Sub shape ID of colliding shape
		/// </summary>
		private SubShapeID _subShapeID1;

		/// <summary>
		/// Sign of the scale of object 2, -1 if object is inside out, 1 if not
		/// </summary>
		private float _scaleSign2;

		/// <summary>
		/// Buffer that holds the support function data excluding convex radius
		/// </summary>
		private ConvexShape.SupportBuffer _bufferExCvxRadius;

		/// <summary>
		/// Buffer that holds the support function data including convex radius
		/// </summary>
		private ConvexShape.SupportBuffer _bufferIncCvxRadius;

		/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
		public void Dispose()
		{
			_bufferIncCvxRadius.Release();
			_bufferExCvxRadius.Release();
		}

		/// <summary>
		/// Actual support function object excluding convex radius
		/// </summary>
		private ConvexShape.Support? _shape1ExCvxRadius;

		/// <summary>
		/// Actual support function object including convex radius
		/// </summary>
		private ConvexShape.Support? _shape1IncCvxRadius;

		// Members of sCollideConvexVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => _collector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => true;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(_scale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(_boundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.And(collides, Vec4.LessOrEqual(boundsMinY, boundsMaxY));

			return CountAndSortTrues(collides, ref properties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2)
		{
			// Create ID for triangle
			SubShapeID triangleSubShapeId = Shape2.EncodeSubShapeID(SubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			byte activeEdges = Shape2.GetEdgeFlags(x, y, triangle);

			Collide(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape Shape2;
		public SubShapeIDCreator SubShapeIDCreator2;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit]
	private static void CollideConvexVsHeightField(Shape inShape1, Shape inShape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.Type == ShapeType.Convex);
		JPH.Assert(inShape2.Type == ShapeType.HeightField);
		ConvexShape shape1 = JPH.StaticCast<ConvexShape>(inShape1);
		HeightFieldShape shape2 = JPH.StaticCast<HeightFieldShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		scoped sCollideConvexVsHeightField_Visitor visitor = default;
		visitor.CollideShapeSettings = ref collideShapeSettings;
		visitor.Init(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.ID, collideShapeSettings, collector);
		try
		{
			visitor.Shape2 = shape2;
			visitor.SubShapeIDCreator2 = subShapeIDCreator2;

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

	// Visitor used by CollideSphereVsHeightField
	private ref struct sCollideSphereVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members from CollideSphereVsTriangles.cpp
		private static readonly byte[] s_closestFeatureToActiveEdgesMask = {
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
		public sCollideSphereVsHeightField_Visitor(SphereShape shape1, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, SubShapeID subShapeID1, CollideShapeSettings collideShapeSettings, CollideShapeCollector collector)
		{
			_collideShapeSettings = ref collideShapeSettings;
			_collector = collector;
			_shape1 = shape1;
			_scale2 = scale2;
			_transform2 = centerOfMassTransform2;
			_subShapeID1 = subShapeID1;

			// Calculate the center of the sphere in the space of 2
			_sphereCenterIn2 = centerOfMassTransform2.Multiply3x3Transposed(centerOfMassTransform1.GetTranslation() - centerOfMassTransform2.GetTranslation());

			// Determine if shape 2 is inside out or not
			_scaleSign2 = ScaleHelpers.IsInsideOut(scale2) ? -1.0f : 1.0f;

			// Check that the sphere is uniformly scaled
			JPH.Assert(ScaleHelpers.IsUniformScale(scale1.Abs()));
			_radius = MathF.Abs(scale1.GetX()) * shape1.Radius;
			_radiusPlusMaxSeparationSq = Square(_radius + collideShapeSettings.MaxSeparationDistance);
		}

		/// <summary>
		/// Collide sphere with a single triangle
		/// </summary>
		/// <param name="inV0">, inV1 , inV2: CCW triangle vertices</param>
		/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
		/// <param name="subShapeID2">The sub shape ID for the triangle</param>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public readonly void Collide(Vec3 inV0, Vec3 inV1, Vec3 inV2, byte activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle and make it relative to the center of the sphere
			Vec3 v0 = _scale2 * inV0 - _sphereCenterIn2;
			Vec3 v1 = _scale2 * inV1 - _sphereCenterIn2;
			Vec3 v2 = _scale2 * inV2 - _sphereCenterIn2;

			// Calculate triangle normal
			Vec3 triangleNormal = _scaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool backFacing = triangleNormal.Dot(v0) > 0.0f;
			if (_collideShapeSettings.BackFaceMode == BackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Check if we collide with the sphere
			uint closestFeature;
			Vec3 point2 = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closestFeature);
			float point2LenSq = point2.LengthSq();
			if (point2LenSq > _radiusPlusMaxSeparationSq)
				return;

			// Calculate penetration depth
			float penetrationDepth = _radius - Sqrt(point2LenSq);
			if (-penetrationDepth >= _collector.GetEarlyOutFraction())
				return;

			// Calculate penetration axis, direction along which to push 2 to move it out of collision (this is always away from the sphere center)
			Vec3 penetrationAxis = point2.NormalizedOr(Vec3.AxisY());

			// Calculate the point on the sphere
			Vec3 point1 = _radius * penetrationAxis;

			// Check if we have enabled active edge detection
			JPH.Assert(closestFeature != 0);
			if (_collideShapeSettings.ActiveEdgeMode == ActiveEdgeMode.CollideOnlyWithActive
				&& closestFeature != 0b111 // For an interior hit we should already have the right normal
				&& (activeEdges & s_closestFeatureToActiveEdgesMask[closestFeature]) == 0 // If we didn't hit an active edge we should take the triangle normal
				&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = _transform2.Multiply3x3Transposed(_collideShapeSettings.ActiveEdgeMovementDirection);

				// See ActiveEdges::FixNormal. If penetration_axis affects the movement less than the triangle normal we keep penetration_axis.
				Vec3 newPenetrationAxis = backFacing ? triangleNormal : -triangleNormal;
				if (activeEdgeMovementDirection.Dot(penetrationAxis) * newPenetrationAxis.Length() >= activeEdgeMovementDirection.Dot(newPenetrationAxis))
					penetrationAxis = newPenetrationAxis;
			}

			// Convert to world space
			point1 = _transform2 * (_sphereCenterIn2 + point1);
			point2 = _transform2 * (_sphereCenterIn2 + point2);
			Vec3 penetrationAxisWorld = _transform2.Multiply3x3(penetrationAxis);

			// Create collision result
			CollideShapeResult result = new(point1, point2, penetrationAxisWorld, penetrationDepth, _subShapeID1, subShapeID2, TransformedShape.GetBodyID(_collector.GetContext()));

			// Gather faces
			if (_collideShapeSettings.CollectFacesMode == CollectFacesMode.CollectFaces)
			{
				// The sphere doesn't have a supporting face

				// Get face of triangle 2
				result.Shape2Face.resize(3);
				result.Shape2Face[0] = _transform2 * (_sphereCenterIn2 + v0);
				result.Shape2Face[1] = _transform2 * (_sphereCenterIn2 + v1);
				result.Shape2Face[2] = _transform2 * (_sphereCenterIn2 + v2);

				// When inside out, we need to swap the triangle winding
				if (_scaleSign2 < 0.0f)
					(result.Shape2Face[1], result.Shape2Face[2]) = (result.Shape2Face[2], result.Shape2Face[1]);
			}

			// Notify the collector
			_collector.AddHit(result);
		}

		/// <summary>
		/// Settings for this collision operation
		/// </summary>
		private ref readonly CollideShapeSettings _collideShapeSettings;
		/// <summary>
		/// The collector that will receive the results
		/// </summary>
		private readonly CollideShapeCollector _collector;
		/// <summary>
		/// The shape that we're colliding with
		/// </summary>
		private readonly SphereShape _shape1;
		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding against
		/// </summary>
		private Vec3 _scale2;
		/// <summary>
		/// Transform of the shape we're colliding against
		/// </summary>
		private Mat44 _transform2;
		/// <summary>
		/// The center of the sphere in the space of 2
		/// </summary>
		private Vec3 _sphereCenterIn2;
		/// <summary>
		/// Sub shape ID of colliding shape
		/// </summary>
		private SubShapeID _subShapeID1;
		/// <summary>
		/// Sign of the scale of object 2, -1 if object is inside out, 1 if not
		/// </summary>
		private readonly float _scaleSign2;
		/// <summary>
		/// Radius of the sphere
		/// </summary>
		private readonly float _radius;
		/// <summary>
		/// (Radius + Max SeparationDistance)^2
		/// </summary>
		private readonly float _radiusPlusMaxSeparationSq;

		// Members of sCollideSphereVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => _collector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => true;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(_scale2, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsSphere(_sphereCenterIn2, _radiusPlusMaxSeparationSq, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Filter out invalid bounding boxes
			collides = UVec4.And(collides, Vec4.LessOrEqual(boundsMinY, boundsMaxY));

			return CountAndSortTrues(collides, ref properties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2)
		{
			// Create ID for triangle
			SubShapeID triangleSubShapeId = Shape2.EncodeSubShapeID(SubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			byte activeEdges = Shape2.GetEdgeFlags(x, y, triangle);

			Collide(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape Shape2;
		public SubShapeIDCreator SubShapeIDCreator2;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void CollideSphereVsHeightField(Shape inShape1, Shape inShape2, Vec3 scale1, Vec3 scale2, Mat44 centerOfMassTransform1, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.SubType == ShapeSubType.Sphere);
		JPH.Assert(inShape2.Type == ShapeType.HeightField);
		SphereShape shape1 = JPH.StaticCast<SphereShape>(inShape1);
		HeightFieldShape shape2 = JPH.StaticCast<HeightFieldShape>(inShape2);

		sCollideSphereVsHeightField_Visitor visitor = new(shape1, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1.ID, collideShapeSettings, collector);
		visitor.Shape2 = shape2;
		visitor.SubShapeIDCreator2 = subShapeIDCreator2;
		shape2.WalkHeightField(ref visitor);
	}

	// Visitor used by CastConvexVsHeightField
	private ref struct sCastConvexVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members of CastConvexVsTriangles
		/// <summary>
		/// Constructor
		/// </summary>
		/// <param name="shapeCast">The shape to cast against the triangles and its start and direction</param>
		/// <param name="shapeCastSettings">Settings for performing the cast</param>
		/// <param name="scale">Local space scale for the shape to cast against (scales relative to its center of mass).</param>
		/// <param name="centerOfMassTransform2">Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.</param>
		/// <param name="subShapeIDCreator1">Class that tracks the current sub shape ID for the casting shape</param>
		/// <param name="collector">The collector that receives the results.</param>
		public sCastConvexVsHeightField_Visitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Vec3 scale, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, CastShapeCollector collector)
		{
			_shapeCast = ref shapeCast;
			_shapeCastSettings = ref shapeCastSettings;
			_centerOfMassTransform2 = centerOfMassTransform2;
			_scale = scale;
			_subShapeIDCreator1 = subShapeIDCreator1;
			_collector = collector;

			JPH.Assert(shapeCast.Shape.Type == ShapeType.Convex);

			// Determine if shape is inside out or not
			_scaleSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast convex object with a single triangle
		/// </summary>
		/// <param name="inV0">, inV1 , inV2: CCW triangle vertices</param>
		/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
		/// <param name="subShapeID2">The sub shape ID for the triangle</param>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3 inV0, Vec3 inV1, Vec3 inV2, byte activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle
			Vec3 v0 = _scale * inV0;
			Vec3 v1 = _scale * inV1;
			Vec3 v2 = _scale * inV2;

			// Calculate triangle normal
			Vec3 triangleNormal = _scaleSign * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool backFacing = triangleNormal.Dot(_shapeCast.Direction) > 0.0f;
			if (_shapeCastSettings.BackFaceModeTriangles == BackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Create triangle support function
			TriangleConvexSupport triangle = new(v0, v1, v2);

			// Check if we already created the cast shape support function
			if (_support == null)
			{
				// Determine if we want to use the actual shape or a shrunken shape with convex radius
				ConvexShape.SupportMode supportMode = _shapeCastSettings.UseShrunkenShapeAndConvexRadius ? ConvexShape.SupportMode.ExcludeConvexRadius : ConvexShape.SupportMode.Default;

				// Create support function
				_support = (JPH.StaticCast<ConvexShape>(_shapeCast.Shape)).GetSupportFunction(supportMode, ref _supportBuffer, _shapeCast.Scale);
			}

			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			float fraction = _collector.GetEarlyOutFraction();
			Vec3 contactPointA = new(), contactPointB = new(), contactNormal = new();
			// Port: the support is passed by value so this resolves to EPAPenetrationDepth's overload specialised for a convex shape against a triangle, as CastConvexVsTriangles.Cast does (the source's visitor derives from CastConvexVsTriangles)
			if (epa.CastShape(_shapeCast.CenterOfMassStart, _shapeCast.Direction, _shapeCastSettings.CollisionTolerance, _shapeCastSettings.PenetrationTolerance, _support, ref triangle, _support.GetConvexRadius() + _shapeCastSettings.ExtraConvexRadius, 0.0f, _shapeCastSettings.ReturnDeepestPoint, ref fraction, ref contactPointA, ref contactPointB, ref contactNormal))
			{
				// Check if we have enabled active edge detection
				if (_shapeCastSettings.ActiveEdgeMode == ActiveEdgeMode.CollideOnlyWithActive
					&& activeEdges != 0b111
					&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
				{
					// Convert the active edge velocity hint to local space
					Vec3 activeEdgeMovementDirection = _centerOfMassTransform2.Multiply3x3Transposed(_shapeCastSettings.ActiveEdgeMovementDirection);

					// Update the contact normal to account for active edges
					// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
					contactNormal = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, contactPointB, contactNormal, activeEdgeMovementDirection);
				}

				// Convert to world space
				contactPointA = _centerOfMassTransform2 * contactPointA;
				contactPointB = _centerOfMassTransform2 * contactPointB;
				Vec3 contactNormalWorld = _centerOfMassTransform2.Multiply3x3(contactNormal);

				// Its a hit, store the sub shape id's
				ShapeCastResult result = new(fraction, contactPointA, contactPointB, contactNormalWorld, backFacing, _subShapeIDCreator1.ID, subShapeID2, TransformedShape.GetBodyID(_collector.GetContext()));

				// Early out if this hit is deeper than the collector's early out value
				if (fraction == 0.0f && -result.PenetrationDepth >= _collector.GetEarlyOutFraction())
					return;

				// Gather faces
				if (_shapeCastSettings.CollectFacesMode == CollectFacesMode.CollectFaces)
				{
					// Get supporting face of shape 1
					Mat44 transform1To2 = _shapeCast.CenterOfMassStart;
					transform1To2.SetTranslation(transform1To2.GetTranslation() + fraction * _shapeCast.Direction);
					(JPH.StaticCast<ConvexShape>(_shapeCast.Shape)).GetSupportingFace(new SubShapeID(), transform1To2.Multiply3x3Transposed(-contactNormal), _shapeCast.Scale, _centerOfMassTransform2 * transform1To2, ref result.Shape1Face);

					// Get face of the triangle
					result.Shape2Face.resize(3);
					result.Shape2Face[0] = _centerOfMassTransform2 * v0;
					result.Shape2Face[1] = _centerOfMassTransform2 * v1;
					result.Shape2Face[2] = _centerOfMassTransform2 * v2;

					// When inside out, we need to swap the triangle winding
					if (_scaleSign < 0.0f)
						(result.Shape2Face[1], result.Shape2Face[2]) = (result.Shape2Face[2], result.Shape2Face[1]);
				}

				_collector.AddHit(result);
			}
		}

		private readonly ref readonly ShapeCast _shapeCast;

		private ref readonly ShapeCastSettings _shapeCastSettings;

		private Mat44 _centerOfMassTransform2;

		private Vec3 _scale;

		private SubShapeIDCreator _subShapeIDCreator1;

		private readonly CastShapeCollector _collector;

		/// <summary>
		/// Buffer that holds the support function of the cast shape
		/// </summary>
		private ConvexShape.SupportBuffer _supportBuffer = ConvexShape.SupportBuffer.FromThreadPool(); // Port: storage from this thread's pool, released in Dispose

		/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
		public void Dispose() => _supportBuffer.Release();

		/// <summary>
		/// Support function of the cast shape
		/// </summary>
		private ConvexShape.Support _support = null;

		/// <summary>
		/// Sign of the scale, -1 if object is inside out, 1 if not
		/// </summary>
		private readonly float _scaleSign;

		// Members of sCastConvexVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => _collector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => DistanceStack[stackTop] < _collector.PositiveEarlyOutFraction;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(_scale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(BoxExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(BoxCenter, InvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distance = Vec4.Select(Vec4.Replicate(FLT_MAX), distance, Vec4.LessOrEqual(boundsMinY, boundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, _collector.PositiveEarlyOutFraction, ref properties, ((Span<float>)DistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2)
		{
			// Create sub shape id for this part
			SubShapeID triangleSubShapeId = Shape2.EncodeSubShapeID(SubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			byte activeEdges = Shape2.GetEdgeFlags(x, y, triangle);

			Cast(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape Shape2;
		public RayInvDirection InvDirection;
		public Vec3 BoxCenter;
		public Vec3 BoxExtent;
		public SubShapeIDCreator SubShapeIDCreator2;
		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void CastConvexVsHeightField(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.SubType == ShapeSubType.HeightField);
		HeightFieldShape shape = JPH.StaticCast<HeightFieldShape>(inShape);

		sCastConvexVsHeightField_Visitor visitor = new(shapeCast, shapeCastSettings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		try
		{
			visitor.Shape2 = shape;
			visitor.InvDirection.Set(shapeCast.Direction);
			visitor.BoxCenter = shapeCast.ShapeWorldBounds.Center;
			visitor.BoxExtent = shapeCast.ShapeWorldBounds.Extent + Vec3.Replicate(shapeCastSettings.ExtraConvexRadius);
			visitor.SubShapeIDCreator2 = subShapeIDCreator2;
			shape.WalkHeightField(ref visitor);
		}
		finally
		{
			visitor.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	// Visitor used by CastSphereVsHeightField
	private ref struct sCastSphereVsHeightField_Visitor : IHeightFieldVisitor
	{
		// Members of CastSphereVsTriangles
		/// <summary>
		/// Constructor
		/// </summary>
		/// <param name="shapeCast">The sphere to cast against the triangles and its start and direction</param>
		/// <param name="shapeCastSettings">Settings for performing the cast</param>
		/// <param name="scale">Local space scale for the shape to cast against (scales relative to its center of mass).</param>
		/// <param name="centerOfMassTransform2">Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.</param>
		/// <param name="subShapeIDCreator1">Class that tracks the current sub shape ID for the casting shape</param>
		/// <param name="collector">The collector that receives the results.</param>
		public sCastSphereVsHeightField_Visitor(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Vec3 scale, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, CastShapeCollector collector)
		{
			_start = shapeCast.CenterOfMassStart.GetTranslation();
			_direction = shapeCast.Direction;
			_shapeCastSettings = ref shapeCastSettings;
			_centerOfMassTransform2 = centerOfMassTransform2;
			_scale = scale;
			_subShapeIDCreator1 = subShapeIDCreator1;
			_collector = collector;

			// Cast to sphere shape
			JPH.Assert(shapeCast.Shape.SubType == ShapeSubType.Sphere);
			SphereShape sphere = JPH.StaticCast<SphereShape>(shapeCast.Shape);

			// Scale the radius
			_radius = sphere.Radius * MathF.Abs(shapeCast.Scale.GetX()) + shapeCastSettings.ExtraConvexRadius;

			// Determine if shape is inside out or not
			_scaleSign = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast sphere with a single triangle
		/// </summary>
		/// <param name="inV0">, inV1 , inV2: CCW triangle vertices</param>
		/// <param name="activeEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
		/// <param name="subShapeID2">The sub shape ID for the triangle</param>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3 inV0, Vec3 inV1, Vec3 inV2, byte activeEdges, in SubShapeID subShapeID2)
		{
			// Scale triangle and make it relative to the start of the cast
			Vec3 v0 = _scale * inV0 - _start;
			Vec3 v1 = _scale * inV1 - _start;
			Vec3 v2 = _scale * inV2 - _start;

			// Calculate triangle normal
			Vec3 triangleNormal = _scaleSign * (v1 - v0).Cross(v2 - v0);
			float triangleNormalLen = triangleNormal.Length();
			bool triangleDegenerate = triangleNormalLen < 1.0e-6f;
			if (!triangleDegenerate)
				triangleNormal /= triangleNormalLen;

			// Backface check
			float normalDotDirection = triangleNormal.Dot(_direction);
			bool backFacing = normalDotDirection > 0.0f;
			if (_shapeCastSettings.BackFaceModeTriangles == BackFaceMode.IgnoreBackFaces && backFacing)
				return;

			// Test if distance between the sphere and plane of triangle is smaller or equal than the radius.
			// For a degenerate triangle, we cannot test a hit against the triangle plane, so we check only if there is an initial collision
			if (MathF.Abs(v0.Dot(triangleNormal)) <= _radius || triangleDegenerate)
			{
				// Check if the sphere intersects at the start of the cast
				uint closestFeature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closestFeature);
				float qLenSq = q.LengthSq();
				if (qLenSq <= Square(_radius))
				{
					// Early out if this hit is deeper than the collector's early out value
					float qLen = Sqrt(qLenSq);
					float penetrationDepth = _radius - qLen;
					if (-penetrationDepth >= _collector.GetEarlyOutFraction())
						return;

					// Generate contact point
					Vec3 contactNormal = qLen > 0.0f ? q / qLen : Vec3.AxisY();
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
					Vec3 d = Sign(normalDotDirection) * _radius * triangleNormal;
					float planeIntersection = (v0 - d).Dot(triangleNormal) / normalDotDirection;

					// Check if sphere will hit in the interval that we're interested in
					if (planeIntersection * absNormalDotDirection < -_radius	// Sphere hits the plane before the sweep, cannot intersect
						|| planeIntersection >= _collector.GetEarlyOutFraction())	// Sphere hits the plane after the sweep / early out fraction, cannot intersect
						return;

					// We can only report an interior hit if we're hitting the plane during our sweep and not before
					if (planeIntersection >= 0.0f)
					{
						// Calculate the point of contact on the plane
						Vec3 p = d + planeIntersection * _direction;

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
			float fraction = RayCylinder(_direction, v0, v1, _radius);
			fraction = RayCylinder(_direction, v1, v2, _radius) < fraction ? RayCylinder(_direction, v1, v2, _radius) : fraction;
			fraction = RayCylinder(_direction, v2, v0, _radius) < fraction ? RayCylinder(_direction, v2, v0, _radius) : fraction;

			// Test 3 vertices
			fraction = RaySphere(Vec3.Zero(), _direction, v0, _radius) < fraction ? RaySphere(Vec3.Zero(), _direction, v0, _radius) : fraction;
			fraction = RaySphere(Vec3.Zero(), _direction, v1, _radius) < fraction ? RaySphere(Vec3.Zero(), _direction, v1, _radius) : fraction;
			fraction = RaySphere(Vec3.Zero(), _direction, v2, _radius) < fraction ? RaySphere(Vec3.Zero(), _direction, v2, _radius) : fraction;

			// Check if we have a collision
			JPH.Assert(fraction >= 0.0f);
			if (fraction < _collector.GetEarlyOutFraction())
			{
				// Calculate the center of the sphere at the point of contact
				Vec3 p = fraction * _direction;

				// Get contact point and normal
				uint closestFeature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0 - p, v1 - p, v2 - p, out closestFeature);
				// The distance between p and the triangle should be _radius, but for very long casts,
				// floating point accuracy can become low enough so that p is on the plane and q is zero.
				// For a degenerate triangle we don't have a triangle normal, so we fall back to the cast direction
				Vec3 contactNormal = q.NormalizedOr(triangleDegenerate ? _direction : (backFacing ? triangleNormal : -triangleNormal));
				Vec3 contactPointAb = p + q;
				AddHitWithActiveEdgeDetection(v0, v1, v2, backFacing, triangleNormal, activeEdges, subShapeID2, fraction, contactPointAb, contactPointAb, contactNormal);
			}
		}

		/// <summary>
		/// Starting location of the sphere
		/// </summary>
		private Vec3 _start;

		/// <summary>
		/// Direction and length of movement of sphere
		/// </summary>
		private Vec3 _direction;

		/// <summary>
		/// Scaled radius of sphere
		/// </summary>
		private readonly float _radius;

		private ref readonly ShapeCastSettings _shapeCastSettings;

		private Mat44 _centerOfMassTransform2;

		private Vec3 _scale;

		private SubShapeIDCreator _subShapeIDCreator1;

		private readonly CastShapeCollector _collector;

		private readonly void AddHit(bool backFacing, in SubShapeID subShapeID2, float fraction, Vec3 contactPointA, Vec3 contactPointB, Vec3 contactNormal)
		{
			// Convert to world space
			Vec3 contact_point_a = _centerOfMassTransform2 * (_start + contactPointA);
			Vec3 contact_point_b = _centerOfMassTransform2 * (_start + contactPointB);
			Vec3 contactNormalWorld = _centerOfMassTransform2.Multiply3x3(contactNormal);

			// Its a hit, store the sub shape id's
			ShapeCastResult result = new(fraction, contact_point_a, contact_point_b, contactNormalWorld, backFacing, _subShapeIDCreator1.ID, subShapeID2, TransformedShape.GetBodyID(_collector.GetContext()));

			// Note: We don't gather faces here because that's only useful if both shapes have a face. Since the sphere always has only 1 contact point, the manifold is always a point.

			_collector.AddHit(result);
		}

		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		private void AddHitWithActiveEdgeDetection(Vec3 v0, Vec3 v1, Vec3 v2, bool backFacing, Vec3 triangleNormal, byte activeEdges, in SubShapeID subShapeID2, float fraction, Vec3 contactPointA, Vec3 contactPointB, Vec3 contactNormal)
		{
			// Check if we have enabled active edge detection
			Vec3 contact_normal = contactNormal;
			if (_shapeCastSettings.ActiveEdgeMode == ActiveEdgeMode.CollideOnlyWithActive
				&& activeEdges != 0b111
				&& !triangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 activeEdgeMovementDirection = _centerOfMassTransform2.Multiply3x3Transposed(_shapeCastSettings.ActiveEdgeMovementDirection);

				// Update the contact normal to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				contact_normal = ActiveEdges.FixNormal(v0, v1, v2, backFacing ? triangleNormal : -triangleNormal, activeEdges, contactPointB, contactNormal, activeEdgeMovementDirection);
			}

			AddHit(backFacing, subShapeID2, fraction, contactPointA, contactPointB, contact_normal);
		}

		// This is a simplified version of the ray cylinder test from: Real Time Collision Detection - Christer Ericson
		// Chapter 5.3.7, page 194-197. Some conditions have been removed as we're not interested in hitting the caps of the cylinder.
		// Note that the ray origin is assumed to be the origin here.
		private readonly float RayCylinder(Vec3 rayDirection, Vec3 cylinderA, Vec3 cylinderB, float radius)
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
		private readonly float _scaleSign;

		// Members of sCastSphereVsHeightField_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort() => _collector.ShouldEarlyOut();

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitRangeBlock(int stackTop) => DistanceStack[stackTop] < _collector.PositiveEarlyOutFraction;

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitRangeBlock(Vec4 boundsMinX, Vec4 boundsMinY, Vec4 boundsMinZ, Vec4 boundsMaxX, Vec4 boundsMaxY, Vec4 boundsMaxZ, ref UVec4 properties, int stackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(_scale, boundsMinX, boundsMinY, boundsMinZ, boundsMaxX, boundsMaxY, boundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the radius of the sphere
			AABox4EnlargeWithExtent(Vec3.Replicate(_radius), ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(_start, InvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Clear distance for invalid bounds
			distance = Vec4.Select(Vec4.Replicate(FLT_MAX), distance, Vec4.LessOrEqual(boundsMinY, boundsMaxY));

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, _collector.PositiveEarlyOutFraction, ref properties, ((Span<float>)DistanceStack).Slice(stackTop, 4));
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(uint x, uint y, uint triangle, Vec3 v0, Vec3 v1, Vec3 v2)
		{
			// Create sub shape id for this part
			SubShapeID triangleSubShapeId = Shape2.EncodeSubShapeID(SubShapeIDCreator2, x, y, triangle);

			// Determine active edges
			byte activeEdges = Shape2.GetEdgeFlags(x, y, triangle);

			Cast(v0, v1, v2, activeEdges, triangleSubShapeId);
		}

		public HeightFieldShape Shape2;
		public RayInvDirection InvDirection;
		public SubShapeIDCreator SubShapeIDCreator2;
		[System.Runtime.CompilerServices.InlineArray(StackSize)]
		public struct mDistanceStack_Array { private float _element0; }
		public mDistanceStack_Array DistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void CastSphereVsHeightField(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape inShape, Vec3 scale, ShapeFilter shapeFilter, Mat44 centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		JPH.Assert(inShape.SubType == ShapeSubType.HeightField);
		HeightFieldShape shape = JPH.StaticCast<HeightFieldShape>(inShape);

		sCastSphereVsHeightField_Visitor visitor = new(shapeCast, shapeCastSettings, scale, centerOfMassTransform2, subShapeIDCreator1, collector);
		visitor.Shape2 = shape;
		visitor.InvDirection.Set(shapeCast.Direction);
		visitor.SubShapeIDCreator2 = subShapeIDCreator2;
		shape.WalkHeightField(ref visitor);
	}

	/// <summary>
	/// Port: number of entries of the vertex and 'no collision' buffers that DecodingContext.WalkHeightField needs
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private int GetWalkArraySize() => (int)Square(_blockSize + 1);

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
		public struct mMin_Array { private ushort _element0; }
		public mMin_Array Min;
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mMax_Array { private ushort _element0; }
		public mMax_Array Max;
	}

	/// <summary>
	/// For block (blockX, blockY) get the range block and the entry in the range block
	/// </summary>
	private void GetRangeBlock(uint blockX, uint blockY, uint rangeBlockOffset, uint rangeBlockStride, out RangeBlock* block, out uint indexInBlock)
	{
		JPH.Assert(blockX < NumBlocks && blockY < NumBlocks);

		// Convert to location of range block
		uint rbx = blockX >> 1;
		uint rby = blockY >> 1;
		indexInBlock = ((blockY & 1) << 1) + (blockX & 1);

		uint offset = rangeBlockOffset + rby * rangeBlockStride + rbx;
		JPH.Assert(offset < _rangeBlocksSize);
		block = _rangeBlocks + offset;
	}

	/// <summary>
	/// Offset of first RangedBlock in grid per level
	/// </summary>
	private static readonly uint[] s_gridOffsets =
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
	/// The height field is a surface defined by: _offset + _scale * (x, _heightSamples[y * _sampleCount + x], y).
	/// where x and y are integers in the range x and y e [0, _sampleCount - 1].
	/// </summary>
	private Vec3 _offset = Vec3.Zero();
	private Vec3 _scale = Vec3.One();

	// Height data
	/// <summary>
	/// See HeightFieldShapeSettings.SampleCount
	/// </summary>
	private uint _sampleCount = 0;
	/// <summary>
	/// See HeightFieldShapeSettings.BlockSize
	/// </summary>
	private uint _blockSize = 2;
	/// <summary>
	/// Size of _heightSamples in bytes
	/// </summary>
	private uint _heightSamplesSize = 0;
	/// <summary>
	/// Size of _rangeBlocks in elements
	/// </summary>
	private uint _rangeBlocksSize = 0;
	/// <summary>
	/// Size of _activeEdges in bytes
	/// </summary>
	private uint _activeEdgesSize = 0;
	/// <summary>
	/// See HeightFieldShapeSettings.BitsPerSample
	/// </summary>
	private byte _bitsPerSample = 8;
	/// <summary>
	/// All bits set for a sample: (1 << _bitsPerSample) - 1, used to indicate that there's no collision
	/// </summary>
	private ushort _sampleMask = 0xff;
	/// <summary>
	/// Min and max value in _heightSamples quantized to 16 bit, for calculating bounding box
	/// </summary>
	private ushort _minSample = HeightFieldShapeConstants.NoCollisionValue16;
	private ushort _maxSample = HeightFieldShapeConstants.NoCollisionValue16;
	/// <summary>
	/// Hierarchical grid of range data describing the height variations within 1 block. The grid for level &lt;level&gt; starts at offset s_gridOffsets[&lt;level&gt;]
	/// </summary>
	private RangeBlock* _rangeBlocks = null;
	/// <summary>
	/// _bitsPerSample-bit height samples. Value [0, mMaxHeightValue] maps to highest detail grid in _rangeBlocks [Min, Max]. mNoCollisionValue is reserved to indicate no collision.
	/// </summary>
	private byte* _heightSamples = null;
	/// <summary>
	/// (_sampleCount - 1)^2 * 3-bit active edge flags.
	/// </summary>
	private byte* _activeEdges = null;

	// Materials
	/// <summary>
	/// The materials of square at (x, y) is: _materials[_materialIndices[x + y * (_sampleCount - 1)]]
	/// </summary>
	private PhysicsMaterialList _materials = new();
	/// <summary>
	/// Compressed to the minimum amount of bits per material index (_sampleCount - 1) * (_sampleCount - 1) * _numBitsPerMaterialIndex bits of data
	/// </summary>
	private List<byte> _materialIndices = new();
	/// <summary>
	/// Number of bits per material index
	/// </summary>
	private uint _numBitsPerMaterialIndex = 0;

#if JPH_DEBUG_RENDERER
	// Temporary rendering data
	private List<DebugRenderer.Geometry> _geometry = new List<DebugRenderer.Geometry>();
	/// <summary>
	/// This is used to regenerate the triangle batch if the drawing settings change
	/// </summary>
	private bool _cachedUseMaterialColors = false;
#endif // JPH_DEBUG_RENDERER
}

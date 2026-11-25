// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class HeightFieldShapeTests
{
	[Fact]
	public void TestHeightFieldCreateErrors()
	{
		// Creates valid settings that can be modified to trigger an error
		var make_settings = () => {
			HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
			settings.mSampleCount = 32;
			settings.mBlockSize = 2;
			settings.mBitsPerSample = 8;
			settings.mHeightSamples.Resize((int)Square(settings.mSampleCount), 0.0f);
			return settings;
		};

		// Sanity check that the unmodified settings are valid
		CHECK(!make_settings().Create().HasError());

		// Block size out of range
		foreach (uint32 block_size in new uint32[] { 0u, 1u, 9u })
		{
			HeightFieldShapeSettings settings = make_settings();
			settings.mBlockSize = block_size;
			CHECK(settings.Create().HasError());
		}

		// Bits per sample out of range
		foreach (uint32 bits_per_sample in new uint32[] { 0u, (uint32)(HeightFieldShapeConstants.cMaxBitsPerSample + 1) })
		{
			HeightFieldShapeSettings settings = make_settings();
			settings.mBitsPerSample = bits_per_sample;
			CHECK(settings.Create().HasError());
		}

		// Sample count too low, we need at least 2 blocks
		{
			HeightFieldShapeSettings settings = make_settings();
			settings.mSampleCount = 2;
			settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
			CHECK(settings.Create().HasError());
		}

		// Sample count too high, the number of blocks doesn't fit in the properties of a range block.
		{
			HeightFieldShapeSettings settings = make_settings();
			settings.mSampleCount = settings.mBlockSize * (uint)((1 << HeightFieldShapeConstants.cNumBitsXY) + 1);
			// Samples are not actually read before error and allocating them causes WASM to go out of memory
			CHECK(settings.Create().HasError());
		}

		// Sample count too high to fit the X and Y coordinates in a sub shape ID.
		// With a block size of 8, the number of blocks is still small enough to fit in the range block properties.
		{
			HeightFieldShapeSettings settings = make_settings();
			settings.mBlockSize = 8;
			settings.mSampleCount = (uint)((1 << ((SubShapeID.MaxBits - 1) / 2)) + settings.mBlockSize); // 1 bit for triangle, equal amount of bits for X and Y
			CHECK(settings.Create().HasError());
		}

		// Too many materials
		{
			HeightFieldShapeSettings settings = make_settings();
			for (uint i = 0; i < 257; ++i)
				settings.mMaterials.Add(new PhysicsMaterialSimple("Material " + ConvertToString(i), Color.sGetDistinctColor(i)));
			CHECK(settings.Create().HasError());
		}

		// Material index beyond the material list
		{
			HeightFieldShapeSettings settings = make_settings();
			settings.mMaterials.Add(new PhysicsMaterialSimple("Material 0", Color.sGetDistinctColor(0)));
			settings.mMaterialIndices.Resize((int)Square(settings.mSampleCount - 1), (uint8)0);
			settings.mMaterialIndices[10] = 1;
			CHECK(settings.Create().HasError());
		}

		// Material indices without materials
		{
			HeightFieldShapeSettings settings = make_settings();
			settings.mMaterialIndices.Resize((int)Square(settings.mSampleCount - 1), (uint8)0);
			CHECK(settings.Create().HasError());
		}
	}

	private static void sRandomizeMaterials(HeightFieldShapeSettings ioSettings, uint inMaxMaterials)
	{
		// Create materials
		for (uint i = 0; i < inMaxMaterials; ++i)
			ioSettings.mMaterials.Add(new PhysicsMaterialSimple("Material " + ConvertToString(i), Color.sGetDistinctColor(i)));

		if (inMaxMaterials > 1)
		{
			// Make random material indices
			UnitTestRandom random = new UnitTestRandom();
			var index_distribution = new UniformIntDistribution<uint>(0, inMaxMaterials - 1);
			ioSettings.mMaterialIndices.Resize((int)Square(ioSettings.mSampleCount - 1));
			for (uint y = 0; y < ioSettings.mSampleCount - 1; ++y)
				for (uint x = 0; x < ioSettings.mSampleCount - 1; ++x)
					ioSettings.mMaterialIndices[(int)(y * (ioSettings.mSampleCount - 1) + x)] = (uint8)index_distribution.Invoke(random);
		}
	}

	private static HeightFieldShape sValidateGetPosition(HeightFieldShapeSettings inSettings, float inMaxError)
	{
		// Create shape
		HeightFieldShape shape = (HeightFieldShape)inSettings.Create().Get();

		// Validate it
		float max_diff = -1.0f;
		for (uint y = 0; y < inSettings.mSampleCount; ++y)
			for (uint x = 0; x < inSettings.mSampleCount; ++x)
			{
				// Perform a raycast from above the height field on this location
				RayCast ray = new RayCast(inSettings.mOffset + inSettings.mScale * new Vec3((float)x, 100.0f, (float)y), inSettings.mScale.GetY() * new Vec3(0, -200, 0));
				RayCastResult hit = new RayCastResult();
				shape.CastRay(ray, new SubShapeIDCreator(), hit);

				// Get original (unscaled) height
				float height = inSettings.mHeightSamples[(int)(y * inSettings.mSampleCount + x)];
				if (height != HeightFieldShapeConstants.cNoCollisionValue)
				{
					// Check there is collision
					CHECK(!shape.IsNoCollision(x, y));

					// Calculate position
					Vec3 original_pos = inSettings.mOffset + inSettings.mScale * new Vec3((float)x, height, (float)y);

					// Calculate position from the shape
					Vec3 shape_pos = shape.GetPosition(x, y);

					// Calculate delta
					float diff = (original_pos - shape_pos).Length();
					max_diff = (max_diff < diff ? diff : max_diff);

					// Materials are defined on the triangle, not on the sample points
					if (x < inSettings.mSampleCount - 1 && y < inSettings.mSampleCount - 1)
					{
						PhysicsMaterial m1 = PhysicsMaterial.sDefault;
						if (!(inSettings.mMaterialIndices.Count == 0))
							m1 = inSettings.mMaterials[inSettings.mMaterialIndices[(int)(y * (inSettings.mSampleCount - 1) + x)]];
						else if (!(inSettings.mMaterials.Count == 0))
							m1 = inSettings.mMaterials[0];

						PhysicsMaterial m2 = shape.GetMaterial(x, y);
						CHECK(m1 == m2);
					}

					// Don't test borders, the ray may or may not hit
					if (x > 0 && y > 0 && x < inSettings.mSampleCount - 1 && y < inSettings.mSampleCount - 1)
					{
						// Check that the ray hit the height field
						Vec3 hit_pos = ray.GetPointOnRay(hit.mFraction);
						CHECK_APPROX_EQUAL(hit_pos, shape_pos, 1.0e-3f);
					}
				}
				else
				{
					// Should be no collision here
					CHECK(shape.IsNoCollision(x, y));

					// Ray should not have given a hit
					CHECK(hit.mFraction > 1.0f);
				}
			}

		// Check error
		CHECK(max_diff <= inMaxError);

		return shape;
	}

	[Fact]
	public void TestPlane()
	{
		// Create flat plane with offset and scale
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mOffset = new Vec3(3, 5, 7);
		settings.mScale = new Vec3(9, 13, 17);
		settings.mSampleCount = 32;
		settings.mBitsPerSample = 1;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = 1.0f;

		// Make some random holes
		UnitTestRandom random = new UnitTestRandom();
		var index_distribution = new UniformIntDistribution<uint>(0, (uint)settings.mHeightSamples.Count - 1);
		for (int i = 0; i < 10; ++i)
			settings.mHeightSamples[(int)index_distribution.Invoke(random)] = HeightFieldShapeConstants.cNoCollisionValue;

		// We should be able to encode a flat plane in 1 bit
		CHECK(settings.CalculateBitsPerSampleForError(0.0f) == 1);

		sRandomizeMaterials(settings, 256);
		sValidateGetPosition(settings, 0.0f);
	}

	[Fact]
	public void TestPlaneCloseToOrigin()
	{
		// Create flat plane very close to origin, this tests that we don't introduce a quantization error on a flat plane
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mSampleCount = 32;
		settings.mBitsPerSample = 1;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = 1.0e-6f;

		// We should be able to encode a flat plane in 1 bit
		CHECK(settings.CalculateBitsPerSampleForError(0.0f) == 1);

		sRandomizeMaterials(settings, 50);
		sValidateGetPosition(settings, 0.0f);
	}

	[Fact]
	public void TestRandomHeightField()
	{
		const float cMinHeight = -5.0f;
		const float cMaxHeight = 10.0f;

		// Check if bits per sample is ok
		for (uint32 bits_per_sample = 1; bits_per_sample <= HeightFieldShapeConstants.cMaxBitsPerSample; ++bits_per_sample)
		{
			UnitTestRandom random = new UnitTestRandom();
			var height_distribution = new UniformRealDistribution<float>(cMinHeight, cMaxHeight);

			// Create height field with random samples
			HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
			settings.mOffset = new Vec3(0.3f, 0.5f, 0.7f);
			settings.mScale = new Vec3(1.1f, 1.2f, 1.3f);
			settings.mSampleCount = 32;
			settings.mBitsPerSample = bits_per_sample;
			settings.mBlockSize = 4;
			settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
			foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
				h = height_distribution.Invoke(random);

			// Calculate maximum error you can get if you quantize using bits_per_sample.
			// We ignore the fact that we have range blocks that give much better compression, although
			// with random input data there shouldn't be much benefit of that.
			float max_error = 0.5f * (cMaxHeight - cMinHeight) / ((1 << (int)bits_per_sample) - 1);
			uint32 calculated_bits_per_sample = settings.CalculateBitsPerSampleForError(max_error);
			CHECK(calculated_bits_per_sample <= bits_per_sample);

			sRandomizeMaterials(settings, 1);
			sValidateGetPosition(settings, settings.mScale.GetY() * (cMaxHeight - cMinHeight) / ((1 << (int)settings.mBitsPerSample) - 1));
		}
	}

	[Fact]
	public void TestEmptyHeightField()
	{
		// Create height field with no collision
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mSampleCount = 32;
		settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = HeightFieldShapeConstants.cNoCollisionValue;

		// This should use the minimum amount of bits
		CHECK(settings.CalculateBitsPerSampleForError(0.0f) == 1);

		sRandomizeMaterials(settings, 50);
		HeightFieldShape shape = sValidateGetPosition(settings, 0.0f);

		// Check that we allocated the minimum amount of memory
		Shape.Stats stats = shape.GetStats();
		CHECK(stats.mNumTriangles == 0);
		// PORT-TODO(other): sizeof of a class kind has no equivalent, Unsafe.SizeOf gives the reference size
		CHECK(stats.mSizeBytes == (size_t)Unsafe.SizeOf<HeightFieldShape>());

		// Check that a clone also has no collision and also allocated the minimum amount of memory
		HeightFieldShape clone = shape.Clone();
		CHECK(clone.GetSampleCount() == shape.GetSampleCount());
		for (uint y = 0; y < clone.GetSampleCount(); ++y)
			for (uint x = 0; x < clone.GetSampleCount(); ++x)
				CHECK(clone.IsNoCollision(x, y));
		Shape.Stats clone_stats = clone.GetStats();
		CHECK(clone_stats.mNumTriangles == 0);
		// PORT-TODO(other): sizeof of a class kind has no equivalent, Unsafe.SizeOf gives the reference size
		CHECK(clone_stats.mSizeBytes == (size_t)Unsafe.SizeOf<HeightFieldShape>());
	}

	[Fact]
	public void TestCalculateBitsPerSampleSampleCountNotMultipleOfBlockSize()
	{
		const float cMinHeight = 0.0f;
		const float cMaxHeight = 10.0f;

		UnitTestRandom random = new UnitTestRandom();
		var height_distribution = new UniformRealDistribution<float>(cMinHeight, cMaxHeight);

		// Create height field where the sample count is not a multiple of the block size
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mSampleCount = 20;
		settings.mBlockSize = 8;
		settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = height_distribution.Invoke(random);

		// Test a small error and an error that allows any height (so that we visit all samples before returning)
		foreach (float max_error in new float[] { 0.05f, cMaxHeight - cMinHeight })
		{
			// This should not read outside of mHeightSamples
			uint32 bits_per_sample = settings.CalculateBitsPerSampleForError(max_error);
			CHECK(bits_per_sample >= 1);
			CHECK(bits_per_sample < HeightFieldShapeConstants.cMaxBitsPerSample);

			// Check that the calculated amount of bits is enough to reach the requested accuracy
			settings.mBitsPerSample = bits_per_sample;
			HeightFieldShape shape = sValidateGetPosition(settings, max_error);
			CHECK(shape.GetSampleCount() == 24);
		}
	}

	[Fact]
	public void TestGetHeights()
	{
		const float cMinHeight = -5.0f;
		const float cMaxHeight = 10.0f;
		const uint cSampleCount = 32;
		const uint cNoCollisionIndex = 10;

		UnitTestRandom random = new UnitTestRandom();
		var height_distribution = new UniformRealDistribution<float>(cMinHeight, cMaxHeight);

		// Create height field with random samples
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mOffset = new Vec3(0.3f, 0.5f, 0.7f);
		settings.mScale = new Vec3(1.1f, 1.2f, 1.3f);
		settings.mSampleCount = cSampleCount;
		settings.mBitsPerSample = 8;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(cSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = height_distribution.Invoke(random);

		// Add 1 sample that has no collision
		settings.mHeightSamples[(int)cNoCollisionIndex] = HeightFieldShapeConstants.cNoCollisionValue;

		// Create shape
		ShapeRefC shape = settings.Create().Get();
		HeightFieldShape height_field = (HeightFieldShape)shape;

		{
			// Check that the GetHeights function returns the same values as the original height samples
			List<float> sampled_heights = new List<float>();
			sampled_heights.Resize((int)Square(cSampleCount));
			height_field.GetHeights(0, 0, cSampleCount, cSampleCount, CollectionsMarshal.AsSpan(sampled_heights), cSampleCount);
			for (uint i = 0; i < Square(cSampleCount); ++i)
				if (i == cNoCollisionIndex)
					CHECK(sampled_heights[(int)i] == HeightFieldShapeConstants.cNoCollisionValue);
				else
					CHECK_APPROX_EQUAL(sampled_heights[(int)i], settings.mOffset.GetY() + settings.mScale.GetY() * settings.mHeightSamples[(int)i], 0.05f);
		}

		{
			// With a random height field the max error is going to be limited by the amount of bits we have per sample as we will not get any benefit from a reduced range per block
			float tolerance = (cMaxHeight - cMinHeight) / ((1 << (int)settings.mBitsPerSample) - 2);

			// Check a sub rect of the height field
			uint sx = 4, sy = 8, cx = 16, cy = 8;
			List<float> sampled_heights = new List<float>();
			sampled_heights.Resize((int)(cx * cy));
			height_field.GetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(sampled_heights), cx);
			for (uint y = 0; y < cy; ++y)
				for (uint x = 0; x < cx; ++x)
					CHECK_APPROX_EQUAL(sampled_heights[(int)(y * cx + x)], settings.mOffset.GetY() + settings.mScale.GetY() * settings.mHeightSamples[(int)((sy + y) * cSampleCount + sx + x)], tolerance);
		}
	}

	[Fact]
	public void TestSetHeights()
	{
		const float cMinHeight = -5.0f;
		const float cMaxHeight = 10.0f;
		const uint cSampleCount = 32;

		UnitTestRandom random = new UnitTestRandom();
		var height_distribution = new UniformRealDistribution<float>(cMinHeight, cMaxHeight);

		// Create height field with random samples
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mOffset = new Vec3(0.3f, 0.5f, 0.7f);
		settings.mScale = new Vec3(1.1f, 1.2f, 1.3f);
		settings.mSampleCount = cSampleCount;
		settings.mBitsPerSample = 8;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(cSampleCount));
		settings.mMinHeightValue = cMinHeight;
		settings.mMaxHeightValue = cMaxHeight;
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = height_distribution.Invoke(random);

		// Create shape
		Shape shape = settings.Create().Get();
		HeightFieldShape height_field = (HeightFieldShape)shape;

		// Get the original (quantized) heights
		List<float> original_heights = new List<float>();
		original_heights.Resize((int)Square(cSampleCount));
		height_field.GetHeights(0, 0, cSampleCount, cSampleCount, CollectionsMarshal.AsSpan(original_heights), cSampleCount);

		// Create new data for height field
		List<float> patched_heights = new List<float>();
		uint sx = 4, sy = 16, cx = 16, cy = 8;
		patched_heights.Resize((int)(cx * cy));
		for (uint y = 0; y < cy; ++y)
			for (uint x = 0; x < cx; ++x)
				patched_heights[(int)(y * cx + x)] = height_distribution.Invoke(random);

		// Add 1 sample that has no collision
		uint no_collision_idx = (sy + 1) * cSampleCount + sx + 2;
		patched_heights[(int)(1 * cx + 2)] = HeightFieldShapeConstants.cNoCollisionValue;

		// Update the height field
		TempAllocatorMalloc temp_allocator = new TempAllocatorMalloc();
		height_field.SetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(patched_heights), cx, temp_allocator);

		// With a random height field the max error is going to be limited by the amount of bits we have per sample as we will not get any benefit from a reduced range per block
		float tolerance = (cMaxHeight - cMinHeight) / ((1 << (int)settings.mBitsPerSample) - 2);

		// Check a sub rect of the height field
		List<float> verify_heights = new List<float>();
		verify_heights.Resize((int)(cSampleCount * cSampleCount));
		height_field.GetHeights(0, 0, cSampleCount, cSampleCount, CollectionsMarshal.AsSpan(verify_heights), cSampleCount);
		for (uint y = 0; y < cSampleCount; ++y)
			for (uint x = 0; x < cSampleCount; ++x)
			{
				uint idx = y * cSampleCount + x;
				if (idx == no_collision_idx)
					CHECK(verify_heights[(int)idx] == HeightFieldShapeConstants.cNoCollisionValue);
				else if (x >= sx && x < sx + cx && y >= sy && y < sy + cy)
					CHECK_APPROX_EQUAL(verify_heights[(int)(y * cSampleCount + x)], patched_heights[(int)((y - sy) * cx + x - sx)], tolerance);
				else if (x >= sx - settings.mBlockSize && x < sx + cx && y >= sy - settings.mBlockSize && y < sy + cy)
					CHECK_APPROX_EQUAL(verify_heights[(int)idx], original_heights[(int)idx], tolerance); // We didn't modify this but it has been quantized again
				else
					CHECK(verify_heights[(int)idx] == original_heights[(int)idx]); // We didn't modify this and it is outside of the affected range
			}
	}

	[Fact]
	public void TestSetHeightsNonPowerOf2BlockCount()
	{
		// 20 x 20 samples with a block size of 2 gives 10 blocks per side, which is not a power of 2.
		// The coarser levels of the range block hierarchy are stored at stride 1 << level, only the most
		// detailed level is stored at stride (num_blocks + 1) / 2. SetHeights must update them at the same
		// strides, otherwise the updated ranges land on unrelated nodes and the cells below those nodes
		// stop colliding until something big enough overlaps the wrong range.
		const uint cSampleCount = 20;

		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mSampleCount = cSampleCount;
		settings.mBlockSize = 2;
		settings.mMinHeightValue = 0.0f;
		settings.mMaxHeightValue = 200.0f;
		settings.mHeightSamples.Resize((int)Square(cSampleCount), 0.0f);

		Shape shape = settings.Create().Get();
		HeightFieldShape height_field = (HeightFieldShape)shape;

		// Raise a block aligned rectangle in one corner of the height field
		const uint sx = 0, sy = 16, cx = 6, cy = 4;
		const float cRaisedHeight = 100.0f;
		List<float> raised_heights = new List<float>();
		raised_heights.Resize((int)(cx * cy), cRaisedHeight);
		TempAllocatorMalloc temp_allocator = new TempAllocatorMalloc();
		height_field.SetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(raised_heights), cx, temp_allocator);

		// Heights as the shape quantized them, so the sphere below can be placed on the actual surface
		List<float> heights = new List<float>();
		heights.Resize((int)Square(cSampleCount));
		height_field.GetHeights(0, 0, cSampleCount, cSampleCount, CollectionsMarshal.AsSpan(heights), cSampleCount);

		// A sphere that dips 0.25 below the highest corner of a cell must collide with that cell.
		// Its bounding box is 1 high, so it only overlaps the range of the node it is really under.
		const float cSphereRadius = 0.5f;
		Shape sphere = new SphereShape(cSphereRadius);
		CollideShapeSettings collide_settings = new CollideShapeSettings();
		var test_cell = (uint inX, uint inY) =>
		{
			float top = (((heights[(int)(inY * cSampleCount + inX)] < heights[(int)(inY * cSampleCount + inX + 1)] ? heights[(int)(inY * cSampleCount + inX + 1)] : heights[(int)(inY * cSampleCount + inX)]) < (heights[(int)((inY + 1) * cSampleCount + inX)] < heights[(int)((inY + 1) * cSampleCount + inX + 1)] ? heights[(int)((inY + 1) * cSampleCount + inX + 1)] : heights[(int)((inY + 1) * cSampleCount + inX)])) ? (heights[(int)((inY + 1) * cSampleCount + inX)] < heights[(int)((inY + 1) * cSampleCount + inX + 1)] ? heights[(int)((inY + 1) * cSampleCount + inX + 1)] : heights[(int)((inY + 1) * cSampleCount + inX)]) : (heights[(int)(inY * cSampleCount + inX)] < heights[(int)(inY * cSampleCount + inX + 1)] ? heights[(int)(inY * cSampleCount + inX + 1)] : heights[(int)(inY * cSampleCount + inX)]));
			Vec3 sphere_position = new Vec3((float)inX + 0.5f, top + cSphereRadius - 0.25f, (float)inY + 0.5f);
			AllHitCollisionCollector<CollideShapeCollector> collector = new AllHitCollisionCollector<CollideShapeCollector>();
			CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(sphere_position), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collide_settings, collector);
			return collector.HadHit();
		};

		// Every cell that was not raised must still collide
		for (uint y = 0; y + 1 < cSampleCount; ++y)
			for (uint x = 0; x + 1 < cSampleCount; ++x)
			{
				// Skip the raised rectangle and the cells that connect to it
				if (x < sx + cx && y + 1 >= sy)
					continue;

				// PORT-TODO(macro): CAPTURE(x) has no harness mapping
				// CAPTURE(x);
				// PORT-TODO(macro): CAPTURE(y) has no harness mapping
				// CAPTURE(y);
				CHECK(test_cell(x, y));
			}

		// And the raised part must collide at its new height
		CHECK(test_cell(sx + 1, sy + 1));
	}

	[Fact]
	public void TestSetHeightsOddBlockCountLastBlock()
	{
		// 20 x 20 samples with a block size of 2 gives 10 blocks per side. Going up the range block hierarchy this
		// becomes 5 and then 3 blocks (not 2), so an edit that touches the last block of a level with an odd number
		// of blocks must also update the last block of the next level.
		const uint cSampleCount = 20;

		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mSampleCount = cSampleCount;
		settings.mBlockSize = 2;
		settings.mMinHeightValue = 0.0f;
		settings.mMaxHeightValue = 200.0f;
		settings.mHeightSamples.Resize((int)Square(cSampleCount), 0.0f);

		Shape shape = settings.Create().Get();
		HeightFieldShape height_field = (HeightFieldShape)shape;

		// Raise the last rows over the full width of the height field
		const uint sx = 0, sy = 16, cx = cSampleCount, cy = 4;
		const float cRaisedHeight = 100.0f;
		List<float> raised_heights = new List<float>();
		raised_heights.Resize((int)(cx * cy), cRaisedHeight);
		TempAllocatorMalloc temp_allocator = new TempAllocatorMalloc();
		height_field.SetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(raised_heights), cx, temp_allocator);

		// Heights as the shape quantized them
		List<float> heights = new List<float>();
		heights.Resize((int)Square(cSampleCount));
		height_field.GetHeights(0, 0, cSampleCount, cSampleCount, CollectionsMarshal.AsSpan(heights), cSampleCount);

		// A sphere that dips 0.25 below the highest corner of a cell must collide with that cell
		const float cSphereRadius = 0.5f;
		Shape sphere = new SphereShape(cSphereRadius);
		CollideShapeSettings collide_settings = new CollideShapeSettings();
		var test_cell = (uint inX, uint inY) =>
		{
			float top = (((heights[(int)(inY * cSampleCount + inX)] < heights[(int)(inY * cSampleCount + inX + 1)] ? heights[(int)(inY * cSampleCount + inX + 1)] : heights[(int)(inY * cSampleCount + inX)]) < (heights[(int)((inY + 1) * cSampleCount + inX)] < heights[(int)((inY + 1) * cSampleCount + inX + 1)] ? heights[(int)((inY + 1) * cSampleCount + inX + 1)] : heights[(int)((inY + 1) * cSampleCount + inX)])) ? (heights[(int)((inY + 1) * cSampleCount + inX)] < heights[(int)((inY + 1) * cSampleCount + inX + 1)] ? heights[(int)((inY + 1) * cSampleCount + inX + 1)] : heights[(int)((inY + 1) * cSampleCount + inX)]) : (heights[(int)(inY * cSampleCount + inX)] < heights[(int)(inY * cSampleCount + inX + 1)] ? heights[(int)(inY * cSampleCount + inX + 1)] : heights[(int)(inY * cSampleCount + inX)]));
			Vec3 sphere_position = new Vec3((float)inX + 0.5f, top + cSphereRadius - 0.25f, (float)inY + 0.5f);
			AllHitCollisionCollector<CollideShapeCollector> collector = new AllHitCollisionCollector<CollideShapeCollector>();
			CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(sphere_position), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collide_settings, collector);
			return collector.HadHit();
		};

		// Every raised cell must collide at its new height, including those under the last block of each level
		for (uint y = sy; y + 1 < cSampleCount; ++y)
			for (uint x = 0; x + 1 < cSampleCount; ++x)
			{
				// PORT-TODO(macro): CAPTURE(x) has no harness mapping
				// CAPTURE(x);
				// PORT-TODO(macro): CAPTURE(y) has no harness mapping
				// CAPTURE(y);
				CHECK(test_cell(x, y));
			}
	}

	[Fact]
	public void TestFlatHeightFieldNonPowerOf2BlockCount()
	{
		// 20 x 20 samples with a block size of 2 gives 10 blocks per side. The range block hierarchy is built as if there were
		// 16 blocks per side, the blocks beyond the edge of the height field get an inside-out height range. When the height
		// field is flat, the height range is so small that it is no longer inside-out after dequantizing it, so a query near
		// the far edges must not visit these blocks.
		const uint cSampleCount = 20;
		const float cMaxCoordinate = (float)(cSampleCount - 1);
		const float cHeight = 100.0f;

		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mSampleCount = cSampleCount;
		settings.mBlockSize = 2;
		settings.mHeightSamples.Resize((int)Square(cSampleCount), cHeight);
		Shape shape = settings.Create().Get();

		// Collide spheres along the far edges, they overlap both the last cells and the blocks beyond the height field
		const float cSphereRadius = 1.0f;
		Shape sphere = new SphereShape(cSphereRadius);
		CollideShapeSettings collide_settings = new CollideShapeSettings();
		for (uint i = 0; i < cSampleCount; ++i)
			foreach (Vec3 sphere_position in new Vec3[] { new Vec3(cMaxCoordinate + 0.5f, cHeight + 0.5f, (float)i), new Vec3((float)i, cHeight + 0.5f, cMaxCoordinate + 0.5f) })
			{
				// PORT-TODO(macro): CAPTURE(sphere_position) has no harness mapping
				// CAPTURE(sphere_position);
				AllHitCollisionCollector<CollideShapeCollector> collector = new AllHitCollisionCollector<CollideShapeCollector>();
				CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(sphere_position), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collide_settings, collector);
				CHECK(collector.HadHit());
				foreach (CollideShapeResult hit in collector.mHits)
				{
					Vec3 contact = hit.mContactPointOn2;
					CHECK(contact.GetX() <= cMaxCoordinate);
					CHECK(contact.GetZ() <= cMaxCoordinate);
				}
			}

		// Get the triangles in a box that overlaps the far corner and extends beyond the height field
		Shape.GetTrianglesContext context = new Shape.GetTrianglesContext();
		shape.GetTrianglesStart(context, new AABox(new Vec3(cMaxCoordinate - 0.5f, cHeight - 1.0f, cMaxCoordinate - 0.5f), new Vec3(cMaxCoordinate + 10.0f, cHeight + 1.0f, cMaxCoordinate + 10.0f)), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());
		Span<Float3> vertices = stackalloc Float3[3 * Shape.cGetTrianglesMinTrianglesRequested];
		int num_triangles = 0;
		for (;;)
		{
			int count = shape.GetTrianglesNext(context, Shape.cGetTrianglesMinTrianglesRequested, vertices);
			if (count == 0)
				break;
			for (int i = 0; i < 3 * count; ++i)
			{
				CHECK(vertices[i].x <= cMaxCoordinate);
				CHECK(vertices[i].z <= cMaxCoordinate);
			}
			num_triangles += count;
		}
		CHECK(num_triangles > 0);
	}

	[Fact]
	public void TestSetMaterials()
	{
		const uint cSampleCount = 32;

		PhysicsMaterialRefC material_0 = new PhysicsMaterialSimple("Material 0", Color.sGetDistinctColor(0));
		PhysicsMaterialRefC material_1 = new PhysicsMaterialSimple("Material 1", Color.sGetDistinctColor(1));
		PhysicsMaterialRefC material_2 = new PhysicsMaterialSimple("Material 2", Color.sGetDistinctColor(2));
		PhysicsMaterialRefC material_3 = new PhysicsMaterialSimple("Material 3", Color.sGetDistinctColor(3));
		PhysicsMaterialRefC material_4 = new PhysicsMaterialSimple("Material 4", Color.sGetDistinctColor(4));
		PhysicsMaterialRefC material_5 = new PhysicsMaterialSimple("Material 5", Color.sGetDistinctColor(5));

		// Create height field with a single material
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings();
		settings.mSampleCount = cSampleCount;
		settings.mBitsPerSample = 8;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(cSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = 0.0f;
		settings.mMaterials.Add(material_0);
		settings.mMaterialIndices.Resize((int)Square(cSampleCount - 1));
		foreach (ref uint8 m in CollectionsMarshal.AsSpan(settings.mMaterialIndices))
			m = 0;

		// Store the current state
		List<PhysicsMaterial> current_state = new List<PhysicsMaterial>();
		current_state.Resize((int)Square(cSampleCount - 1));
		foreach (ref PhysicsMaterial m in CollectionsMarshal.AsSpan(current_state))
			m = material_0;

		// Create shape
		Shape shape = settings.Create().Get();
		HeightFieldShape height_field = (HeightFieldShape)shape;

		// Check that the material is set
		var check_materials = () => {
			PhysicsMaterialList material_list = height_field.GetMaterialList();

			uint sample_count_min_1 = height_field.GetSampleCount() - 1;

			List<uint8> material_indices = new List<uint8>();
			material_indices.Resize((int)Square(sample_count_min_1));
			height_field.GetMaterials(0, 0, sample_count_min_1, sample_count_min_1, CollectionsMarshal.AsSpan(material_indices), sample_count_min_1);

			for (uint i = 0; i < (uint)current_state.Count; ++i)
				CHECK(current_state[(int)i] == material_list[material_indices[(int)i]]);
		};
		check_materials();

		// Function to randomize materials
		var update_materials = (uint inStartX, uint inStartY, uint inSizeX, uint inSizeY, PhysicsMaterialList? inMaterialList) => {
			TempAllocatorMalloc temp_allocator = new TempAllocatorMalloc();

			PhysicsMaterialList material_list = inMaterialList != null? inMaterialList : height_field.GetMaterialList();

			UnitTestRandom random = new UnitTestRandom();
			var index_distribution = new UniformIntDistribution<uint>(0, (uint)material_list.Count - 1);

			uint sample_count_min_1 = height_field.GetSampleCount() - 1;

			List<uint8> patched_materials = new List<uint8>();
			patched_materials.Resize((int)(inSizeX * inSizeY));
			for (uint y = 0; y < inSizeY; ++y)
				for (uint x = 0; x < inSizeX; ++x)
				{
					// Initialize the patch
					uint8 index = (uint8)index_distribution.Invoke(random);
					patched_materials[(int)(y * inSizeX + x)] = index;

					// Update reference state
					current_state[(int)((inStartY + y) * sample_count_min_1 + inStartX + x)] = material_list[index];
				}
			CHECK(height_field.SetMaterials(inStartX, inStartY, inSizeX, inSizeY, CollectionsMarshal.AsSpan(patched_materials), inSizeX, inMaterialList, temp_allocator));
		};

		{
			// Add material 1
			PhysicsMaterialList patched_materials_list = new PhysicsMaterialList();
			patched_materials_list.Add(material_1);
			patched_materials_list.Add(material_0);
			update_materials(4, 16, 16, 8, patched_materials_list);
			check_materials();
		}

		{
			// Add material 2
			PhysicsMaterialList patched_materials_list = new PhysicsMaterialList();
			patched_materials_list.Add(material_0);
			patched_materials_list.Add(material_2);
			update_materials(8, 16, 16, 8, patched_materials_list);
			check_materials();
		}

		{
			// Add material 3
			PhysicsMaterialList patched_materials_list = new PhysicsMaterialList();
			patched_materials_list.Add(material_0);
			patched_materials_list.Add(material_1);
			patched_materials_list.Add(material_2);
			patched_materials_list.Add(material_3);
			update_materials(8, 8, 16, 8, patched_materials_list);
			check_materials();
		}

		{
			// Add material 4
			PhysicsMaterialList patched_materials_list = new PhysicsMaterialList();
			patched_materials_list.Add(material_0);
			patched_materials_list.Add(material_1);
			patched_materials_list.Add(material_4);
			patched_materials_list.Add(material_2);
			patched_materials_list.Add(material_3);
			update_materials(0, 0, 30, 30, patched_materials_list);
			check_materials();
		}

		{
			// Add material 5
			PhysicsMaterialList patched_materials_list = new PhysicsMaterialList();
			patched_materials_list.Add(material_4);
			patched_materials_list.Add(material_3);
			patched_materials_list.Add(material_0);
			patched_materials_list.Add(material_1);
			patched_materials_list.Add(material_2);
			patched_materials_list.Add(material_5);
			update_materials(1, 1, 30, 30, patched_materials_list);
			check_materials();
		}

		{
			// Update materials without new material list
			update_materials(2, 5, 10, 15, null);
			check_materials();
		}

		// Check materials using GetMaterial call
		for (uint y = 0; y < cSampleCount - 1; ++y)
			for (uint x = 0; x < cSampleCount - 1; ++x)
				CHECK(height_field.GetMaterial(x, y) == current_state[(int)(y * (cSampleCount - 1) + x)]);
	}

	// Smooth height field with a hole, used to test queries against triangles where the expected result can be calculated analytically
	private struct SinCosHeightField
	{
		public const uint cHoleX = 10;
		public const uint cHoleY = 13;

		public SinCosHeightField(uint inSampleCount, uint inBlockSize = 2)
		{
			mSettings = new HeightFieldShapeSettings();
			mSettings.mOffset = new Vec3(-20.0f, 3.0f, -15.0f);
			mSettings.mScale = new Vec3(1.5f, 2.0f, 1.25f);
			mSettings.mSampleCount = inSampleCount;
			mSettings.mBlockSize = inBlockSize;
			mSettings.mBitsPerSample = HeightFieldShapeConstants.cMaxBitsPerSample; // Minimize quantization error so we can compare with the analytic surface
			mSettings.mHeightSamples.Resize((int)Square(inSampleCount));
			for (uint y = 0; y < inSampleCount; ++y)
				for (uint x = 0; x < inSampleCount; ++x)
					mSettings.mHeightSamples[(int)(y * inSampleCount + x)] = IsHole(x, y)? HeightFieldShapeConstants.cNoCollisionValue : sHeight(x, y);

			mShape = (HeightFieldShape)mSettings.Create().Get();
		}

		// Analytic height function
		public static float sHeight(uint inX, uint inY)
		{
			return Sin(0.3f * (float)inX) * Cos(0.25f * (float)inY);
		}

		// Check if a sample is the hole
		public static bool IsHole(uint inX, uint inY)
		{
			return inX == cHoleX && inY == cHoleY;
		}

		// Get the position of a sample in the local space of the height field
		public readonly Vec3 GetPosition(uint inX, uint inY)
		{
			return mSettings.mOffset + mSettings.mScale * new Vec3((float)inX, sHeight(inX, inY), (float)inY);
		}

		// Get the vertices of a triangle, triangle 0 is (x, y), (x, y + 1), (x + 1, y + 1) and triangle 1 is (x, y), (x + 1, y + 1), (x + 1, y)
		// @return False if the triangle has no collision because it touches the hole
		public readonly bool GetTriangle(uint inX, uint inY, uint inTriangle, out Vec3 outV0, out Vec3 outV1, out Vec3 outV2)
		{
			uint x2 = inTriangle == 0? inX : inX + 1;
			uint y2 = inTriangle == 0? inY + 1 : inY;
			outV0 = GetPosition(inX, inY);
			outV1 = GetPosition(x2, y2);
			outV2 = GetPosition(inX + 1, inY + 1);
			if (inTriangle == 1)
				(outV1, outV2) = (outV2, outV1); // Triangle 1 is (x, y), (x + 1, y + 1), (x + 1, y) to keep the normal pointing up
			return !IsHole(inX, inY) && !IsHole(x2, y2) && !IsHole(inX + 1, inY + 1);
		}

		// Iterate all triangles and call inFunction(x, y, triangle, has_collision, centroid, normal)
		public readonly void ForEachTriangle(Action<uint, uint, uint, bool, Vec3, Vec3> inFunction)
		{
			for (uint y = 0; y < mSettings.mSampleCount - 1; ++y)
				for (uint x = 0; x < mSettings.mSampleCount - 1; ++x)
					for (uint t = 0; t < 2; ++t)
					{
						Vec3 v0, v1, v2;
						bool has_collision = GetTriangle(x, y, t, out v0, out v1, out v2);
						Vec3 centroid = (v0 + v1 + v2) / 3.0f;
						Vec3 normal = (v1 - v0).Cross(v2 - v0).Normalized();
						CHECK(normal.GetY() > 0.0f); // Normal should point up
						inFunction(x, y, t, has_collision, centroid, normal);
					}
		}

		// Check that a sub shape ID refers to the expected triangle
		public readonly void CheckSubShapeID(in SubShapeID inSubShapeID, uint inX, uint inY, uint inTriangle)
		{
			uint x, y, t;
			mShape.GetSubShapeCoordinates(inSubShapeID, x, y, t);
			CHECK(x == inX);
			CHECK(y == inY);
			CHECK(t == inTriangle);
		}

		public HeightFieldShapeSettings mSettings;
		public HeightFieldShape mShape;
	}

	[Fact]
	public void TestHeightFieldCastSphere()
	{
		const float cRadius = 0.1f; // Small enough so that the sphere fits inside a triangle and doesn't touch neighboring triangles
		const float cDistance = 0.5f;

		Shape sphere = new SphereShape(cRadius);

		foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField height_field = new SinCosHeightField(sample_count);

			uint num_hits = 0, num_misses = 0;
			height_field.ForEachTriangle((uint inX, uint inY, uint inTriangle, bool inHasCollision, Vec3Arg inCentroid, Vec3Arg inNormal) => {
				// Cast the sphere along the normal towards the centroid of the triangle, it should touch the triangle halfway
				Vec3 start = inCentroid + (cRadius + cDistance) * inNormal;
				Vec3 direction = -2.0f * cDistance * inNormal;
				ShapeCast shape_cast = ShapeCast.sFromWorldTransform(sphere, Vec3.sOne(), Mat44.sTranslation(start), direction);
				ShapeCastSettings settings = new ShapeCastSettings();
				ClosestHitCollisionCollector<CastShapeCollector> collector = new ClosestHitCollisionCollector<CastShapeCollector>();
				CollisionDispatch.sCastShapeVsShapeWorldSpace(shape_cast, settings, height_field.mShape, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);

				if (inHasCollision)
				{
					++num_hits;
					CHECK(collector.HadHit());
					ShapeCastResult hit = collector.mHit;
					CHECK_APPROX_EQUAL(hit.mFraction, 0.5f, 1.0e-5f);
					CHECK_APPROX_EQUAL(hit.mContactPointOn1, inCentroid, 1.0e-5f);
					CHECK_APPROX_EQUAL(hit.mContactPointOn2, inCentroid, 1.0e-5f);
					CHECK_APPROX_EQUAL(-hit.mPenetrationAxis.Normalized(), inNormal, 1.0e-4f);
					CHECK(hit.mPenetrationDepth == 0.0f);
					height_field.CheckSubShapeID(hit.mSubShapeID2, inX, inY, inTriangle);
					CHECK(!hit.mIsBackFaceHit);
				}
				else
				{
					// Sphere passes through the hole
					++num_misses;
					CHECK(!collector.HadHit());
				}
			});

			// The hole removes 6 triangles
			CHECK(num_misses == 6);
			CHECK(num_hits == 2 * Square(sample_count - 1) - 6);
		}
	}

	[Fact]
	public void TestHeightFieldCastRay()
	{
		foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField height_field = new SinCosHeightField(sample_count);

			uint num_hits = 0, num_misses = 0;
			height_field.ForEachTriangle((uint inX, uint inY, uint inTriangle, bool inHasCollision, Vec3Arg inCentroid, Vec3Arg inNormal) => {
				// Cast a ray along the normal towards the centroid of the triangle, it should hit halfway
				RayCast ray = new RayCast(inCentroid + inNormal, -2.0f * inNormal);

				// Cast ray without collector
				RayCastResult hit = new RayCastResult();
				bool had_hit = height_field.mShape.CastRay(ray, new SubShapeIDCreator(), hit);
				CHECK(had_hit == inHasCollision);
				if (inHasCollision)
					CHECK_APPROX_EQUAL(hit.mFraction, 0.5f, 1.0e-5f);
				else
					CHECK(hit.mFraction > 1.0f);

				// Cast ray with collector
				AllHitCollisionCollector<CastRayCollector> collector = new AllHitCollisionCollector<CastRayCollector>();
				height_field.mShape.CastRay(ray, new RayCastSettings(), new SubShapeIDCreator(), collector);
				if (inHasCollision)
				{
					++num_hits;

					// Check result without collector
					CHECK_APPROX_EQUAL(hit.mFraction, 0.5f, 1.0e-5f);
					height_field.CheckSubShapeID(hit.mSubShapeID2, inX, inY, inTriangle);
					Vec3 hit_pos = ray.GetPointOnRay(hit.mFraction);
					CHECK_APPROX_EQUAL(hit_pos, inCentroid, 1.0e-5f);
					CHECK_APPROX_EQUAL(height_field.mShape.GetSurfaceNormal(hit.mSubShapeID2, hit_pos), inNormal, 1.0e-4f);

					// Check result with collector, back faces are ignored by default so we should only hit the front face
					CHECK(collector.mHits.Count == 1);
					if (collector.mHits.Count == 1)
					{
						RayCastResult collector_hit = collector.mHits[0];
						CHECK_APPROX_EQUAL(collector_hit.mFraction, 0.5f, 1.0e-5f);
						height_field.CheckSubShapeID(collector_hit.mSubShapeID2, inX, inY, inTriangle);
						Vec3 collector_hit_pos = ray.GetPointOnRay(collector_hit.mFraction);
						CHECK_APPROX_EQUAL(collector_hit_pos, inCentroid, 1.0e-5f);
						CHECK_APPROX_EQUAL(height_field.mShape.GetSurfaceNormal(collector_hit.mSubShapeID2, collector_hit_pos), inNormal, 1.0e-4f);
					}
				}
				else
				{
					// Ray passes through the hole
					++num_misses;
					CHECK(collector.mHits.Count == 0);
				}
			});

			// The hole removes 6 triangles
			CHECK(num_misses == 6);
			CHECK(num_hits == 2 * Square(sample_count - 1) - 6);
		}
	}

	[Fact]
	public void TestHeightFieldProjectOntoSurface()
	{
		foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField height_field = new SinCosHeightField(sample_count);

			uint num_hits = 0, num_misses = 0;
			height_field.ForEachTriangle((uint inX, uint inY, uint inTriangle, bool inHasCollision, Vec3Arg inCentroid, Vec3Arg inNormal) => {
				// Project a point above the centroid onto the surface, it should land on the centroid
				Vec3 surface_pos;
				SubShapeID sub_shape_id;
				bool had_hit = height_field.mShape.ProjectOntoSurface(inCentroid + new Vec3(0, 10, 0), surface_pos, sub_shape_id);
				CHECK(had_hit == inHasCollision);

				if (inHasCollision)
				{
					++num_hits;
					CHECK_APPROX_EQUAL(surface_pos, inCentroid, 1.0e-5f);
					height_field.CheckSubShapeID(sub_shape_id, inX, inY, inTriangle);
				}
				else
				{
					// Point is above the hole
					++num_misses;
				}
			});

			// The hole removes 6 triangles
			CHECK(num_misses == 6);
			CHECK(num_hits == 2 * Square(sample_count - 1) - 6);

			// Points outside of the height field should not project
			HeightFieldShapeSettings settings = height_field.mSettings;
			Vec3 surface_pos;
			SubShapeID sub_shape_id;
			float max_coord = (float)(sample_count - 1) + 0.5f; // Note that for 33 samples, this tests the padding that is added internally to round up to a multiple of the block size
			const float cInsideCoord = 5.5f; // Inside the height field and away from the hole
			CHECK(!height_field.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(-0.5f, 0, cInsideCoord), surface_pos, sub_shape_id));
			CHECK(!height_field.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(cInsideCoord, 0, -0.5f), surface_pos, sub_shape_id));
			CHECK(!height_field.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(max_coord, 0, cInsideCoord), surface_pos, sub_shape_id));
			CHECK(!height_field.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(cInsideCoord, 0, max_coord), surface_pos, sub_shape_id));
		}
	}

	private struct TestHeightFieldCollideSoftBodyVertices_Expected
	{
		public bool mHasCollision;
		public Vec3 mCentroid;
		public Vec3 mNormal;
	}

	[Fact]
	public void TestHeightFieldCollideSoftBodyVertices()
	{
		const float cDistance = 0.05f; // Small enough that the closest point is inside the triangle below the vertex
		const int cCollidingShapeIndex = 3;

		foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField height_field = new SinCosHeightField(sample_count);

			// Create a vertex slightly above the centroid of every triangle
			List<TestHeightFieldCollideSoftBodyVertices_Expected> expected = new List<TestHeightFieldCollideSoftBodyVertices_Expected>();
			List<SoftBodyVertex> vertices = new List<SoftBodyVertex>();
			height_field.ForEachTriangle((uint _, uint _, uint _, bool inHasCollision, Vec3Arg inCentroid, Vec3Arg inNormal) => {
				expected.Add(new TestHeightFieldCollideSoftBodyVertices_Expected { mHasCollision = inHasCollision, mCentroid = inCentroid, mNormal = inNormal });

				SoftBodyVertex v = new SoftBodyVertex();
				v.mPreviousPosition = v.mPosition = inCentroid + cDistance * inNormal;
				v.mVelocity = Vec3.sZero();
				v.mInvMass = 1.0f;
				v.ResetCollision();
				vertices.Add(v);
			});

			height_field.mShape.CollideSoftBodyVertices(Mat44.sIdentity(), Vec3.sOne(), new CollideSoftBodyVertexIterator(CollectionsMarshal.AsSpan(vertices)), (uint)vertices.Count, cCollidingShapeIndex);

			for (size_t i = 0; i < (size_t)vertices.Count; ++i)
			{
				SoftBodyVertex v = vertices[(int)i];
				TestHeightFieldCollideSoftBodyVertices_Expected e = expected[(int)i];

				// The vertex is always above the surface, so we should find a collision with a negative penetration
				CHECK(v.mCollidingShapeIndex == cCollidingShapeIndex);
				CHECK(v.mLargestPenetration < 0.0f);
				CHECK(v.mCollisionPlane.SignedDistance(v.mPosition) > 0.0f);

				if (e.mHasCollision)
				{
					// The vertex should collide with the plane of the triangle below it
					CHECK_APPROX_EQUAL(v.mCollisionPlane.GetNormal(), e.mNormal, 1.0e-4f);
					CHECK_APPROX_EQUAL(v.mCollisionPlane.SignedDistance(e.mCentroid), 0.0f, 1.0e-4f);
					CHECK_APPROX_EQUAL(v.mLargestPenetration, -cDistance, 1.0e-4f);
				}
			}
		}
	}

	[Fact]
	public void TestHeightFieldGetSupportingFace()
	{
		foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField height_field = new SinCosHeightField(sample_count);

			height_field.ForEachTriangle((uint inX, uint inY, uint inTriangle, bool inHasCollision, Vec3Arg inCentroid, Vec3Arg inNormal) => {
				if (!inHasCollision)
					return;

				// Get the sub shape ID of this triangle
				Vec3 surface_pos;
				SubShapeID sub_shape_id;
				CHECK(height_field.mShape.ProjectOntoSurface(inCentroid + new Vec3(0, 10, 0), surface_pos, sub_shape_id));
				height_field.CheckSubShapeID(sub_shape_id, inX, inY, inTriangle);

				Vec3 v0, v1, v2;
				height_field.GetTriangle(inX, inY, inTriangle, out v0, out v1, out v2);

				// Get the supporting face in local space
				// PORT-TODO(type): StaticArray<Vec3, 32> has a non-type capacity argument, its C# form is not given
				StaticArray<Vec3> face = new StaticArray<Vec3>(32);
				height_field.mShape.GetSupportingFace(sub_shape_id, Vec3.sAxisY(), Vec3.sOne(), Mat44.sIdentity(), ref face);
				CHECK(face.Count == 3);
				if (face.Count == 3)
				{
					CHECK_APPROX_EQUAL(face[0], v0, 1.0e-5f);
					CHECK_APPROX_EQUAL(face[1], v1, 1.0e-5f);
					CHECK_APPROX_EQUAL(face[2], v2, 1.0e-5f);
				}

				// Get the supporting face with a transform and an inside out scale, the winding order should be reversed
				Vec3 scale = new Vec3(-1.0f, 2.0f, 3.0f);
				Mat44 transform = Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisY(), 0.3f), new Vec3(1, 2, 3));
				Mat44 scaled_transform = transform.PreScaled(scale);
				height_field.mShape.GetSupportingFace(sub_shape_id, Vec3.sAxisY(), scale, transform, ref face);
				CHECK(face.Count == 3);
				if (face.Count == 3)
				{
					CHECK_APPROX_EQUAL(face[0], scaled_transform * v0, 1.0e-4f);
					CHECK_APPROX_EQUAL(face[1], scaled_transform * v2, 1.0e-4f);
					CHECK_APPROX_EQUAL(face[2], scaled_transform * v1, 1.0e-4f);
				}
			});
		}
	}

	[Fact]
	public void TestHeightFieldClone()
	{
		foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField height_field = new SinCosHeightField(sample_count);
			HeightFieldShape original = height_field.mShape;

			HeightFieldShape clone = original.Clone();
			CHECK(clone != original);
			CHECK(clone.GetSampleCount() == original.GetSampleCount());
			CHECK(clone.GetBlockSize() == original.GetBlockSize());

			// Check that all positions and holes match (also the padding for the non-power of 2 sample count)
			for (uint y = 0; y < original.GetSampleCount(); ++y)
				for (uint x = 0; x < original.GetSampleCount(); ++x)
				{
					bool no_collision = original.IsNoCollision(x, y);
					CHECK(clone.IsNoCollision(x, y) == no_collision);
					if (!no_collision)
						CHECK(clone.GetPosition(x, y) == original.GetPosition(x, y));
				}
		}
	}

	[Fact]
	public void TestHeightFieldGetTriangles()
	{
		const float cHalfExtent = 0.01f; // Small enough that the box only overlaps with the quad that contains the centroid

		foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField height_field = new SinCosHeightField(sample_count);

			height_field.ForEachTriangle((uint inX, uint inY, uint inTriangle, bool inHasCollision, Vec3Arg inCentroid, Vec3Arg inNormal) => {
				// Get the triangles of the quad that contains the centroid.
				// Note that the height field culls at the level of a quad, so we can get both triangles of the quad.
				// PORT-TODO(other): two-dimensional local array of Vec3 is not covered by the conventions
				Vec3[,] quad_vertices = new Vec3[2, 3];
				Span<bool> quad_has_collision = stackalloc bool[2];
				for (uint t = 0; t < 2; ++t)
					quad_has_collision[(int)t] = height_field.GetTriangle(inX, inY, t, out quad_vertices[t, 0], out quad_vertices[t, 1], out quad_vertices[t, 2]);

				// Collect triangles in a small box around the centroid
				Shape.GetTrianglesContext context = new Shape.GetTrianglesContext();
				height_field.mShape.GetTrianglesStart(context, AABox.sFromTwoPoints(inCentroid - Vec3.sReplicate(cHalfExtent), inCentroid + Vec3.sReplicate(cHalfExtent)), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());
				Span<Float3> vertices = stackalloc Float3[3 * Shape.cGetTrianglesMinTrianglesRequested];
				int num_triangles = height_field.mShape.GetTrianglesNext(context, Shape.cGetTrianglesMinTrianglesRequested, vertices);
				CHECK(height_field.mShape.GetTrianglesNext(context, Shape.cGetTrianglesMinTrianglesRequested, vertices.Slice(3 * num_triangles)) == 0);

				// Check that all returned triangles are in this quad
				Span<bool> found = [false, false];
				for (int i = 0; i < num_triangles; ++i)
				{
					Vec3 v0 = new Vec3(vertices[3 * i]), v1 = new Vec3(vertices[3 * i + 1]), v2 = new Vec3(vertices[3 * i + 2]);
					int match = -1;
					for (uint t = 0; t < 2; ++t)
						if (quad_has_collision[(int)t] && v0.IsClose(quad_vertices[t, 0], 1.0e-8f) && v1.IsClose(quad_vertices[t, 1], 1.0e-8f) && v2.IsClose(quad_vertices[t, 2], 1.0e-8f))
							match = (int)t;
					CHECK(match != -1);
					if (match != -1)
					{
						CHECK(!found[match]); // Each triangle should be returned only once
						found[match] = true;
					}
				}

				// When the triangle has collision, it should be returned together with the other triangle in the quad (if it has collision)
				if (inHasCollision)
				{
					CHECK(found[(int)inTriangle]);
					CHECK(num_triangles == (quad_has_collision[0] ? 1 : 0) + (quad_has_collision[1] ? 1 : 0));
				}
				else
					CHECK(!found[(int)inTriangle]);
			});
		}
	}

	[Fact]
	public void TestHeightFieldGetTrianglesInBatches()
	{
		// Block size 2 has up to 8 triangles per block so the batch ends in the middle of a block,
		// block size 8 has up to 128 triangles per block so a single block needs to be returned over multiple batches
		foreach (uint block_size in new uint[] { 2u, 8u })
		{
			foreach (uint sample_count in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
			{
				SinCosHeightField height_field = new SinCosHeightField(sample_count, block_size);
				uint num_quads = sample_count - 1;

				// Different batch sizes so that the output buffer fills up at different positions within a block
				foreach (int batch_size in new int[] { Shape.cGetTrianglesMinTrianglesRequested, 33, 47, 100 })
				{
					// PORT-TODO(macro): CAPTURE(block_size) has no harness mapping
					// CAPTURE(block_size);
					// PORT-TODO(macro): CAPTURE(sample_count) has no harness mapping
					// CAPTURE(sample_count);
					// PORT-TODO(macro): CAPTURE(batch_size) has no harness mapping
					// CAPTURE(batch_size);

					// Get all triangles in batches and count how often each triangle is returned
					List<uint> count = new List<uint>();
					count.Resize((int)(2 * Square(num_quads)), 0u);
					Shape.GetTrianglesContext context = new Shape.GetTrianglesContext();
					height_field.mShape.GetTrianglesStart(context, height_field.mShape.GetLocalBounds(), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());
					List<Float3> vertices = new List<Float3>();
					vertices.Resize((int)(3 * (size_t)batch_size));
					uint total_triangles = 0;
					for (int num_triangles = height_field.mShape.GetTrianglesNext(context, batch_size, CollectionsMarshal.AsSpan(vertices)); num_triangles > 0; num_triangles = height_field.mShape.GetTrianglesNext(context, batch_size, CollectionsMarshal.AsSpan(vertices)))
					{
						// Guard against GetTrianglesNext never finishing
						total_triangles += (uint)num_triangles;
						if (total_triangles > (uint)count.Count)
						{
							// PORT-TODO(macro): FAIL_CHECK is non-fatal in the source, FAIL is the nearest harness method
							FAIL("GetTrianglesNext returned more triangles than the height field has");
							break;
						}

						for (int i = 0; i < num_triangles; ++i)
						{
							// Find the triangle from its centroid, triangle 0 has its centroid at (x + 1/3, y + 2/3) and triangle 1 at (x + 2/3, y + 1/3)
							Vec3 centroid = (new Vec3(vertices[3 * i]) + new Vec3(vertices[3 * i + 1]) + new Vec3(vertices[3 * i + 2])) / 3.0f;
							Vec3 sample = (centroid - height_field.mSettings.mOffset) / height_field.mSettings.mScale;
							uint x = (uint)sample.GetX(), y = (uint)sample.GetZ();
							uint t = sample.GetX() - (float)x > 0.5f? 1u : 0u;
							CHECK(x < num_quads);
							CHECK(y < num_quads);
							if (x < num_quads && y < num_quads)
								++count[(int)(2 * (y * num_quads + x) + t)];
						}
					}

					// Each triangle that has collision should be returned exactly once
					height_field.ForEachTriangle((uint inX, uint inY, uint inTriangle, bool inHasCollision, Vec3Arg inCentroid, Vec3Arg inNormal) => {
						// PORT-TODO(macro): CAPTURE(inX) has no harness mapping
						// CAPTURE(inX);
						// PORT-TODO(macro): CAPTURE(inY) has no harness mapping
						// CAPTURE(inY);
						// PORT-TODO(macro): CAPTURE(inTriangle) has no harness mapping
						// CAPTURE(inTriangle);
						CHECK(count[(int)(2 * (inY * num_quads + inX) + inTriangle)] == (inHasCollision? 1u : 0u));
					});
				}
			}
		}
	}
}

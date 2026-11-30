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
		var makeSettings = () => {
			HeightFieldShapeSettings settings = new();
			settings.mSampleCount = 32;
			settings.mBlockSize = 2;
			settings.mBitsPerSample = 8;
			settings.mHeightSamples.Resize((int)Square(settings.mSampleCount), 0.0f);
			return settings;
		};

		// Sanity check that the unmodified settings are valid
		CHECK(!makeSettings().Create().HasError());

		// Block size out of range
		foreach (uint32 blockSize in new uint32[] { 0u, 1u, 9u })
		{
			HeightFieldShapeSettings settings = makeSettings();
			settings.mBlockSize = blockSize;
			CHECK(settings.Create().HasError());
		}

		// Bits per sample out of range
		foreach (uint32 bitsPerSample in new uint32[] { 0u, (uint32)(HeightFieldShapeConstants.cMaxBitsPerSample + 1) })
		{
			HeightFieldShapeSettings settings = makeSettings();
			settings.mBitsPerSample = bitsPerSample;
			CHECK(settings.Create().HasError());
		}

		// Sample count too low, we need at least 2 blocks
		{
			HeightFieldShapeSettings settings = makeSettings();
			settings.mSampleCount = 2;
			settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
			CHECK(settings.Create().HasError());
		}

		// Sample count too high, the number of blocks doesn't fit in the properties of a range block.
		{
			HeightFieldShapeSettings settings = makeSettings();
			settings.mSampleCount = settings.mBlockSize * (uint)((1 << (int)HeightFieldShapeConstants.cNumBitsXY) + 1);
			// Samples are not actually read before error and allocating them causes WASM to go out of memory
			CHECK(settings.Create().HasError());
		}

		// Sample count too high to fit the X and Y coordinates in a sub shape ID.
		// With a block size of 8, the number of blocks is still small enough to fit in the range block properties.
		{
			HeightFieldShapeSettings settings = makeSettings();
			settings.mBlockSize = 8;
			settings.mSampleCount = (uint)((1 << (int)((SubShapeID.MaxBits - 1) / 2)) + settings.mBlockSize); // 1 bit for triangle, equal amount of bits for X and Y
			CHECK(settings.Create().HasError());
		}

		// Too many materials
		{
			HeightFieldShapeSettings settings = makeSettings();
			for (uint i = 0; i < 257; ++i)
				settings.mMaterials.Add(new PhysicsMaterialSimple("Material " + ConvertToString(i), Color.sGetDistinctColor((int)i)));
			CHECK(settings.Create().HasError());
		}

		// Material index beyond the material list
		{
			HeightFieldShapeSettings settings = makeSettings();
			settings.mMaterials.Add(new PhysicsMaterialSimple("Material 0", Color.sGetDistinctColor(0)));
			settings.mMaterialIndices.Resize((int)Square(settings.mSampleCount - 1), (uint8)0);
			settings.mMaterialIndices[10] = 1;
			CHECK(settings.Create().HasError());
		}

		// Material indices without materials
		{
			HeightFieldShapeSettings settings = makeSettings();
			settings.mMaterialIndices.Resize((int)Square(settings.mSampleCount - 1), (uint8)0);
			CHECK(settings.Create().HasError());
		}
	}

	private static void sRandomizeMaterials(HeightFieldShapeSettings settings, uint maxMaterials)
	{
		// Create materials
		for (uint i = 0; i < maxMaterials; ++i)
			settings.mMaterials.Add(new PhysicsMaterialSimple("Material " + ConvertToString(i), Color.sGetDistinctColor((int)i)));

		if (maxMaterials > 1)
		{
			// Make random material indices
			UnitTestRandom random = new();
			var indexDistribution = new UniformIntDistribution<uint>(0, maxMaterials - 1);
			settings.mMaterialIndices.Resize((int)Square(settings.mSampleCount - 1));
			for (uint y = 0; y < settings.mSampleCount - 1; ++y)
				for (uint x = 0; x < settings.mSampleCount - 1; ++x)
					settings.mMaterialIndices[(int)(y * (settings.mSampleCount - 1) + x)] = (uint8)indexDistribution.Invoke(random);
		}
	}

	private static HeightFieldShape sValidateGetPosition(HeightFieldShapeSettings settings, float maxError)
	{
		// Create shape
		HeightFieldShape shape = (HeightFieldShape)settings.Create().Get();

		// Validate it
		float maxDiff = -1.0f;
		for (uint y = 0; y < settings.mSampleCount; ++y)
			for (uint x = 0; x < settings.mSampleCount; ++x)
			{
				// Perform a raycast from above the height field on this location
				RayCast ray = new(settings.mOffset + settings.mScale * new Vec3((float)x, 100.0f, (float)y), settings.mScale.GetY() * new Vec3(0, -200, 0));
				RayCastResult hit = new();
				shape.CastRay(ray, new SubShapeIDCreator(), ref hit);

				// Get original (unscaled) height
				float height = settings.mHeightSamples[(int)(y * settings.mSampleCount + x)];
				if (height != HeightFieldShapeConstants.cNoCollisionValue)
				{
					// Check there is collision
					CHECK(!shape.IsNoCollision(x, y));

					// Calculate position
					Vec3 originalPos = settings.mOffset + settings.mScale * new Vec3((float)x, height, (float)y);

					// Calculate position from the shape
					Vec3 shapePos = shape.GetPosition(x, y);

					// Calculate delta
					float diff = (originalPos - shapePos).Length();
					maxDiff = (maxDiff < diff ? diff : maxDiff);

					// Materials are defined on the triangle, not on the sample points
					if (x < settings.mSampleCount - 1 && y < settings.mSampleCount - 1)
					{
						PhysicsMaterial m1 = PhysicsMaterial.sDefault;
						if (!(settings.mMaterialIndices.Count == 0))
							m1 = settings.mMaterials[settings.mMaterialIndices[(int)(y * (settings.mSampleCount - 1) + x)]];
						else if (!(settings.mMaterials.Count == 0))
							m1 = settings.mMaterials[0];

						PhysicsMaterial m2 = shape.GetMaterial(x, y);
						CHECK(m1 == m2);
					}

					// Don't test borders, the ray may or may not hit
					if (x > 0 && y > 0 && x < settings.mSampleCount - 1 && y < settings.mSampleCount - 1)
					{
						// Check that the ray hit the height field
						Vec3 hitPos = ray.GetPointOnRay(hit.mFraction);
						CHECK_APPROX_EQUAL(hitPos, shapePos, 1.0e-3f);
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
		CHECK(maxDiff <= maxError);

		return shape;
	}

	[Fact]
	public void TestPlane()
	{
		// Create flat plane with offset and scale
		HeightFieldShapeSettings settings = new();
		settings.mOffset = new Vec3(3, 5, 7);
		settings.mScale = new Vec3(9, 13, 17);
		settings.mSampleCount = 32;
		settings.mBitsPerSample = 1;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = 1.0f;

		// Make some random holes
		UnitTestRandom random = new();
		var indexDistribution = new UniformIntDistribution<uint>(0, (uint)settings.mHeightSamples.Count - 1);
		for (int i = 0; i < 10; ++i)
			settings.mHeightSamples[(int)indexDistribution.Invoke(random)] = HeightFieldShapeConstants.cNoCollisionValue;

		// We should be able to encode a flat plane in 1 bit
		CHECK(settings.CalculateBitsPerSampleForError(0.0f) == 1);

		sRandomizeMaterials(settings, 256);
		sValidateGetPosition(settings, 0.0f);
	}

	[Fact]
	public void TestPlaneCloseToOrigin()
	{
		// Create flat plane very close to origin, this tests that we don't introduce a quantization error on a flat plane
		HeightFieldShapeSettings settings = new();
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
		const float MinHeight = -5.0f;
		const float MaxHeight = 10.0f;

		// Check if bits per sample is ok
		for (uint32 bitsPerSample = 1; bitsPerSample <= HeightFieldShapeConstants.cMaxBitsPerSample; ++bitsPerSample)
		{
			UnitTestRandom random = new();
			var heightDistribution = new UniformRealDistribution<float>(MinHeight, MaxHeight);

			// Create height field with random samples
			HeightFieldShapeSettings settings = new();
			settings.mOffset = new Vec3(0.3f, 0.5f, 0.7f);
			settings.mScale = new Vec3(1.1f, 1.2f, 1.3f);
			settings.mSampleCount = 32;
			settings.mBitsPerSample = bitsPerSample;
			settings.mBlockSize = 4;
			settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
			foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
				h = heightDistribution.Invoke(random);

			// Calculate maximum error you can get if you quantize using bits_per_sample.
			// We ignore the fact that we have range blocks that give much better compression, although
			// with random input data there shouldn't be much benefit of that.
			float maxError = 0.5f * (MaxHeight - MinHeight) / ((1 << (int)bitsPerSample) - 1);
			uint32 calculatedBitsPerSample = settings.CalculateBitsPerSampleForError(maxError);
			CHECK(calculatedBitsPerSample <= bitsPerSample);

			sRandomizeMaterials(settings, 1);
			sValidateGetPosition(settings, settings.mScale.GetY() * (MaxHeight - MinHeight) / ((1 << (int)settings.mBitsPerSample) - 1));
		}
	}

	[Fact]
	public void TestEmptyHeightField()
	{
		// Create height field with no collision
		HeightFieldShapeSettings settings = new();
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
		CHECK(stats.mSizeBytes == (size_t)HeightFieldShape.sObjectSizeEstimate());

		// Check that a clone also has no collision and also allocated the minimum amount of memory
		HeightFieldShape clone = shape.Clone();
		CHECK(clone.GetSampleCount() == shape.GetSampleCount());
		for (uint y = 0; y < clone.GetSampleCount(); ++y)
			for (uint x = 0; x < clone.GetSampleCount(); ++x)
				CHECK(clone.IsNoCollision(x, y));
		Shape.Stats cloneStats = clone.GetStats();
		CHECK(cloneStats.mNumTriangles == 0);
		CHECK(cloneStats.mSizeBytes == (size_t)HeightFieldShape.sObjectSizeEstimate());
	}

	[Fact]
	public void TestCalculateBitsPerSampleSampleCountNotMultipleOfBlockSize()
	{
		const float MinHeight = 0.0f;
		const float MaxHeight = 10.0f;

		UnitTestRandom random = new();
		var heightDistribution = new UniformRealDistribution<float>(MinHeight, MaxHeight);

		// Create height field where the sample count is not a multiple of the block size
		HeightFieldShapeSettings settings = new();
		settings.mSampleCount = 20;
		settings.mBlockSize = 8;
		settings.mHeightSamples.Resize((int)Square(settings.mSampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = heightDistribution.Invoke(random);

		// Test a small error and an error that allows any height (so that we visit all samples before returning)
		foreach (float maxError in new float[] { 0.05f, MaxHeight - MinHeight })
		{
			// This should not read outside of mHeightSamples
			uint32 bitsPerSample = settings.CalculateBitsPerSampleForError(maxError);
			CHECK(bitsPerSample >= 1);
			CHECK(bitsPerSample < HeightFieldShapeConstants.cMaxBitsPerSample);

			// Check that the calculated amount of bits is enough to reach the requested accuracy
			settings.mBitsPerSample = bitsPerSample;
			HeightFieldShape shape = sValidateGetPosition(settings, maxError);
			CHECK(shape.GetSampleCount() == 24);
		}
	}

	[Fact]
	public void TestGetHeights()
	{
		const float MinHeight = -5.0f;
		const float MaxHeight = 10.0f;
		const uint SampleCount = 32;
		const uint NoCollisionIndex = 10;

		UnitTestRandom random = new();
		var heightDistribution = new UniformRealDistribution<float>(MinHeight, MaxHeight);

		// Create height field with random samples
		HeightFieldShapeSettings settings = new();
		settings.mOffset = new Vec3(0.3f, 0.5f, 0.7f);
		settings.mScale = new Vec3(1.1f, 1.2f, 1.3f);
		settings.mSampleCount = SampleCount;
		settings.mBitsPerSample = 8;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(SampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = heightDistribution.Invoke(random);

		// Add 1 sample that has no collision
		settings.mHeightSamples[(int)NoCollisionIndex] = HeightFieldShapeConstants.cNoCollisionValue;

		// Create shape
		ShapeRefC shape = settings.Create().Get();
		HeightFieldShape heightField = (HeightFieldShape)shape;

		{
			// Check that the GetHeights function returns the same values as the original height samples
			List<float> sampledHeights = new();
			sampledHeights.Resize((int)Square(SampleCount));
			heightField.GetHeights(0, 0, SampleCount, SampleCount, CollectionsMarshal.AsSpan(sampledHeights), 0, (nint)SampleCount);
			for (uint i = 0; i < Square(SampleCount); ++i)
				if (i == NoCollisionIndex)
					CHECK(sampledHeights[(int)i] == HeightFieldShapeConstants.cNoCollisionValue);
				else
					CHECK_APPROX_EQUAL(sampledHeights[(int)i], settings.mOffset.GetY() + settings.mScale.GetY() * settings.mHeightSamples[(int)i], 0.05f);
		}

		{
			// With a random height field the max error is going to be limited by the amount of bits we have per sample as we will not get any benefit from a reduced range per block
			float tolerance = (MaxHeight - MinHeight) / ((1 << (int)settings.mBitsPerSample) - 2);

			// Check a sub rect of the height field
			uint sx = 4, sy = 8, cx = 16, cy = 8;
			List<float> sampledHeights = new();
			sampledHeights.Resize((int)(cx * cy));
			heightField.GetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(sampledHeights), 0, (nint)cx);
			for (uint y = 0; y < cy; ++y)
				for (uint x = 0; x < cx; ++x)
					CHECK_APPROX_EQUAL(sampledHeights[(int)(y * cx + x)], settings.mOffset.GetY() + settings.mScale.GetY() * settings.mHeightSamples[(int)((sy + y) * SampleCount + sx + x)], tolerance);
		}
	}

	[Fact]
	public void TestSetHeights()
	{
		const float MinHeight = -5.0f;
		const float MaxHeight = 10.0f;
		const uint SampleCount = 32;

		UnitTestRandom random = new();
		var heightDistribution = new UniformRealDistribution<float>(MinHeight, MaxHeight);

		// Create height field with random samples
		HeightFieldShapeSettings settings = new();
		settings.mOffset = new Vec3(0.3f, 0.5f, 0.7f);
		settings.mScale = new Vec3(1.1f, 1.2f, 1.3f);
		settings.mSampleCount = SampleCount;
		settings.mBitsPerSample = 8;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(SampleCount));
		settings.mMinHeightValue = MinHeight;
		settings.mMaxHeightValue = MaxHeight;
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = heightDistribution.Invoke(random);

		// Create shape
		Shape shape = settings.Create().Get();
		HeightFieldShape heightField = (HeightFieldShape)shape;

		// Get the original (quantized) heights
		List<float> originalHeights = new();
		originalHeights.Resize((int)Square(SampleCount));
		heightField.GetHeights(0, 0, SampleCount, SampleCount, CollectionsMarshal.AsSpan(originalHeights), 0, (nint)SampleCount);

		// Create new data for height field
		List<float> patchedHeights = new();
		uint sx = 4, sy = 16, cx = 16, cy = 8;
		patchedHeights.Resize((int)(cx * cy));
		for (uint y = 0; y < cy; ++y)
			for (uint x = 0; x < cx; ++x)
				patchedHeights[(int)(y * cx + x)] = heightDistribution.Invoke(random);

		// Add 1 sample that has no collision
		uint noCollisionIdx = (sy + 1) * SampleCount + sx + 2;
		patchedHeights[(int)(1 * cx + 2)] = HeightFieldShapeConstants.cNoCollisionValue;

		// Update the height field
		TempAllocatorMalloc tempAllocator = new();
		heightField.SetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(patchedHeights), 0, (nint)cx, tempAllocator);

		// With a random height field the max error is going to be limited by the amount of bits we have per sample as we will not get any benefit from a reduced range per block
		float tolerance = (MaxHeight - MinHeight) / ((1 << (int)settings.mBitsPerSample) - 2);

		// Check a sub rect of the height field
		List<float> verifyHeights = new();
		verifyHeights.Resize((int)(SampleCount * SampleCount));
		heightField.GetHeights(0, 0, SampleCount, SampleCount, CollectionsMarshal.AsSpan(verifyHeights), 0, (nint)SampleCount);
		for (uint y = 0; y < SampleCount; ++y)
			for (uint x = 0; x < SampleCount; ++x)
			{
				uint idx = y * SampleCount + x;
				if (idx == noCollisionIdx)
					CHECK(verifyHeights[(int)idx] == HeightFieldShapeConstants.cNoCollisionValue);
				else if (x >= sx && x < sx + cx && y >= sy && y < sy + cy)
					CHECK_APPROX_EQUAL(verifyHeights[(int)(y * SampleCount + x)], patchedHeights[(int)((y - sy) * cx + x - sx)], tolerance);
				else if (x >= sx - settings.mBlockSize && x < sx + cx && y >= sy - settings.mBlockSize && y < sy + cy)
					CHECK_APPROX_EQUAL(verifyHeights[(int)idx], originalHeights[(int)idx], tolerance); // We didn't modify this but it has been quantized again
				else
					CHECK(verifyHeights[(int)idx] == originalHeights[(int)idx]); // We didn't modify this and it is outside of the affected range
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
		const uint SampleCount = 20;

		HeightFieldShapeSettings settings = new();
		settings.mSampleCount = SampleCount;
		settings.mBlockSize = 2;
		settings.mMinHeightValue = 0.0f;
		settings.mMaxHeightValue = 200.0f;
		settings.mHeightSamples.Resize((int)Square(SampleCount), 0.0f);

		Shape shape = settings.Create().Get();
		HeightFieldShape heightField = (HeightFieldShape)shape;

		// Raise a block aligned rectangle in one corner of the height field
		const uint sx = 0, sy = 16, cx = 6, cy = 4;
		const float RaisedHeight = 100.0f;
		List<float> raisedHeights = new();
		raisedHeights.Resize((int)(cx * cy), RaisedHeight);
		TempAllocatorMalloc tempAllocator = new();
		heightField.SetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(raisedHeights), 0, (nint)cx, tempAllocator);

		// Heights as the shape quantized them, so the sphere below can be placed on the actual surface
		List<float> heights = new();
		heights.Resize((int)Square(SampleCount));
		heightField.GetHeights(0, 0, SampleCount, SampleCount, CollectionsMarshal.AsSpan(heights), 0, (nint)SampleCount);

		// A sphere that dips 0.25 below the highest corner of a cell must collide with that cell.
		// Its bounding box is 1 high, so it only overlaps the range of the node it is really under.
		const float SphereRadius = 0.5f;
		Shape sphere = new SphereShape(SphereRadius);
		CollideShapeSettings collideSettings = new();
		var testCell = (uint inX, uint inY) =>
		{
			float top = (((heights[(int)(inY * SampleCount + inX)] < heights[(int)(inY * SampleCount + inX + 1)] ? heights[(int)(inY * SampleCount + inX + 1)] : heights[(int)(inY * SampleCount + inX)]) < (heights[(int)((inY + 1) * SampleCount + inX)] < heights[(int)((inY + 1) * SampleCount + inX + 1)] ? heights[(int)((inY + 1) * SampleCount + inX + 1)] : heights[(int)((inY + 1) * SampleCount + inX)])) ? (heights[(int)((inY + 1) * SampleCount + inX)] < heights[(int)((inY + 1) * SampleCount + inX + 1)] ? heights[(int)((inY + 1) * SampleCount + inX + 1)] : heights[(int)((inY + 1) * SampleCount + inX)]) : (heights[(int)(inY * SampleCount + inX)] < heights[(int)(inY * SampleCount + inX + 1)] ? heights[(int)(inY * SampleCount + inX + 1)] : heights[(int)(inY * SampleCount + inX)]));
			Vec3 spherePosition = new((float)inX + 0.5f, top + SphereRadius - 0.25f, (float)inY + 0.5f);
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(spherePosition), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collideSettings, collector);
			return collector.HadHit();
		};

		// Every cell that was not raised must still collide
		for (uint y = 0; y + 1 < SampleCount; ++y)
			for (uint x = 0; x + 1 < SampleCount; ++x)
			{
				// Skip the raised rectangle and the cells that connect to it
				if (x < sx + cx && y + 1 >= sy)
					continue;

				// CAPTURE(x);
				// CAPTURE(y);
				CHECK(testCell(x, y));
			}

		// And the raised part must collide at its new height
		CHECK(testCell(sx + 1, sy + 1));
	}

	[Fact]
	public void TestSetHeightsOddBlockCountLastBlock()
	{
		// 20 x 20 samples with a block size of 2 gives 10 blocks per side. Going up the range block hierarchy this
		// becomes 5 and then 3 blocks (not 2), so an edit that touches the last block of a level with an odd number
		// of blocks must also update the last block of the next level.
		const uint SampleCount = 20;

		HeightFieldShapeSettings settings = new();
		settings.mSampleCount = SampleCount;
		settings.mBlockSize = 2;
		settings.mMinHeightValue = 0.0f;
		settings.mMaxHeightValue = 200.0f;
		settings.mHeightSamples.Resize((int)Square(SampleCount), 0.0f);

		Shape shape = settings.Create().Get();
		HeightFieldShape heightField = (HeightFieldShape)shape;

		// Raise the last rows over the full width of the height field
		const uint sx = 0, sy = 16, cx = SampleCount, cy = 4;
		const float RaisedHeight = 100.0f;
		List<float> raisedHeights = new();
		raisedHeights.Resize((int)(cx * cy), RaisedHeight);
		TempAllocatorMalloc tempAllocator = new();
		heightField.SetHeights(sx, sy, cx, cy, CollectionsMarshal.AsSpan(raisedHeights), 0, (nint)cx, tempAllocator);

		// Heights as the shape quantized them
		List<float> heights = new();
		heights.Resize((int)Square(SampleCount));
		heightField.GetHeights(0, 0, SampleCount, SampleCount, CollectionsMarshal.AsSpan(heights), 0, (nint)SampleCount);

		// A sphere that dips 0.25 below the highest corner of a cell must collide with that cell
		const float SphereRadius = 0.5f;
		Shape sphere = new SphereShape(SphereRadius);
		CollideShapeSettings collideSettings = new();
		var testCell = (uint inX, uint inY) =>
		{
			float top = (((heights[(int)(inY * SampleCount + inX)] < heights[(int)(inY * SampleCount + inX + 1)] ? heights[(int)(inY * SampleCount + inX + 1)] : heights[(int)(inY * SampleCount + inX)]) < (heights[(int)((inY + 1) * SampleCount + inX)] < heights[(int)((inY + 1) * SampleCount + inX + 1)] ? heights[(int)((inY + 1) * SampleCount + inX + 1)] : heights[(int)((inY + 1) * SampleCount + inX)])) ? (heights[(int)((inY + 1) * SampleCount + inX)] < heights[(int)((inY + 1) * SampleCount + inX + 1)] ? heights[(int)((inY + 1) * SampleCount + inX + 1)] : heights[(int)((inY + 1) * SampleCount + inX)]) : (heights[(int)(inY * SampleCount + inX)] < heights[(int)(inY * SampleCount + inX + 1)] ? heights[(int)(inY * SampleCount + inX + 1)] : heights[(int)(inY * SampleCount + inX)]));
			Vec3 spherePosition = new((float)inX + 0.5f, top + SphereRadius - 0.25f, (float)inY + 0.5f);
			AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
			CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(spherePosition), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collideSettings, collector);
			return collector.HadHit();
		};

		// Every raised cell must collide at its new height, including those under the last block of each level
		for (uint y = sy; y + 1 < SampleCount; ++y)
			for (uint x = 0; x + 1 < SampleCount; ++x)
			{
				// CAPTURE(x);
				// CAPTURE(y);
				CHECK(testCell(x, y));
			}
	}

	[Fact]
	public void TestFlatHeightFieldNonPowerOf2BlockCount()
	{
		// 20 x 20 samples with a block size of 2 gives 10 blocks per side. The range block hierarchy is built as if there were
		// 16 blocks per side, the blocks beyond the edge of the height field get an inside-out height range. When the height
		// field is flat, the height range is so small that it is no longer inside-out after dequantizing it, so a query near
		// the far edges must not visit these blocks.
		const uint SampleCount = 20;
		const float MaxCoordinate = (float)(SampleCount - 1);
		const float Height = 100.0f;

		HeightFieldShapeSettings settings = new();
		settings.mSampleCount = SampleCount;
		settings.mBlockSize = 2;
		settings.mHeightSamples.Resize((int)Square(SampleCount), Height);
		Shape shape = settings.Create().Get();

		// Collide spheres along the far edges, they overlap both the last cells and the blocks beyond the height field
		const float SphereRadius = 1.0f;
		Shape sphere = new SphereShape(SphereRadius);
		CollideShapeSettings collideSettings = new();
		for (uint i = 0; i < SampleCount; ++i)
			foreach (Vec3 spherePosition in new Vec3[] { new(MaxCoordinate + 0.5f, Height + 0.5f, (float)i), new((float)i, Height + 0.5f, MaxCoordinate + 0.5f) })
			{
				// CAPTURE(sphere_position);
				AllHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
				CollisionDispatch.sCollideShapeVsShape(sphere, shape, Vec3.sOne(), Vec3.sOne(), Mat44.sTranslation(spherePosition), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collideSettings, collector);
				CHECK(collector.HadHit());
				foreach (CollideShapeResult hit in collector.mHits)
				{
					Vec3 contact = hit.mContactPointOn2;
					CHECK(contact.GetX() <= MaxCoordinate);
					CHECK(contact.GetZ() <= MaxCoordinate);
				}
			}

		// Get the triangles in a box that overlaps the far corner and extends beyond the height field
		Shape.GetTrianglesContext context = new();
		shape.GetTrianglesStart(ref context, new AABox(new Vec3(MaxCoordinate - 0.5f, Height - 1.0f, MaxCoordinate - 0.5f), new Vec3(MaxCoordinate + 10.0f, Height + 1.0f, MaxCoordinate + 10.0f)), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());
		Span<Float3> vertices = stackalloc Float3[3 * Shape.cGetTrianglesMinTrianglesRequested];
		int numTriangles = 0;
		for (;;)
		{
			int count = shape.GetTrianglesNext(ref context, Shape.cGetTrianglesMinTrianglesRequested, vertices);
			if (count == 0)
				break;
			for (int i = 0; i < 3 * count; ++i)
			{
				CHECK(vertices[i].x <= MaxCoordinate);
				CHECK(vertices[i].z <= MaxCoordinate);
			}
			numTriangles += count;
		}
		CHECK(numTriangles > 0);
	}

	[Fact]
	public void TestSetMaterials()
	{
		const uint SampleCount = 32;

		PhysicsMaterialRefC material0 = new PhysicsMaterialSimple("Material 0", Color.sGetDistinctColor(0));
		PhysicsMaterialRefC material1 = new PhysicsMaterialSimple("Material 1", Color.sGetDistinctColor(1));
		PhysicsMaterialRefC material2 = new PhysicsMaterialSimple("Material 2", Color.sGetDistinctColor(2));
		PhysicsMaterialRefC material3 = new PhysicsMaterialSimple("Material 3", Color.sGetDistinctColor(3));
		PhysicsMaterialRefC material4 = new PhysicsMaterialSimple("Material 4", Color.sGetDistinctColor(4));
		PhysicsMaterialRefC material5 = new PhysicsMaterialSimple("Material 5", Color.sGetDistinctColor(5));

		// Create height field with a single material
		HeightFieldShapeSettings settings = new();
		settings.mSampleCount = SampleCount;
		settings.mBitsPerSample = 8;
		settings.mBlockSize = 4;
		settings.mHeightSamples.Resize((int)Square(SampleCount));
		foreach (ref float h in CollectionsMarshal.AsSpan(settings.mHeightSamples))
			h = 0.0f;
		settings.mMaterials.Add(material0);
		settings.mMaterialIndices.Resize((int)Square(SampleCount - 1));
		foreach (ref uint8 m in CollectionsMarshal.AsSpan(settings.mMaterialIndices))
			m = 0;

		// Store the current state
		List<PhysicsMaterial> currentState = new();
		currentState.Resize((int)Square(SampleCount - 1));
		foreach (ref PhysicsMaterial m in CollectionsMarshal.AsSpan(currentState))
			m = material0;

		// Create shape
		Shape shape = settings.Create().Get();
		HeightFieldShape heightField = (HeightFieldShape)shape;

		// Check that the material is set
		var checkMaterials = () => {
			PhysicsMaterialList material_list = heightField.GetMaterialList();

			uint sampleCountMin1 = heightField.GetSampleCount() - 1;

			List<uint8> materialIndices = new();
			materialIndices.Resize((int)Square(sampleCountMin1));
			heightField.GetMaterials(0, 0, sampleCountMin1, sampleCountMin1, CollectionsMarshal.AsSpan(materialIndices), 0, (nint)sampleCountMin1);

			for (uint i = 0; i < (uint)currentState.Count; ++i)
				CHECK(currentState[(int)i] == material_list[materialIndices[(int)i]]);
		};
		checkMaterials();

		// Function to randomize materials
		var updateMaterials = (uint startX, uint startY, uint sizeX, uint sizeY, PhysicsMaterialList? materialList) => {
			TempAllocatorMalloc tempAllocator = new();

			PhysicsMaterialList material_list = materialList ?? heightField.GetMaterialList();

			UnitTestRandom random = new();
			var indexDistribution = new UniformIntDistribution<uint>(0, (uint)material_list.Count - 1);

			uint sampleCountMin1 = heightField.GetSampleCount() - 1;

			List<uint8> patchedMaterials = new();
			patchedMaterials.Resize((int)(sizeX * sizeY));
			for (uint y = 0; y < sizeY; ++y)
				for (uint x = 0; x < sizeX; ++x)
				{
					// Initialize the patch
					uint8 index = (uint8)indexDistribution.Invoke(random);
					patchedMaterials[(int)(y * sizeX + x)] = index;

					// Update reference state
					currentState[(int)((startY + y) * sampleCountMin1 + startX + x)] = material_list[index];
				}
			CHECK(heightField.SetMaterials(startX, startY, sizeX, sizeY, CollectionsMarshal.AsSpan(patchedMaterials), 0, (nint)sizeX, materialList, tempAllocator));
		};

		{
			// Add material 1
			PhysicsMaterialList patchedMaterialsList = new();
			patchedMaterialsList.Add(material1);
			patchedMaterialsList.Add(material0);
			updateMaterials(4, 16, 16, 8, patchedMaterialsList);
			checkMaterials();
		}

		{
			// Add material 2
			PhysicsMaterialList patchedMaterialsList = new();
			patchedMaterialsList.Add(material0);
			patchedMaterialsList.Add(material2);
			updateMaterials(8, 16, 16, 8, patchedMaterialsList);
			checkMaterials();
		}

		{
			// Add material 3
			PhysicsMaterialList patchedMaterialsList = new();
			patchedMaterialsList.Add(material0);
			patchedMaterialsList.Add(material1);
			patchedMaterialsList.Add(material2);
			patchedMaterialsList.Add(material3);
			updateMaterials(8, 8, 16, 8, patchedMaterialsList);
			checkMaterials();
		}

		{
			// Add material 4
			PhysicsMaterialList patchedMaterialsList = new();
			patchedMaterialsList.Add(material0);
			patchedMaterialsList.Add(material1);
			patchedMaterialsList.Add(material4);
			patchedMaterialsList.Add(material2);
			patchedMaterialsList.Add(material3);
			updateMaterials(0, 0, 30, 30, patchedMaterialsList);
			checkMaterials();
		}

		{
			// Add material 5
			PhysicsMaterialList patchedMaterialsList = new();
			patchedMaterialsList.Add(material4);
			patchedMaterialsList.Add(material3);
			patchedMaterialsList.Add(material0);
			patchedMaterialsList.Add(material1);
			patchedMaterialsList.Add(material2);
			patchedMaterialsList.Add(material5);
			updateMaterials(1, 1, 30, 30, patchedMaterialsList);
			checkMaterials();
		}

		{
			// Update materials without new material list
			updateMaterials(2, 5, 10, 15, null);
			checkMaterials();
		}

		// Check materials using GetMaterial call
		for (uint y = 0; y < SampleCount - 1; ++y)
			for (uint x = 0; x < SampleCount - 1; ++x)
				CHECK(heightField.GetMaterial(x, y) == currentState[(int)(y * (SampleCount - 1) + x)]);
	}

	// Smooth height field with a hole, used to test queries against triangles where the expected result can be calculated analytically
	private struct SinCosHeightField
	{
		public const uint cHoleX = 10;
		public const uint cHoleY = 13;

		public SinCosHeightField(uint sampleCount, uint blockSize = 2)
		{
			mSettings = new HeightFieldShapeSettings();
			mSettings.mOffset = new Vec3(-20.0f, 3.0f, -15.0f);
			mSettings.mScale = new Vec3(1.5f, 2.0f, 1.25f);
			mSettings.mSampleCount = sampleCount;
			mSettings.mBlockSize = blockSize;
			mSettings.mBitsPerSample = HeightFieldShapeConstants.cMaxBitsPerSample; // Minimize quantization error so we can compare with the analytic surface
			mSettings.mHeightSamples.Resize((int)Square(sampleCount));
			for (uint y = 0; y < sampleCount; ++y)
				for (uint x = 0; x < sampleCount; ++x)
					mSettings.mHeightSamples[(int)(y * sampleCount + x)] = IsHole(x, y)? HeightFieldShapeConstants.cNoCollisionValue : sHeight(x, y);

			mShape = (HeightFieldShape)mSettings.Create().Get();
		}

		// Analytic height function
		public static float sHeight(uint x, uint y) => Sin(0.3f * (float)x) * Cos(0.25f * (float)y);

		// Check if a sample is the hole
		public static bool IsHole(uint x, uint y) => x == cHoleX && y == cHoleY;

		// Get the position of a sample in the local space of the height field
		public readonly Vec3 GetPosition(uint x, uint y) => mSettings.mOffset + mSettings.mScale * new Vec3((float)x, sHeight(x, y), (float)y);

		// Get the vertices of a triangle, triangle 0 is (x, y), (x, y + 1), (x + 1, y + 1) and triangle 1 is (x, y), (x + 1, y + 1), (x + 1, y)
		// @return False if the triangle has no collision because it touches the hole
		public readonly bool GetTriangle(uint x, uint y, uint triangle, out Vec3 v0, out Vec3 v1, out Vec3 v2)
		{
			uint x2 = triangle == 0? x : x + 1;
			uint y2 = triangle == 0? y + 1 : y;
			v0 = GetPosition(x, y);
			v1 = GetPosition(x2, y2);
			v2 = GetPosition(x + 1, y + 1);
			if (triangle == 1)
				(v1, v2) = (v2, v1); // Triangle 1 is (x, y), (x + 1, y + 1), (x + 1, y) to keep the normal pointing up
			return !IsHole(x, y) && !IsHole(x2, y2) && !IsHole(x + 1, y + 1);
		}

		// Iterate all triangles and call inFunction(x, y, triangle, has_collision, centroid, normal)
		public readonly void ForEachTriangle(Action<uint, uint, uint, bool, Vec3, Vec3> function)
		{
			for (uint y = 0; y < mSettings.mSampleCount - 1; ++y)
				for (uint x = 0; x < mSettings.mSampleCount - 1; ++x)
					for (uint t = 0; t < 2; ++t)
					{
						Vec3 v0, v1, v2;
						bool hasCollision = GetTriangle(x, y, t, out v0, out v1, out v2);
						Vec3 centroid = (v0 + v1 + v2) / 3.0f;
						Vec3 normal = (v1 - v0).Cross(v2 - v0).Normalized();
						CHECK(normal.GetY() > 0.0f); // Normal should point up
						function(x, y, t, hasCollision, centroid, normal);
					}
		}

		// Check that a sub shape ID refers to the expected triangle
		public readonly void CheckSubShapeID(in SubShapeID subShapeID, uint inX, uint inY, uint triangle)
		{
			uint x, y, t;
			mShape.GetSubShapeCoordinates(subShapeID, out x, out y, out t);
			CHECK(x == inX);
			CHECK(y == inY);
			CHECK(t == triangle);
		}

		public HeightFieldShapeSettings mSettings;
		public HeightFieldShape mShape;
	}

	[Fact]
	public void TestHeightFieldCastSphere()
	{
		const float Radius = 0.1f; // Small enough so that the sphere fits inside a triangle and doesn't touch neighboring triangles
		const float Distance = 0.5f;

		Shape sphere = new SphereShape(Radius);

		foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField heightField = new(sampleCount);

			uint numHits = 0, numMisses = 0;
			heightField.ForEachTriangle((uint x, uint y, uint triangle, bool hasCollision, Vec3Arg centroid, Vec3Arg normal) => {
				// Cast the sphere along the normal towards the centroid of the triangle, it should touch the triangle halfway
				Vec3 start = centroid + (Radius + Distance) * normal;
				Vec3 direction = -2.0f * Distance * normal;
				ShapeCast shapeCast = ShapeCast.sFromWorldTransform(sphere, Vec3.sOne(), Mat44.sTranslation(start), direction);
				ShapeCastSettings settings = new();
				ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new();
				CollisionDispatch.sCastShapeVsShapeWorldSpace(shapeCast, settings, heightField.mShape, Vec3.sOne(), new ShapeFilter(), Mat44.sIdentity(), new SubShapeIDCreator(), new SubShapeIDCreator(), collector);

				if (hasCollision)
				{
					++numHits;
					CHECK(collector.HadHit());
					ShapeCastResult hit = collector.mHit;
					CHECK_APPROX_EQUAL(hit.mFraction, 0.5f, 1.0e-5f);
					CHECK_APPROX_EQUAL(hit.mContactPointOn1, centroid, 1.0e-5f);
					CHECK_APPROX_EQUAL(hit.mContactPointOn2, centroid, 1.0e-5f);
					CHECK_APPROX_EQUAL(-hit.mPenetrationAxis.Normalized(), normal, 1.0e-4f);
					CHECK(hit.mPenetrationDepth == 0.0f);
					heightField.CheckSubShapeID(hit.mSubShapeID2, x, y, triangle);
					CHECK(!hit.mIsBackFaceHit);
				}
				else
				{
					// Sphere passes through the hole
					++numMisses;
					CHECK(!collector.HadHit());
				}
			});

			// The hole removes 6 triangles
			CHECK(numMisses == 6);
			CHECK(numHits == 2 * Square(sampleCount - 1) - 6);
		}
	}

	[Fact]
	public void TestHeightFieldCastRay()
	{
		foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField heightField = new(sampleCount);

			uint numHits = 0, numMisses = 0;
			heightField.ForEachTriangle((uint x, uint y, uint triangle, bool hasCollision, Vec3Arg centroid, Vec3Arg normal) => {
				// Cast a ray along the normal towards the centroid of the triangle, it should hit halfway
				RayCast ray = new(centroid + normal, -2.0f * normal);

				// Cast ray without collector
				RayCastResult hit = new();
				bool hadHit = heightField.mShape.CastRay(ray, new SubShapeIDCreator(), ref hit);
				CHECK(hadHit == hasCollision);
				if (hasCollision)
					CHECK_APPROX_EQUAL(hit.mFraction, 0.5f, 1.0e-5f);
				else
					CHECK(hit.mFraction > 1.0f);

				// Cast ray with collector
				AllHitCollisionCollector<RayCastResult, CollisionCollectorTraitsCastRay> collector = new();
				heightField.mShape.CastRay(ray, new RayCastSettings(), new SubShapeIDCreator(), collector);
				if (hasCollision)
				{
					++numHits;

					// Check result without collector
					CHECK_APPROX_EQUAL(hit.mFraction, 0.5f, 1.0e-5f);
					heightField.CheckSubShapeID(hit.mSubShapeID2, x, y, triangle);
					Vec3 hitPos = ray.GetPointOnRay(hit.mFraction);
					CHECK_APPROX_EQUAL(hitPos, centroid, 1.0e-5f);
					CHECK_APPROX_EQUAL(heightField.mShape.GetSurfaceNormal(hit.mSubShapeID2, hitPos), normal, 1.0e-4f);

					// Check result with collector, back faces are ignored by default so we should only hit the front face
					CHECK(collector.mHits.Count == 1);
					if (collector.mHits.Count == 1)
					{
						RayCastResult collectorHit = collector.mHits[0];
						CHECK_APPROX_EQUAL(collectorHit.mFraction, 0.5f, 1.0e-5f);
						heightField.CheckSubShapeID(collectorHit.mSubShapeID2, x, y, triangle);
						Vec3 collectorHitPos = ray.GetPointOnRay(collectorHit.mFraction);
						CHECK_APPROX_EQUAL(collectorHitPos, centroid, 1.0e-5f);
						CHECK_APPROX_EQUAL(heightField.mShape.GetSurfaceNormal(collectorHit.mSubShapeID2, collectorHitPos), normal, 1.0e-4f);
					}
				}
				else
				{
					// Ray passes through the hole
					++numMisses;
					CHECK(collector.mHits.Count == 0);
				}
			});

			// The hole removes 6 triangles
			CHECK(numMisses == 6);
			CHECK(numHits == 2 * Square(sampleCount - 1) - 6);
		}
	}

	[Fact]
	public void TestHeightFieldProjectOntoSurface()
	{
		foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField heightField = new(sampleCount);

			uint numHits = 0, numMisses = 0;
			heightField.ForEachTriangle((uint x, uint y, uint triangle, bool hasCollision, Vec3Arg centroid, Vec3Arg normal) => {
				// Project a point above the centroid onto the surface, it should land on the centroid
				Vec3 surfacePos;
				SubShapeID subShapeId;
				bool hadHit = heightField.mShape.ProjectOntoSurface(centroid + new Vec3(0, 10, 0), out surfacePos, out subShapeId);
				CHECK(hadHit == hasCollision);

				if (hasCollision)
				{
					++numHits;
					CHECK_APPROX_EQUAL(surfacePos, centroid, 1.0e-5f);
					heightField.CheckSubShapeID(subShapeId, x, y, triangle);
				}
				else
				{
					// Point is above the hole
					++numMisses;
				}
			});

			// The hole removes 6 triangles
			CHECK(numMisses == 6);
			CHECK(numHits == 2 * Square(sampleCount - 1) - 6);

			// Points outside of the height field should not project
			HeightFieldShapeSettings settings = heightField.mSettings;
			Vec3 surfacePos;
			SubShapeID subShapeId;
			float maxCoord = (float)(sampleCount - 1) + 0.5f; // Note that for 33 samples, this tests the padding that is added internally to round up to a multiple of the block size
			const float InsideCoord = 5.5f; // Inside the height field and away from the hole
			CHECK(!heightField.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(-0.5f, 0, InsideCoord), out surfacePos, out subShapeId));
			CHECK(!heightField.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(InsideCoord, 0, -0.5f), out surfacePos, out subShapeId));
			CHECK(!heightField.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(maxCoord, 0, InsideCoord), out surfacePos, out subShapeId));
			CHECK(!heightField.mShape.ProjectOntoSurface(settings.mOffset + settings.mScale * new Vec3(InsideCoord, 0, maxCoord), out surfacePos, out subShapeId));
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
		const float Distance = 0.05f; // Small enough that the closest point is inside the triangle below the vertex
		const int CollidingShapeIndex = 3;

		foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField heightField = new(sampleCount);

			// Create a vertex slightly above the centroid of every triangle
			List<TestHeightFieldCollideSoftBodyVertices_Expected> expected = new();
			List<SoftBodyVertex> vertices = new();
			heightField.ForEachTriangle((uint _, uint _, uint _, bool hasCollision, Vec3Arg centroid, Vec3Arg normal) => {
				expected.Add(new TestHeightFieldCollideSoftBodyVertices_Expected { mHasCollision = hasCollision, mCentroid = centroid, mNormal = normal });

				SoftBodyVertex v = new();
				v.mPreviousPosition = v.mPosition = centroid + Distance * normal;
				v.mVelocity = Vec3.sZero();
				v.mInvMass = 1.0f;
				v.ResetCollision();
				vertices.Add(v);
			});

			heightField.mShape.CollideSoftBodyVertices(Mat44.sIdentity(), Vec3.sOne(), new CollideSoftBodyVertexIterator(ref CollectionsMarshal.AsSpan(vertices)[0]), (uint)vertices.Count, CollidingShapeIndex);

			for (size_t i = 0; i < (size_t)vertices.Count; ++i)
			{
				SoftBodyVertex v = vertices[(int)i];
				TestHeightFieldCollideSoftBodyVertices_Expected e = expected[(int)i];

				// The vertex is always above the surface, so we should find a collision with a negative penetration
				CHECK(v.mCollidingShapeIndex == CollidingShapeIndex);
				CHECK(v.mLargestPenetration < 0.0f);
				CHECK(v.mCollisionPlane.SignedDistance(v.mPosition) > 0.0f);

				if (e.mHasCollision)
				{
					// The vertex should collide with the plane of the triangle below it
					CHECK_APPROX_EQUAL(v.mCollisionPlane.GetNormal(), e.mNormal, 1.0e-4f);
					CHECK_APPROX_EQUAL(v.mCollisionPlane.SignedDistance(e.mCentroid), 0.0f, 1.0e-4f);
					CHECK_APPROX_EQUAL(v.mLargestPenetration, -Distance, 1.0e-4f);
				}
			}
		}
	}

	[Fact]
	public void TestHeightFieldGetSupportingFace()
	{
		foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField heightField = new(sampleCount);

			heightField.ForEachTriangle((uint x, uint y, uint triangle, bool hasCollision, Vec3Arg centroid, Vec3Arg normal) => {
				if (!hasCollision)
					return;

				// Get the sub shape ID of this triangle
				Vec3 surfacePos;
				SubShapeID subShapeId;
				CHECK(heightField.mShape.ProjectOntoSurface(centroid + new Vec3(0, 10, 0), out surfacePos, out subShapeId));
				heightField.CheckSubShapeID(subShapeId, x, y, triangle);

				Vec3 v0, v1, v2;
				heightField.GetTriangle(x, y, triangle, out v0, out v1, out v2);

				// Get the supporting face in local space
				StaticArray<Vec3, Storage_32<Vec3>> face = new();
				heightField.mShape.GetSupportingFace(subShapeId, Vec3.sAxisY(), Vec3.sOne(), Mat44.sIdentity(), ref face);
				CHECK(face.Count == 3);
				if (face.Count == 3)
				{
					CHECK_APPROX_EQUAL(face[0], v0, 1.0e-5f);
					CHECK_APPROX_EQUAL(face[1], v1, 1.0e-5f);
					CHECK_APPROX_EQUAL(face[2], v2, 1.0e-5f);
				}

				// Get the supporting face with a transform and an inside out scale, the winding order should be reversed
				Vec3 scale = new(-1.0f, 2.0f, 3.0f);
				Mat44 transform = Mat44.sRotationTranslation(Quat.sRotation(Vec3.sAxisY(), 0.3f), new Vec3(1, 2, 3));
				Mat44 scaledTransform = transform.PreScaled(scale);
				heightField.mShape.GetSupportingFace(subShapeId, Vec3.sAxisY(), scale, transform, ref face);
				CHECK(face.Count == 3);
				if (face.Count == 3)
				{
					CHECK_APPROX_EQUAL(face[0], scaledTransform * v0, 1.0e-4f);
					CHECK_APPROX_EQUAL(face[1], scaledTransform * v2, 1.0e-4f);
					CHECK_APPROX_EQUAL(face[2], scaledTransform * v1, 1.0e-4f);
				}
			});
		}
	}

	[Fact]
	public void TestHeightFieldClone()
	{
		foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField heightField = new(sampleCount);
			HeightFieldShape original = heightField.mShape;

			HeightFieldShape clone = original.Clone();
			CHECK(clone != original);
			CHECK(clone.GetSampleCount() == original.GetSampleCount());
			CHECK(clone.GetBlockSize() == original.GetBlockSize());

			// Check that all positions and holes match (also the padding for the non-power of 2 sample count)
			for (uint y = 0; y < original.GetSampleCount(); ++y)
				for (uint x = 0; x < original.GetSampleCount(); ++x)
				{
					bool noCollision = original.IsNoCollision(x, y);
					CHECK(clone.IsNoCollision(x, y) == noCollision);
					if (!noCollision)
						CHECK(clone.GetPosition(x, y) == original.GetPosition(x, y));
				}
		}
	}

	[Fact]
	public void TestHeightFieldGetTriangles()
	{
		const float HalfExtent = 0.01f; // Small enough that the box only overlaps with the quad that contains the centroid

		foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
		{
			SinCosHeightField heightField = new(sampleCount);

			heightField.ForEachTriangle((uint x, uint y, uint triangle, bool hasCollision, Vec3Arg centroid, Vec3Arg normal) => {
				// Get the triangles of the quad that contains the centroid.
				// Note that the height field culls at the level of a quad, so we can get both triangles of the quad.
				Vec3[,] quadVertices = new Vec3[2, 3];
				Span<bool> quadHasCollision = stackalloc bool[2];
				for (uint t = 0; t < 2; ++t)
					quadHasCollision[(int)t] = heightField.GetTriangle(x, y, t, out quadVertices[t, 0], out quadVertices[t, 1], out quadVertices[t, 2]);

				// Collect triangles in a small box around the centroid
				Shape.GetTrianglesContext context = new();
				heightField.mShape.GetTrianglesStart(ref context, AABox.sFromTwoPoints(centroid - Vec3.sReplicate(HalfExtent), centroid + Vec3.sReplicate(HalfExtent)), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());
				Span<Float3> vertices = stackalloc Float3[3 * Shape.cGetTrianglesMinTrianglesRequested];
				int numTriangles = heightField.mShape.GetTrianglesNext(ref context, Shape.cGetTrianglesMinTrianglesRequested, vertices);
				CHECK(heightField.mShape.GetTrianglesNext(ref context, Shape.cGetTrianglesMinTrianglesRequested, vertices.Slice(3 * numTriangles)) == 0);

				// Check that all returned triangles are in this quad
				Span<bool> found = [false, false];
				for (int i = 0; i < numTriangles; ++i)
				{
					Vec3 v0 = new(vertices[3 * i]), v1 = new(vertices[3 * i + 1]), v2 = new(vertices[3 * i + 2]);
					int match = -1;
					for (uint t = 0; t < 2; ++t)
						if (quadHasCollision[(int)t] && v0.IsClose(quadVertices[t, 0], 1.0e-8f) && v1.IsClose(quadVertices[t, 1], 1.0e-8f) && v2.IsClose(quadVertices[t, 2], 1.0e-8f))
							match = (int)t;
					CHECK(match != -1);
					if (match != -1)
					{
						CHECK(!found[match]); // Each triangle should be returned only once
						found[match] = true;
					}
				}

				// When the triangle has collision, it should be returned together with the other triangle in the quad (if it has collision)
				if (hasCollision)
				{
					CHECK(found[(int)triangle]);
					CHECK(numTriangles == (quadHasCollision[0] ? 1 : 0) + (quadHasCollision[1] ? 1 : 0));
				}
				else
					CHECK(!found[(int)triangle]);
			});
		}
	}

	[Fact]
	public void TestHeightFieldGetTrianglesInBatches()
	{
		// Block size 2 has up to 8 triangles per block so the batch ends in the middle of a block,
		// block size 8 has up to 128 triangles per block so a single block needs to be returned over multiple batches
		foreach (uint blockSize in new uint[] { 2u, 8u })
		{
			foreach (uint sampleCount in new uint[] { 32u, 33u }) // Test power of 2 and non-power of 2 sample counts
			{
				SinCosHeightField heightField = new(sampleCount, blockSize);
				uint numQuads = sampleCount - 1;

				// Different batch sizes so that the output buffer fills up at different positions within a block
				foreach (int batchSize in new int[] { Shape.cGetTrianglesMinTrianglesRequested, 33, 47, 100 })
				{
					// CAPTURE(block_size);
					// CAPTURE(sample_count);
					// CAPTURE(batch_size);

					// Get all triangles in batches and count how often each triangle is returned
					List<uint> count = new();
					count.Resize((int)(2 * Square(numQuads)), 0u);
					Shape.GetTrianglesContext context = new();
					heightField.mShape.GetTrianglesStart(ref context, heightField.mShape.GetLocalBounds(), Vec3.sZero(), Quat.sIdentity(), Vec3.sOne());
					List<Float3> vertices = new();
					vertices.Resize((int)(3 * (size_t)batchSize));
					uint totalTriangles = 0;
					for (int numTriangles = heightField.mShape.GetTrianglesNext(ref context, batchSize, CollectionsMarshal.AsSpan(vertices)); numTriangles > 0; numTriangles = heightField.mShape.GetTrianglesNext(ref context, batchSize, CollectionsMarshal.AsSpan(vertices)))
					{
						// Guard against GetTrianglesNext never finishing
						totalTriangles += (uint)numTriangles;
						if (totalTriangles > (uint)count.Count)
						{
							FAIL("GetTrianglesNext returned more triangles than the height field has");
							break;
						}

						for (int i = 0; i < numTriangles; ++i)
						{
							// Find the triangle from its centroid, triangle 0 has its centroid at (x + 1/3, y + 2/3) and triangle 1 at (x + 2/3, y + 1/3)
							Vec3 centroid = (new Vec3(vertices[3 * i]) + new Vec3(vertices[3 * i + 1]) + new Vec3(vertices[3 * i + 2])) / 3.0f;
							Vec3 sample = (centroid - heightField.mSettings.mOffset) / heightField.mSettings.mScale;
							uint x = (uint)sample.GetX(), y = (uint)sample.GetZ();
							uint t = sample.GetX() - (float)x > 0.5f? 1u : 0u;
							CHECK(x < numQuads);
							CHECK(y < numQuads);
							if (x < numQuads && y < numQuads)
								++count[(int)(2 * (y * numQuads + x) + t)];
						}
					}

					// Each triangle that has collision should be returned exactly once
					heightField.ForEachTriangle((uint inX, uint inY, uint triangle, bool hasCollision, Vec3Arg inCentroid, Vec3Arg normal) => {
						// CAPTURE(inX);
						// CAPTURE(inY);
						// CAPTURE(inTriangle);
						CHECK(count[(int)(2 * (inY * numQuads + inX) + triangle)] == (hasCollision ? 1u : 0u));
					});
				}
			}
		}
	}
}

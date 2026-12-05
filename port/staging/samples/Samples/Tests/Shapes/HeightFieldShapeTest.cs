// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

public class HeightFieldShapeTest : Test
{
	private static int sTerrainType = 0;

	private static readonly string[] sTerrainTypes = [
		"Procedural Terrain 2^N",
		"Procedural Terrain 2^N + 1",
		"Heightfield 1",
		"Flat 2^N",
		"Flat 2^N + 1",
		"No Collision 2^N",
		"No Collision 2^N + 1"
	];

	// Initialize the test
	public override void Initialize()
	{
		if (sTerrainType == 0 || sTerrainType == 1)
		{
			const int n = sTerrainType == 0 ? 128 : 129;
			const float cell_size = 1.0f;
			const float max_height = 5.0f;

			// Create height samples
			mTerrainSize = n;
			mTerrain.Resize(n * n);
			for (int y = 0; y < n; ++y)
				for (int x = 0; x < n; ++x)
					mTerrain[y * n + x] = max_height * PerlinNoise3((float)x * 8.0f / n, 0, (float)y * 8.0f / n, 256, 256, 256);

			// Make some holes
			mTerrain[2 * n + 2] = HeightFieldShapeConstants.cNoCollisionValue;
			for (int y = 4; y < 33; ++y)
				for (int x = 4; x < 33; ++x)
					mTerrain[y * n + x] = HeightFieldShapeConstants.cNoCollisionValue;

			// Make material indices
			uint8 max_material_index = 0;
			mMaterialIndices.Resize(Square(n - 1));
			for (int y = 0; y < n - 1; ++y)
				for (int x = 0; x < n - 1; ++x)
				{
					uint8 material_index = (uint8)MathF.Round((new Vec3(x * cell_size, 0, y * cell_size) - new Vec3(n * cell_size / 2, 0, n * cell_size / 2)).Length() / 10.0f, MidpointRounding.AwayFromZero);
					max_material_index = (max_material_index < material_index ? material_index : max_material_index);
					mMaterialIndices[y * (n - 1) + x] = material_index;
				}

			// Mark the corners to validate that materials and heights match
			mTerrain[0] = 0.0f;
			mTerrain[n - 1] = 10.0f;
			mTerrain[(n - 1) * n] = 20.0f;
			mTerrain[n * n - 1] = 30.0f;
			mMaterialIndices[0] = 0;
			mMaterialIndices[n - 2] = 1;
			mMaterialIndices[(n - 2) * (n - 1)] = 2;
			mMaterialIndices[Square(n - 1) - 1] = 3;

			// Create materials
			for (uint8 i = 0; i <= max_material_index; ++i)
				mMaterials.Add(new PhysicsMaterialSimple("Material " + ConvertToString((uint)i), Color.sGetDistinctColor(i)));

			// Determine scale and offset (deliberately apply extra offset and scale in Y direction)
			mTerrainOffset = new Vec3(-0.5f * cell_size * n, -2.0f, -0.5f * cell_size * n);
			mTerrainScale = new Vec3(cell_size, 1.5f, cell_size);
		}
		else if (sTerrainType == 2)
		{
			const int n = 1024;
			const float cell_size = 0.5f;

			// Get height samples
			List<uint8> data = ReadData("heightfield1.bin");
			if (data.Count != 4 * n * n)
				FatalError("Invalid file size");
			mTerrainSize = n;
			mTerrain.Resize(n * n);
			CollectionsMarshal.AsSpan(data).CopyTo(MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(mTerrain)));

			// Determine scale and offset
			mTerrainOffset = new Vec3(-0.5f * cell_size * n, 0.0f, -0.5f * cell_size * n);
			mTerrainScale = new Vec3(cell_size, 1.0f, cell_size);
		}
		else if (sTerrainType == 3 || sTerrainType == 4)
		{
			const int n = sTerrainType == 3 ? 128 : 129;
			const float cell_size = 1.0f;
			const float height = JPH_PI;

			// Determine scale and offset
			mTerrainOffset = new Vec3(-0.5f * cell_size * n, 0.0f, -0.5f * cell_size * n);
			mTerrainScale = new Vec3(cell_size, 1.0f, cell_size);

			// Mark the entire terrain as single height
			mTerrainSize = n;
			mTerrain.Resize(n * n);
			foreach (ref float v in CollectionsMarshal.AsSpan(mTerrain))
				v = height;
		}
		else if (sTerrainType == 5 || sTerrainType == 6)
		{
			const int n = sTerrainType == 4 ? 128 : 129;
			const float cell_size = 1.0f;

			// Determine scale and offset
			mTerrainOffset = new Vec3(-0.5f * cell_size * n, 0.0f, -0.5f * cell_size * n);
			mTerrainScale = new Vec3(cell_size, 1.0f, cell_size);

			// Mark the entire terrain as no collision
			mTerrainSize = n;
			mTerrain.Resize(n * n);
			foreach (ref float v in CollectionsMarshal.AsSpan(mTerrain))
				v = HeightFieldShapeConstants.cNoCollisionValue;
		}

		// Create height field
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings(CollectionsMarshal.AsSpan(mTerrain), mTerrainOffset, mTerrainScale, mTerrainSize, CollectionsMarshal.AsSpan(mMaterialIndices), mMaterials);
		settings.mBlockSize = sBlockSize;
		settings.mBitsPerSample = sBitsPerSample;
		mHeightField = (HeightFieldShape)settings.Create().Get();
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(mHeightField, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Validate it
		float max_diff = -1.0f;
		uint max_diff_x = 0, max_diff_y = 0;
		// PORT-TODO(other): max_height is also a const local of the first branch; C# rejects a name reused in an enclosing scope, C++ does not
		float min_height = FLT_MAX, max_height = -FLT_MAX, avg_diff = 0.0f;
		for (uint y = 0; y < mTerrainSize; ++y)
			for (uint x = 0; x < mTerrainSize; ++x)
			{
				float h1 = mTerrain[(int)(y * mTerrainSize + x)];
				if (h1 != HeightFieldShapeConstants.cNoCollisionValue)
				{
					h1 = mTerrainOffset.GetY() + mTerrainScale.GetY() * h1;
					if (mHeightField.IsNoCollision(x, y))
						FatalError("No collision where there should be");
					float h2 = mHeightField.GetPosition(x, y).GetY();
					float diff = MathF.Abs(h2 - h1);
					if (diff > max_diff)
					{
						max_diff = diff;
						max_diff_x = x;
						max_diff_y = y;
					}
					min_height = (h1 < min_height ? h1 : min_height);
					max_height = (max_height < h1 ? h1 : max_height);
					avg_diff += diff;
				}
				else
				{
					if (!mHeightField.IsNoCollision(x, y))
						FatalError("Collision where there shouldn't be");
				}
			}

		// Calculate relative error
		float rel_error = min_height < max_height ? 100.0f * max_diff / (max_height - min_height) : 0.0f;

		// Max error we expect given sBitsPerSample (normally the error should be much lower because we quantize relative to the block rather than the full height)
		float max_error = 0.5f * 100.0f / ((1 << sBitsPerSample) - 1);

		// Calculate average
		avg_diff /= mTerrainSize * mTerrainSize;

		// Calculate amount of memory used
		Shape.Stats stats = mHeightField.GetStats();

		// Trace stats
		Trace(string.Create(CultureInfo.InvariantCulture, $"Block size: {sBlockSize}, bits per sample: {sBitsPerSample}, min height: {FormatG((double)min_height, 6)}, max height: {FormatG((double)max_height, 6)}, avg diff: {FormatG((double)avg_diff, 6)}, max diff: {FormatG((double)max_diff, 6)} at ({max_diff_x}, {max_diff_y}), relative error: {FormatG((double)rel_error, 6)}%, size: {stats.mSizeBytes} bytes"));
		if (rel_error > max_error)
			FatalError("Error too big!");

		// Determine terrain height
		RayCastResult result;
		RVec3 start = new RVec3(0, 1000, 0);
		Vec3 direction = new Vec3(0, -2000, 0);
		// PORT-TODO(other): the source brace-initialises RRayCast from start and direction; the brief does not name its members, so a constructor call is written
		RRayCast ray = new RRayCast(start, direction);
		if (mPhysicsSystem.GetNarrowPhaseQuery().CastRay(ray, result, new SpecifiedBroadPhaseLayerFilter(BroadPhaseLayers.NON_MOVING), new SpecifiedObjectLayerFilter(Layers.NON_MOVING)))
			mHitPos = ray.GetPointOnRay(result.mFraction);

		// Dynamic body
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 1.0f, 2.0f)), mHitPos + new Vec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Test the 'GetHeight' function and draw a marker on the surface
		Vec3 test_pos = new Vec3(inParams.mCameraState.mPos) + 10.0f * inParams.mCameraState.mForward;
		Vec3 surface_pos;
		SubShapeID sub_shape_id;
		if (mHeightField.ProjectOntoSurface(test_pos, surface_pos, sub_shape_id))
		{
			Vec3 surface_normal = mHeightField.GetSurfaceNormal(sub_shape_id, surface_pos);
			DrawMarkerSP(mDebugRenderer, surface_pos, Color.sWhite, 1.0f);
			DrawArrowSP(mDebugRenderer, surface_pos, surface_pos + surface_normal, Color.sRed, 0.1f);
		}

		// Draw the original uncompressed terrain
		if (sShowOriginalTerrain)
			for (uint y = 0; y < mTerrainSize; ++y)
				for (uint x = 0; x < mTerrainSize; ++x)
				{
					// Get original height
					float h = mTerrain[(int)(y * mTerrainSize + x)];
					if (h == HeightFieldShapeConstants.cNoCollisionValue)
						continue;

					// Get original position
					Vec3 original = mTerrainOffset + mTerrainScale * new Vec3((float)x, h, (float)y);

					// Get compressed position
					Vec3 compressed = mHeightField.GetPosition(x, y);

					// Draw marker that is red when error is too big and green when not
					const float cMaxError = 0.1f;
					float error = (original - compressed).Length();
					uint8 c = (uint8)MathF.Round(255.0f * (1.0f < error / cMaxError ? 1.0f : error / cMaxError), MidpointRounding.AwayFromZero);
					DrawMarkerSP(mDebugRenderer, original, new Color(c, (uint8)(255 - c), 0, 255), 0.1f);
				}
	}

	// Override to specify the initial camera state (local to GetCameraPivot)
	public override void GetInitialCamera(ref CameraState ioState)
	{
		// Correct camera pos for hit position
		ioState.mPos += mHitPos;
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }

	// PORT-TODO(other): inUI is a struct pointer that the lambdas below capture, and C# cannot capture a ref parameter; the struct-or-class kind of DebugUI decides between ref and a plain reference
	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Terrain", () => {
			UIElement terrain_name = inUI.CreateMenu();
			for (uint i = 0; i < (uint)sTerrainTypes.Length; ++i)
			{
				// PORT-TODO(other): C++ captures i by value in each iteration; a C# for-loop variable is shared by every closure, so a per-iteration copy is made
				uint iCapture = i;
				inUI.CreateTextButton(terrain_name, sTerrainTypes[i], () => { sTerrainType = (int)iCapture; RestartTest(); });
			}
			inUI.ShowMenu(terrain_name);
		});

		inUI.CreateTextButton(inSubMenu, "Configuration Settings", () => {
			UIElement terrain_settings = inUI.CreateMenu();
			inUI.CreateSlider(terrain_settings, "BlockSize", (float)sBlockSize, 2.0f, 8.0f, 1.0f, (float inValue) => { sBlockSize = (int)inValue; });
			inUI.CreateSlider(terrain_settings, "Bits Per Sample", (float)sBitsPerSample, 1.0f, 16.0f, 1.0f, (float inValue) => { sBitsPerSample = (int)inValue; });
			inUI.CreateTextButton(terrain_settings, "Accept", () => { RestartTest(); });
			inUI.ShowMenu(terrain_settings);
		});

		inUI.CreateCheckBox(inSubMenu, "Show Original Terrain", sShowOriginalTerrain, (UICheckBox.EState inState) => { sShowOriginalTerrain = inState == UICheckBox.STATE_CHECKED; });
	}

	// Original (uncompressed) terrain
	public List<float> mTerrain = new List<float>();
	public PhysicsMaterialList mMaterials = new PhysicsMaterialList();
	public List<uint8> mMaterialIndices = new List<uint8>();
	public uint mTerrainSize;
	public Vec3 mTerrainOffset;
	public Vec3 mTerrainScale;

	// Block size
	public static int sBlockSize = 2;

	// Bits per sample
	public static int sBitsPerSample = 8;

	// Draw the terrain
	public static bool sShowOriginalTerrain = false;

	public HeightFieldShape mHeightField;

	public RVec3 mHitPos = RVec3.sZero();
}

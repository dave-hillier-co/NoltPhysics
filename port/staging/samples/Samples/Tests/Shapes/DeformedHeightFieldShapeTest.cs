// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class DeformedHeightFieldShapeTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how to deform a height field shape after it has been created.";
	}

	// Initialize the test
	public override void Initialize()
	{
		float cCellSize = 1.0f;
		float cMaxHeight = 2.5f;
		float cSphereRadius = 2.0f;

		// Create height samples
		mHeightSamples.Resize(cSampleCount * cSampleCount);
		for (int y = 0; y < cSampleCount; ++y)
			for (int x = 0; x < cSampleCount; ++x)
				mHeightSamples[y * cSampleCount + x] = cMaxHeight * PerlinNoise3((float)x * 8.0f / cSampleCount, 0, (float)y * 8.0f / cSampleCount, 256, 256, 256);

		// Determine scale and offset of the terrain
		Vec3 offset = new Vec3(-0.5f * cCellSize * cSampleCount, 0, -0.5f * cCellSize * cSampleCount);
		Vec3 scale = new Vec3(cCellSize, 1.0f, cCellSize);

		// Create height field
		// PORT-TODO(other): the count argument is the sample row width, not a length; the span rule for a pointer followed by a count does not say what the callee keeps
		HeightFieldShapeSettings settings = new HeightFieldShapeSettings(CollectionsMarshal.AsSpan(mHeightSamples), offset, scale, cSampleCount);
		settings.mBlockSize = cBlockSize;
		settings.mBitsPerSample = 8;
		settings.mMinHeightValue = -15.0f;
		mHeightField = (HeightFieldShape)settings.Create().Get();
		mHeightFieldID = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(mHeightField, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Spheres on top of the terrain
		Shape sphere_shape = new SphereShape(cSphereRadius);
		for (float t = 0.2f; t < 12.4f; t += 0.1f)
		{
			// Get the center of the path
			Vec3 center = offset + GetPathCenter(t);

			// Cast a ray onto the terrain
			RShapeCast shape_cast = new RShapeCast(sphere_shape, Vec3.sOne(), RMat44.sTranslation(new RVec3(0, 10, 0) + center), new Vec3(0, -20, 0));
			ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape> collector = new ClosestHitCollisionCollector<ShapeCastResult, CollisionCollectorTraitsCastShape>();
			mPhysicsSystem.GetNarrowPhaseQuery().CastShape(shape_cast, new(), RVec3.sZero(), collector);
			if (collector.mHit.mBodyID2 == mHeightFieldID)
			{
				// Create sphere on terrain
				BodyCreationSettings bcs = new BodyCreationSettings(sphere_shape, shape_cast.GetPointOnRay(collector.mHit.mFraction), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				mBodyInterface.CreateAndAddBody(bcs, EActivation.DontActivate);
			}
		}
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		float cPitRadius = 6.0f;
		float cPitHeight = 1.0f;
		float cSpeedScale = 2.0f;

		// Calculate center of pit
		Vec3 center = GetPathCenter(cSpeedScale * mTime);
		mTime += inParams.mDeltaTime;

		// Calculate affected area
		int start_x = (((int)MathF.Floor(center.GetX() - cPitRadius) & ~cBlockMask) < 0 ? 0 : ((int)MathF.Floor(center.GetX() - cPitRadius) & ~cBlockMask));
		int start_y = (((int)MathF.Floor(center.GetZ() - cPitRadius) & ~cBlockMask) < 0 ? 0 : ((int)MathF.Floor(center.GetZ() - cPitRadius) & ~cBlockMask));
		int count_x = (cSampleCount < (((int)MathF.Ceiling(center.GetX() + cPitRadius) + cBlockMask) & ~cBlockMask) ? cSampleCount : (((int)MathF.Ceiling(center.GetX() + cPitRadius) + cBlockMask) & ~cBlockMask)) - start_x;
		int count_y = (cSampleCount < (((int)MathF.Ceiling(center.GetZ() + cPitRadius) + cBlockMask) & ~cBlockMask) ? cSampleCount : (((int)MathF.Ceiling(center.GetZ() + cPitRadius) + cBlockMask) & ~cBlockMask)) - start_y;

		if (count_x > 0 && count_y > 0)
		{
			// Remember COM before we change the height field
			Vec3 old_com = mHeightField.GetCenterOfMass();

			// A function to calculate the delta height at a certain distance from the center of the pit
			float cHalfPi = 0.5f * JPH_PI;
			var pit_shape = (float inDistanceX, float inDistanceY) => { return Cos((cHalfPi < (Sqrt(Square(inDistanceX) + Square(inDistanceY)) * cHalfPi / cPitRadius) ? cHalfPi : (Sqrt(Square(inDistanceX) + Square(inDistanceY)) * cHalfPi / cPitRadius))); };

			AABox affected_area = new AABox();
			for (int y = 0; y < count_y; ++y)
				for (int x = 0; x < count_x; ++x)
				{
					// Update the height field
					float delta = pit_shape((float)start_x + x - center.GetX(), (float)start_y + y - center.GetZ()) * cPitHeight;
					mHeightSamples[(start_y + y) * cSampleCount + start_x + x] -= delta;

					// Keep track of affected area to wake up bodies
					affected_area.Encapsulate(mHeightField.GetPosition(start_x + x, start_y + y));
				}
			// PORT-TODO(other): the stride argument is the sample row width; the span rule for a pointer followed by a count does not say what the callee keeps
			mHeightField.SetHeights(start_x, start_y, count_x, count_y, CollectionsMarshal.AsSpan(mHeightSamples).Slice(start_y * cSampleCount + start_x), cSampleCount, mTempAllocator);

			// Notify the shape that it has changed its bounding box
			mBodyInterface.NotifyShapeChanged(mHeightFieldID, old_com, false, EActivation.DontActivate);

			// Activate bodies in the affected area (a change in the height field doesn't wake up bodies)
			affected_area.ExpandBy(Vec3.sReplicate(0.1f));
			DefaultBroadPhaseLayerFilter broadphase_layer_filter = mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING);
			DefaultObjectLayerFilter object_layer_filter = mPhysicsSystem.GetDefaultLayerFilter(Layers.MOVING);
			mBodyInterface.ActivateBodiesInAABox(affected_area, broadphase_layer_filter, object_layer_filter);
		}
	}

	// Test will never be deterministic since we're modifying the height field shape and not saving it
	public override bool IsDeterministic()
	{
		return false;
	}

	// Get the center of the path at time inTime, this follows a path that resembles the Jolt logo
	private Vec3 GetPathCenter(float inTime)
	{
		float cOffset = 5.0f;
		float cRadiusX = 60.0f;
		float cRadiusY = 25.0f;
		float cFallOff = 0.1f;
		float cAngularSpeed = 2.0f;
		float cDisplacementSpeed = 10.0f;

		float fall_off = MathF.Exp(-cFallOff * inTime);
		float angle = cAngularSpeed * inTime;
		return new Vec3(cRadiusX * Cos(angle) * fall_off + 64.0f, 0, cOffset + cDisplacementSpeed * inTime + cRadiusY * Sin(angle) * fall_off);
	}

	// Size of the terrain
	private const int cSampleCount = 128;

	// Size of a block in the terrain
	private const int cBlockSize = 4;

	// Bits to mask out index within a block
	private const int cBlockMask = cBlockSize - 1;

	// The list of original height samples, we keep this to avoid precision loss of repeatedly decompressing and recompressing height samples
	private List<float> mHeightSamples = new List<float>();

	// The height field shape
	private HeightFieldShape mHeightField;

	// ID of the height field body
	private BodyID mHeightFieldID = new BodyID();

	// Current time
	private float mTime = 0.0f;
}

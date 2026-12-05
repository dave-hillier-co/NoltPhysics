// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class DynamicScaledShape : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Demonstrates how you can scale a shape dynamically while a body is being simulated.";
	}

	// See: Test
	public override void Initialize()
	{
		// Floor
		CreateHeightFieldTerrain();

		// Create scaled sphere
		Shape scaled_sphere_shape = new ScaledShape(new SphereShape(2.0f), Vec3.sOne());
		mBodyID = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(scaled_sphere_shape, new RVec3(0, 10, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update time
		mTime += inParams.mDeltaTime;

		using var @lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), mBodyID);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();

			// Fetch the inner shape
			// Note that we know here that the inner shape is the original shape, but if you're scaling a CompoundShape non-uniformly the inner shape
			// may be a new compound shape with the scale baked into the children. In this case you need to keep track of your original shape yourself.
			JPH.Assert(body.GetShape().GetSubType() == EShapeSubType.Scaled);
			ScaledShape scaled_shape = (ScaledShape)body.GetShape();
			Shape non_scaled_shape = scaled_shape.GetInnerShape();

			// Rescale the sphere
			float new_scale = 1.0f + 0.5f * Sin(mTime);
			ShapeSettings.ShapeResult new_shape = non_scaled_shape.ScaleShape(Vec3.sReplicate(new_scale));
			JPH.Assert(new_shape.IsValid()); // We're uniformly scaling a sphere, this should always succeed

			// Note: Using non-locking interface here because we already have the lock
			// Also note that scaling shapes may cause simulation issues as the bodies can get stuck when they get bigger.
			// Recalculating mass every frame can also be an expensive operation.
			mPhysicsSystem.GetBodyInterfaceNoLock().SetShape(body.GetID(), new_shape.Get(), true, EActivation.Activate);
		}
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(mTime);
	}

	private BodyID mBodyID = new BodyID();
	private float mTime = 0.0f;
}

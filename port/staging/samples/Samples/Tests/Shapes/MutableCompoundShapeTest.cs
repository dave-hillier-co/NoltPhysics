// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

internal class MutableCompoundShapeTest : Test
{
	// See: Test
	public override void Initialize()
	{
		// Floor (extra thick because we can randomly add sub shapes that then may stick out underneath the floor and cause objects to be pushed through)
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(100.0f, 10.0f, 100.0f), 0.0f), new RVec3(0.0f, -10.0f, 0.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

		// Compound with sub compound and rotation
		StaticCompoundShapeSettings sub_compound_settings = new StaticCompoundShapeSettings();
		sub_compound_settings.AddShape(new Vec3(0, 1.5f, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new BoxShape(new Vec3(1.5f, 0.25f, 0.2f)));
		sub_compound_settings.AddShape(new Vec3(1.5f, 0, 0), Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI), new CylinderShape(1.5f, 0.2f));
		sub_compound_settings.AddShape(new Vec3(0, 0, 1.5f), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), new TaperedCapsuleShapeSettings(1.5f, 0.25f, 0.2f));
		mSubCompound = sub_compound_settings.Create().Get();

		for (int i = 0; i < 10; ++i)
		{
			// Create a mutable compound per body and fill it up with 2 shapes initially
			MutableCompoundShapeSettings compound_shape = new MutableCompoundShapeSettings();
			compound_shape.AddShape(Vec3.sZero(), Quat.sRotation(Vec3.sAxisX(), -0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI), mSubCompound);
			compound_shape.AddShape(Vec3.sZero(), Quat.sRotation(Vec3.sAxisX(), 0.25f * JPH_PI) * Quat.sRotation(Vec3.sAxisZ(), -0.75f * JPH_PI), mSubCompound);

			// Create a body
			BodyID body_id = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound_shape, new RVec3(0, 10.0f + 5.0f * i, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);
			mBodyIDs.Add(body_id);
		}
	}

	// Simulate an engine data structure with strided positions/rotations
	private struct PrePhysicsUpdate_PositionRotation
	{
		public Vec3 mPosition;
		public Quat mRotation;
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		BodyInterface no_lock = mPhysicsSystem.GetBodyInterfaceNoLock();

		var roll_distribution = new UniformRealDistribution<float>(0, 1);

		foreach (BodyID id in mBodyIDs)
		{
			using var @lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), id);
			if (@lock.Succeeded())
			{
				Body body = @lock.GetBody();

				// Get the shape
				MutableCompoundShape shape = (MutableCompoundShape)body.GetShape();

				// Remember center of mass from before changes
				Vec3 old_com = shape.GetCenterOfMass();

				// Consistently seeded random engine so that bodies move in a predictable way
				var consistent_random = new Mt19937();

				// Simulate an engine data structure with strided positions/rotations
				List<PrePhysicsUpdate_PositionRotation> pos_rot = new List<PrePhysicsUpdate_PositionRotation>();

				// Animate sub shapes
				uint count = shape.GetNumSubShapes();
				for (uint i = 0; i < count; ++i)
				{
					ref readonly CompoundShape.SubShape sub_shape = ref shape.GetSubShape(i);
					pos_rot.Add(new PrePhysicsUpdate_PositionRotation { mPosition = Vec3.sZero(), mRotation = (Quat.sRotation(Vec3.sRandom(consistent_random), DegreesToRadians(10.0f) * inParams.mDeltaTime) * sub_shape.GetRotation()).Normalized() });
				}

				// Set the new rotations/orientations on the sub shapes
				// PORT-TODO(other): ModifyShapes takes pointers into pos_rot strided by sizeof(PositionRotation); the pointer rules have no C# form for a stride
				shape.ModifyShapes(0, count, CollectionsMarshal.AsSpan(pos_rot)[0].mPosition, CollectionsMarshal.AsSpan(pos_rot)[0].mRotation, Unsafe.SizeOf<PrePhysicsUpdate_PositionRotation>(), Unsafe.SizeOf<PrePhysicsUpdate_PositionRotation>());

				// Initialize frame dependent random number generator
				// Note: Explicitly using the Mersenne Twister random generator as on some platforms you get the seed back as the first random number
				var frame_random = new Mt19937((uint)mFrameNumber++);

				// Roll the dice
				float roll = roll_distribution.Invoke(frame_random);
				if (roll < 0.001f && count > 1)
				{
					// Remove a random shape
					var index_distribution = new UniformIntDistribution<uint>(0, count - 1);
					shape.RemoveShape(index_distribution.Invoke(frame_random));
				}
				else if (roll < 0.002f && count < 10)
				{
					// Add a shape in a random rotation
					shape.AddShape(Vec3.sZero(), Quat.sRandom(frame_random), mSubCompound);
				}

				// Ensure that the center of mass is updated
				shape.AdjustCenterOfMass();

				// Since we're already locking the body, we don't need to lock it again
				// We always update the mass properties of the shape because we're reorienting them every frame
				no_lock.NotifyShapeChanged(id, old_com, true, EActivation.Activate);
			}
		}
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mFrameNumber);

		foreach (BodyID id in mBodyIDs)
		{
			using var @lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), id);
			if (@lock.Succeeded())
			{
				Body body = @lock.GetBody();

				// Write the shape as a binary string
				StringBuilder data = new StringBuilder();
				StreamOutWrapper stream_out = new StreamOutWrapper(data);
				body.GetShape().SaveBinaryState(stream_out);
				inStream.Write(data.ToString());
			}
		}
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(mFrameNumber);

		foreach (BodyID id in mBodyIDs)
		{
			using var @lock = new BodyLockWrite(mPhysicsSystem.GetBodyLockInterface(), id);
			if (@lock.Succeeded())
			{
				Body body = @lock.GetBody();

				// Read the shape as a binary string
				string str = "";
				if (inStream.IsValidating())
				{
					StringBuilder data = new StringBuilder();
					StreamOutWrapper stream_out = new StreamOutWrapper(data);
					body.GetShape().SaveBinaryState(stream_out);
					str = data.ToString();
				}
				inStream.Read(str);

				// Deserialize the shape
				// PORT-TODO(other): this data local has the same name as the one in the if block above; C++ scopes them apart, C# does not. Also, a string stream read from str needs a reader, not a StringBuilder (type map)
				StringBuilder data = new StringBuilder(str);
				StreamInWrapper stream_in = new StreamInWrapper(data);
				ShapeSettings.ShapeResult result = Shape.sRestoreFromBinaryState(stream_in);
				MutableCompoundShape shape = (MutableCompoundShape)result.Get();

				// Restore the pointers to the sub compound
				// PORT-TODO(type): Array<T> has no constructor taking a count and a value; Resize fills the count instead
				ShapeList sub_shapes = new ShapeList();
				sub_shapes.Resize(shape.GetNumSubShapes(), mSubCompound);
				shape.RestoreSubShapeState(CollectionsMarshal.AsSpan(sub_shapes));

				// Update the shape (we're under lock protection, so use the no lock interface)
				mPhysicsSystem.GetBodyInterfaceNoLock().SetShape(id, shape, false, EActivation.DontActivate);
			}
		}
	}

	private BodyIDVector mBodyIDs = new BodyIDVector();

	private Shape mSubCompound;

	private int mFrameNumber = 0;
}

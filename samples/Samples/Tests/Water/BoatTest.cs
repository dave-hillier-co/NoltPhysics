// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class BoatTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return "Shows how a boat could be constructed and how waves could be simulated.";
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener() { return mContactListener ??= new ContactListenerAdapter(this); }

	// See: Test
	public override void Initialize()
	{
		// Create boat
		ConvexHullShapeSettings boat_hull = new ConvexHullShapeSettings();
		boat_hull.Points = new List<Vec3>
		{
			new Vec3(-cHalfBoatTopWidth, cHalfBoatHeight, -cHalfBoatLength),
			new Vec3(cHalfBoatTopWidth, cHalfBoatHeight, -cHalfBoatLength),
			new Vec3(-cHalfBoatTopWidth, cHalfBoatHeight, cHalfBoatLength),
			new Vec3(cHalfBoatTopWidth, cHalfBoatHeight, cHalfBoatLength),
			new Vec3(-cHalfBoatBottomWidth, -cHalfBoatHeight, -cHalfBoatLength),
			new Vec3(cHalfBoatBottomWidth, -cHalfBoatHeight, -cHalfBoatLength),
			new Vec3(-cHalfBoatBottomWidth, -cHalfBoatHeight, cHalfBoatLength),
			new Vec3(cHalfBoatBottomWidth, -cHalfBoatHeight, cHalfBoatLength),
			new Vec3(0, cHalfBoatHeight, cHalfBoatLength + cBoatBowLength)
		};
		// boat_hull.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		OffsetCenterOfMassShapeSettings com_offset = new OffsetCenterOfMassShapeSettings(new Vec3(0, -cHalfBoatHeight, 0), boat_hull);
		// com_offset.SetEmbedded(); (Ref<T> convention: SetEmbedded is deleted)
		RVec3 position = new RVec3(0, cMaxWaterHeight + 2, 0);
		BodyCreationSettings boat = new BodyCreationSettings(com_offset, position, Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		boat.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		boat.MassPropertiesOverride.Mass = cBoatMass;
		mBoatBody = mBodyInterface.CreateBody(boat);
		mBodyInterface.AddBody(mBoatBody.ID, Activation.Activate);

		// Create water sensor. We use this to detect which bodies entered the water (in this sample we could have assumed everything is in the water)
		BodyCreationSettings water_sensor = new BodyCreationSettings(new BoxShape(new Vec3(cWaterWidth, cMaxWaterHeight, cWaterWidth)), RVec3.Zero(), Quat.Identity(), MotionType.Static, Layers.SENSOR);
		water_sensor.IsSensor = true;
		mWaterSensor = mBodyInterface.CreateAndAddBody(water_sensor, Activation.Activate);

		// Create some barrels to float in the water
		var random = new Mt19937();
		BodyCreationSettings barrel = new BodyCreationSettings(new CylinderShape(1.0f, 0.7f), RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		barrel.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		barrel.MassPropertiesOverride.Mass = cBarrelMass;
		for (int i = 0; i < 10; ++i)
		{
			barrel.Position = new RVec3(-10.0f + i * 2.0f, cMaxWaterHeight + 2, 10);
			barrel.Rotation = Quat.Random(random);
			mBodyInterface.CreateAndAddBody(barrel, Activation.Activate);
		}

		UpdateCameraPivot();
	}

	public override void ProcessInput(in ProcessInputParams inParams)
	{
		// Determine acceleration and brake
		mForward = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Up))
			mForward = 1.0f;
		else if (inParams.mKeyboard.IsKeyPressed(EKey.Down))
			mForward = -1.0f;

		// Steering
		mRight = 0.0f;
		if (inParams.mKeyboard.IsKeyPressed(EKey.Left))
			mRight = -1.0f;
		else if (inParams.mKeyboard.IsKeyPressed(EKey.Right))
			mRight = 1.0f;
	}

	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update time
		mTime += inParams.mDeltaTime;

		// Draw the water surface
		const float step = 1.0f;
		for (float z = -cWaterWidth; z < cWaterWidth; z += step)
		{
			RVec3 p1 = GetWaterSurfacePosition(new RVec3(-cWaterWidth, 0, z));
			RVec3 p2 = GetWaterSurfacePosition(new RVec3(-cWaterWidth, 0, z + step));
			RVec3 p3 = GetWaterSurfacePosition(new RVec3(cWaterWidth, 0, z));
			RVec3 p4 = GetWaterSurfacePosition(new RVec3(cWaterWidth, 0, z + step));
			mDebugRenderer.DrawTriangle(p1, p2, p3, Color.Blue);
			mDebugRenderer.DrawTriangle(p2, p4, p3, Color.Blue);
		}

		// Apply buoyancy to all bodies in the water
		{
			using var @lock = mBodiesInWaterMutex.EnterScope();
			foreach (BodyID id in mBodiesInWater)
			{
				using var body_lock = new BodyLockWrite(mPhysicsSystem.BodyLockInterface, id);
				Body body = body_lock.GetBody();
				if (body.IsActive())
				{
					// Use center of mass position to determine water surface position (you could test multiple points on the actual shape of the boat to get a more accurate result)
					RVec3 surface_position = GetWaterSurfacePosition(body.GetCenterOfMassPosition());

					// Crude way of approximating the surface normal
					RVec3 p2 = GetWaterSurfacePosition(body.GetCenterOfMassPosition() + new Vec3(0, 0, 1));
					RVec3 p3 = GetWaterSurfacePosition(body.GetCenterOfMassPosition() + new Vec3(1, 0, 0));
					Vec3 surface_normal = (p2 - surface_position).Cross(p3 - surface_position).Normalized();

					// Determine buoyancy and drag
					float buoyancy, linear_drag, angular_drag;
					if (id == mBoatBody.ID)
					{
						buoyancy = cBoatBuoyancy;
						linear_drag = cBoatLinearDrag;
						angular_drag = cBoatAngularDrag;
					}
					else
					{
						buoyancy = cBarrelBuoyancy;
						linear_drag = cBarrelLinearDrag;
						angular_drag = cBarrelAngularDrag;
					}

					// Apply buoyancy to the body
					body.ApplyBuoyancyImpulse(surface_position, surface_normal, buoyancy, linear_drag, angular_drag, Vec3.Zero(), mPhysicsSystem.Gravity, inParams.mDeltaTime);
				}
			}
		}

		// On user input, assure that the boat is active
		if (mRight != 0.0f || mForward != 0.0f)
			mBodyInterface.ActivateBody(mBoatBody.ID);

		// Apply forces to rear of boat where the propeller would be but only when the propeller is under water
		RVec3 propeller_position = mBoatBody.GetWorldTransform() * new Vec3(0, -cHalfBoatHeight, -cHalfBoatLength);
		RVec3 propeller_surface_position = GetWaterSurfacePosition(propeller_position);
		if (propeller_surface_position.GetY() > propeller_position.GetY())
		{
			Vec3 forward = mBoatBody.GetRotation().RotateAxisZ();
			Vec3 right = mBoatBody.GetRotation().RotateAxisX();
			mBoatBody.AddImpulse((forward * mForward * cForwardAcceleration + right * Sign(mForward) * mRight * cSteerAcceleration) * cBoatMass * inParams.mDeltaTime, propeller_position);
		}

		UpdateCameraPivot();
	}

	public override void SaveInputState(StateRecorder inStream)
	{
		inStream.Write(mForward);
		inStream.Write(mRight);
	}

	public override void RestoreInputState(StateRecorder inStream)
	{
		inStream.Read(ref mForward);
		inStream.Read(ref mRight);
	}

	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
		inStream.Write(mBodiesInWater);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);
		inStream.Read(ref mBodiesInWater);
	}

	public override void GetInitialCamera(ref CameraState ioState)
	{
		// Position camera behind boat
		RVec3 cam_tgt = new RVec3(0, 0, 5);
		ioState.mPos = new RVec3(0, 5, -10);
		ioState.mForward = (cam_tgt - ioState.mPos).Normalized();
	}

	public override RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch) { return mCameraPivot; }

	// operator < of BodyID as a comparer (see ILess)
	private readonly struct OnContactAdded_Less : ILess<BodyID>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(BodyID inLHS, BodyID inRHS) => inLHS < inRHS;
	}

	// See: ContactListener
	public void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// When a body enters the water add it to the list of bodies in the water
		using var @lock = mBodiesInWaterMutex.EnterScope();
		if (inBody1.ID == mWaterSensor)
			mBodiesInWater.Add(inBody2.ID);
		else if (inBody2.ID == mWaterSensor)
			mBodiesInWater.Add(inBody1.ID);
		QuickSort(CollectionsMarshal.AsSpan(mBodiesInWater), 0, mBodiesInWater.Count, new OnContactAdded_Less()); // Sort to make deterministic (OnContactAdded is called from multiple threads and the order is not guaranteed)
	}

	// See: ContactListener
	public void OnContactRemoved(in SubShapeIDPair inSubShapePair)
	{
		// When a body leaves the water remove it from the list of bodies in the water
		using var @lock = mBodiesInWaterMutex.EnterScope();
		if (inSubShapePair.Body1ID == mWaterSensor)
			mBodiesInWater.RemoveAt(mBodiesInWater.IndexOf(inSubShapePair.Body2ID));
		else if (inSubShapePair.Body2ID == mWaterSensor)
			mBodiesInWater.RemoveAt(mBodiesInWater.IndexOf(inSubShapePair.Body1ID));
	}

	// Deviation: C# has one base class, so the ContactListener base of the source is a nested adapter that forwards to the members above
	private sealed class ContactListenerAdapter : ContactListener
	{
		private readonly BoatTest mOwner;

		public ContactListenerAdapter(BoatTest inOwner) { mOwner = inOwner; }

		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
		}

		public override void OnContactRemoved(in SubShapeIDPair inSubShapePair)
		{
			mOwner.OnContactRemoved(inSubShapePair);
		}
	}

	private ContactListenerAdapter? mContactListener;

	private void UpdateCameraPivot()
	{
		// Pivot is center of boat and rotates with boat around Y axis only
		Vec3 fwd = mBoatBody.GetRotation().RotateAxisZ();
		fwd.SetY(0.0f);
		float len = fwd.Length();
		if (len != 0.0f)
			fwd /= len;
		else
			fwd = Vec3.AxisZ();
		Vec3 up = Vec3.AxisY();
		Vec3 right = up.Cross(fwd);
		mCameraPivot = new RMat44(new Vec4(right, 0), new Vec4(up, 0), new Vec4(fwd, 0), mBoatBody.GetPosition());
	}

	// Determines the water surface position at a given XZ position
	private RVec3 GetWaterSurfacePosition(RVec3Arg inXZPosition)
	{
		return new RVec3(inXZPosition.GetX(), cMinWaterHeight + Sin(0.1f * (float)inXZPosition.GetZ() + mTime) * (cMaxWaterHeight - cMinWaterHeight), inXZPosition.GetZ());
	}

	// Configuration
	public const float cMaxWaterHeight = 5.0f;
	public const float cMinWaterHeight = 3.0f;
	public const float cWaterWidth = 100.0f;

	public const float cHalfBoatLength = 4.0f;
	public const float cHalfBoatTopWidth = 1.5f;
	public const float cHalfBoatBottomWidth = 1.2f;
	public const float cBoatBowLength = 2.0f;
	public const float cHalfBoatHeight = 0.75f;

	public const float cBoatMass = 1000.0f;
	public const float cBoatBuoyancy = 3.0f;
	public const float cBoatLinearDrag = 0.5f;
	public const float cBoatAngularDrag = 0.7f;

	public const float cBarrelMass = 50.0f;
	public const float cBarrelBuoyancy = 1.5f;
	public const float cBarrelLinearDrag = 0.5f;
	public const float cBarrelAngularDrag = 0.1f;

	public const float cForwardAcceleration = 15.0f;
	public const float cSteerAcceleration = 1.5f;

	// The boat
	private Body mBoatBody;

	// The sensor that detects objects in the water
	private BodyID mWaterSensor = new BodyID();

	// The camera pivot, recorded before the physics update to align with the drawn world
	private RMat44 mCameraPivot = RMat44.Identity();

	// Keeping track of which bodies are in the water
	private Lock mBodiesInWaterMutex = new Lock();
	private BodyIDVector mBodiesInWater = new BodyIDVector();

	// Time
	private float mTime = 0.0f;

	// Player input
	private float mForward = 0.0f;
	private float mRight = 0.0f;
}

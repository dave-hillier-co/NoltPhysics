// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CharacterPlanetTest : Test, PhysicsStepListener
{
	// Description of the test
	public override string GetDescription()
	{
		return "Demonstrates how to do custom gravity to simulate a character walking on a planet.";
	}

	// Initialize the test
	public override void Initialize()
	{
		// Create planet
		mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new SphereShape(cPlanetRadius), RVec3.Zero(), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

		// Create spheres
		BodyCreationSettings sphere = new BodyCreationSettings(new SphereShape(0.5f), RVec3.Zero(), Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		sphere.GravityFactor = 0.0f; // We do our own gravity
		sphere.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		sphere.MassPropertiesOverride.Mass = 10.0f;
		sphere.AngularDamping = 0.5f;
		var random = new Mt19937();
		for (int i = 0; i < 200; ++i)
		{
			var theta = new UniformRealDistribution<float>(0, JPH_PI);
			var phi = new UniformRealDistribution<float>(0, 2 * JPH_PI);
			sphere.Position = (RVec3)(1.1f * cPlanetRadius * Vec3.UnitSpherical(theta.Invoke(random), phi.Invoke(random)));
			mBodyInterface.CreateAndAddBody(sphere, Activation.Activate);
		}

		// Register to receive OnStep callbacks to apply gravity
		mPhysicsSystem.AddStepListener(this);

		// Create 'player' character
		CharacterVirtualSettings settings = new CharacterVirtualSettings();
		settings.Shape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.Identity(), new CapsuleShape(0.5f * cCharacterHeightStanding, cCharacterRadiusStanding)).Create().Get();
		settings.SupportingVolume = new Plane(Vec3.AxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
		mCharacter = new CharacterVirtual(settings, new RVec3(0, cPlanetRadius, 0), Quat.Identity(), 0, mPhysicsSystem);
		mCharacter.SetListener(new ContactListener());
	}

	// Process input
	public override void ProcessInput(in ProcessInputParams inParams)
	{
		// Determine controller input
		Vec3 control_input = Vec3.Zero();
		if (inParams.mKeyboard.IsKeyPressed(EKey.Left))	control_input.SetZ(-1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Right))	control_input.SetZ(1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Up))		control_input.SetX(1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Down))	control_input.SetX(-1);
		if (control_input != Vec3.Zero())
			control_input = control_input.Normalized();

		// Smooth the player input
		mDesiredVelocity = 0.25f * control_input * cCharacterSpeed + 0.75f * mDesiredVelocity;

		// Convert player input to world space
		Vec3 up = mCharacter.GetUp();
		Vec3 right = inParams.mCameraState.mForward.Cross(up).NormalizedOr(Vec3.AxisZ());
		Vec3 forward = up.Cross(right).NormalizedOr(Vec3.AxisX());
		mDesiredVelocityWS = right * mDesiredVelocity.GetZ() + forward * mDesiredVelocity.GetX();

		// Check actions
		mJump = inParams.mKeyboard.IsKeyPressedAndTriggered(EKey.RControl, ref mWasJump);
	}

	// Update the test, called before the physics update
	[SkipLocalsInit]
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Calculate up vector based on position on planet surface
		Vec3 old_up = mCharacter.GetUp();
		Vec3 up = ((Vec3)mCharacter.Position).Normalized();
		mCharacter.SetUp(up);

		// Rotate capsule so it points up relative to the planet surface
		mCharacter.SetRotation((Quat.FromTo(old_up, up) * mCharacter.Rotation).Normalized());

		// Draw character pre update (the sim is also drawn pre update)
#if JPH_DEBUG_RENDERER
		mCharacter.GetShape().Draw(mDebugRenderer, mCharacter.GetCenterOfMassTransform(), Vec3.One(), Color.Green, false, true);
#endif // JPH_DEBUG_RENDERER

		// Determine new character velocity
		Vec3 current_vertical_velocity = mCharacter.GetLinearVelocity().Dot(up) * up;
		Vec3 ground_velocity = mCharacter.GetGroundVelocity();
		Vec3 new_velocity;
		Unsafe.SkipInit(out new_velocity);
		if (mCharacter.GetGroundState() == CharacterVirtual.GroundState.OnGround // If on ground
			&& (current_vertical_velocity - ground_velocity).Dot(up) < 0.1f) // And not moving away from ground
		{
			// Assume velocity of ground when on ground
			new_velocity = ground_velocity;

			// Jump
			if (mJump)
				new_velocity += cJumpSpeed * up;
		}
		else
			new_velocity = current_vertical_velocity;

		// Apply gravity
		Vec3 gravity = -up * mPhysicsSystem.Gravity.Length();
		new_velocity += gravity * inParams.mDeltaTime;

		// Apply player input
		new_velocity += mDesiredVelocityWS;

		// Update character velocity
		mCharacter.SetLinearVelocity(new_velocity);

		// Update the character position
		CharacterVirtual.ExtendedUpdateSettings update_settings = new CharacterVirtual.ExtendedUpdateSettings();
		mCharacter.ExtendedUpdate(inParams.mDeltaTime,
			gravity,
			update_settings,
			mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
			mPhysicsSystem.GetDefaultLayerFilter(Layers.MOVING),
			new BodyFilter(),
			new ShapeFilter(),
			mTempAllocator);
	}

	// Override to specify the initial camera state (local to GetCameraPivot)
	public override void GetInitialCamera(ref CameraState ioState)
	{
		ioState.mPos = new RVec3(0, 0.5f, 0);
		ioState.mForward = new Vec3(1, -0.3f, 0).Normalized();
	}

	// Override to specify a camera pivot point and orientation (world space)
	public override RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch)
	{
		// Pivot is center of character + distance behind based on the heading and pitch of the camera.
		Vec3 fwd = new Vec3(Cos(inCameraPitch) * Cos(inCameraHeading), Sin(inCameraPitch), Cos(inCameraPitch) * Sin(inCameraHeading));
		RVec3 cam_pos = mCharacter.Position - 5.0f * (mCharacter.Rotation * fwd);
		return RMat44.RotationTranslation(mCharacter.Rotation, cam_pos);
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		mCharacter.SaveState(inStream);

		// Save character up, it's not stored by default but we use it in this case update the rotation of the character
		inStream.Write(mCharacter.GetUp());
	}

	public override void RestoreState(StateRecorder inStream)
	{
		mCharacter.RestoreState(inStream);

		Vec3 up = mCharacter.GetUp();
		inStream.Read(ref up);
		mCharacter.SetUp(up);
	}

	// Saving / restoring controller input state for replay
	public override void SaveInputState(StateRecorder inStream)
	{
		inStream.Write(mDesiredVelocity);
		inStream.Write(mDesiredVelocityWS);
		inStream.Write(mJump);
	}

	public override void RestoreInputState(StateRecorder inStream)
	{
		inStream.Read(ref mDesiredVelocity);
		inStream.Read(ref mDesiredVelocityWS);
		inStream.Read(ref mJump);
	}

	// See: PhysicsStepListener
	public void OnStep(in PhysicsStepListenerContext inContext)
	{
		// Use the length of the global gravity vector
		float gravity = inContext.PhysicsSystem.Gravity.Length();

		// We don't need to lock the bodies since they're already locked in the OnStep callback.
		// Note that this means we're responsible for avoiding race conditions with other step listeners while accessing bodies.
		// We know that this is safe because in this demo there's only one step listener.
		BodyLockInterface body_interface = inContext.PhysicsSystem.GetBodyLockInterfaceNoLock();

		// Loop over all active bodies
		BodyIDVector body_ids = new BodyIDVector();
		inContext.PhysicsSystem.GetActiveBodies(BodyType.RigidBody, ref body_ids);
		foreach (BodyID id in body_ids)
		{
			using var @lock = new BodyLockWrite(body_interface, id);
			if (@lock.Succeeded())
			{
				// Apply gravity towards the center of the planet
				Body body = @lock.GetBody();
				RVec3 position = body.GetPosition();
				float mass = 1.0f / body.GetMotionProperties().GetInverseMass();
				body.AddForce(-gravity * mass * ((Vec3)position).Normalized());
			}
		}
	}

	// See: CharacterContactListener
	// Test already is the one base class, so the contact listener is a nested class that CharacterPlanetTest hands to SetListener
	private sealed class ContactListener : CharacterContactListener
	{
		public override void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
		{
			// We don't want the spheres to push the player character
			ioSettings.CanPushCharacter = false;
		}
	}

	// Planet size
	private const float cPlanetRadius = 20.0f;

	// Character size
	private const float cCharacterHeightStanding = 1.35f;
	private const float cCharacterRadiusStanding = 0.3f;
	private const float cCharacterSpeed = 6.0f;
	private const float cJumpSpeed = 4.0f;

	// The 'player' character
	private CharacterVirtual mCharacter;

	// Player input
	private Vec3 mDesiredVelocity = Vec3.Zero();
	private Vec3 mDesiredVelocityWS = Vec3.Zero();
	private bool mJump = false;
	private bool mWasJump = false;
}

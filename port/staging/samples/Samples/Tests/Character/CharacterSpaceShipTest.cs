// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// PORT-TODO(type): CharacterContactListener is a second class base; C# has one base class and the brief lists it as a class, not an interface, so neither base qualifies to become the interface
public class CharacterSpaceShipTest : Test, CharacterContactListener
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Demonstrates how a character may walk around a fast moving/accelerating sci-fi space ship that is equipped with inertial dampeners.\n" +
				"Note that this is 'game physics' and not real physics, inertial dampeners only exist in the movies.\n" +
				"You can walk off the ship and remain attached to the ship. A proper implementation would detect this and detach the character.";
	}

	// Initialize the test
	public override void Initialize()
	{
		// Dimensions of our space ship
		float cSpaceShipHeight = 2.0f;
		float cSpaceShipRingHeight = 0.2f;
		float cSpaceShipRadius = 100.0f;
		RVec3 cShipInitialPosition = new RVec3(-25, 15, 0);

		// Create floor for reference
		CreateFloor();

		// Create 'player' character
		CharacterVirtualSettings settings = new CharacterVirtualSettings();
		settings.mShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightStanding, cCharacterRadiusStanding)).Create().Get();
		settings.mSupportingVolume = new Plane(Vec3.sAxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
		mCharacter = new CharacterVirtual(settings, cShipInitialPosition + new Vec3(0, cSpaceShipHeight, 0), Quat.sIdentity(), 0, mPhysicsSystem);
		mCharacter.SetListener(this);

		// Create the space ship
		StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
		for (float h = cSpaceShipRingHeight; h < cSpaceShipHeight; h += cSpaceShipRingHeight)
			compound.AddShape(Vec3.sZero(), Quat.sIdentity(), new CylinderShape(h, Sqrt(Square(cSpaceShipRadius) - Square(cSpaceShipRadius - cSpaceShipHeight - cSpaceShipRingHeight + h))));
		mSpaceShip = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(compound, cShipInitialPosition, Quat.sIdentity(), EMotionType.Kinematic, Layers.MOVING), EActivation.Activate);
		mSpaceShipPrevTransform = mBodyInterface.GetCenterOfMassTransform(mSpaceShip);
	}

	// Process input
	public override void ProcessInput(in ProcessInputParams inParams)
	{
		// Determine controller input
		Vec3 control_input = Vec3.sZero();
		if (inParams.mKeyboard.IsKeyPressed(EKey.Left))	control_input.SetZ(-1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Right))	control_input.SetZ(1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Up))		control_input.SetX(1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Down))	control_input.SetX(-1);
		if (control_input != Vec3.sZero())
			control_input = control_input.Normalized();

		// Calculate the desired velocity in local space to the ship based on the camera forward
		RMat44 new_space_ship_transform = mBodyInterface.GetCenterOfMassTransform(mSpaceShip);
		Vec3 cam_fwd = new_space_ship_transform.GetRotation().Multiply3x3Transposed(inParams.mCameraState.mForward);
		cam_fwd.SetY(0.0f);
		cam_fwd = cam_fwd.NormalizedOr(Vec3.sAxisX());
		Quat rotation = Quat.sFromTo(Vec3.sAxisX(), cam_fwd);
		control_input = rotation * control_input;

		// Smooth the player input in local space to the ship
		mDesiredVelocity = 0.25f * control_input * cCharacterSpeed + 0.75f * mDesiredVelocity;

		// Check actions
		mJump = inParams.mKeyboard.IsKeyPressedAndTriggered(EKey.RControl, mWasJump);
	}

	// Update the test, called before the physics update
	[SkipLocalsInit]
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update scene time
		mTime += inParams.mDeltaTime;

		// Update the character so it stays relative to the space ship
		RMat44 new_space_ship_transform = mBodyInterface.GetCenterOfMassTransform(mSpaceShip);
		mCharacter.SetPosition(new_space_ship_transform * mSpaceShipPrevTransform.Inversed() * mCharacter.GetPosition());

		// Update the character rotation and its up vector to match the new up vector of the ship
		mCharacter.SetUp(new_space_ship_transform.GetAxisY());
		mCharacter.SetRotation(new_space_ship_transform.GetQuaternion());

		// Draw character pre update (the sim is also drawn pre update)
		// Note that we have first updated the position so that it matches the new position of the ship
#if JPH_DEBUG_RENDERER
		mCharacter.GetShape().Draw(mDebugRenderer, mCharacter.GetCenterOfMassTransform(), Vec3.sOne(), Color.sGreen, false, true);
#endif // JPH_DEBUG_RENDERER

		// Determine new character velocity
		Vec3 current_vertical_velocity = mCharacter.GetLinearVelocity().Dot(mSpaceShipPrevTransform.GetAxisY()) * mCharacter.GetUp();
		Vec3 ground_velocity = mCharacter.GetGroundVelocity();
		Unsafe.SkipInit(out Vec3 new_velocity);
		if (mCharacter.GetGroundState() == CharacterVirtual.EGroundState.OnGround // If on ground
			&& (current_vertical_velocity.GetY() - ground_velocity.GetY()) < 0.1f) // And not moving away from ground
		{
			// Assume velocity of ground when on ground
			new_velocity = ground_velocity;

			// Jump
			if (mJump)
				new_velocity += cJumpSpeed * mCharacter.GetUp();
		}
		else
			new_velocity = current_vertical_velocity;

		// Gravity always acts relative to the ship
		Vec3 gravity = new_space_ship_transform.Multiply3x3(mPhysicsSystem.GetGravity());
		new_velocity += gravity * inParams.mDeltaTime;

		// Transform player input to world space
		new_velocity += new_space_ship_transform.Multiply3x3(mDesiredVelocity);

		// Update character velocity
		mCharacter.SetLinearVelocity(new_velocity);

		// Update the character position
		CharacterVirtual.ExtendedUpdateSettings update_settings = new CharacterVirtual.ExtendedUpdateSettings();
		// PORT-TODO(other): the two empty braced arguments are default BodyFilter and ShapeFilter values; C# has no braced argument and those types are not named in this brief
		mCharacter.ExtendedUpdate(inParams.mDeltaTime,
			gravity,
			update_settings,
			mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
			mPhysicsSystem.GetDefaultLayerFilter(Layers.MOVING),
			{ },
			{ },
			mTempAllocator);

		// Update previous transform
		mSpaceShipPrevTransform = new_space_ship_transform;

		// Calculate new velocity
		UpdateShipVelocity();
	}

	// Override to specify the initial camera state (local to GetCameraPivot)
	public override void GetInitialCamera(ref CameraState ioState)
	{
		// This will become the local space offset, look down the x axis and slightly down
		ioState.mPos = RVec3.sZero();
		ioState.mForward = new Vec3(10.0f, -2.0f, 0).Normalized();
	}

	// Override to specify a camera pivot point and orientation (world space)
	public override RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch)
	{
		// Pivot is center of character + distance behind based on the heading and pitch of the camera
		Vec3 fwd = new Vec3(Cos(inCameraPitch) * Cos(inCameraHeading), Sin(inCameraPitch), Cos(inCameraPitch) * Sin(inCameraHeading));
		return RMat44.sTranslation(mCharacter.GetPosition() + new Vec3(0, cCharacterHeightStanding + cCharacterRadiusStanding, 0) - 5.0f * fwd);
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		mCharacter.SaveState(inStream);

		inStream.Write(mTime);
		inStream.Write(mSpaceShipPrevTransform);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		mCharacter.RestoreState(inStream);

		inStream.Read(mTime);
		inStream.Read(mSpaceShipPrevTransform);

		// Calculate new velocity
		UpdateShipVelocity();
	}

	// Saving / restoring controller input state for replay
	public override void SaveInputState(StateRecorder inStream)
	{
		inStream.Write(mDesiredVelocity);
		inStream.Write(mJump);
	}

	public override void RestoreInputState(StateRecorder inStream)
	{
		inStream.Read(mDesiredVelocity);
		inStream.Read(mJump);
	}

	// Calculate new ship velocity
	private void UpdateShipVelocity()
	{
		// Make it a rocky ride...
		mSpaceShipLinearVelocity = new Vec3(Sin(mTime), 0, Cos(mTime)) * 50.0f;
		mSpaceShipAngularVelocity = new Vec3(Sin(2.0f * mTime), 1, Cos(2.0f * mTime)) * 0.5f;

		mBodyInterface.SetLinearAndAngularVelocity(mSpaceShip, mSpaceShipLinearVelocity, mSpaceShipAngularVelocity);
	}

	/// <summary>
	/// Callback to adjust the velocity of a body as seen by the character. Can be adjusted to e.g. implement a conveyor belt or an inertial dampener system of a sci-fi space ship.
	/// </summary>
	public override void OnAdjustBodyVelocity(CharacterVirtual inCharacter, Body inBody2, ref Vec3 ioLinearVelocity, ref Vec3 ioAngularVelocity)
	{
		// Cancel out velocity of space ship, we move relative to this which means we don't feel any of the acceleration of the ship (= engage inertial dampeners!)
		ioLinearVelocity -= mSpaceShipLinearVelocity;
		ioAngularVelocity -= mSpaceShipAngularVelocity;
	}

	// Character size
	public const float cCharacterHeightStanding = 1.35f;
	public const float cCharacterRadiusStanding = 0.3f;
	public const float cCharacterSpeed = 6.0f;
	public const float cJumpSpeed = 4.0f;

	// The 'player' character
	private CharacterVirtual mCharacter;

	// The space ship
	private BodyID mSpaceShip = new BodyID();

	// Previous frame space ship transform
	private RMat44 mSpaceShipPrevTransform;

	// Space ship velocity
	private Vec3 mSpaceShipLinearVelocity;
	private Vec3 mSpaceShipAngularVelocity;

	// Global time
	private float mTime = 0.0f;

	// Player input
	private Vec3 mDesiredVelocity = Vec3.sZero();
	private bool mJump = false;
	private bool mWasJump = false;
}

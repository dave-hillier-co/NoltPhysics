// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

//#define CHARACTER_TRACE_CONTACTS

internal class CharacterVirtualTest : CharacterBaseTest
{
	// Deviation: C# allows one base class, so the CharacterContactListener base is a nested listener that forwards to the test
	private sealed class ContactListener : CharacterContactListener
	{
		private readonly CharacterVirtualTest _test;

		public ContactListener(CharacterVirtualTest test) { _test = test; }

		public override bool OnContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact) => _test.OnContactValidate(inCharacter, inContact);
		public override void OnAdjustBodyVelocity(CharacterVirtual inCharacter, Body inBody2, ref Vec3 ioLinearVelocity, ref Vec3 ioAngularVelocity) => _test.OnAdjustBodyVelocity(inCharacter, inBody2, ref ioLinearVelocity, ref ioAngularVelocity);
		public override void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) => _test.OnContactAdded(inCharacter, inContact, ref ioSettings);
		public override void OnContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) => _test.OnContactPersisted(inCharacter, inContact, ref ioSettings);
		public override void OnContactRemoved(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2) => _test.OnContactRemoved(inCharacter, inBodyID2, inSubShapeID2);
		public override void OnCharacterContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) => _test.OnCharacterContactAdded(inCharacter, inContact, ref ioSettings);
		public override void OnCharacterContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings) => _test.OnCharacterContactPersisted(inCharacter, inContact, ref ioSettings);
		public override void OnCharacterContactRemoved(CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2) => _test.OnCharacterContactRemoved(inCharacter, inOtherCharacterID, inSubShapeID2);
		public override void OnContactSolve(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2, RVec3Arg inContactPosition, Vec3 inContactNormal, Vec3 inContactVelocity, PhysicsMaterial inContactMaterial, Vec3 inCharacterVelocity, ref Vec3 ioNewCharacterVelocity) => _test.OnContactSolve(inCharacter, inBodyID2, inSubShapeID2, inContactPosition, inContactNormal, inContactVelocity, inContactMaterial, inCharacterVelocity, ref ioNewCharacterVelocity);
	}

	public CharacterVirtualTest() { mListener = new ContactListener(this); }

	private readonly CharacterContactListener mListener;

	// Description of the test
	public override string GetDescription()
	{
		return "Shows the CharacterVirtual class. Move around with the arrow keys, Shift for crouch and Ctrl for jump.";
	}

	// Initialize the test
	public override void Initialize()
	{
		base.Initialize();

		// Create 'player' character
		CharacterVirtualSettings settings = new CharacterVirtualSettings();
		settings.MaxSlopeAngle = sMaxSlopeAngle;
		settings.MaxStrength = sMaxStrength;
		settings.Shape = mStandingShape;
		settings.BackFaceMode = sBackFaceMode;
		settings.CharacterPadding = sCharacterPadding;
		settings.PenetrationRecoverySpeed = sPenetrationRecoverySpeed;
		settings.PredictiveContactDistance = sPredictiveContactDistance;
		settings.SupportingVolume = new Plane(Vec3.AxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
		settings.EnhancedInternalEdgeRemoval = sEnhancedInternalEdgeRemoval;
		settings.InnerBodyShape = sCreateInnerBody ? mInnerStandingShape : null;
		settings.InnerBodyLayer = Layers.MOVING;
		mCharacter = new CharacterVirtual(settings, RVec3.Zero(), Quat.Identity(), 0, mPhysicsSystem);
		mCharacter.SetCharacterVsCharacterCollision(mCharacterVsCharacterCollision);
		mCharacterVsCharacterCollision.Add(mCharacter);

		// Install contact listener for all characters
		foreach (CharacterVirtual character in mCharacterVsCharacterCollision.Characters)
			character.SetListener(mListener);

		// Draw labels on ramp blocks
		for (size_t i = 0; i < (size_t)mRampBlocks.Count; ++i)
			SetBodyLabel(mRampBlocks[(int)i], string.Create(CultureInfo.InvariantCulture, $"PushesPlayer: {((i & 1) != 0 ? "True" : "False")}\nPushable: {((i & 2) != 0 ? "True" : "False")}"));
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		base.PrePhysicsUpdate(inParams);

		// Draw character pre update (the sim is also drawn pre update)
		RMat44 com = mCharacter.GetCenterOfMassTransform();
		RMat44 world_transform = mCharacter.GetWorldTransform();
#if JPH_DEBUG_RENDERER
		mCharacter.GetShape().Draw(mDebugRenderer, com, Vec3.One(), Color.Green, false, true);
#endif // JPH_DEBUG_RENDERER

		DrawPaddedCharacter(mCharacter.GetShape(), mCharacter.CharacterPadding, com);

		// Remember old position
		RVec3 old_position = mCharacter.Position;

		// Settings for our update function
		CharacterVirtual.ExtendedUpdateSettings update_settings = new CharacterVirtual.ExtendedUpdateSettings();
		if (!sEnableStickToFloor)
			update_settings.StickToFloorStepDown = Vec3.Zero();
		else
			update_settings.StickToFloorStepDown = -mCharacter.GetUp() * update_settings.StickToFloorStepDown.Length();
		if (!sEnableWalkStairs)
			update_settings.WalkStairsStepUp = Vec3.Zero();
		else
			update_settings.WalkStairsStepUp = mCharacter.GetUp() * update_settings.WalkStairsStepUp.Length();

		// Update the character position
		mCharacter.ExtendedUpdate(inParams.mDeltaTime,
			-mCharacter.GetUp() * mPhysicsSystem.Gravity.Length(),
			update_settings,
			mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
			mPhysicsSystem.GetDefaultLayerFilter(Layers.MOVING),
			new BodyFilter(),
			new ShapeFilter(),
			mTempAllocator);

#if JPH_ENABLE_ASSERTS
		// Validate that our contact list is in sync with that of the character
		// Note that compound shapes could be non convex so we may detect more contacts than have been reported by the character
		// as the character only reports contacts as it is sliding through the world. If 2 sub shapes hit at the same time then
		// most likely only one will be reported as it stops the character and prevents the 2nd one from being seen.
		uint num_contacts = 0;
		foreach (CharacterContact c in mCharacter.ActiveContacts)
			if (c.HadCollision)
			{
				JPH.Assert(mActiveContacts.IndexOf(c) != -1);
				num_contacts++;
			}
		JPH.Assert(sShapeType == EType.Compound ? num_contacts >= mActiveContacts.Count : num_contacts == mActiveContacts.Count);
#endif

		// Calculate effective velocity
		RVec3 new_position = mCharacter.Position;
		Vec3 velocity = (Vec3)(new_position - old_position) / inParams.mDeltaTime;

		// Draw state of character
		DrawCharacterState(mCharacter, world_transform, velocity);
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mCharacter.SaveState(inStream);

		bool is_standing = mCharacter.GetShape() == mStandingShape;
		inStream.Write(is_standing);

		inStream.Write(mAllowSliding);
		inStream.Write(mDesiredVelocity);
		inStream.Write(mActiveContacts);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mCharacter.RestoreState(inStream);

		bool is_standing = mCharacter.GetShape() == mStandingShape; // Initialize variable for validation mode
		inStream.Read(ref is_standing);
		Shape shape = is_standing ? mStandingShape : mCrouchingShape;
		mCharacter.SetShape(shape, FLT_MAX, new BroadPhaseLayerFilter(), new ObjectLayerFilter(), new BodyFilter(), new ShapeFilter(), mTempAllocator);
		Shape inner_shape = is_standing ? mInnerStandingShape : mInnerCrouchingShape;
		mCharacter.SetInnerBodyShape(inner_shape);

		inStream.Read(ref mAllowSliding);
		inStream.Read(ref mDesiredVelocity);
		inStream.Read(ref mActiveContacts);
	}

	/// <summary>
	/// Checks if a character can collide with specified body. Return true if the contact is valid.
	/// </summary>
	public bool OnContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact)
	{
		// Only accept back facing contacts if the surface normal (which was flipped) points outside of a cone of 30 degrees from the up axis (to prevent being able to stand on upside down faces)
		// This prevents us from sticking on the bottom plane of the 'steep slope and an acute angle with triangles that face downwards'
		// (but you can use a different condition like tagging materials to indicate which ones are double sided)
		return !inContact.IsBackFacingContact
			|| inContact.SurfaceNormal.Dot(inCharacter.GetUp()) < 0.866025f;
	}

	/// <summary>
	/// Callback to adjust the velocity of a body as seen by the character. Can be adjusted to e.g. implement a conveyor belt or an inertial dampener system of a sci-fi space ship.
	/// </summary>
	public void OnAdjustBodyVelocity(CharacterVirtual inCharacter, Body inBody2, ref Vec3 ioLinearVelocity, ref Vec3 ioAngularVelocity)
	{
		// Apply artificial velocity to the character when standing on the conveyor belt
		if (inBody2.ID == mConveyorBeltBody)
			ioLinearVelocity += new Vec3(0, 0, 2);
	}

	// Called whenever the character collides with a body.
	public void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		OnContactCommon(inCharacter, inContact, ref ioSettings);

		if (inCharacter == mCharacter)
		{
			if (mActiveContacts.IndexOf(inContact) != -1)
				FatalError("Got an add contact that should have been a persisted contact");
			mActiveContacts.Add(inContact);
		}
	}

	// Called whenever the character persists colliding with a body.
	public void OnContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		OnContactCommon(inCharacter, inContact, ref ioSettings);

		if (inCharacter == mCharacter)
		{
			if (mActiveContacts.IndexOf(inContact) == -1)
				FatalError("Got a persisted contact that should have been an add contact");
		}
	}

	// Called whenever the character loses contact with a body.
	public void OnContactRemoved(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2)
	{
		if (inCharacter == mCharacter)
		{
			int it = mActiveContacts.IndexOf(new CharacterContactKey(inBodyID2, inSubShapeID2));
			if (it == -1)
				FatalError("Got a remove contact that has not been added");
			mActiveContacts.RemoveAt(it);
		}
	}

	// Called whenever the character collides with a virtual character.
	public void OnCharacterContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		OnCharacterContactCommon(inCharacter, inContact, ref ioSettings);

		if (inCharacter == mCharacter)
		{
			if (mActiveContacts.IndexOf(inContact) != -1)
				FatalError("Got an add contact that should have been a persisted contact");
			mActiveContacts.Add(inContact);
		}
	}

	// Called whenever the character persists colliding with a virtual character.
	public void OnCharacterContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		OnCharacterContactCommon(inCharacter, inContact, ref ioSettings);

		if (inCharacter == mCharacter)
		{
			if (mActiveContacts.IndexOf(inContact) == -1)
				FatalError("Got a persisted contact that should have been an add contact");
		}
	}

	// Called whenever the character loses contact with a virtual character.
	public void OnCharacterContactRemoved(CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2)
	{
		if (inCharacter == mCharacter)
		{
			int it = mActiveContacts.IndexOf(new CharacterContactKey(inOtherCharacterID, inSubShapeID2));
			if (it == -1)
				FatalError("Got a remove contact that has not been added");
			mActiveContacts.RemoveAt(it);
		}
	}

	// Called whenever the character movement is solved and a constraint is hit. Allows the listener to override the resulting character velocity (e.g. by preventing sliding along certain surfaces).
	public void OnContactSolve(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2, RVec3Arg inContactPosition, Vec3Arg inContactNormal, Vec3Arg inContactVelocity, PhysicsMaterial inContactMaterial, Vec3Arg inCharacterVelocity, ref Vec3 ioNewCharacterVelocity)
	{
		// Ignore callbacks for other characters than the player
		if (inCharacter != mCharacter)
			return;

		// Don't allow the player to slide down static not-too-steep surfaces when not actively moving and when not on a moving platform
		if (!mAllowSliding && inContactVelocity.IsNearZero() && !inCharacter.IsSlopeTooSteep(inContactNormal))
			ioNewCharacterVelocity = Vec3.Zero();
	}

	// Common function to be called when contacts are added/persisted
	protected void OnContactCommon(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		// Draw a box around the character when it enters the sensor
		if (inContact.BodyB == mSensorBody)
		{
			AABox box = inCharacter.GetShape().GetWorldSpaceBounds(inCharacter.GetCenterOfMassTransform(), Vec3.One());
			mDebugRenderer.DrawBox(box, Color.Green, DebugRenderer.CastShadow.Off, DebugRenderer.DrawMode.Wireframe);
		}

		// Dynamic boxes on the ramp go through all permutations
		int i = mRampBlocks.IndexOf(inContact.BodyB);
		if (i != -1)
		{
			size_t index = (size_t)i;
			ioSettings.CanPushCharacter = (index & 1) != 0;
			ioSettings.CanReceiveImpulses = (index & 2) != 0;
		}

		// If we encounter an object that can push the player, enable sliding
		if (inCharacter == mCharacter
			&& ioSettings.CanPushCharacter
			&& inContact.MotionTypeB != MotionType.Static)
			mAllowSliding = true;
	}

	protected void OnCharacterContactCommon(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
	{
		// Characters can only be pushed in their own update
		if (sPlayerCanPushOtherCharacters)
			ioSettings.CanPushCharacter = sOtherCharactersCanPushPlayer || inContact.CharacterB == mCharacter;
		else if (sOtherCharactersCanPushPlayer)
			ioSettings.CanPushCharacter = inCharacter == mCharacter;
		else
			ioSettings.CanPushCharacter = false;

		// If the player can be pushed by the other virtual character, we allow sliding
		if (inCharacter == mCharacter && ioSettings.CanPushCharacter)
			mAllowSliding = true;
	}

	// Get position of the character
	protected override RVec3 GetCharacterPosition()
	{
		return mCharacter.Position;
	}

	// Handle user input to the character
	[SkipLocalsInit]
	protected override void HandleInput(Vec3Arg inMovementDirection, bool inJump, bool inSwitchStance, float inDeltaTime)
	{
		bool player_controls_horizontal_velocity = sControlMovementDuringJump || mCharacter.IsSupported;
		if (player_controls_horizontal_velocity)
		{
			// Smooth the player input
			mDesiredVelocity = sEnableCharacterInertia ? 0.25f * inMovementDirection * sCharacterSpeed + 0.75f * mDesiredVelocity : inMovementDirection * sCharacterSpeed;

			// True if the player intended to move
			mAllowSliding = !inMovementDirection.IsNearZero();
		}
		else
		{
			// While in air we allow sliding
			mAllowSliding = true;
		}

		// Update the character rotation and its up vector to match the up vector set by the user settings
		Quat character_up_rotation = Quat.EulerAngles(new Vec3(sUpRotationX, 0, sUpRotationZ));
		mCharacter.SetUp(character_up_rotation.RotateAxisY());
		mCharacter.SetRotation(character_up_rotation);

		// A cheaper way to update the character's ground velocity,
		// the platforms that the character is standing on may have changed velocity
		mCharacter.UpdateGroundVelocity();

		// Determine new basic velocity
		Vec3 current_vertical_velocity = mCharacter.GetLinearVelocity().Dot(mCharacter.GetUp()) * mCharacter.GetUp();
		Vec3 ground_velocity = mCharacter.GetGroundVelocity();
		Vec3 new_velocity;
		Unsafe.SkipInit(out new_velocity);
		bool moving_towards_ground = (current_vertical_velocity.GetY() - ground_velocity.GetY()) < 0.1f;
		if (mCharacter.GetGroundState() == CharacterVirtual.GroundState.OnGround	// If on ground
			&& (sEnableCharacterInertia ?
				moving_towards_ground													// Inertia enabled: And not moving away from ground
				: !mCharacter.IsSlopeTooSteep(mCharacter.GetGroundNormal())))			// Inertia disabled: And not on a slope that is too steep
		{
			// Assume velocity of ground when on ground
			new_velocity = ground_velocity;

			// Jump
			if (inJump && moving_towards_ground)
				new_velocity += sJumpSpeed * mCharacter.GetUp();
		}
		else
			new_velocity = current_vertical_velocity;

		// Gravity
		new_velocity += (character_up_rotation * mPhysicsSystem.Gravity) * inDeltaTime;

		if (player_controls_horizontal_velocity)
		{
			// Player input
			new_velocity += character_up_rotation * mDesiredVelocity;
		}
		else
		{
			// Preserve horizontal velocity
			Vec3 current_horizontal_velocity = mCharacter.GetLinearVelocity() - current_vertical_velocity;
			new_velocity += current_horizontal_velocity;
		}

		// Update character velocity
		mCharacter.SetLinearVelocity(new_velocity);

		// Stance switch
		if (inSwitchStance)
		{
			bool is_standing = mCharacter.GetShape() == mStandingShape;
			Shape shape = is_standing ? mCrouchingShape : mStandingShape;
			if (mCharacter.SetShape(shape, 1.5f * mPhysicsSystem.GetPhysicsSettings().PenetrationSlop, mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING), mPhysicsSystem.GetDefaultLayerFilter(Layers.MOVING), new BodyFilter(), new ShapeFilter(), mTempAllocator))
			{
				Shape inner_shape = is_standing ? mInnerCrouchingShape : mInnerStandingShape;
				mCharacter.SetInnerBodyShape(inner_shape);
			}
		}
	}

	// Add character movement settings
	protected override void AddCharacterMovementSettings(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateCheckBox(inSubMenu, "Enable Character Inertia", sEnableCharacterInertia, (UICheckBox.EState inState) => { sEnableCharacterInertia = inState == UICheckBox.EState.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Player Can Push Other Virtual Characters", sPlayerCanPushOtherCharacters, (UICheckBox.EState inState) => { sPlayerCanPushOtherCharacters = inState == UICheckBox.EState.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Other Virtual Characters Can Push Player", sOtherCharactersCanPushPlayer, (UICheckBox.EState inState) => { sOtherCharactersCanPushPlayer = inState == UICheckBox.EState.STATE_CHECKED; });
	}

	// Add test configuration settings
	protected override void AddConfigurationSettings(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateComboBox(inSubMenu, "Back Face Mode", ["Ignore", "Collide"], (int)sBackFaceMode, (int inItem) => { sBackFaceMode = (BackFaceMode)inItem; });
		inUI.CreateSlider(inSubMenu, "Up Rotation X (degrees)", RadiansToDegrees(sUpRotationX), -90.0f, 90.0f, 1.0f, (float inValue) => { sUpRotationX = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Up Rotation Z (degrees)", RadiansToDegrees(sUpRotationZ), -90.0f, 90.0f, 1.0f, (float inValue) => { sUpRotationZ = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Max Slope Angle (degrees)", RadiansToDegrees(sMaxSlopeAngle), 0.0f, 90.0f, 1.0f, (float inValue) => { sMaxSlopeAngle = DegreesToRadians(inValue); });
		inUI.CreateSlider(inSubMenu, "Max Strength (N)", sMaxStrength, 0.0f, 500.0f, 1.0f, (float inValue) => { sMaxStrength = inValue; });
		inUI.CreateSlider(inSubMenu, "Character Padding", sCharacterPadding, 0.01f, 0.5f, 0.01f, (float inValue) => { sCharacterPadding = inValue; });
		inUI.CreateSlider(inSubMenu, "Penetration Recovery Speed", sPenetrationRecoverySpeed, 0.0f, 1.0f, 0.05f, (float inValue) => { sPenetrationRecoverySpeed = inValue; });
		inUI.CreateSlider(inSubMenu, "Predictive Contact Distance", sPredictiveContactDistance, 0.01f, 1.0f, 0.01f, (float inValue) => { sPredictiveContactDistance = inValue; });
		inUI.CreateCheckBox(inSubMenu, "Enable Walk Stairs", sEnableWalkStairs, (UICheckBox.EState inState) => { sEnableWalkStairs = inState == UICheckBox.EState.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Enable Stick To Floor", sEnableStickToFloor, (UICheckBox.EState inState) => { sEnableStickToFloor = inState == UICheckBox.EState.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Enhanced Internal Edge Removal", sEnhancedInternalEdgeRemoval, (UICheckBox.EState inState) => { sEnhancedInternalEdgeRemoval = inState == UICheckBox.EState.STATE_CHECKED; });
		inUI.CreateCheckBox(inSubMenu, "Create Inner Body", sCreateInnerBody, (UICheckBox.EState inState) => { sCreateInnerBody = inState == UICheckBox.EState.STATE_CHECKED; });
	}

	// Character movement settings
	private static bool sEnableCharacterInertia = true;

	// Test configuration settings
	private static BackFaceMode sBackFaceMode = BackFaceMode.CollideWithBackFaces;
	private static float sUpRotationX = 0;
	private static float sUpRotationZ = 0;
	private static float sMaxSlopeAngle = DegreesToRadians(45.0f);
	private static float sMaxStrength = 100.0f;
	private static float sCharacterPadding = 0.02f;
	private static float sPenetrationRecoverySpeed = 1.0f;
	private static float sPredictiveContactDistance = 0.1f;
	private static bool sEnableWalkStairs = true;
	private static bool sEnableStickToFloor = true;
	private static bool sEnhancedInternalEdgeRemoval = false;
	private static bool sCreateInnerBody = false;
	private static bool sPlayerCanPushOtherCharacters = true;
	private static bool sOtherCharactersCanPushPlayer = true;

	// The 'player' character
	private CharacterVirtual mCharacter;

	// Smoothed value of the player input
	private Vec3 mDesiredVelocity = Vec3.Zero();

	// True when the player is pressing movement controls
	private bool mAllowSliding = false;

	// Track active contacts for debugging purposes
	// using ContactSet = Array<CharacterContactKey>;
	private List<CharacterContactKey> mActiveContacts = new List<CharacterContactKey>();
}

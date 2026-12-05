// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CharacterTest : CharacterBaseTest, IDisposable
{
	private const float cCollisionTolerance = 0.05f;

	// Description of the test
	public override string GetDescription()
	{
		return "Shows the Character class. Move around with the arrow keys, Shift for crouch and Ctrl for jump.\n" +
			"Note that most games should use CharacterVirtual instead of the Character class.";
	}

	// Destructor
	public override void Dispose()
	{
		mCharacter.RemoveFromPhysicsSystem();
		base.Dispose();
	}

	// Initialize the test
	public override void Initialize()
	{
		base.Initialize();

		// Create 'player' character
		CharacterSettings settings = new CharacterSettings();
		settings.MaxSlopeAngle = DegreesToRadians(45.0f);
		settings.Layer = Layers.MOVING;
		settings.Shape = mStandingShape;
		settings.Friction = 0.5f;
		settings.SupportingVolume = new Plane(Vec3.AxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
		mCharacter = new Character(settings, RVec3.Zero(), Quat.Identity(), 0, mPhysicsSystem);
		mCharacter.AddToPhysicsSystem(Activation.Activate);
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		base.PrePhysicsUpdate(inParams);

		// Draw state of character
		DrawCharacterState(mCharacter, mCharacter.GetWorldTransform(), mCharacter.GetLinearVelocity());
	}

	// Update the test, called after the physics update
	public override void PostPhysicsUpdate(float inDeltaTime)
	{
		// Fetch the new ground properties
		mCharacter.PostSimulation(cCollisionTolerance);
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		base.SaveState(inStream);

		mCharacter.SaveState(inStream);

		bool is_standing = mCharacter.GetShape() == mStandingShape;
		inStream.Write(is_standing);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		base.RestoreState(inStream);

		mCharacter.RestoreState(inStream);

		bool is_standing = mCharacter.GetShape() == mStandingShape; // Initialize variable for validation mode
		inStream.Read(ref is_standing);
		mCharacter.SetShape(is_standing? mStandingShape : mCrouchingShape, FLT_MAX);
	}

	// If this test implements a contact listener, it should be returned here
	public override ContactListener GetContactListener()
	{
		mContactListener ??= new ContactListenerAdapter(this);
		return mContactListener;
	}

	// Forwards ContactListener callbacks to the test, since C# has a single base class
	private sealed class ContactListenerAdapter : ContactListener
	{
		private readonly CharacterTest mOwner;

		public ContactListenerAdapter(CharacterTest inOwner)
		{
			mOwner = inOwner;
		}

		public override void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
		}

		public override void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
		{
			mOwner.OnContactPersisted(inBody1, inBody2, inManifold, ref ioSettings);
		}
	}

	private ContactListener? mContactListener;

	// See: ContactListener
	public void OnContactAdded(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Draw a box around the character when it enters the sensor
		if (inBody1.ID == mSensorBody)
			mDebugRenderer.DrawBox(inBody2.WorldSpaceBounds, Color.Green, DebugRenderer.CastShadow.Off, DebugRenderer.DrawMode.Wireframe);
		else if (inBody2.ID == mSensorBody)
			mDebugRenderer.DrawBox(inBody1.WorldSpaceBounds, Color.Green, DebugRenderer.CastShadow.Off, DebugRenderer.DrawMode.Wireframe);
	}

	// See: ContactListener
	public void OnContactPersisted(Body inBody1, Body inBody2, in ContactManifold inManifold, ref ContactSettings ioSettings)
	{
		// Same behavior as contact added
		OnContactAdded(inBody1, inBody2, inManifold, ref ioSettings);
	}

	// Get position of the character
	protected override RVec3 GetCharacterPosition()
	{
		return mCharacter.GetPosition();
	}

	// Handle user input to the character
	protected override void HandleInput(Vec3Arg inMovementDirection, bool inJump, bool inSwitchStance, float inDeltaTime)
	{
		// Cancel movement in opposite direction of normal when touching something we can't walk up
		Vec3 movement_direction = inMovementDirection;
		Character.GroundState ground_state = mCharacter.GetGroundState();
		if (ground_state == Character.GroundState.OnSteepGround
			|| ground_state == Character.GroundState.NotSupported)
		{
			Vec3 normal = mCharacter.GetGroundNormal();
			normal.SetY(0.0f);
			float dot = normal.Dot(movement_direction);
			if (dot < 0.0f)
				movement_direction -= (dot * normal) / normal.LengthSq();
		}

		// Stance switch
		if (inSwitchStance)
			mCharacter.SetShape(mCharacter.GetShape() == mStandingShape? mCrouchingShape : mStandingShape, 1.5f * mPhysicsSystem.GetPhysicsSettings().PenetrationSlop);

		if (sControlMovementDuringJump || mCharacter.IsSupported)
		{
			// Update velocity
			Vec3 current_velocity = mCharacter.GetLinearVelocity();
			Vec3 desired_velocity = sCharacterSpeed * movement_direction;
			if (!desired_velocity.IsNearZero() || current_velocity.GetY() < 0.0f || !mCharacter.IsSupported)
				desired_velocity.SetY(current_velocity.GetY());
			Vec3 new_velocity = 0.75f * current_velocity + 0.25f * desired_velocity;

			// Jump
			if (inJump && ground_state == Character.GroundState.OnGround)
				new_velocity += new Vec3(0, sJumpSpeed, 0);

			// Update the velocity
			mCharacter.SetLinearVelocity(new_velocity);
		}
	}

	// The 'player' character
	private Character mCharacter;
}

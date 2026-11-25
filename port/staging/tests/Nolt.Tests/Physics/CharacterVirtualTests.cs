// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CharacterVirtualTests
{
	// PORT-TODO(type): Array<T> has no mapping in this brief; push_back and size() are written as List<T> members Add and Count
	// PORT-TODO(type): user-defined _r literals are written as float literals because Real is float

	private class Character : CharacterContactListener
	{
		// Construct
		public Character(PhysicsTestContext ioContext) : mContext(ioContext) { }

		// Create the character
		public void Create()
		{
			// Create capsule
			Shape capsule = new CapsuleShape(0.5f * mHeightStanding, mRadiusStanding);
			mCharacterSettings.mShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * mHeightStanding + mRadiusStanding, 0), Quat.sIdentity(), capsule).Create().Get();

			// Configure supporting volume
			mCharacterSettings.mSupportingVolume = new Plane(Vec3.sAxisY(), -mHeightStanding); // Accept contacts that touch the lower sphere of the capsule

			// Create character
			mCharacter = new CharacterVirtual(mCharacterSettings, mInitialPosition, Quat.sIdentity(), 0, mContext.GetSystem());
			mCharacter.SetListener(this);
			mCharacter.SetCharacterVsCharacterCollision(mCharacterVsCharacter);
		}

		// Step the character and the world
		public void Step()
		{
			// Step the world
			mContext.SimulateSingleStep();

			// Determine new basic velocity
			Vec3 current_vertical_velocity = new Vec3(0, mCharacter.GetLinearVelocity().GetY(), 0);
			Vec3 ground_velocity = mCharacter.GetGroundVelocity();
			Vec3 new_velocity;
			if (mCharacter.GetGroundState() == CharacterVirtual.EGroundState.OnGround // If on ground
				&& (current_vertical_velocity.GetY() - ground_velocity.GetY()) < 0.1f) // And not moving away from ground
			{
				// Assume velocity of ground when on ground
				new_velocity = ground_velocity;

				// Jump
				new_velocity += new Vec3(0, mJumpSpeed, 0);
				mJumpSpeed = 0.0f;
			}
			else
				new_velocity = current_vertical_velocity;

			// Gravity
			PhysicsSystem system = mContext.GetSystem();
			float delta_time = mContext.GetDeltaTime();
			new_velocity += system.GetGravity() * delta_time;

			// Player input
			new_velocity += mHorizontalSpeed;

			// Update character velocity
			mCharacter.SetLinearVelocity(new_velocity);

			RVec3 start_pos = GetPosition();

			// Update the character position
			TempAllocatorMalloc allocator = new TempAllocatorMalloc();
			// PORT-TODO(other): braced empty initialiser arguments are written as target-typed new()
			mCharacter.ExtendedUpdate(delta_time,
				system.GetGravity(),
				mUpdateSettings,
				system.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
				system.GetDefaultLayerFilter(Layers.MOVING),
				new(),
				new(),
				allocator);

			// Calculate effective velocity in this step
			mEffectiveVelocity = new Vec3(GetPosition() - start_pos) / delta_time;
		}

		// Simulate a longer period of time
		public void Simulate(float inTime)
		{
			int num_steps = (int)MathF.Round(inTime / mContext.GetDeltaTime(), MidpointRounding.AwayFromZero);
			for (int step = 0; step < num_steps; ++step)
				Step();
		}

		// Get the number of active contacts
		public size_t GetNumContacts()
		{
			return (size_t)mCharacter.GetActiveContacts().Count;
		}

		// Check if the character is in contact with another body
		public bool HasCollidedWith(in BodyID inBody)
		{
			return mCharacter.HasCollidedWith(inBody);
		}

		// Check if the character is in contact with another character
		public bool HasCollidedWith(CharacterVirtual inCharacter)
		{
			return mCharacter.HasCollidedWith(inCharacter);
		}

		// Get position of character
		public RVec3 GetPosition()
		{
			return mCharacter.GetPosition();
		}

		// Configuration
		public RVec3 mInitialPosition = RVec3.sZero();
		public float mHeightStanding = 1.35f;
		public float mRadiusStanding = 0.3f;
		public CharacterVirtualSettings mCharacterSettings = new CharacterVirtualSettings();
		public CharacterVirtual.ExtendedUpdateSettings mUpdateSettings = new CharacterVirtual.ExtendedUpdateSettings();

		// Character movement settings (update to control the movement of the character)
		public Vec3 mHorizontalSpeed = Vec3.sZero();
		public float mJumpSpeed = 0.0f; // Character will jump when not 0, will auto reset

		// The character
		public CharacterVirtual mCharacter;

		// Character vs character
		public CharacterVsCharacterCollisionSimple mCharacterVsCharacter = new CharacterVsCharacterCollisionSimple();

		// Calculated effective velocity after a step
		public Vec3 mEffectiveVelocity = Vec3.sZero();

		// Log of contact events
		public LoggingCharacterContactListener mContactLog = new LoggingCharacterContactListener();

		// CharacterContactListener callback
		// PORT-TODO(other): C# override accessibility is inherited from the base member, so the C++ private section has no modifier here
		override bool OnContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact)
		{
			return mContactLog.OnContactValidate(inCharacter, inContact);
		}

		override bool OnCharacterContactValidate(CharacterVirtual inCharacter, in CharacterContact inContact)
		{
			return mContactLog.OnCharacterContactValidate(inCharacter, inContact);
		}

		override void OnContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
		{
			mContactLog.OnContactAdded(inCharacter, inContact, ref ioSettings);
		}

		override void OnContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
		{
			mContactLog.OnContactPersisted(inCharacter, inContact, ref ioSettings);
		}

		override void OnContactRemoved(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2)
		{
			mContactLog.OnContactRemoved(inCharacter, inBodyID2, inSubShapeID2);
		}

		override void OnCharacterContactAdded(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
		{
			mContactLog.OnCharacterContactAdded(inCharacter, inContact, ref ioSettings);
		}

		override void OnCharacterContactPersisted(CharacterVirtual inCharacter, in CharacterContact inContact, ref CharacterContactSettings ioSettings)
		{
			mContactLog.OnCharacterContactPersisted(inCharacter, inContact, ref ioSettings);
		}

		override void OnCharacterContactRemoved(CharacterVirtual inCharacter, in CharacterID inOtherCharacterID, in SubShapeID inSubShapeID2)
		{
			mContactLog.OnCharacterContactRemoved(inCharacter, inOtherCharacterID, inSubShapeID2);
		}

		override void OnContactSolve(CharacterVirtual inCharacter, in BodyID inBodyID2, in SubShapeID inSubShapeID2, RVec3Arg inContactPosition, Vec3Arg inContactNormal, Vec3Arg inContactVelocity, PhysicsMaterial inContactMaterial, Vec3Arg inCharacterVelocity, ref Vec3 ioNewCharacterVelocity)
		{
			// Don't allow sliding if the character doesn't want to move
			if (mHorizontalSpeed.IsNearZero() && inContactVelocity.IsNearZero() && !inCharacter.IsSlopeTooSteep(inContactNormal))
				ioNewCharacterVelocity = Vec3.sZero();
		}

		// PORT-TODO(type): a reference member to a struct kind cannot be a C# field; held by value until resolved
		private PhysicsTestContext mContext;
	}

	[Fact]
	public void TestFallingAndJumping()
	{
		// Create floor
		PhysicsTestContext c = new PhysicsTestContext();
		c.CreateFloor();

		// Create character
		Character character = new Character(c);
		character.mInitialPosition = new RVec3(0, 2, 0);
		character.Create();

		// After 1 step we should still be in air
		character.Step();
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.InAir);

		// After some time we should be on the floor
		character.Simulate(1.0f);
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
		CHECK_APPROX_EQUAL(character.GetPosition(), RVec3.sZero());
		CHECK_APPROX_EQUAL(character.mEffectiveVelocity, Vec3.sZero());

		// Jump
		character.mJumpSpeed = 1.0f;
		character.Step();
		Vec3 velocity = new Vec3(0, 1.0f + c.GetDeltaTime() * c.GetSystem().GetGravity().GetY(), 0);
		CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(velocity * c.GetDeltaTime()));
		CHECK_APPROX_EQUAL(character.mEffectiveVelocity, velocity);
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.InAir);

		// After some time we should be on the floor again
		character.Simulate(1.0f);
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
		CHECK_APPROX_EQUAL(character.GetPosition(), RVec3.sZero());
		CHECK_APPROX_EQUAL(character.mEffectiveVelocity, Vec3.sZero());
	}

	[Fact]
	public void TestMovingOnSlope()
	{
		float cFloorHalfHeight = 1.0f;
		float cMovementTime = 1.5f;

		// Iterate various slope angles
		for (float slope_angle = DegreesToRadians(5.0f); slope_angle < DegreesToRadians(85.0f); slope_angle += DegreesToRadians(10.0f))
		{
			// Create sloped floor
			PhysicsTestContext c = new PhysicsTestContext();
			Quat slope_rotation = Quat.sRotation(Vec3.sAxisZ(), slope_angle);
			c.CreateBox(RVec3.sZero(), slope_rotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, new Vec3(100.0f, cFloorHalfHeight, 100.0f));

			// Create character so that it is touching the slope
			Character character = new Character(c);
			float radius_and_padding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;
			character.mInitialPosition = new RVec3(0, (radius_and_padding + cFloorHalfHeight) / Cos(slope_angle) - radius_and_padding, 0);
			character.Create();

			// Determine if the slope is too steep for the character
			bool too_steep = slope_angle > character.mCharacterSettings.mMaxSlopeAngle;
			CharacterBase.EGroundState expected_ground_state = (too_steep ? CharacterBase.EGroundState.OnSteepGround : CharacterBase.EGroundState.OnGround);

			Vec3 gravity = c.GetSystem().GetGravity();
			float time_step = c.GetDeltaTime();
			Vec3 slope_normal = slope_rotation.RotateAxisY();

			// Calculate expected position after 1 time step
			RVec3 position_after_1_step = character.mInitialPosition;
			if (too_steep)
			{
				// Apply 1 frame of gravity and cancel movement in the slope normal direction
				Vec3 velocity = gravity * time_step;
				velocity -= velocity.Dot(slope_normal) * slope_normal;
				position_after_1_step += velocity * time_step;
			}

			// After 1 step we should be on the slope
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == expected_ground_state);
			CHECK_APPROX_EQUAL(character.GetPosition(), position_after_1_step, 1.0e-5f);

			// Cancel any velocity to make the calculation below easier (otherwise we have to take gravity for 1 time step into account)
			character.mCharacter.SetLinearVelocity(Vec3.sZero());

			RVec3 start_pos = character.GetPosition();

			// Start moving in X direction
			character.mHorizontalSpeed = new Vec3(2.0f, 0, 0);
			character.Simulate(cMovementTime);
			CHECK(character.mCharacter.GetGroundState() == expected_ground_state);

			// Calculate resulting translation
			Vec3 translation = new Vec3(character.GetPosition() - start_pos);

			// Calculate expected translation
			Vec3 expected_translation;
			if (too_steep)
			{
				// If too steep, we're just falling. Integrate using an Euler integrator.
				Vec3 velocity = Vec3.sZero();
				expected_translation = Vec3.sZero();
				int num_steps = (int)MathF.Round(cMovementTime / time_step, MidpointRounding.AwayFromZero);
				for (int i = 0; i < num_steps; ++i)
				{
					velocity += gravity * time_step;
					expected_translation += velocity * time_step;
				}
			}
			else
			{
				// Every frame we apply 1 delta time * gravity which gets reset on the next update, add this to the horizontal speed
				expected_translation = (character.mHorizontalSpeed + gravity * time_step) * cMovementTime;
			}

			// Cancel movement in slope direction
			expected_translation -= expected_translation.Dot(slope_normal) * slope_normal;

			// Check that we traveled the right amount
			CHECK_APPROX_EQUAL(translation, expected_translation, 1.0e-4f);
		}
	}

	[Fact]
	public void TestStickToFloor()
	{
		float cFloorHalfHeight = 1.0f;
		float cSlopeAngle = DegreesToRadians(45.0f);
		float cMovementTime = 1.5f;

		for (int mode = 0; mode < 2; ++mode)
		{
			// If this run is with 'stick to floor' enabled
			bool stick_to_floor = mode == 0;

			// Create sloped floor
			PhysicsTestContext c = new PhysicsTestContext();
			Quat slope_rotation = Quat.sRotation(Vec3.sAxisZ(), cSlopeAngle);
			Body floor = c.CreateBox(RVec3.sZero(), slope_rotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, new Vec3(100.0f, cFloorHalfHeight, 100.0f));

			// Create character so that it is touching the slope
			Character character = new Character(c);
			float radius_and_padding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;
			character.mInitialPosition = new RVec3(0, (radius_and_padding + cFloorHalfHeight) / Cos(cSlopeAngle) - radius_and_padding, 0);
			character.mUpdateSettings.mStickToFloorStepDown = stick_to_floor ? new Vec3(0, -0.5f, 0) : Vec3.sZero();
			character.Create();

			// After 1 step we should be on the slope
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			CHECK(character.mContactLog.GetEntryCount() == 2);
			CHECK(character.mContactLog.Contains(LoggingCharacterContactListener.EType.ValidateBody, character.mCharacter, floor.GetID()));
			CHECK(character.mContactLog.Contains(LoggingCharacterContactListener.EType.AddBody, character.mCharacter, floor.GetID()));
			character.mContactLog.Clear();

			// Cancel any velocity to make the calculation below easier (otherwise we have to take gravity for 1 time step into account)
			character.mCharacter.SetLinearVelocity(Vec3.sZero());

			RVec3 start_pos = character.GetPosition();

			float time_step = c.GetDeltaTime();
			int num_steps = (int)MathF.Round(cMovementTime / time_step, MidpointRounding.AwayFromZero);

			for (int i = 0; i < num_steps; ++i)
			{
				// Start moving down the slope at a speed high enough so that gravity will not keep us on the floor
				character.mHorizontalSpeed = new Vec3(-10.0f, 0, 0);
				character.Step();

				if (stick_to_floor)
				{
					// Should stick to floor
					CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

					// Should have received callbacks
					CHECK(character.mContactLog.GetEntryCount() == 2);
					CHECK(character.mContactLog.Contains(LoggingCharacterContactListener.EType.ValidateBody, character.mCharacter, floor.GetID()));
					CHECK(character.mContactLog.Contains(LoggingCharacterContactListener.EType.PersistBody, character.mCharacter, floor.GetID()));
					character.mContactLog.Clear();
				}
				else
				{
					// Should be off ground
					CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.InAir);

					// Remove callbacks
					CHECK(character.mContactLog.GetEntryCount() == 1);
					CHECK(character.mContactLog.Contains(LoggingCharacterContactListener.EType.RemoveBody, character.mCharacter, floor.GetID()));
				}
			}

			// Calculate resulting translation
			Vec3 translation = new Vec3(character.GetPosition() - start_pos);

			// Calculate expected translation
			Vec3 expected_translation;
			if (stick_to_floor)
			{
				// We should stick to the floor, so the vertical translation follows the slope perfectly
				expected_translation = character.mHorizontalSpeed * cMovementTime;
				expected_translation.SetY(expected_translation.GetX() * Tan(cSlopeAngle));
			}
			else
			{
				// If too steep, we're just falling. Integrate using an Euler integrator.
				Vec3 velocity = character.mHorizontalSpeed;
				expected_translation = Vec3.sZero();
				Vec3 gravity = c.GetSystem().GetGravity();
				for (int i = 0; i < num_steps; ++i)
				{
					velocity += gravity * time_step;
					expected_translation += velocity * time_step;
				}
			}

			// Check that we traveled the right amount
			CHECK_APPROX_EQUAL(translation, expected_translation, 1.0e-4f);
		}
	}

	// Tests that a character gets projected onto another character when StickToFloor is called
	[Fact]
	public void TestStickToFloorCharacter()
	{
		PhysicsTestContext ctx = new PhysicsTestContext();

		const float cRadius = 0.3f;
		const float cHalfHeight = 0.6f;
		float cHeight = 2.0f * (cHalfHeight + cRadius);

		CharacterVirtualSettings s = new CharacterVirtualSettings();
		s.mShape = new RotatedTranslatedShape(new Vec3(0, 0.5f * cHeight, 0), Quat.sIdentity(), new CapsuleShape(cHalfHeight, cRadius));
		s.mSupportingVolume = new Plane(Vec3.sAxisY(), -cRadius);
		CharacterContactListener listener = new CharacterContactListener();
		CharacterVsCharacterCollisionSimple cvc = new CharacterVsCharacterCollisionSimple();
		CharacterVirtual a = new CharacterVirtual(s, new RVec3(0, cHeight + 2.0f * s.mCharacterPadding + 0.05f, 0), Quat.sIdentity(), 0, ctx.GetSystem()); // 5 cm above B's head
		s.mID = CharacterID.sNextCharacterID();
		CharacterVirtual b = new CharacterVirtual(s, new RVec3(0, 0, 0), Quat.sIdentity(), 0, ctx.GetSystem()); // Below A
		s.mID = CharacterID.sNextCharacterID();
		CharacterVirtual c = new CharacterVirtual(s, new RVec3(0.61f, cHeight + 2.0f * s.mCharacterPadding + 0.05f, 0), Quat.sIdentity(), 0, ctx.GetSystem()); // 1 cm beside A, should not affect A's position when sticking to floor
		// PORT-TODO(other): braced initialiser list in range-for is written as a new[] array
		foreach (CharacterVirtual ch in new[] { a, b, c })
		{
			cvc.Add(ch);
			ch.SetCharacterVsCharacterCollision(cvc);
			ch.SetListener(listener);
		}

		// PORT-TODO(other): braced empty initialiser arguments are written as target-typed new()
		a.StickToFloor(new Vec3(0, -0.5f, 0), new(), new(), new(), new(), ctx.GetTempAllocator());

		CHECK_APPROX_EQUAL(a.GetPosition(), new RVec3(0, cHeight + 2.0f * s.mCharacterPadding, 0), 1.0e-6f);
	}

	[Fact]
	public void TestWalkStairs()
	{
		const float cStepHeight = 0.3f;
		const int cNumSteps = 10;

		// Create stairs from triangles
		TriangleList triangles = new TriangleList();
		for (int i = 0; i < cNumSteps; ++i)
		{
			// Start of step
			Vec3 @base = new Vec3(0, cStepHeight * i, cStepHeight * i);

			// Left side
			Vec3 b1 = @base + new Vec3(2.0f, 0, 0);
			Vec3 s1 = b1 + new Vec3(0, cStepHeight, 0);
			Vec3 p1 = s1 + new Vec3(0, 0, cStepHeight);

			// Right side
			Vec3 width = new Vec3(-4.0f, 0, 0);
			Vec3 b2 = b1 + width;
			Vec3 s2 = s1 + width;
			Vec3 p2 = p1 + width;

			triangles.Add(new Triangle(s1, b1, s2));
			triangles.Add(new Triangle(b1, b2, s2));
			triangles.Add(new Triangle(s1, p2, p1));
			triangles.Add(new Triangle(s1, s2, p2));
		}

		MeshShapeSettings mesh = new MeshShapeSettings(triangles);
		// mesh.SetEmbedded(); (RefTarget ownership is dropped in C#)
		BodyCreationSettings mesh_stairs = new BodyCreationSettings(mesh, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);

		// Stair stepping is very delta time sensitive, so test various update frequencies
		float[] frequencies = { 60.0f, 120.0f, 240.0f, 360.0f };
		foreach (float frequency in frequencies)
		{
			float time_step = 1.0f / frequency;

			PhysicsTestContext c = new PhysicsTestContext(time_step);
			c.CreateFloor();
			c.GetBodyInterface().CreateAndAddBody(mesh_stairs, EActivation.DontActivate);

			// Create character so that it is touching the slope
			Character character = new Character(c);
			character.mInitialPosition = new RVec3(0, 0, -2.0f); // Start in front of the stairs
			character.mUpdateSettings.mWalkStairsStepUp = Vec3.sZero(); // No stair walking
			character.Create();

			// Start moving towards the stairs
			character.mHorizontalSpeed = new Vec3(0, 0, 4.0f);
			character.Simulate(1.0f);

			// We should have gotten stuck at the start of the stairs (can't move up)
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			float radius_and_padding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;
			CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(0, 0, -radius_and_padding), 1.1e-2f);

			// Enable stair walking
			character.mUpdateSettings.mWalkStairsStepUp = new Vec3(0, 0.4f, 0);

			// Calculate time it should take to move up the stairs at constant speed
			float movement_time = (cNumSteps * cStepHeight + radius_and_padding) / character.mHorizontalSpeed.GetZ();
			int max_steps = (int)(1.5f * MathF.Round(movement_time / time_step, MidpointRounding.AwayFromZero)); // In practice there is a bit of slowdown while stair stepping, so add a bit of slack

			// Step until we reach the top of the stairs
			RVec3 last_position = character.GetPosition();
			bool reached_goal = false;
			for (int i = 0; i < max_steps; ++i)
			{
				character.Step();

				// We should always be on the floor during stair stepping
				CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

				// Check position progression
				RVec3 position = character.GetPosition();
				CHECK_APPROX_EQUAL(position.GetX(), 0); // No movement in X
				CHECK(position.GetZ() > last_position.GetZ()); // Always moving forward
				CHECK(position.GetZ() < cNumSteps * cStepHeight); // No movement beyond stairs
				if (position.GetY() > cNumSteps * cStepHeight - 1.0e-3f)
				{
					reached_goal = true;
					break;
				}

				last_position = position;
			}
			CHECK(reached_goal);
		}
	}

	[Fact]
	public void TestRotatingPlatform()
	{
		float cFloorHalfHeight = 1.0f;
		float cFloorHalfWidth = 10.0f;
		float cCharacterPosition = 0.9f * cFloorHalfWidth;
		float cAngularVelocity = 2.0f * JPH_PI;

		PhysicsTestContext c = new PhysicsTestContext();

		// Create box
		Body box = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(cFloorHalfWidth, cFloorHalfHeight, cFloorHalfWidth));
		box.SetAllowSleeping(false);

		// Create character so that it is touching the box at the
		Character character = new Character(c);
		character.mInitialPosition = new RVec3(cCharacterPosition, cFloorHalfHeight, 0);
		character.Create();

		// Step to ensure the character is on the box
		character.Step();
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

		// Set the box to rotate a full circle per second
		box.SetAngularVelocity(new Vec3(0, cAngularVelocity, 0));

		// Rotate and check that character stays on the box
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

			// Note that the character moves according to the ground velocity and the ground velocity is updated at the end of the step
			// so the character is always 1 time step behind the platform. This is why we use t and not t + 1 to calculate the expected position.
			RVec3 expected_position = RMat44.sRotation(Quat.sRotation(Vec3.sAxisY(), (float)t * c.GetDeltaTime() * cAngularVelocity)) * character.mInitialPosition;
			CHECK_APPROX_EQUAL(character.GetPosition(), expected_position, 1.0e-4f);
		}
	}

	[Fact]
	public void TestMovingPlatformUp()
	{
		float cFloorHalfHeight = 1.0f;
		float cFloorHalfWidth = 10.0f;
		float cLinearVelocity = 0.5f;

		PhysicsTestContext c = new PhysicsTestContext();

		// Create box
		Body box = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(cFloorHalfWidth, cFloorHalfHeight, cFloorHalfWidth));
		box.SetAllowSleeping(false);

		// Create character so that it is touching the box at the
		Character character = new Character(c);
		character.mInitialPosition = new RVec3(0, cFloorHalfHeight, 0);
		character.Create();

		// Step to ensure the character is on the box
		character.Step();
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

		// Set the box to move up
		box.SetLinearVelocity(new Vec3(0, cLinearVelocity, 0));

		// Check that character stays on the box
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			RVec3 expected_position = box.GetPosition() + character.mInitialPosition;
			CHECK_APPROX_EQUAL(character.GetPosition(), expected_position, 1.0e-2f);
		}

		// Stop box
		box.SetLinearVelocity(Vec3.sZero());
		character.Simulate(0.5f);

		// Set the box to move down
		box.SetLinearVelocity(new Vec3(0, -cLinearVelocity, 0));

		// Check that character stays on the box
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			RVec3 expected_position = box.GetPosition() + character.mInitialPosition;
			CHECK_APPROX_EQUAL(character.GetPosition(), expected_position, 1.0e-2f);
		}
	}

	[Fact]
	public void TestContactPointLimit()
	{
		PhysicsTestContext ctx = new PhysicsTestContext();
		Body floor = ctx.CreateFloor();

		// Create character at the origin
		Character character = new Character(ctx);
		character.mInitialPosition = new RVec3(0, 1, 0);
		character.mUpdateSettings.mStickToFloorStepDown = Vec3.sZero();
		character.mUpdateSettings.mWalkStairsStepUp = Vec3.sZero();
		character.Create();

		// Radius including padding
		float character_radius = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;

		// Create a half cylinder with caps for testing contact point limit
		VertexList vertices = new VertexList();
		IndexedTriangleList triangles = new IndexedTriangleList();

		// The half cylinder
		const int cPosSegments = 2;
		const int cAngleSegments = 768;
		const float cCylinderLength = 2.0f;
		for (int pos = 0; pos < cPosSegments; ++pos)
			for (int angle = 0; angle < cAngleSegments; ++angle)
			{
				uint32 start = (uint32)vertices.Count;

				float radius = character_radius + 0.01f;
				float angle_rad = (-0.5f + (float)angle / cAngleSegments) * JPH_PI;
				float s = Sin(angle_rad);
				float c = Cos(angle_rad);
				float x = cCylinderLength * (-0.5f + (float)pos / (cPosSegments - 1));
				float y = angle == 0 || angle == cAngleSegments - 1 ? 0.5f : (1.0f - c) * radius;
				float z = s * radius;
				vertices.Add(new Float3(x, y, z));

				if (pos > 0 && angle > 0)
				{
					triangles.Add(new IndexedTriangle(start, (uint32)(start - 1), (uint32)(start - cAngleSegments)));
					triangles.Add(new IndexedTriangle((uint32)(start - 1), (uint32)(start - cAngleSegments - 1), (uint32)(start - cAngleSegments)));
				}
			}

		// Add end caps
		uint32 end = (uint32)(cAngleSegments * (cPosSegments - 1));
		for (int angle = 0; angle < cAngleSegments - 1; ++angle)
		{
			triangles.Add(new IndexedTriangle(0, (uint32)(angle + 1), (uint32)angle));
			triangles.Add(new IndexedTriangle(end, (uint32)(end + angle), (uint32)(end + angle + 1)));
		}

		// Create test body
		MeshShapeSettings mesh = new MeshShapeSettings(vertices, triangles);
		// mesh.SetEmbedded(); (RefTarget ownership is dropped in C#)
		BodyCreationSettings mesh_cylinder = new BodyCreationSettings(mesh, character.mInitialPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		BodyID cylinder_id = ctx.GetBodyInterface().CreateAndAddBody(mesh_cylinder, EActivation.DontActivate);

		// End positions that can be reached by character
		RVec3 pos_end = new RVec3(0.5f * cCylinderLength - character_radius, 1, 0);
		RVec3 neg_end = new RVec3(-0.5f * cCylinderLength + character_radius, 1, 0);

		// Move towards positive cap and test if we hit the end
		character.mHorizontalSpeed = new Vec3(cCylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() <= character.mCharacter.GetMaxNumHits());
			CHECK(character.mCharacter.GetGroundBodyID() == cylinder_id);
			CHECK(character.mCharacter.GetGroundNormal().Dot(Vec3.sAxisY()) > 0.999f);
		}
		CHECK_APPROX_EQUAL(character.GetPosition(), pos_end, 1.0e-4f);

		// Move towards negative cap and test if we hit the end
		character.mHorizontalSpeed = new Vec3(-cCylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() <= character.mCharacter.GetMaxNumHits());
			CHECK(character.mCharacter.GetGroundBodyID() == cylinder_id);
			CHECK(character.mCharacter.GetGroundNormal().Dot(Vec3.sAxisY()) > 0.999f);
		}
		CHECK_APPROX_EQUAL(character.GetPosition(), neg_end, 1.0e-4f);

		// Turn off contact point reduction
		character.mCharacter.SetHitReductionCosMaxAngle(-1.0f);

		// Move towards positive cap and test that we did not reach the end
		character.mHorizontalSpeed = new Vec3(cCylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() == character.mCharacter.GetMaxNumHits());
		}
		RVec3 cur_pos = character.GetPosition();
		CHECK((pos_end - cur_pos).Length() > 0.01f);

		// Move towards negative cap and test that we got stuck
		character.mHorizontalSpeed = new Vec3(-cCylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() == character.mCharacter.GetMaxNumHits());
		}
		CHECK(cur_pos.IsClose(character.GetPosition(), 1.0e-6f));

		// Now teleport the character next to the half cylinder
		character.mCharacter.SetPosition(new RVec3(0, 0, 1));

		// Move in positive X and check that we did not exceed max hits and that we were able to move unimpeded
		character.mHorizontalSpeed = new Vec3(cCylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(!character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() == 1); // We should only hit the floor
			CHECK(character.mCharacter.GetGroundBodyID() == floor.GetID());
			CHECK(character.mCharacter.GetGroundNormal().Dot(Vec3.sAxisY()) > 0.999f);
		}
		CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(cCylinderLength, 0, 1), 1.0e-4f);
	}

	[Fact]
	public void TestStairWalkAlongWall()
	{
		// Stair stepping is very delta time sensitive, so test various update frequencies
		float[] frequencies = { 60.0f, 120.0f, 240.0f, 360.0f };
		foreach (float frequency in frequencies)
		{
			float time_step = 1.0f / frequency;

			PhysicsTestContext c = new PhysicsTestContext(time_step);
			c.CreateFloor();

			// Create character
			Character character = new Character(c);
			character.Create();

			// Create a wall
			const float cWallHalfThickness = 0.05f;
			c.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 1.0f, cWallHalfThickness)), new RVec3(0, 1.0f, (Real)(-character.mRadiusStanding - character.mCharacter.GetCharacterPadding() - cWallHalfThickness)), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Start moving along the wall, if the stair stepping algorithm is working correctly it should not trigger and not apply extra speed to the character
			character.mHorizontalSpeed = new Vec3(5.0f, 0, -1.0f);
			character.Simulate(1.0f);

			// We should have moved along the wall at the desired speed
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(5.0f, 0, 0), 1.0e-2f);
		}
	}

	[Fact]
	public void TestInitiallyIntersecting()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.CreateFloor();

		// Create box that is intersecting with the character
		c.CreateBox(new RVec3(-0.5f, 0.5f, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, Vec3.sReplicate(0.5f));

		// Try various penetration recovery values
		foreach (float penetration_recovery in new float[] { 0.0f, 0.5f, 0.75f, 1.0f })
		{
			// Create character
			Character character = new Character(c);
			character.mCharacterSettings.mPenetrationRecoverySpeed = penetration_recovery;
			character.Create();
			CHECK_APPROX_EQUAL(character.GetPosition(), RVec3.sZero());

			// Total radius of character
			float radius_and_padding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;

			float x = 0.0f;
			for (int step = 0; step < 3; ++step)
			{
				// Calculate expected position
				x += penetration_recovery * (radius_and_padding - x);

				// Step character and check that it matches expected recovery
				character.Step();
				CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(x, 0, 0));
			}
		}
	}

	[Fact]
	public void TestInitiallyIntersecting2()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.CreateFloor();

		// Create box that is intersecting with the character
		c.CreateBox(new RVec3(-0.5f, 0.5f, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, Vec3.sReplicate(0.5f));

		// Create two very steep sloped floors that are initially intersecting with the character
		const float cSize = 1.0f;
		const float cThickness = 0.1f;
		float cSlopeAngle = DegreesToRadians(75.0f);
		Shape box = new BoxShape(new Vec3(cSize, cThickness, cSize));
		BodyCreationSettings settings = new BodyCreationSettings(box, new RVec3(0, 0, 0), Quat.sRotation(Vec3.sAxisZ(), cSlopeAngle), EMotionType.Static, Layers.NON_MOVING);
		c.GetBodyInterface().CreateAndAddBody(settings, EActivation.DontActivate);
		settings.mRotation = Quat.sRotation(Vec3.sAxisZ(), -cSlopeAngle);
		c.GetBodyInterface().CreateAndAddBody(settings, EActivation.DontActivate);

		// Create character
		Character character = new Character(c);
		character.Create();
		CHECK_APPROX_EQUAL(character.GetPosition(), RVec3.sZero());

		// Allow the character to step and see that it gets driven upwards
		Real y = 0;
		for (int step = 0; step < 10; ++step)
		{
			character.Step();
			Real new_y = character.GetPosition().GetY();
			CHECK(new_y >= y);
			y = new_y;
		}
		CHECK(MathF.Abs(character.GetPosition().GetX()) < 1.0e-3f);
		CHECK(y > 0.5f);
		CHECK(MathF.Abs(character.GetPosition().GetZ()) < 1.0e-3f);

		// When moving along the to sloped floors, check that we are not stuck and fall back on the floor when we've passed them
		character.mHorizontalSpeed = 2.0f * Vec3.sAxisX();
		int cNumSteps = 60; // 1 second
		RVec3 starting_position = character.GetPosition();
		for (int step = 0; step < cNumSteps; ++step)
			character.Step();
		RVec3 expected_position = starting_position + character.mHorizontalSpeed * cNumSteps * c.GetDeltaTime();
		expected_position.SetY(0);
		CHECK_APPROX_EQUAL(character.GetPosition(), expected_position, 0.05f);
	}

	[Fact]
	public void TestCharacterVsCharacter()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		BodyID floor_id = c.CreateFloor().GetID();

		// Create characters with different radii and padding
		Character character1 = new Character(c);
		character1.mInitialPosition = RVec3.sZero();
		character1.mRadiusStanding = 0.2f;
		character1.mCharacterSettings.mCharacterPadding = 0.04f;
		character1.Create();

		Character character2 = new Character(c);
		character2.mInitialPosition = new RVec3(1, 0, 0);
		character2.mRadiusStanding = 0.3f;
		character2.mCharacterSettings.mCharacterPadding = 0.03f;
		character2.Create();

		// Make both collide
		character1.mCharacterVsCharacter.Add(character2.mCharacter);
		character2.mCharacterVsCharacter.Add(character1.mCharacter);

		// Add a box behind character 2, we should never hit this
		Vec3 box_extent = new Vec3(0.1f, 1.0f, 1.0f);
		c.CreateBox(new RVec3(1.5f, 0, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, box_extent, EActivation.DontActivate);

		// Move character 1 towards character 2 so that in 1 step it will hit both character 2 and the box
		character1.mHorizontalSpeed = new Vec3(600.0f, 0, 0);
		character1.Step();

		// Character 1 should have stopped at character 2
		float character1_radius = character1.mRadiusStanding + character1.mCharacterSettings.mCharacterPadding;
		float character2_radius = character2.mRadiusStanding + character2.mCharacterSettings.mCharacterPadding;
		float separation = character1_radius + character2_radius;
		RVec3 expected_colliding_with_character = character2.mInitialPosition - new Vec3(separation, 0, 0);
		CHECK_APPROX_EQUAL(character1.GetPosition(), expected_colliding_with_character);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floor_id));
		CHECK(character1.HasCollidedWith(character2.mCharacter));

		// Move character 1 back to its initial position
		character1.mCharacter.SetPosition(character1.mInitialPosition);
		character1.mCharacter.SetLinearVelocity(Vec3.sZero());

		// Now move slowly so that we will detect the collision during the normal collide shape step
		character1.mHorizontalSpeed = new Vec3(1.0f, 0, 0);
		character1.Step();
		CHECK(character1.GetNumContacts() == 1);
		CHECK(character1.HasCollidedWith(floor_id));
		character1.Simulate(1.0f);

		// Character 1 should have stopped at character 2
		CHECK_APPROX_EQUAL(character1.GetPosition(), expected_colliding_with_character);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floor_id));
		CHECK(character1.HasCollidedWith(character2.mCharacter));

		// Move character 1 back to its initial position
		character1.mCharacter.SetPosition(character1.mInitialPosition);
		character1.mCharacter.SetLinearVelocity(Vec3.sZero());

		// Add a box in between the characters
		RVec3 box_position = new RVec3(0.5f, 0, 0);
		BodyID box_id = c.CreateBox(box_position, Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, box_extent, EActivation.DontActivate).GetID();

		// Move character 1 so that it will step through both the box and the character in 1 time step
		character1.mHorizontalSpeed = new Vec3(600.0f, 0, 0);
		character1.Step();

		// Expect that it ends up at the box
		RVec3 expected_colliding_with_box = box_position - new Vec3(character1_radius + box_extent.GetX(), 0, 0);
		CHECK_APPROX_EQUAL(character1.GetPosition(), expected_colliding_with_box);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floor_id));
		CHECK(character1.HasCollidedWith(box_id));

		// Move character 1 back to its initial position
		character1.mCharacter.SetPosition(character1.mInitialPosition);
		character1.mCharacter.SetLinearVelocity(Vec3.sZero());

		// Now move slowly so that we will detect the collision during the normal collide shape step
		character1.mHorizontalSpeed = new Vec3(1.0f, 0, 0);
		character1.Step();
		CHECK(character1.GetNumContacts() == 1);
		CHECK(character1.HasCollidedWith(floor_id));
		character1.Simulate(1.0f);

		// Expect that it ends up at the box
		CHECK_APPROX_EQUAL(character1.GetPosition(), expected_colliding_with_box);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floor_id));
		CHECK(character1.HasCollidedWith(box_id));
	}
}

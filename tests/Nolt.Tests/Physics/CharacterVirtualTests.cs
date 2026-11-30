// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CharacterVirtualTests
{
	private class Character : CharacterContactListener
	{
		// Construct
		public Character(PhysicsTestContext context) { mContext = context; }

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
			Vec3 currentVerticalVelocity = new(0, mCharacter.GetLinearVelocity().GetY(), 0);
			Vec3 groundVelocity = mCharacter.GetGroundVelocity();
			Vec3 newVelocity;
			if (mCharacter.GetGroundState() == CharacterVirtual.EGroundState.OnGround // If on ground
				&& (currentVerticalVelocity.GetY() - groundVelocity.GetY()) < 0.1f) // And not moving away from ground
			{
				// Assume velocity of ground when on ground
				newVelocity = groundVelocity;

				// Jump
				newVelocity += new Vec3(0, mJumpSpeed, 0);
				mJumpSpeed = 0.0f;
			}
			else
				newVelocity = currentVerticalVelocity;

			// Gravity
			PhysicsSystem system = mContext.GetSystem();
			float deltaTime = mContext.GetDeltaTime();
			newVelocity += system.GetGravity() * deltaTime;

			// Player input
			newVelocity += mHorizontalSpeed;

			// Update character velocity
			mCharacter.SetLinearVelocity(newVelocity);

			RVec3 startPos = GetPosition();

			// Update the character position
			TempAllocatorMalloc allocator = new();
			mCharacter.ExtendedUpdate(deltaTime,
				system.GetGravity(),
				mUpdateSettings,
				system.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
				system.GetDefaultLayerFilter(Layers.MOVING),
				new(),
				new(),
				allocator);

			// Calculate effective velocity in this step
			mEffectiveVelocity = (GetPosition() - startPos) / deltaTime;
		}

		// Simulate a longer period of time
		public void Simulate(float time)
		{
			int numSteps = (int)MathF.Round(time / mContext.GetDeltaTime(), MidpointRounding.AwayFromZero);
			for (int step = 0; step < numSteps; ++step)
				Step();
		}

		// Get the number of active contacts
		public size_t GetNumContacts() => (size_t)mCharacter.GetActiveContacts().Count;

		// Check if the character is in contact with another body
		public bool HasCollidedWith(in BodyID body) => mCharacter.HasCollidedWith(body);

		// Check if the character is in contact with another character
		public bool HasCollidedWith(CharacterVirtual character) => mCharacter.HasCollidedWith(character);

		// Get position of character
		public RVec3 GetPosition() => mCharacter.GetPosition();

		// Configuration
		public RVec3 mInitialPosition = RVec3.sZero();
		public float mHeightStanding = 1.35f;
		public float mRadiusStanding = 0.3f;
		public CharacterVirtualSettings mCharacterSettings = new();
		public CharacterVirtual.ExtendedUpdateSettings mUpdateSettings = new();

		// Character movement settings (update to control the movement of the character)
		public Vec3 mHorizontalSpeed = Vec3.sZero();
		public float mJumpSpeed = 0.0f; // Character will jump when not 0, will auto reset

		// The character
		public CharacterVirtual mCharacter;

		// Character vs character
		public CharacterVsCharacterCollisionSimple mCharacterVsCharacter = new();

		// Calculated effective velocity after a step
		public Vec3 mEffectiveVelocity = Vec3.sZero();

		// Log of contact events
		public LoggingCharacterContactListener mContactLog = new();

		// CharacterContactListener callback
		public override bool OnContactValidate(CharacterVirtual character, in CharacterContact contact) => mContactLog.OnContactValidate(character, contact);

		public override bool OnCharacterContactValidate(CharacterVirtual character, in CharacterContact contact) => mContactLog.OnCharacterContactValidate(character, contact);

		public override void OnContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => mContactLog.OnContactAdded(character, contact, ref settings);

		public override void OnContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => mContactLog.OnContactPersisted(character, contact, ref settings);

		public override void OnContactRemoved(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2) => mContactLog.OnContactRemoved(character, bodyID2, subShapeID2);

		public override void OnCharacterContactAdded(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => mContactLog.OnCharacterContactAdded(character, contact, ref settings);

		public override void OnCharacterContactPersisted(CharacterVirtual character, in CharacterContact contact, ref CharacterContactSettings settings) => mContactLog.OnCharacterContactPersisted(character, contact, ref settings);

		public override void OnCharacterContactRemoved(CharacterVirtual character, in CharacterID otherCharacterID, in SubShapeID subShapeID2) => mContactLog.OnCharacterContactRemoved(character, otherCharacterID, subShapeID2);

		public override void OnContactSolve(CharacterVirtual character, in BodyID bodyID2, in SubShapeID subShapeID2, RVec3Arg contactPosition, Vec3Arg contactNormal, Vec3Arg contactVelocity, PhysicsMaterial contactMaterial, Vec3Arg characterVelocity, ref Vec3 newCharacterVelocity)
		{
			// Don't allow sliding if the character doesn't want to move
			if (mHorizontalSpeed.IsNearZero() && contactVelocity.IsNearZero() && !character.IsSlopeTooSteep(contactNormal))
				newCharacterVelocity = Vec3.sZero();
		}

		private PhysicsTestContext mContext;
	}

	[Fact]
	public void TestFallingAndJumping()
	{
		// Create floor
		PhysicsTestContext c = new();
		c.CreateFloor();

		// Create character
		Character character = new(c);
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
		Vec3 velocity = new(0, 1.0f + c.GetDeltaTime() * c.GetSystem().GetGravity().GetY(), 0);
		CHECK_APPROX_EQUAL(character.GetPosition(), (velocity * c.GetDeltaTime()));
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
		float floorHalfHeight = 1.0f;
		float movementTime = 1.5f;

		// Iterate various slope angles
		for (float slopeAngle = DegreesToRadians(5.0f); slopeAngle < DegreesToRadians(85.0f); slopeAngle += DegreesToRadians(10.0f))
		{
			// Create sloped floor
			PhysicsTestContext c = new();
			Quat slopeRotation = Quat.sRotation(Vec3.sAxisZ(), slopeAngle);
			c.CreateBox(RVec3.sZero(), slopeRotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, new Vec3(100.0f, floorHalfHeight, 100.0f));

			// Create character so that it is touching the slope
			Character character = new(c);
			float radiusAndPadding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;
			character.mInitialPosition = new RVec3(0, (radiusAndPadding + floorHalfHeight) / Cos(slopeAngle) - radiusAndPadding, 0);
			character.Create();

			// Determine if the slope is too steep for the character
			bool tooSteep = slopeAngle > character.mCharacterSettings.mMaxSlopeAngle;
			CharacterBase.EGroundState expectedGroundState = (tooSteep ? CharacterBase.EGroundState.OnSteepGround : CharacterBase.EGroundState.OnGround);

			Vec3 gravity = c.GetSystem().GetGravity();
			float timeStep = c.GetDeltaTime();
			Vec3 slopeNormal = slopeRotation.RotateAxisY();

			// Calculate expected position after 1 time step
			RVec3 positionAfter1Step = character.mInitialPosition;
			if (tooSteep)
			{
				// Apply 1 frame of gravity and cancel movement in the slope normal direction
				Vec3 velocity = gravity * timeStep;
				velocity -= velocity.Dot(slopeNormal) * slopeNormal;
				positionAfter1Step += velocity * timeStep;
			}

			// After 1 step we should be on the slope
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == expectedGroundState);
			CHECK_APPROX_EQUAL(character.GetPosition(), positionAfter1Step, 1.0e-5f);

			// Cancel any velocity to make the calculation below easier (otherwise we have to take gravity for 1 time step into account)
			character.mCharacter.SetLinearVelocity(Vec3.sZero());

			RVec3 startPos = character.GetPosition();

			// Start moving in X direction
			character.mHorizontalSpeed = new Vec3(2.0f, 0, 0);
			character.Simulate(movementTime);
			CHECK(character.mCharacter.GetGroundState() == expectedGroundState);

			// Calculate resulting translation
			Vec3 translation = (character.GetPosition() - startPos);

			// Calculate expected translation
			Vec3 expectedTranslation;
			if (tooSteep)
			{
				// If too steep, we're just falling. Integrate using an Euler integrator.
				Vec3 velocity = Vec3.sZero();
				expectedTranslation = Vec3.sZero();
				int numSteps = (int)MathF.Round(movementTime / timeStep, MidpointRounding.AwayFromZero);
				for (int i = 0; i < numSteps; ++i)
				{
					velocity += gravity * timeStep;
					expectedTranslation += velocity * timeStep;
				}
			}
			else
			{
				// Every frame we apply 1 delta time * gravity which gets reset on the next update, add this to the horizontal speed
				expectedTranslation = (character.mHorizontalSpeed + gravity * timeStep) * movementTime;
			}

			// Cancel movement in slope direction
			expectedTranslation -= expectedTranslation.Dot(slopeNormal) * slopeNormal;

			// Check that we traveled the right amount
			CHECK_APPROX_EQUAL(translation, expectedTranslation, 1.0e-4f);
		}
	}

	[Fact]
	public void TestStickToFloor()
	{
		float floorHalfHeight = 1.0f;
		float slopeAngle = DegreesToRadians(45.0f);
		float movementTime = 1.5f;

		for (int mode = 0; mode < 2; ++mode)
		{
			// If this run is with 'stick to floor' enabled
			bool stickToFloor = mode == 0;

			// Create sloped floor
			PhysicsTestContext c = new();
			Quat slopeRotation = Quat.sRotation(Vec3.sAxisZ(), slopeAngle);
			Body floor = c.CreateBox(RVec3.sZero(), slopeRotation, EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, new Vec3(100.0f, floorHalfHeight, 100.0f));

			// Create character so that it is touching the slope
			Character character = new(c);
			float radiusAndPadding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;
			character.mInitialPosition = new RVec3(0, (radiusAndPadding + floorHalfHeight) / Cos(slopeAngle) - radiusAndPadding, 0);
			character.mUpdateSettings.mStickToFloorStepDown = stickToFloor ? new Vec3(0, -0.5f, 0) : Vec3.sZero();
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

			RVec3 startPos = character.GetPosition();

			float timeStep = c.GetDeltaTime();
			int numSteps = (int)MathF.Round(movementTime / timeStep, MidpointRounding.AwayFromZero);

			for (int i = 0; i < numSteps; ++i)
			{
				// Start moving down the slope at a speed high enough so that gravity will not keep us on the floor
				character.mHorizontalSpeed = new Vec3(-10.0f, 0, 0);
				character.Step();

				if (stickToFloor)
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
			Vec3 translation = (character.GetPosition() - startPos);

			// Calculate expected translation
			Vec3 expectedTranslation;
			if (stickToFloor)
			{
				// We should stick to the floor, so the vertical translation follows the slope perfectly
				expectedTranslation = character.mHorizontalSpeed * movementTime;
				expectedTranslation.SetY(expectedTranslation.GetX() * Tan(slopeAngle));
			}
			else
			{
				// If too steep, we're just falling. Integrate using an Euler integrator.
				Vec3 velocity = character.mHorizontalSpeed;
				expectedTranslation = Vec3.sZero();
				Vec3 gravity = c.GetSystem().GetGravity();
				for (int i = 0; i < numSteps; ++i)
				{
					velocity += gravity * timeStep;
					expectedTranslation += velocity * timeStep;
				}
			}

			// Check that we traveled the right amount
			CHECK_APPROX_EQUAL(translation, expectedTranslation, 1.0e-4f);
		}
	}

	// Tests that a character gets projected onto another character when StickToFloor is called
	[Fact]
	public void TestStickToFloorCharacter()
	{
		PhysicsTestContext ctx = new();

		const float Radius = 0.3f;
		const float HalfHeight = 0.6f;
		float height = 2.0f * (HalfHeight + Radius);

		CharacterVirtualSettings s = new();
		s.mShape = new RotatedTranslatedShape(new Vec3(0, 0.5f * height, 0), Quat.sIdentity(), new CapsuleShape(HalfHeight, Radius));
		s.mSupportingVolume = new Plane(Vec3.sAxisY(), -Radius);
		CharacterContactListener listener = new();
		CharacterVsCharacterCollisionSimple cvc = new();
		CharacterVirtual a = new(s, new RVec3(0, height + 2.0f * s.mCharacterPadding + 0.05f, 0), Quat.sIdentity(), 0, ctx.GetSystem()); // 5 cm above B's head
		s.mID = CharacterID.sNextCharacterID();
		CharacterVirtual b = new(s, new RVec3(0, 0, 0), Quat.sIdentity(), 0, ctx.GetSystem()); // Below A
		s.mID = CharacterID.sNextCharacterID();
		CharacterVirtual c = new(s, new RVec3(0.61f, height + 2.0f * s.mCharacterPadding + 0.05f, 0), Quat.sIdentity(), 0, ctx.GetSystem()); // 1 cm beside A, should not affect A's position when sticking to floor
		foreach (CharacterVirtual ch in new[] { a, b, c })
		{
			cvc.Add(ch);
			ch.SetCharacterVsCharacterCollision(cvc);
			ch.SetListener(listener);
		}

		a.StickToFloor(new Vec3(0, -0.5f, 0), new(), new(), new(), new(), ctx.GetTempAllocator());

		CHECK_APPROX_EQUAL(a.GetPosition(), new RVec3(0, height + 2.0f * s.mCharacterPadding, 0), 1.0e-6f);
	}

	[Fact]
	public void TestWalkStairs()
	{
		const float StepHeight = 0.3f;
		const int NumSteps = 10;

		// Create stairs from triangles
		TriangleList triangles = new();
		for (int i = 0; i < NumSteps; ++i)
		{
			// Start of step
			Vec3 @base = new(0, StepHeight * i, StepHeight * i);

			// Left side
			Vec3 b1 = @base + new Vec3(2.0f, 0, 0);
			Vec3 s1 = b1 + new Vec3(0, StepHeight, 0);
			Vec3 p1 = s1 + new Vec3(0, 0, StepHeight);

			// Right side
			Vec3 width = new(-4.0f, 0, 0);
			Vec3 b2 = b1 + width;
			Vec3 s2 = s1 + width;
			Vec3 p2 = p1 + width;

			triangles.Add(new Triangle(s1, b1, s2));
			triangles.Add(new Triangle(b1, b2, s2));
			triangles.Add(new Triangle(s1, p2, p1));
			triangles.Add(new Triangle(s1, s2, p2));
		}

		MeshShapeSettings mesh = new(triangles);
		// mesh.SetEmbedded(); (RefTarget ownership is dropped in C#)
		BodyCreationSettings meshStairs = new(mesh, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);

		// Stair stepping is very delta time sensitive, so test various update frequencies
		float[] frequencies = { 60.0f, 120.0f, 240.0f, 360.0f };
		foreach (float frequency in frequencies)
		{
			float timeStep = 1.0f / frequency;

			PhysicsTestContext c = new(timeStep);
			c.CreateFloor();
			c.GetBodyInterface().CreateAndAddBody(meshStairs, EActivation.DontActivate);

			// Create character so that it is touching the slope
			Character character = new(c);
			character.mInitialPosition = new RVec3(0, 0, -2.0f); // Start in front of the stairs
			character.mUpdateSettings.mWalkStairsStepUp = Vec3.sZero(); // No stair walking
			character.Create();

			// Start moving towards the stairs
			character.mHorizontalSpeed = new Vec3(0, 0, 4.0f);
			character.Simulate(1.0f);

			// We should have gotten stuck at the start of the stairs (can't move up)
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			float radiusAndPadding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;
			CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(0, 0, -radiusAndPadding), 1.1e-2f);

			// Enable stair walking
			character.mUpdateSettings.mWalkStairsStepUp = new Vec3(0, 0.4f, 0);

			// Calculate time it should take to move up the stairs at constant speed
			float movementTime = (NumSteps * StepHeight + radiusAndPadding) / character.mHorizontalSpeed.GetZ();
			int maxSteps = (int)(1.5f * MathF.Round(movementTime / timeStep, MidpointRounding.AwayFromZero)); // In practice there is a bit of slowdown while stair stepping, so add a bit of slack

			// Step until we reach the top of the stairs
			RVec3 lastPosition = character.GetPosition();
			bool reachedGoal = false;
			for (int i = 0; i < maxSteps; ++i)
			{
				character.Step();

				// We should always be on the floor during stair stepping
				CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

				// Check position progression
				RVec3 position = character.GetPosition();
				CHECK_APPROX_EQUAL(position.GetX(), 0); // No movement in X
				CHECK(position.GetZ() > lastPosition.GetZ()); // Always moving forward
				CHECK(position.GetZ() < NumSteps * StepHeight); // No movement beyond stairs
				if (position.GetY() > NumSteps * StepHeight - 1.0e-3f)
				{
					reachedGoal = true;
					break;
				}

				lastPosition = position;
			}
			CHECK(reachedGoal);
		}
	}

	[Fact]
	public void TestRotatingPlatform()
	{
		float floorHalfHeight = 1.0f;
		float floorHalfWidth = 10.0f;
		float characterPosition = 0.9f * floorHalfWidth;
		float angularVelocity = 2.0f * JPH_PI;

		PhysicsTestContext c = new();

		// Create box
		Body box = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(floorHalfWidth, floorHalfHeight, floorHalfWidth));
		box.SetAllowSleeping(false);

		// Create character so that it is touching the box at the
		Character character = new(c);
		character.mInitialPosition = new RVec3(characterPosition, floorHalfHeight, 0);
		character.Create();

		// Step to ensure the character is on the box
		character.Step();
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

		// Set the box to rotate a full circle per second
		box.SetAngularVelocity(new Vec3(0, angularVelocity, 0));

		// Rotate and check that character stays on the box
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

			// Note that the character moves according to the ground velocity and the ground velocity is updated at the end of the step
			// so the character is always 1 time step behind the platform. This is why we use t and not t + 1 to calculate the expected position.
			RVec3 expectedPosition = RMat44.sRotation(Quat.sRotation(Vec3.sAxisY(), (float)t * c.GetDeltaTime() * angularVelocity)) * character.mInitialPosition;
			CHECK_APPROX_EQUAL(character.GetPosition(), expectedPosition, 1.0e-4f);
		}
	}

	[Fact]
	public void TestMovingPlatformUp()
	{
		float floorHalfHeight = 1.0f;
		float floorHalfWidth = 10.0f;
		float linearVelocity = 0.5f;

		PhysicsTestContext c = new();

		// Create box
		Body box = c.CreateBox(RVec3.sZero(), Quat.sIdentity(), EMotionType.Kinematic, EMotionQuality.Discrete, Layers.MOVING, new Vec3(floorHalfWidth, floorHalfHeight, floorHalfWidth));
		box.SetAllowSleeping(false);

		// Create character so that it is touching the box at the
		Character character = new(c);
		character.mInitialPosition = new RVec3(0, floorHalfHeight, 0);
		character.Create();

		// Step to ensure the character is on the box
		character.Step();
		CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);

		// Set the box to move up
		box.SetLinearVelocity(new Vec3(0, linearVelocity, 0));

		// Check that character stays on the box
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			RVec3 expectedPosition = box.GetPosition() + character.mInitialPosition;
			CHECK_APPROX_EQUAL(character.GetPosition(), expectedPosition, 1.0e-2f);
		}

		// Stop box
		box.SetLinearVelocity(Vec3.sZero());
		character.Simulate(0.5f);

		// Set the box to move down
		box.SetLinearVelocity(new Vec3(0, -linearVelocity, 0));

		// Check that character stays on the box
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetGroundState() == CharacterBase.EGroundState.OnGround);
			RVec3 expectedPosition = box.GetPosition() + character.mInitialPosition;
			CHECK_APPROX_EQUAL(character.GetPosition(), expectedPosition, 1.0e-2f);
		}
	}

	[Fact]
	public void TestContactPointLimit()
	{
		PhysicsTestContext ctx = new();
		Body floor = ctx.CreateFloor();

		// Create character at the origin
		Character character = new(ctx);
		character.mInitialPosition = new RVec3(0, 1, 0);
		character.mUpdateSettings.mStickToFloorStepDown = Vec3.sZero();
		character.mUpdateSettings.mWalkStairsStepUp = Vec3.sZero();
		character.Create();

		// Radius including padding
		float characterRadius = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;

		// Create a half cylinder with caps for testing contact point limit
		VertexList vertices = new();
		IndexedTriangleList triangles = new();

		// The half cylinder
		const int PosSegments = 2;
		const int AngleSegments = 768;
		const float CylinderLength = 2.0f;
		for (int pos = 0; pos < PosSegments; ++pos)
			for (int angle = 0; angle < AngleSegments; ++angle)
			{
				uint32 start = (uint32)vertices.Count;

				float radius = characterRadius + 0.01f;
				float angleRad = (-0.5f + (float)angle / AngleSegments) * JPH_PI;
				float s = Sin(angleRad);
				float c = Cos(angleRad);
				float x = CylinderLength * (-0.5f + (float)pos / (PosSegments - 1));
				float y = angle == 0 || angle == AngleSegments - 1 ? 0.5f : (1.0f - c) * radius;
				float z = s * radius;
				vertices.Add(new Float3(x, y, z));

				if (pos > 0 && angle > 0)
				{
					triangles.Add(new IndexedTriangle(start, (uint32)(start - 1), (uint32)(start - AngleSegments)));
					triangles.Add(new IndexedTriangle((uint32)(start - 1), (uint32)(start - AngleSegments - 1), (uint32)(start - AngleSegments)));
				}
			}

		// Add end caps
		uint32 end = (uint32)(AngleSegments * (PosSegments - 1));
		for (int angle = 0; angle < AngleSegments - 1; ++angle)
		{
			triangles.Add(new IndexedTriangle(0, (uint32)(angle + 1), (uint32)angle));
			triangles.Add(new IndexedTriangle(end, (uint32)(end + angle), (uint32)(end + angle + 1)));
		}

		// Create test body
		MeshShapeSettings mesh = new(vertices, triangles);
		// mesh.SetEmbedded(); (RefTarget ownership is dropped in C#)
		BodyCreationSettings meshCylinder = new(mesh, character.mInitialPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		BodyID cylinderId = ctx.GetBodyInterface().CreateAndAddBody(meshCylinder, EActivation.DontActivate);

		// End positions that can be reached by character
		RVec3 posEnd = new((Real)0.5 * CylinderLength - characterRadius, 1, 0);
		RVec3 negEnd = new(-(Real)0.5 * CylinderLength + characterRadius, 1, 0);

		// Move towards positive cap and test if we hit the end
		character.mHorizontalSpeed = new Vec3(CylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() <= character.mCharacter.GetMaxNumHits());
			CHECK(character.mCharacter.GetGroundBodyID() == cylinderId);
			CHECK(character.mCharacter.GetGroundNormal().Dot(Vec3.sAxisY()) > 0.999f);
		}
		CHECK_APPROX_EQUAL(character.GetPosition(), posEnd, 1.0e-4f);

		// Move towards negative cap and test if we hit the end
		character.mHorizontalSpeed = new Vec3(-CylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() <= character.mCharacter.GetMaxNumHits());
			CHECK(character.mCharacter.GetGroundBodyID() == cylinderId);
			CHECK(character.mCharacter.GetGroundNormal().Dot(Vec3.sAxisY()) > 0.999f);
		}
		CHECK_APPROX_EQUAL(character.GetPosition(), negEnd, 1.0e-4f);

		// Turn off contact point reduction
		character.mCharacter.SetHitReductionCosMaxAngle(-1.0f);

		// Move towards positive cap and test that we did not reach the end
		character.mHorizontalSpeed = new Vec3(CylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() == character.mCharacter.GetMaxNumHits());
		}
		RVec3 curPos = character.GetPosition();
		CHECK((posEnd - curPos).Length() > (Real)0.01);

		// Move towards negative cap and test that we got stuck
		character.mHorizontalSpeed = new Vec3(-CylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() == character.mCharacter.GetMaxNumHits());
		}
		CHECK(curPos.IsClose(character.GetPosition(), 1.0e-6f));

		// Now teleport the character next to the half cylinder
		character.mCharacter.SetPosition(new RVec3(0, 0, 1));

		// Move in positive X and check that we did not exceed max hits and that we were able to move unimpeded
		character.mHorizontalSpeed = new Vec3(CylinderLength, 0, 0);
		for (int t = 0; t < 60; ++t)
		{
			character.Step();
			CHECK(!character.mCharacter.GetMaxHitsExceeded());
			CHECK(character.GetNumContacts() == 1); // We should only hit the floor
			CHECK(character.mCharacter.GetGroundBodyID() == floor.GetID());
			CHECK(character.mCharacter.GetGroundNormal().Dot(Vec3.sAxisY()) > 0.999f);
		}
		CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(CylinderLength, 0, 1), 1.0e-4f);
	}

	[Fact]
	public void TestStairWalkAlongWall()
	{
		// Stair stepping is very delta time sensitive, so test various update frequencies
		float[] frequencies = { 60.0f, 120.0f, 240.0f, 360.0f };
		foreach (float frequency in frequencies)
		{
			float timeStep = 1.0f / frequency;

			PhysicsTestContext c = new(timeStep);
			c.CreateFloor();

			// Create character
			Character character = new(c);
			character.Create();

			// Create a wall
			const float WallHalfThickness = 0.05f;
			c.GetBodyInterface().CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(50.0f, 1.0f, WallHalfThickness)), new RVec3(0, (Real)1.0, (Real)(-character.mRadiusStanding - character.mCharacter.GetCharacterPadding() - WallHalfThickness)), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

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
		PhysicsTestContext c = new();
		c.CreateFloor();

		// Create box that is intersecting with the character
		c.CreateBox(new RVec3(-0.5f, 0.5f, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, Vec3.sReplicate(0.5f));

		// Try various penetration recovery values
		foreach (float penetrationRecovery in new float[] { 0.0f, 0.5f, 0.75f, 1.0f })
		{
			// Create character
			Character character = new(c);
			character.mCharacterSettings.mPenetrationRecoverySpeed = penetrationRecovery;
			character.Create();
			CHECK_APPROX_EQUAL(character.GetPosition(), RVec3.sZero());

			// Total radius of character
			float radiusAndPadding = character.mRadiusStanding + character.mCharacterSettings.mCharacterPadding;

			float x = 0.0f;
			for (int step = 0; step < 3; ++step)
			{
				// Calculate expected position
				x += penetrationRecovery * (radiusAndPadding - x);

				// Step character and check that it matches expected recovery
				character.Step();
				CHECK_APPROX_EQUAL(character.GetPosition(), new RVec3(x, 0, 0));
			}
		}
	}

	[Fact]
	public void TestInitiallyIntersecting2()
	{
		PhysicsTestContext c = new();
		c.CreateFloor();

		// Create box that is intersecting with the character
		c.CreateBox(new RVec3(-0.5f, 0.5f, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, Vec3.sReplicate(0.5f));

		// Create two very steep sloped floors that are initially intersecting with the character
		const float Size = 1.0f;
		const float Thickness = 0.1f;
		float slopeAngle = DegreesToRadians(75.0f);
		Shape box = new BoxShape(new Vec3(Size, Thickness, Size));
		BodyCreationSettings settings = new(box, new RVec3(0, 0, 0), Quat.sRotation(Vec3.sAxisZ(), slopeAngle), EMotionType.Static, Layers.NON_MOVING);
		c.GetBodyInterface().CreateAndAddBody(settings, EActivation.DontActivate);
		settings.mRotation = Quat.sRotation(Vec3.sAxisZ(), -slopeAngle);
		c.GetBodyInterface().CreateAndAddBody(settings, EActivation.DontActivate);

		// Create character
		Character character = new(c);
		character.Create();
		CHECK_APPROX_EQUAL(character.GetPosition(), RVec3.sZero());

		// Allow the character to step and see that it gets driven upwards
		Real y = 0;
		for (int step = 0; step < 10; ++step)
		{
			character.Step();
			Real newY = character.GetPosition().GetY();
			CHECK(newY >= y);
			y = newY;
		}
		CHECK(MathF.Abs(character.GetPosition().GetX()) < (Real)1.0e-3);
		CHECK(y > (Real)0.5);
		CHECK(MathF.Abs(character.GetPosition().GetZ()) < (Real)1.0e-3);

		// When moving along the to sloped floors, check that we are not stuck and fall back on the floor when we've passed them
		character.mHorizontalSpeed = 2.0f * Vec3.sAxisX();
		int numSteps = 60; // 1 second
		RVec3 startingPosition = character.GetPosition();
		for (int step = 0; step < numSteps; ++step)
			character.Step();
		RVec3 expectedPosition = startingPosition + character.mHorizontalSpeed * numSteps * c.GetDeltaTime();
		expectedPosition.SetY(0);
		CHECK_APPROX_EQUAL(character.GetPosition(), expectedPosition, 0.05f);
	}

	[Fact]
	public void TestCharacterVsCharacter()
	{
		PhysicsTestContext c = new();
		BodyID floorId = c.CreateFloor().GetID();

		// Create characters with different radii and padding
		Character character1 = new(c);
		character1.mInitialPosition = RVec3.sZero();
		character1.mRadiusStanding = 0.2f;
		character1.mCharacterSettings.mCharacterPadding = 0.04f;
		character1.Create();

		Character character2 = new(c);
		character2.mInitialPosition = new RVec3(1, 0, 0);
		character2.mRadiusStanding = 0.3f;
		character2.mCharacterSettings.mCharacterPadding = 0.03f;
		character2.Create();

		// Make both collide
		character1.mCharacterVsCharacter.Add(character2.mCharacter);
		character2.mCharacterVsCharacter.Add(character1.mCharacter);

		// Add a box behind character 2, we should never hit this
		Vec3 boxExtent = new(0.1f, 1.0f, 1.0f);
		c.CreateBox(new RVec3(1.5f, 0, 0), Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, boxExtent, EActivation.DontActivate);

		// Move character 1 towards character 2 so that in 1 step it will hit both character 2 and the box
		character1.mHorizontalSpeed = new Vec3(600.0f, 0, 0);
		character1.Step();

		// Character 1 should have stopped at character 2
		float character1Radius = character1.mRadiusStanding + character1.mCharacterSettings.mCharacterPadding;
		float character2Radius = character2.mRadiusStanding + character2.mCharacterSettings.mCharacterPadding;
		float separation = character1Radius + character2Radius;
		RVec3 expectedCollidingWithCharacter = character2.mInitialPosition - new Vec3(separation, 0, 0);
		CHECK_APPROX_EQUAL(character1.GetPosition(), expectedCollidingWithCharacter);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floorId));
		CHECK(character1.HasCollidedWith(character2.mCharacter));

		// Move character 1 back to its initial position
		character1.mCharacter.SetPosition(character1.mInitialPosition);
		character1.mCharacter.SetLinearVelocity(Vec3.sZero());

		// Now move slowly so that we will detect the collision during the normal collide shape step
		character1.mHorizontalSpeed = new Vec3(1.0f, 0, 0);
		character1.Step();
		CHECK(character1.GetNumContacts() == 1);
		CHECK(character1.HasCollidedWith(floorId));
		character1.Simulate(1.0f);

		// Character 1 should have stopped at character 2
		CHECK_APPROX_EQUAL(character1.GetPosition(), expectedCollidingWithCharacter);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floorId));
		CHECK(character1.HasCollidedWith(character2.mCharacter));

		// Move character 1 back to its initial position
		character1.mCharacter.SetPosition(character1.mInitialPosition);
		character1.mCharacter.SetLinearVelocity(Vec3.sZero());

		// Add a box in between the characters
		RVec3 boxPosition = new(0.5f, 0, 0);
		BodyID boxId = c.CreateBox(boxPosition, Quat.sIdentity(), EMotionType.Static, EMotionQuality.Discrete, Layers.NON_MOVING, boxExtent, EActivation.DontActivate).GetID();

		// Move character 1 so that it will step through both the box and the character in 1 time step
		character1.mHorizontalSpeed = new Vec3(600.0f, 0, 0);
		character1.Step();

		// Expect that it ends up at the box
		RVec3 expectedCollidingWithBox = boxPosition - new Vec3(character1Radius + boxExtent.GetX(), 0, 0);
		CHECK_APPROX_EQUAL(character1.GetPosition(), expectedCollidingWithBox);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floorId));
		CHECK(character1.HasCollidedWith(boxId));

		// Move character 1 back to its initial position
		character1.mCharacter.SetPosition(character1.mInitialPosition);
		character1.mCharacter.SetLinearVelocity(Vec3.sZero());

		// Now move slowly so that we will detect the collision during the normal collide shape step
		character1.mHorizontalSpeed = new Vec3(1.0f, 0, 0);
		character1.Step();
		CHECK(character1.GetNumContacts() == 1);
		CHECK(character1.HasCollidedWith(floorId));
		character1.Simulate(1.0f);

		// Expect that it ends up at the box
		CHECK_APPROX_EQUAL(character1.GetPosition(), expectedCollidingWithBox);
		CHECK(character1.GetNumContacts() == 2);
		CHECK(character1.HasCollidedWith(floorId));
		CHECK(character1.HasCollidedWith(boxId));
	}
}

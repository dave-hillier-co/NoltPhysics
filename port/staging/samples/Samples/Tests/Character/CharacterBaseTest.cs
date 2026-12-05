// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Base class for the character tests, initializes the test scene.
public abstract class CharacterBaseTest : Test, IDisposable
{
	// Destructor
	// PORT-TODO(destructor): the destructor body is not only an assert; check the owner of this type calls Dispose
	public void Dispose()
	{
		if (mAnimatedCharacter != null)
			mAnimatedCharacter.RemoveFromPhysicsSystem();
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale() { return 0.2f; }

	// Initialize the test
	public override void Initialize()
	{
		// Create capsule shapes for all stances
		switch (sShapeType)
		{
		case EType.Capsule:
			mStandingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightStanding, cCharacterRadiusStanding)).Create().Get();
			mCrouchingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightCrouching, cCharacterRadiusCrouching)).Create().Get();
			mInnerStandingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cInnerShapeFraction * cCharacterHeightStanding, cInnerShapeFraction * cCharacterRadiusStanding)).Create().Get();
			mInnerCrouchingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cInnerShapeFraction * cCharacterHeightCrouching, cInnerShapeFraction * cCharacterRadiusCrouching)).Create().Get();
			break;

		case EType.Cylinder:
			mStandingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CylinderShape(0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, cCharacterRadiusStanding)).Create().Get();
			mCrouchingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new CylinderShape(0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, cCharacterRadiusCrouching)).Create().Get();
			mInnerStandingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CylinderShape(cInnerShapeFraction * (0.5f * cCharacterHeightStanding + cCharacterRadiusStanding), cInnerShapeFraction * cCharacterRadiusStanding)).Create().Get();
			mInnerCrouchingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new CylinderShape(cInnerShapeFraction * (0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching), cInnerShapeFraction * cCharacterRadiusCrouching)).Create().Get();
			break;

		case EType.Box:
			mStandingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new BoxShape(new Vec3(cCharacterRadiusStanding, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, cCharacterRadiusStanding))).Create().Get();
			mCrouchingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new BoxShape(new Vec3(cCharacterRadiusCrouching, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, cCharacterRadiusCrouching))).Create().Get();
			mInnerStandingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new BoxShape(cInnerShapeFraction * new Vec3(cCharacterRadiusStanding, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, cCharacterRadiusStanding))).Create().Get();
			mInnerCrouchingShape = new RotatedTranslatedShapeSettings(new Vec3(0, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new BoxShape(cInnerShapeFraction * new Vec3(cCharacterRadiusCrouching, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, cCharacterRadiusCrouching))).Create().Get();
			break;

		case EType.Compound:
			{
				StaticCompoundShapeSettings standing_compound = new StaticCompoundShapeSettings();
				standing_compound.AddShape(new Vec3(-0.3f, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightStanding, cCharacterRadiusStanding));
				standing_compound.AddShape(new Vec3(0.3f, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new BoxShape(new Vec3(cCharacterRadiusStanding, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, cCharacterRadiusStanding)));
				mStandingShape = standing_compound.Create().Get();

				StaticCompoundShapeSettings crouching_compound = new StaticCompoundShapeSettings();
				crouching_compound.AddShape(new Vec3(-0.3f, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cCharacterHeightCrouching, cCharacterRadiusCrouching));
				crouching_compound.AddShape(new Vec3(0.3f, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new BoxShape(new Vec3(cCharacterRadiusCrouching, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, cCharacterRadiusCrouching)));
				mCrouchingShape = crouching_compound.Create().Get();

				StaticCompoundShapeSettings inner_standing_compound = new StaticCompoundShapeSettings();
				inner_standing_compound.AddShape(new Vec3(-0.3f, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cInnerShapeFraction * cCharacterHeightStanding, cInnerShapeFraction * cCharacterRadiusStanding));
				inner_standing_compound.AddShape(new Vec3(0.3f, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, 0), Quat.sIdentity(), new BoxShape(cInnerShapeFraction * new Vec3(cCharacterRadiusStanding, 0.5f * cCharacterHeightStanding + cCharacterRadiusStanding, cCharacterRadiusStanding)));
				mInnerStandingShape = inner_standing_compound.Create().Get();

				StaticCompoundShapeSettings inner_crouching_compound = new StaticCompoundShapeSettings();
				inner_crouching_compound.AddShape(new Vec3(-0.3f, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new CapsuleShape(0.5f * cInnerShapeFraction * cCharacterHeightCrouching, cInnerShapeFraction * cCharacterRadiusCrouching));
				inner_crouching_compound.AddShape(new Vec3(0.3f, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, 0), Quat.sIdentity(), new BoxShape(cInnerShapeFraction * new Vec3(cCharacterRadiusCrouching, 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching, cCharacterRadiusCrouching)));
				mInnerCrouchingShape = inner_crouching_compound.Create().Get();
			}
			break;
		}

		if (string.CompareOrdinal(sSceneName, "PerlinMesh") == 0)
		{
			// Default terrain
			CreateMeshTerrain();
		}
		else if (string.CompareOrdinal(sSceneName, "PerlinHeightField") == 0)
		{
			// Default terrain
			CreateHeightFieldTerrain();
		}
		else if (string.CompareOrdinal(sSceneName, "InitiallyIntersecting") == 0)
		{
			CreateFloor();

			// Create a grid of boxes that are initially intersecting with the character
			Shape box = new BoxShape(new Vec3(0.1f, 0.1f, 0.1f));
			BodyCreationSettings settings = new BodyCreationSettings(box, new RVec3(0, 0.5f, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
			for (int x = 0; x < 4; ++x)
				for (int y = 0; y <= 10; ++y)
					for (int z = 0; z <= 10; ++z)
					{
						settings.mPosition = new RVec3(-0.5f + 0.1f * x, 0.1f + 0.1f * y, -0.5f + 0.1f * z);
						mBodyInterface.CreateAndAddBody(settings, EActivation.DontActivate);
					}
		}
		else if (string.CompareOrdinal(sSceneName, "InitiallyIntersecting2") == 0)
		{
			CreateFloor();

			// Create two very steep sloped floors that are initially intersecting with the character
			Shape box = new BoxShape(new Vec3(1, 0.1f, 1));
			BodyCreationSettings settings = new BodyCreationSettings(box, new RVec3(0, 0, 0), Quat.sRotation(Vec3.sAxisZ(), DegreesToRadians(75.0f)), EMotionType.Static, Layers.NON_MOVING);
			mBodyInterface.CreateAndAddBody(settings, EActivation.DontActivate);
			settings.mRotation = Quat.sRotation(Vec3.sAxisZ(), DegreesToRadians(-75.0f));
			mBodyInterface.CreateAndAddBody(settings, EActivation.DontActivate);
		}
		else if (string.CompareOrdinal(sSceneName, "ObstacleCourse") == 0)
		{
			// Default terrain
			CreateFloor(1000.0f);

			{
				// Create ramps with different inclinations
				Shape ramp = new RotatedTranslatedShapeSettings(new Vec3(0, 0, -2.5f), Quat.sIdentity(), new BoxShape(new Vec3(1.0f, 0.05f, 2.5f))).Create().Get();
				for (int angle = 0; angle < 18; ++angle)
					mBodyInterface.CreateAndAddBody(new BodyCreationSettings(ramp, new RVec3(-15.0f + angle * 2.0f, 0, -10.0f), Quat.sRotation(Vec3.sAxisX(), DegreesToRadians(10.0f * angle)), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
			}

			{
				// Create ramps with different inclinations intersecting with a steep slope
				Shape ramp = new RotatedTranslatedShapeSettings(new Vec3(0, 0, -2.5f), Quat.sIdentity(), new BoxShape(new Vec3(1.0f, 0.05f, 2.5f))).Create().Get();
				Shape ramp2 = new RotatedTranslatedShapeSettings(new Vec3(0, 2.0f, 0), Quat.sIdentity(), new BoxShape(new Vec3(0.05f, 2.0f, 1.0f))).Create().Get();
				for (int angle = 0; angle < 9; ++angle)
				{
					mBodyInterface.CreateAndAddBody(new BodyCreationSettings(ramp, new RVec3(-15.0f + angle * 2.0f, 0, -20.0f - angle * 0.1f), Quat.sRotation(Vec3.sAxisX(), DegreesToRadians(10.0f * angle)), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
					mBodyInterface.CreateAndAddBody(new BodyCreationSettings(ramp2, new RVec3(-15.0f + angle * 2.0f, 0, -21.0f), Quat.sRotation(Vec3.sAxisZ(), DegreesToRadians(20.0f)), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
				}
			}

			{
				// Create wall consisting of vertical pillars
				// Note: Convex radius 0 because otherwise it will be a bumpy wall
				Shape wall = new BoxShape(new Vec3(0.1f, 2.5f, 0.1f), 0.0f);
				for (int z = 0; z < 30; ++z)
					mBodyInterface.CreateAndAddBody(new BodyCreationSettings(wall, new RVec3(0.0f, 2.5f, 2.0f + 0.2f * z), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
			}

			{
				// Kinematic blocks to test interacting with moving objects
				Shape kinematic = new BoxShape(new Vec3(1, 0.15f, 3.0f));
				mRotatingBody = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(kinematic, cRotatingPosition, cRotatingOrientation, EMotionType.Kinematic, Layers.MOVING), EActivation.Activate);
				mRotatingWallBody = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(3.0f, 1, 0.15f)), cRotatingWallPosition, cRotatingWallOrientation, EMotionType.Kinematic, Layers.MOVING), EActivation.Activate);
				mRotatingAndTranslatingBody = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(kinematic, cRotatingAndTranslatingPosition, cRotatingAndTranslatingOrientation, EMotionType.Kinematic, Layers.MOVING), EActivation.Activate);
				mSmoothVerticallyMovingBody = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(kinematic, cSmoothVerticallyMovingPosition, cSmoothVerticallyMovingOrientation, EMotionType.Kinematic, Layers.MOVING), EActivation.Activate);
				mReversingVerticallyMovingBody = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(kinematic, cReversingVerticallyMovingPosition, cReversingVerticallyMovingOrientation, EMotionType.Kinematic, Layers.MOVING), EActivation.Activate);
				mHorizontallyMovingBody = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(kinematic, cHorizontallyMovingPosition, cHorizontallyMovingOrientation, EMotionType.Kinematic, Layers.MOVING), EActivation.Activate);
			}

			{
				// Conveyor belt (only works with virtual character)
				mConveyorBeltBody = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(1, 0.15f, 3.0f)), cConveyorBeltPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.Activate);
			}

			{
				// A rolling sphere towards the player
				BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(0.2f), new RVec3(0.0f, 0.2f, -1.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				bcs.mLinearVelocity = new Vec3(0, 0, 2.0f);
				bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				bcs.mMassPropertiesOverride.mMass = 10.0f;
				mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
			}

			{
				// Dynamic blocks to test player pushing blocks
				Shape block = new BoxShape(Vec3.sReplicate(0.5f));
				for (int y = 0; y < 3; ++y)
				{
					BodyCreationSettings bcs = new BodyCreationSettings(block, new RVec3(5.0f, 0.5f + (float)y, 0.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
					bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
					bcs.mMassPropertiesOverride.mMass = 10.0f;
					mBodyInterface.CreateAndAddBody(bcs, EActivation.DontActivate);
				}
			}

			{
				// Dynamic block on a static step (to test pushing block on stairs)
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 0.15f, 0.5f)), new RVec3(10.0f, 0.15f, 0.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
				BodyCreationSettings bcs = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.5f)), new RVec3(10.0f, 0.8f, 0.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				bcs.mMassPropertiesOverride.mMass = 10.0f;
				mBodyInterface.CreateAndAddBody(bcs, EActivation.DontActivate);
			}

			{
				// Dynamic spheres to test player pushing stuff you can step on
				float h = 0.0f;
				for (int y = 0; y < 3; ++y)
				{
					float r = 0.4f - 0.1f * y;
					h += r;
					BodyCreationSettings bcs = new BodyCreationSettings(new SphereShape(r), new RVec3(15.0f, h, 0.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
					h += r;
					bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
					bcs.mMassPropertiesOverride.mMass = 10.0f;
					mBodyInterface.CreateAndAddBody(bcs, EActivation.DontActivate);
				}
			}

			{
				// A seesaw to test character gravity
				BodyID b1 = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(1.0f, 0.2f, 0.05f)), new RVec3(20.0f, 0.2f, 0.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
				BodyCreationSettings bcs = new BodyCreationSettings(new BoxShape(new Vec3(1.0f, 0.05f, 5.0f)), new RVec3(20.0f, 0.45f, 0.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				bcs.mMassPropertiesOverride.mMass = 10.0f;
				BodyID b2 = mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);

				// Connect the parts with a hinge
				HingeConstraintSettings hinge = new HingeConstraintSettings();
				hinge.mPoint1 = hinge.mPoint2 = new RVec3(20.0f, 0.4f, 0.0f);
				hinge.mHingeAxis1 = hinge.mHingeAxis2 = Vec3.sAxisX();
				mPhysicsSystem.AddConstraint(mBodyInterface.CreateConstraint(hinge, b1, b2));
			}

			{
				// A board above the character to crouch and jump up against
				float h = 0.5f * cCharacterHeightCrouching + cCharacterRadiusCrouching + 0.1f;
				for (int x = 0; x < 2; ++x)
					mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(1.0f, h, 0.05f)), new RVec3(25.0f, h, x == 0? -0.95f : 0.95f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
				BodyCreationSettings bcs = new BodyCreationSettings(new BoxShape(new Vec3(1.0f, 0.05f, 1.0f)), new RVec3(25.0f, 2.0f * h + 0.05f, 0.0f), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				bcs.mMassPropertiesOverride.mMass = 10.0f;
				mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate);
			}

			{
				// A floating static block
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.5f)), new RVec3(30.0f, 1.5f, 0.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
			}

			{
				// Create ramp
				BodyCreationSettings ramp = new BodyCreationSettings(new BoxShape(new Vec3(4.0f, 0.1f, 3.0f)), cRampPosition, cRampOrientation, EMotionType.Static, Layers.NON_MOVING);
				mBodyInterface.CreateAndAddBody(ramp, EActivation.DontActivate);

				// Create blocks on ramp
				Shape block = new BoxShape(Vec3.sReplicate(0.5f));
				BodyCreationSettings bcs = new BodyCreationSettings(block, cRampBlocksStart, cRampOrientation, EMotionType.Dynamic, Layers.MOVING);
				bcs.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				bcs.mMassPropertiesOverride.mMass = 10.0f;
				for (int i = 0; i < 4; ++i)
				{
					mRampBlocks.Add(mBodyInterface.CreateAndAddBody(bcs, EActivation.Activate));
					bcs.mPosition += cRampBlocksDelta;
				}
			}

			// Create three funnels with walls that are too steep to climb
			Shape funnel = new BoxShape(new Vec3(0.1f, 1.0f, 1.0f));
			for (int i = 0; i < 2; ++i)
			{
				Quat rotation = Quat.sRotation(Vec3.sAxisY(), JPH_PI * i);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(funnel, new RVec3(5.0f, 0.1f, 5.0f) + rotation * new Vec3(0.2f, 0, 0), rotation * Quat.sRotation(Vec3.sAxisZ(), -DegreesToRadians(40.0f)), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
			}
			for (int i = 0; i < 3; ++i)
			{
				Quat rotation = Quat.sRotation(Vec3.sAxisY(), 2.0f / 3.0f * JPH_PI * i);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(funnel, new RVec3(7.5f, 0.1f, 5.0f) + rotation * new Vec3(0.2f, 0, 0), rotation * Quat.sRotation(Vec3.sAxisZ(), -DegreesToRadians(40.0f)), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
			}
			for (int i = 0; i < 4; ++i)
			{
				Quat rotation = Quat.sRotation(Vec3.sAxisY(), 0.5f * JPH_PI * i);
				mBodyInterface.CreateAndAddBody(new BodyCreationSettings(funnel, new RVec3(10.0f, 0.1f, 5.0f) + rotation * new Vec3(0.2f, 0, 0), rotation * Quat.sRotation(Vec3.sAxisZ(), -DegreesToRadians(40.0f)), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);
			}

			// Create mesh with a steep slope and an acute angle with triangles that face downwards
			{
				TriangleList triangles = new TriangleList();
				triangles.Add(new Triangle(new Vec3(-0.5f, 0, 0), new Vec3(0.5f, 0, 0), new Vec3(-0.5f, 1.1f, -1)));
				triangles.Add(new Triangle(new Vec3(0.5f, 0, 0), new Vec3(0.5f, 1.1f, -1), new Vec3(-0.5f, 1.1f, -1)));
				triangles.Add(new Triangle(new Vec3(-0.5f, 0, 0), new Vec3(-0.5f, 0, -1), new Vec3(0.5f, 0, 0)));
				triangles.Add(new Triangle(new Vec3(0.5f, 0, 0), new Vec3(-0.5f, 0, -1), new Vec3(0.5f, 0, -1)));

				MeshShapeSettings mesh = new MeshShapeSettings(triangles);
				BodyCreationSettings body = new BodyCreationSettings(mesh, new RVec3(12.5f, 0.5f, 4.0f), Quat.sRotation(Vec3.sAxisY(), JPH_PI), EMotionType.Static, Layers.NON_MOVING);
				mBodyInterface.CreateAndAddBody(body, EActivation.DontActivate);
			}

			// Create small bumps
			{
				BodyCreationSettings step = new BodyCreationSettings(new BoxShape(new Vec3(2.0f, 0.5f * cSmallBumpHeight, 0.5f * cSmallBumpWidth), 0.0f), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				for (int i = 0; i < 10; ++i)
				{
					step.mPosition = cSmallBumpsPosition + new Vec3(0, 0.5f * cSmallBumpHeight, cSmallBumpDelta * i);
					mBodyInterface.CreateAndAddBody(step, EActivation.DontActivate);
				}
			}

			// Create large bumps
			{
				BodyCreationSettings step = new BodyCreationSettings(new BoxShape(new Vec3(2.0f, 0.5f * cLargeBumpHeight, 0.5f * cLargeBumpWidth)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				for (int i = 0; i < 5; ++i)
				{
					step.mPosition = cLargeBumpsPosition + new Vec3(0, 0.5f * cLargeBumpHeight, cLargeBumpDelta * i);
					mBodyInterface.CreateAndAddBody(step, EActivation.DontActivate);
				}
			}

			// Create stairs
			{
				BodyCreationSettings step = new BodyCreationSettings(new BoxShape(new Vec3(2.0f, 0.5f * cStairsStepHeight, 0.5f * cStairsStepHeight)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				for (int i = 0; i < 10; ++i)
				{
					step.mPosition = cStairsPosition + new Vec3(0, cStairsStepHeight * (0.5f + i), cStairsStepHeight * i);
					mBodyInterface.CreateAndAddBody(step, EActivation.DontActivate);
				}
			}

			// A wall beside the stairs
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 2.0f, 5.0f * cStairsStepHeight)), cStairsPosition + new Vec3(-2.5f, 2.0f, 5.0f * cStairsStepHeight), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Create stairs from triangles
			{
				TriangleList triangles = new TriangleList();

				float rear_z = 10 * cStairsStepHeight;

				for (int i = 0; i < 10; ++i)
				{
					// Start of step
					Vec3 @base = new Vec3(0, cStairsStepHeight * i, cStairsStepHeight * i);

					// Left side
					Vec3 b1 = @base + new Vec3(2.0f, 0, 0);
					Vec3 s1 = b1 + new Vec3(0, cStairsStepHeight, 0);
					Vec3 p1 = s1 + new Vec3(0, 0, cStairsStepHeight);

					// Right side
					Vec3 width = new Vec3(-4.0f, 0, 0);
					Vec3 b2 = b1 + width;
					Vec3 s2 = s1 + width;
					Vec3 p2 = p1 + width;

					triangles.Add(new Triangle(s1, b1, s2));
					triangles.Add(new Triangle(b1, b2, s2));
					triangles.Add(new Triangle(s1, p2, p1));
					triangles.Add(new Triangle(s1, s2, p2));

					// Side of stairs
					Vec3 rb2 = b2; rb2.SetZ(rear_z);
					Vec3 rs2 = s2; rs2.SetZ(rear_z);

					triangles.Add(new Triangle(s2, b2, rs2));
					triangles.Add(new Triangle(rs2, b2, rb2));
				}

				MeshShapeSettings mesh = new MeshShapeSettings(triangles);
				BodyCreationSettings mesh_stairs = new BodyCreationSettings(mesh, cMeshStairsPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				mBodyInterface.CreateAndAddBody(mesh_stairs, EActivation.DontActivate);
			}

			// A wall to the side and behind the stairs
			mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(0.5f, 2.0f, 0.25f)), cStairsPosition + new Vec3(-7.5f, 2.0f, 10.0f * cStairsStepHeight + 0.25f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Create stairs with too little space between the steps
			{
				BodyCreationSettings step = new BodyCreationSettings(new BoxShape(new Vec3(2.0f, 0.5f * cNoStairsStepHeight, 0.5f * cNoStairsStepHeight)), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				for (int i = 0; i < 10; ++i)
				{
					step.mPosition = cNoStairsPosition + new Vec3(0, cNoStairsStepHeight * (0.5f + i), cNoStairsStepDelta * i);
					mBodyInterface.CreateAndAddBody(step, EActivation.DontActivate);
				}
			}

			// Create stairs with too little space between the steps consisting of triangles
			{
				TriangleList triangles = new TriangleList();

				for (int i = 0; i < 10; ++i)
				{
					// Start of step
					Vec3 @base = new Vec3(0, cStairsStepHeight * i, cNoStairsStepDelta * i);

					// Left side
					Vec3 b1 = @base - new Vec3(2.0f, 0, 0);
					Vec3 s1 = b1 + new Vec3(0, cStairsStepHeight, 0);
					Vec3 p1 = s1 + new Vec3(0, 0, cNoStairsStepDelta);

					// Right side
					Vec3 width = new Vec3(4.0f, 0, 0);
					Vec3 b2 = b1 + width;
					Vec3 s2 = s1 + width;
					Vec3 p2 = p1 + width;

					triangles.Add(new Triangle(s1, s2, b1));
					triangles.Add(new Triangle(b1, s2, b2));
					triangles.Add(new Triangle(s1, p1, p2));
					triangles.Add(new Triangle(s1, p2, s2));
				}

				MeshShapeSettings mesh = new MeshShapeSettings(triangles);
				BodyCreationSettings mesh_stairs = new BodyCreationSettings(mesh, cMeshNoStairsPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				mBodyInterface.CreateAndAddBody(mesh_stairs, EActivation.DontActivate);
			}

			// Create mesh with walls at varying angles
			{
				TriangleList triangles = new TriangleList();
				Vec3 p1 = new Vec3(0.5f * cMeshWallWidth, 0, 0);
				Vec3 h = new Vec3(0, cMeshWallHeight, 0);
				for (int i = 0; i < cMeshWallSegments; ++i)
				{
					float delta = cMeshWallStepStart + i * (cMeshWallStepEnd - cMeshWallStepStart) / (cMeshWallSegments - 1);
					Vec3 p2 = new Vec3((i & 1) != 0? 0.5f * cMeshWallWidth : -0.5f * cMeshWallWidth, 0, p1.GetZ() + delta);
					triangles.Add(new Triangle(p1, p1 + h, p2 + h));
					triangles.Add(new Triangle(p1, p2 + h, p2));
					p1 = p2;
				}

				MeshShapeSettings mesh = new MeshShapeSettings(triangles);
				BodyCreationSettings wall = new BodyCreationSettings(mesh, cMeshWallPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				mBodyInterface.CreateAndAddBody(wall, EActivation.DontActivate);
			}

			// Create a half cylinder with caps for testing contact point limit
			{
				VertexList vertices = new VertexList();
				IndexedTriangleList triangles = new IndexedTriangleList();

				// The half cylinder
				const int cPosSegments = 2;
				const int cAngleSegments = 512;
				const float cCylinderLength = 2.0f;
				for (int pos = 0; pos < cPosSegments; ++pos)
					for (int angle = 0; angle < cAngleSegments; ++angle)
					{
						uint32 start = (uint32)vertices.Count;

						float radius = cCharacterRadiusStanding + 0.05f;
						float angle_rad = (-0.5f + (float)angle / cAngleSegments) * JPH_PI;
						float s = Sin(angle_rad);
						float c = Cos(angle_rad);
						float x = cCylinderLength * (-0.5f + (float)pos / (cPosSegments - 1));
						float y = angle == 0 || angle == cAngleSegments - 1? 0.5f : (1.0f - c) * radius;
						float z = s * radius;
						vertices.Add(new Float3(x, y, z));

						if (pos > 0 && angle > 0)
						{
							triangles.Add(new IndexedTriangle(start, start - 1, start - cAngleSegments));
							triangles.Add(new IndexedTriangle(start - 1, start - cAngleSegments - 1, start - cAngleSegments));
						}
					}

				// Add end caps
				uint32 end = cAngleSegments * (cPosSegments - 1);
				for (int angle = 0; angle < cAngleSegments - 1; ++angle)
				{
					triangles.Add(new IndexedTriangle(0, (uint32)(angle + 1), (uint32)angle));
					triangles.Add(new IndexedTriangle(end, (uint32)(end + angle), (uint32)(end + angle + 1)));
				}

				MeshShapeSettings mesh = new MeshShapeSettings(vertices, triangles);
				BodyCreationSettings mesh_cylinder = new BodyCreationSettings(mesh, cHalfCylinderPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				mBodyInterface.CreateAndAddBody(mesh_cylinder, EActivation.DontActivate);
			}

			// Create a box made out of polygons (character should not get stuck behind back facing side)
			{
				VertexList vertices = [
					new Float3(-1,  1, -1),
					new Float3( 1,  1, -1),
					new Float3( 1,  1,  1),
					new Float3(-1,  1,  1),
					new Float3(-1, -1, -1),
					new Float3( 1, -1, -1),
					new Float3( 1, -1,  1),
					new Float3(-1, -1,  1)
				];

				IndexedTriangleList triangles = [
					new IndexedTriangle(0, 3, 2),
					new IndexedTriangle(0, 2, 1),
					new IndexedTriangle(4, 5, 6),
					new IndexedTriangle(4, 6, 7),
					new IndexedTriangle(0, 4, 3),
					new IndexedTriangle(3, 4, 7),
					new IndexedTriangle(2, 6, 5),
					new IndexedTriangle(2, 5, 1),
					new IndexedTriangle(3, 7, 6),
					new IndexedTriangle(3, 6, 2),
					new IndexedTriangle(0, 1, 5),
					new IndexedTriangle(0, 5, 4)
				];

				MeshShapeSettings mesh = new MeshShapeSettings(vertices, triangles);
				BodyCreationSettings box = new BodyCreationSettings(mesh, cMeshBoxPosition, Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
				mBodyInterface.CreateAndAddBody(box, EActivation.DontActivate);
			}

			// Create a sensor
			{
				BodyCreationSettings sensor = new BodyCreationSettings(new BoxShape(Vec3.sOne()), cSensorPosition, Quat.sIdentity(), EMotionType.Kinematic, Layers.SENSOR);
				sensor.mIsSensor = true;
				mSensorBody = mBodyInterface.CreateAndAddBody(sensor, EActivation.Activate);
			}

			// Create Character
			{
				CharacterSettings settings = new CharacterSettings();
				settings.mLayer = Layers.MOVING;
				settings.mShape = mStandingShape;
				settings.mSupportingVolume = new Plane(Vec3.sAxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
				mAnimatedCharacter = new Character(settings, cCharacterPosition, Quat.sIdentity(), 0, mPhysicsSystem);
				mAnimatedCharacter.AddToPhysicsSystem();
			}

			// Create CharacterVirtual
			{
				CharacterVirtualSettings settings = new CharacterVirtualSettings();
				settings.mShape = mStandingShape;
				settings.mSupportingVolume = new Plane(Vec3.sAxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
				mAnimatedCharacterVirtual = new CharacterVirtual(settings, cCharacterVirtualPosition, Quat.sIdentity(), 0, mPhysicsSystem);
				mAnimatedCharacterVirtual.SetCharacterVsCharacterCollision(mCharacterVsCharacterCollision);
				mCharacterVsCharacterCollision.Add(mAnimatedCharacterVirtual);
			}

			// Create CharacterVirtual with inner rigid body
			{
				CharacterVirtualSettings settings = new CharacterVirtualSettings();
				settings.mShape = mStandingShape;
				settings.mInnerBodyShape = mInnerStandingShape;
				settings.mSupportingVolume = new Plane(Vec3.sAxisY(), -cCharacterRadiusStanding); // Accept contacts that touch the lower sphere of the capsule
				mAnimatedCharacterVirtualWithInnerBody = new CharacterVirtual(settings, cCharacterVirtualWithInnerBodyPosition, Quat.sIdentity(), 0, mPhysicsSystem);
				mAnimatedCharacterVirtualWithInnerBody.SetCharacterVsCharacterCollision(mCharacterVsCharacterCollision);
				mCharacterVsCharacterCollision.Add(mAnimatedCharacterVirtualWithInnerBody);
			}

			// Create corners and slopes that used to make CharacterVirtual jitter (see also the TestJumpIntoCorner, TestWalkIntoCornerOnSlope and TestWalkUpSlopeIntoWall unit tests).
			// Each configuration is a single shape so that it can be moved as a whole. We create a static and a moving version of each.
			// In local space the character should approach them from +X, the shapes are rotated so that they open towards the player starting position.
			{
				// Add two vertical walls that meet at inApex with inCornerAngle between them, the corner opens towards +X
				var add_corner_walls = (TriangleList ioTriangles, Vec3Arg inApex, float inCornerAngle) =>
				{
					const float cWallLength = 3.5f;
					Vec3 bottom = inApex - new Vec3(0, 1.5f, 0), top = inApex + new Vec3(0, 3.0f, 0);
					float half_angle = 0.5f * inCornerAngle;
					Vec3 end = cWallLength * new Vec3(Cos(half_angle), 0, Sin(half_angle));
					ioTriangles.Add(new Triangle(bottom, top, end + top));
					ioTriangles.Add(new Triangle(bottom, end + top, end + bottom));
					end = end.FlipSign(1, 1, -1);
					ioTriangles.Add(new Triangle(bottom, end + top, top));
					ioTriangles.Add(new Triangle(bottom, end + bottom, end + top));
				};

				// Add a box to a compound shape. The center of the top surface of the box is at inTopCenter and the box is rotated by inRotation.
				var add_slab = (StaticCompoundShapeSettings ioCompound, Vec3Arg inTopCenter, QuatArg inRotation, float inHalfLength, float inHalfWidth) =>
				{
					const float cHalfThickness = 0.15f;
					ioCompound.AddShape(inTopCenter - cHalfThickness * (inRotation * Vec3.sAxisY()), inRotation, new BoxShape(new Vec3(inHalfLength, cHalfThickness, inHalfWidth), 0.0f));
				};

				// Create a static and a moving body for a compound shape (plus optional walls), inHeight is the height at which to place the bodies
				int index = 0;
				var create_bodies = (StaticCompoundShapeSettings ioCompound, TriangleList inWalls, float inHeight) =>
				{
					if (!(inWalls.Count == 0))
						ioCompound.AddShape(Vec3.sZero(), Quat.sIdentity(), new MeshShapeSettings(inWalls).Create().Get());
					Shape shape = ioCompound.Create().Get();

					Vec3 offset = (float)index++ * cCornersDelta + new Vec3(0, inHeight, 0);
					mBodyInterface.CreateAndAddBody(new BodyCreationSettings(shape, cCornersPosition + offset, cCornersOrientation, EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

					// Create the moving version at the position it will have at time 0
					RVec3 position = cMovingCornersPosition + offset;
					BodyCreationSettings moving = new BodyCreationSettings(shape, position + new Vec3(0, 0, 2.0f), cCornersOrientation, EMotionType.Kinematic, Layers.MOVING);
					moving.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided; // Mesh shapes have no mass properties
					moving.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(Vec3.sReplicate(5.0f), 1000.0f);
					mMovingCorners.Add(new MovingCorner { mBodyID = mBodyInterface.CreateAndAddBody(moving, EActivation.Activate), mPosition = position });
				};

				// Walk up a 10 degree slope into a 135 degree corner
				{
					float slope = DegreesToRadians(10.0f);
					Quat rotation = Quat.sRotation(Vec3.sAxisZ(), -slope);
					StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
					add_slab(compound, rotation * new Vec3(1.5f, 0, 0), rotation, 2.5f, 3.0f);
					TriangleList walls = new TriangleList();
					add_corner_walls(walls, Vec3.sZero(), DegreesToRadians(135.0f));
					create_bodies(compound, walls, 4.0f * Sin(slope) + 0.5f);
				}

				// Walk up a 10 degree slope into a wall at an angle so that the character slides along the wall
				{
					float slope = DegreesToRadians(10.0f);
					Quat rotation = Quat.sRotation(Vec3.sAxisZ(), -slope);
					StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
					add_slab(compound, rotation * new Vec3(1.5f, 0, 0), rotation, 2.5f, 3.0f);
					TriangleList walls = new TriangleList();
					add_corner_walls(walls, Vec3.sZero(), JPH_PI);
					create_bodies(compound, walls, 4.0f * Sin(slope) + 0.5f);
				}

				// Steep pocket: Walk up a 30 degree ramp that turns into a 70 degree slope inside a 120 degree corner
				{
					float ramp = DegreesToRadians(30.0f), steep = DegreesToRadians(70.0f);
					Quat ramp_rotation = Quat.sRotation(Vec3.sAxisZ(), -ramp);
					Quat steep_rotation = Quat.sRotation(Vec3.sAxisZ(), -steep);
					StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
					add_slab(compound, ramp_rotation * new Vec3(1.0f, 0, 0), ramp_rotation, 2.0f, 2.5f);
					Vec3 steep_start = new Vec3(-0.3f, Tan(ramp) * 0.3f, 0);
					add_slab(compound, steep_start + steep_rotation * new Vec3(-1.2f, 0, 0), steep_rotation, 1.5f, 1.5f);
					TriangleList walls = new TriangleList();
					add_corner_walls(walls, new Vec3(-1.0f, 0, 0), DegreesToRadians(120.0f));
					create_bodies(compound, walls, 3.0f * Sin(ramp) + 0.5f);
				}

				// Steep V: Walk up a valley formed by a 55 and a 60 degree slope, the valley rises 10 degrees towards -X
				{
					float incline = DegreesToRadians(10.0f);
					Quat tilt = Quat.sRotation(Vec3.sAxisZ(), -incline);
					StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
					foreach (float side_angle in new[] { 55.0f, -60.0f })
					{
						Quat rotation = tilt * Quat.sRotation(Vec3.sAxisX(), DegreesToRadians(side_angle));
						add_slab(compound, rotation * new Vec3(0, 0, side_angle > 0.0f? -1.45f : 1.45f), rotation, 3.0f, 1.5f);
					}
					create_bodies(compound, new TriangleList(), 3.0f * Sin(incline));
				}

				// Jump into a 130 and a 100 degree corner
				foreach (float corner_angle in new[] { 130.0f, 100.0f })
				{
					StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
					add_slab(compound, new Vec3(1.5f, 0, 0), Quat.sIdentity(), 2.5f, 3.0f);
					TriangleList walls = new TriangleList();
					add_corner_walls(walls, Vec3.sZero(), DegreesToRadians(corner_angle));
					create_bodies(compound, walls, 0.5f);
				}

				// Gondola: A narrow aisle between two benches made out of multiple segments, with pillars and a console at the far end.
				// The character can walk in from +X.
				{
					// Add a box made out of triangles that face outwards
					var add_box = (TriangleList ioTriangles, Vec3Arg inMin, Vec3Arg inMax) =>
					{
						// Port: stackalloc hoisted out of the loops
						Span<Vec3> quad = stackalloc Vec3[4];
						for (uint axis = 0; axis < 3; ++axis)
							for (int side = 0; side < 2; ++side)
							{
								// Pick the tangent axes so that u x v points out of the box
								uint u = (axis + 1) % 3, v = (axis + 2) % 3;
								if (side == 0)
									(u, v) = (v, u);
								for (int i = 0; i < 4; ++i)
								{
									Vec3 p = side == 0? inMin : inMax;
									p.SetComponent(u, i == 1 || i == 2? inMax[u] : inMin[u]);
									p.SetComponent(v, i >= 2? inMax[v] : inMin[v]);
									quad[i] = p;
								}
								ioTriangles.Add(new Triangle(quad[0], quad[1], quad[2]));
								ioTriangles.Add(new Triangle(quad[0], quad[2], quad[3]));
							}
					};

					const float cHalfLength = 3.0f;			// Gondola goes from -cHalfLength to cHalfLength along X
					const float cAisleHalfWidth = 0.5f;		// A bit wider than the character
					const float cBenchDepth = 0.5f;
					const float cBenchHeight = 0.45f;
					const float cBenchStart = -1.8f;		// Benches go from here to cHalfLength along X
					const float cBenchSegmentLength = 1.2f;
					const float cWallThickness = 0.05f;
					const float cWallHeight = 1.0f;
					const float cPillarHalfSize = 0.04f;
					const float cPillarTop = 2.2f;
					const float cBenchOuter = cAisleHalfWidth + cBenchDepth;

					TriangleList triangles = new TriangleList();

					// Floor
					add_box(triangles, new Vec3(-cHalfLength, -0.1f, -cBenchOuter - cWallThickness), new Vec3(cHalfLength, 0, cBenchOuter + cWallThickness));

					foreach (float sign in new[] { -1.0f, 1.0f })
					{
						// Benches consisting of multiple segments
						for (float x = cBenchStart; x < cHalfLength - 1.0e-3f; x += cBenchSegmentLength)
						{
							Vec3 p1 = new Vec3(x, 0, sign * cAisleHalfWidth), p2 = new Vec3(x + cBenchSegmentLength, cBenchHeight, sign * cBenchOuter);
							add_box(triangles, Vec3.sMin(p1, p2), Vec3.sMax(p1, p2));
						}

						// Side walls
						Vec3 w1 = new Vec3(-cHalfLength, 0, sign * cBenchOuter), w2 = new Vec3(cHalfLength, cWallHeight, sign * (cBenchOuter + cWallThickness));
						add_box(triangles, Vec3.sMin(w1, w2), Vec3.sMax(w1, w2));

						// Pillars on top of the side walls
						for (float x = -cHalfLength; x < cHalfLength + 1.0e-3f; x += cBenchSegmentLength)
						{
							Vec3 center = new Vec3(Clamp(x, -cHalfLength + cPillarHalfSize, cHalfLength - cPillarHalfSize), 0, sign * (cBenchOuter + 0.5f * cWallThickness));
							add_box(triangles, center + new Vec3(-cPillarHalfSize, cWallHeight, -cPillarHalfSize), center + new Vec3(cPillarHalfSize, cPillarTop, cPillarHalfSize));
						}
					}

					// Front wall
					add_box(triangles, new Vec3(-cHalfLength - cWallThickness, 0, -cBenchOuter - cWallThickness), new Vec3(-cHalfLength, cWallHeight, cBenchOuter + cWallThickness));

					// Console against the front wall
					add_box(triangles, new Vec3(-cHalfLength, 0, -0.6f), new Vec3(-cHalfLength + 0.4f, 1.0f, 0.6f));

					// Pole next to the console that goes up to the roof
					add_box(triangles, new Vec3(-cHalfLength + 0.5f, 0, -0.6f), new Vec3(-cHalfLength + 0.58f, cPillarTop, -0.52f));

					// Stool in front of the console
					add_box(triangles, new Vec3(-2.35f, 0, 0.1f), new Vec3(-2.05f, 0.6f, 0.4f));

					StaticCompoundShapeSettings compound = new StaticCompoundShapeSettings();
					create_bodies(compound, triangles, 0.5f);
				}
			}
		}
		else
		{
			// Load scene
			PhysicsScene scene = null;
			using var stream = new AssetStream(ToLower(sSceneName) + ".bof");
			if (!ObjectStreamIn.sReadObject(stream.Get(), scene))
				FatalError("Failed to load scene");
			scene.FixInvalidScales();
			foreach (BodyCreationSettings settings in scene.GetBodies())
			{
				settings.mObjectLayer = Layers.NON_MOVING;
				settings.mFriction = 0.5f;
			}
			scene.CreateBodies(mPhysicsSystem);
		}
	}

	// Process input
	public override void ProcessInput(in ProcessInputParams inParams)
	{
		// Determine controller input
		mControlInput = Vec3.sZero();
		if (inParams.mKeyboard.IsKeyPressed(EKey.Left))	mControlInput.SetZ(-1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Right))	mControlInput.SetZ(1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Up))		mControlInput.SetX(1);
		if (inParams.mKeyboard.IsKeyPressed(EKey.Down))	mControlInput.SetX(-1);
		if (mControlInput != Vec3.sZero())
			mControlInput = mControlInput.Normalized();

		// Rotate controls to align with the camera
		Vec3 cam_fwd = inParams.mCameraState.mForward;
		cam_fwd.SetY(0.0f);
		cam_fwd = cam_fwd.NormalizedOr(Vec3.sAxisX());
		Quat rotation = Quat.sFromTo(Vec3.sAxisX(), cam_fwd);
		mControlInput = rotation * mControlInput;

		// Check actions
		mJump = inParams.mKeyboard.IsKeyPressedAndTriggered(EKey.RControl, mWasJump);
		mSwitchStance = inParams.mKeyboard.IsKeyPressedAndTriggered(EKey.RShift, mWasSwitchStance);
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		// Update scene time
		mTime += inParams.mDeltaTime;

		// Update camera pivot
		mCameraPivot = GetCharacterPosition();

		// Animate bodies
		if (!mRotatingBody.IsInvalid())
			mBodyInterface.MoveKinematic(mRotatingBody, cRotatingPosition, Quat.sRotation(Vec3.sAxisY(), JPH_PI * Sin(mTime)), inParams.mDeltaTime);
		if (!mRotatingWallBody.IsInvalid())
			mBodyInterface.MoveKinematic(mRotatingWallBody, cRotatingWallPosition, Quat.sRotation(Vec3.sAxisY(), JPH_PI * Sin(mTime)), inParams.mDeltaTime);
		if (!mRotatingAndTranslatingBody.IsInvalid())
			mBodyInterface.MoveKinematic(mRotatingAndTranslatingBody, cRotatingAndTranslatingPosition + 5.0f * new Vec3(Sin(JPH_PI * mTime), 0, Cos(JPH_PI * mTime)), Quat.sRotation(Vec3.sAxisY(), JPH_PI * Sin(mTime)), inParams.mDeltaTime);
		if (!mHorizontallyMovingBody.IsInvalid())
			mBodyInterface.MoveKinematic(mHorizontallyMovingBody, cHorizontallyMovingPosition + new Vec3(3.0f * Sin(mTime), 0, 0), cHorizontallyMovingOrientation, inParams.mDeltaTime);
		if (!mSmoothVerticallyMovingBody.IsInvalid())
			mBodyInterface.MoveKinematic(mSmoothVerticallyMovingBody, cSmoothVerticallyMovingPosition + new Vec3(0, 1.75f * Sin(mTime), 0), cSmoothVerticallyMovingOrientation, inParams.mDeltaTime);
		if (!mReversingVerticallyMovingBody.IsInvalid())
		{
			RVec3 pos = mBodyInterface.GetPosition(mReversingVerticallyMovingBody);
			if (pos.GetY() < cReversingVerticallyMovingPosition.GetY())
				mReversingVerticallyMovingVelocity = 1.0f;
			else if (pos.GetY() > cReversingVerticallyMovingPosition.GetY() + 5.0f)
				mReversingVerticallyMovingVelocity = -1.0f;
			mBodyInterface.MoveKinematic(mReversingVerticallyMovingBody, pos + new Vec3(0, mReversingVerticallyMovingVelocity * 3.0f * inParams.mDeltaTime, 0), cReversingVerticallyMovingOrientation, inParams.mDeltaTime);
		}
		foreach (MovingCorner corner in mMovingCorners)
			mBodyInterface.MoveKinematic(corner.mBodyID, corner.mPosition + 2.0f * new Vec3(Sin(0.25f * JPH_PI * mTime), 1.0f - Cos(0.1f * JPH_PI * mTime), Cos(0.25f * JPH_PI * mTime)), Quat.sRotation(Vec3.sAxisY(), 0.25f * JPH_PI * Sin(mTime)) * cCornersOrientation, inParams.mDeltaTime);

		// Animate character
		if (mAnimatedCharacter != null)
			mAnimatedCharacter.SetLinearVelocity(Sin(mTime) * cCharacterVelocity);

		// Animate character virtual
		foreach (CharacterVirtual character in new[] { mAnimatedCharacterVirtual, mAnimatedCharacterVirtualWithInnerBody })
			if (character != null)
			{
				// Draw the character
				DrawPaddedCharacter(character.GetShape(), character.GetCharacterPadding(), character.GetCenterOfMassTransform());

				// Update velocity and apply gravity
				Vec3 velocity;
				if (character.GetGroundState() == CharacterVirtual.EGroundState.OnGround)
					velocity = Vec3.sZero();
				else
					velocity = character.GetLinearVelocity() * mAnimatedCharacter.GetUp() + mPhysicsSystem.GetGravity() * inParams.mDeltaTime;
				velocity += Sin(mTime) * cCharacterVelocity;
				character.SetLinearVelocity(velocity);

				// Move character
				CharacterVirtual.ExtendedUpdateSettings update_settings = new CharacterVirtual.ExtendedUpdateSettings();
				// PORT-TODO(other): the two empty brace arguments are assumed to be a default BodyFilter and a default ShapeFilter
				character.ExtendedUpdate(inParams.mDeltaTime,
					mPhysicsSystem.GetGravity(),
					update_settings,
					mPhysicsSystem.GetDefaultBroadPhaseLayerFilter(Layers.MOVING),
					mPhysicsSystem.GetDefaultLayerFilter(Layers.MOVING),
					new BodyFilter(),
					new ShapeFilter(),
					mTempAllocator);
			}

		// Reset ramp blocks
		mRampBlocksTimeLeft -= inParams.mDeltaTime;
		if (mRampBlocksTimeLeft < 0.0f)
		{
			for (size_t i = 0; i < (size_t)mRampBlocks.Count; ++i)
			{
				mBodyInterface.SetPositionAndRotation(mRampBlocks[(int)i], cRampBlocksStart + (float)i * cRampBlocksDelta, cRampOrientation, EActivation.Activate);
				mBodyInterface.SetLinearAndAngularVelocity(mRampBlocks[(int)i], Vec3.sZero(), Vec3.sZero());
			}
			mRampBlocksTimeLeft = cRampBlocksTime;
		}

		// Call handle input after new velocities have been set to avoid frame delay
		HandleInput(mControlInput, mJump, mSwitchStance, inParams.mDeltaTime);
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
		return RMat44.sTranslation(mCameraPivot + new Vec3(0, cCharacterHeightStanding + cCharacterRadiusStanding, 0) - 5.0f * fwd);
	}

	// Optional settings menu
	public override bool HasSettingsMenu() { return true; }
	// PORT-TODO(type): DebugUI is a struct kind taken by ref, but the lambdas below capture it and a ref parameter cannot be captured
	public override void CreateSettingsMenu(ref DebugUI inUI, UIElement inSubMenu)
	{
		inUI.CreateTextButton(inSubMenu, "Select Scene", () => {
			UIElement scene_name = inUI.CreateMenu();
			for (uint i = 0; i < (uint)sScenes.Length; ++i)
			{
				// Port: C++ captures i by value, so each lambda needs its own copy
				uint captured_i = i;
				inUI.CreateTextButton(scene_name, sScenes[i], () => { sSceneName = sScenes[captured_i]; RestartTest(); });
			}
			inUI.ShowMenu(scene_name);
		});

		inUI.CreateTextButton(inSubMenu, "Character Movement Settings", () => {
			UIElement movement_settings = inUI.CreateMenu();

			inUI.CreateCheckBox(movement_settings, "Control Movement During Jump", sControlMovementDuringJump, (UICheckBox.EState inState) => { sControlMovementDuringJump = inState == UICheckBox.STATE_CHECKED; });
			inUI.CreateSlider(movement_settings, "Character Speed", sCharacterSpeed, 0.1f, 10.0f, 0.1f, (float inValue) => { sCharacterSpeed = inValue; });
			inUI.CreateSlider(movement_settings, "Character Jump Speed", sJumpSpeed, 0.1f, 10.0f, 0.1f, (float inValue) => { sJumpSpeed = inValue; });
			AddCharacterMovementSettings(ref inUI, movement_settings);
			inUI.ShowMenu(movement_settings);
		});

		inUI.CreateTextButton(inSubMenu, "Configuration Settings", () => {
			UIElement configuration_settings = inUI.CreateMenu();

			inUI.CreateComboBox(configuration_settings, "Shape Type", ["Capsule", "Cylinder", "Box", "Compound"], (int)sShapeType, (int inItem) => { sShapeType = (EType)inItem; });
			AddConfigurationSettings(ref inUI, configuration_settings);
			inUI.CreateTextButton(configuration_settings, "Accept Changes", () => { RestartTest(); });
			inUI.ShowMenu(configuration_settings);
		});
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
		inStream.Write(mRampBlocksTimeLeft);
		inStream.Write(mReversingVerticallyMovingVelocity);

		if (mAnimatedCharacterVirtual != null)
			mAnimatedCharacterVirtual.SaveState(inStream);

		if (mAnimatedCharacterVirtualWithInnerBody != null)
			mAnimatedCharacterVirtualWithInnerBody.SaveState(inStream);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(mTime);
		inStream.Read(mRampBlocksTimeLeft);
		inStream.Read(mReversingVerticallyMovingVelocity);

		if (mAnimatedCharacterVirtual != null)
			mAnimatedCharacterVirtual.RestoreState(inStream);

		if (mAnimatedCharacterVirtualWithInnerBody != null)
			mAnimatedCharacterVirtualWithInnerBody.RestoreState(inStream);
	}

	// Saving / restoring controller input state for replay
	public override void SaveInputState(StateRecorder inStream)
	{
		inStream.Write(mControlInput);
		inStream.Write(mJump);
		inStream.Write(mSwitchStance);
	}

	public override void RestoreInputState(StateRecorder inStream)
	{
		inStream.Read(mControlInput);
		inStream.Read(mJump);
		inStream.Read(mSwitchStance);
	}

	// Get position of the character
	protected abstract RVec3 GetCharacterPosition();

	// Handle user input to the character
	protected abstract void HandleInput(Vec3Arg inMovementDirection, bool inJump, bool inSwitchStance, float inDeltaTime);

	// Draw the character state
	protected void DrawCharacterState(CharacterBase inCharacter, RMat44Arg inCharacterTransform, Vec3Arg inCharacterVelocity)
	{
		// Draw current location
		// Drawing prior to update since the physics system state is also that prior to the simulation step (so that all detected collisions etc. make sense)
		mDebugRenderer.DrawCoordinateSystem(inCharacterTransform, 0.1f);

		// Draw the state of the ground contact
		CharacterBase.EGroundState ground_state = inCharacter.GetGroundState();
		if (ground_state != CharacterBase.EGroundState.InAir)
		{
			RVec3 ground_position = inCharacter.GetGroundPosition();
			Vec3 ground_normal = inCharacter.GetGroundNormal();
			Vec3 ground_velocity = inCharacter.GetGroundVelocity();

			// Draw ground position
			mDebugRenderer.DrawMarker(ground_position, Color.sRed, 0.1f);
			mDebugRenderer.DrawArrow(ground_position, ground_position + 2.0f * ground_normal, Color.sGreen, 0.1f);

			// Draw ground velocity
			if (!ground_velocity.IsNearZero())
				mDebugRenderer.DrawArrow(ground_position, ground_position + ground_velocity, Color.sBlue, 0.1f);
		}

		// Draw provided character velocity
		if (!inCharacterVelocity.IsNearZero())
			mDebugRenderer.DrawArrow(inCharacterTransform.GetTranslation(), inCharacterTransform.GetTranslation() + inCharacterVelocity, Color.sYellow, 0.1f);

		// Draw text info
		PhysicsMaterial ground_material = inCharacter.GetGroundMaterial();
		Vec3 horizontal_velocity = inCharacterVelocity;
		horizontal_velocity.SetY(0);
		Color color = horizontal_velocity.Length() > 1.01f * sCharacterSpeed? Color.sRed : Color.sWhite;
		mDebugRenderer.DrawText3D(inCharacterTransform.GetTranslation(), StringFormat(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"State: {CharacterBase.sToString(ground_state)}\nMat: {ground_material.GetDebugName()}\nHorizontal Vel: {(double)horizontal_velocity.Length():F1} m/s\nVertical Vel: {(double)inCharacterVelocity.GetY():F1} m/s")), color, 0.25f);
	}

	// Add character movement settings
	protected virtual void AddCharacterMovementSettings(ref DebugUI inUI, UIElement inSubMenu) { /* Nothing by default */ }

	// Add test configuration settings
	protected virtual void AddConfigurationSettings(ref DebugUI inUI, UIElement inSubMenu) { /* Nothing by default */ }

	// Draw the character + padding
	protected void DrawPaddedCharacter(Shape inShape, float inPadding, RMat44Arg inCenterOfMass)
	{
		if (inShape.GetSubType() == EShapeSubType.Capsule)
		{
			CapsuleShape capsule = (CapsuleShape)inShape;
			mDebugRenderer.DrawCapsule(inCenterOfMass, capsule.GetHalfHeightOfCylinder(), capsule.GetRadius() + inPadding, Color.sGrey, DebugRenderer.ECastShadow.Off, DebugRenderer.EDrawMode.Wireframe);
		}
		else if (inShape.GetSubType() == EShapeSubType.Cylinder)
		{
			// Not correct as the edges should be rounded
			CylinderShape cylinder = (CylinderShape)inShape;
			mDebugRenderer.DrawCylinder(inCenterOfMass, cylinder.GetHalfHeight() + inPadding, cylinder.GetRadius() + inPadding, Color.sGrey, DebugRenderer.ECastShadow.Off, DebugRenderer.EDrawMode.Wireframe);
		}
		else if (inShape.GetSubType() == EShapeSubType.Box)
		{
			// Not correct as the edges should be rounded
			BoxShape box = (BoxShape)inShape;
			AABox bounds = box.GetLocalBounds();
			bounds.ExpandBy(Vec3.sReplicate(inPadding));
			mDebugRenderer.DrawWireBox(inCenterOfMass, bounds, Color.sGrey);
		}
		else if (inShape.GetSubType() == EShapeSubType.RotatedTranslated)
		{
			RotatedTranslatedShape rt = (RotatedTranslatedShape)inShape;
			DrawPaddedCharacter(rt.GetInnerShape(), inPadding, inCenterOfMass);
		}
		else if (inShape.GetType() == EShapeType.Compound)
		{
			CompoundShape compound = (CompoundShape)inShape;
			foreach (CompoundShape.SubShape sub_shape in compound.GetSubShapes())
				DrawPaddedCharacter(sub_shape.mShape, inPadding, inCenterOfMass * sub_shape.GetLocalTransformNoScale(Vec3.sOne()));
		}
	}

	// Character size
	protected const float cCharacterHeightStanding = 1.35f;
	protected const float cCharacterRadiusStanding = 0.3f;
	protected const float cCharacterHeightCrouching = 0.8f;
	protected const float cCharacterRadiusCrouching = 0.3f;
	protected const float cInnerShapeFraction = 0.9f;

	// Character movement properties
	/// <summary>
	/// If false the character cannot change movement direction in mid air
	/// </summary>
	protected static bool sControlMovementDuringJump = true;
	protected static float sCharacterSpeed = 6.0f;
	protected static float sJumpSpeed = 4.0f;

	// The different stances for the character
	protected Shape mStandingShape;
	protected Shape mCrouchingShape;
	protected Shape mInnerCrouchingShape;
	protected Shape mInnerStandingShape;

	// List of boxes on ramp
	protected List<BodyID> mRampBlocks = new List<BodyID>();
	protected float mRampBlocksTimeLeft = 0.0f;

	// Conveyor belt body
	protected BodyID mConveyorBeltBody = new BodyID();

	// Sensor body
	protected BodyID mSensorBody = new BodyID();

	// List of active characters in the scene so they can collide
	protected CharacterVsCharacterCollisionSimple mCharacterVsCharacterCollision = new CharacterVsCharacterCollisionSimple();

	// Shape types
	protected enum EType
	{
		Capsule,
		Cylinder,
		Box,
		Compound
	}

	// Character shape type
	protected static EType sShapeType = EType.Capsule;

	// List of possible scene names
	private static readonly string[] sScenes =
	{
		"PerlinMesh",
		"PerlinHeightField",
		"ObstacleCourse",
		"InitiallyIntersecting",
		"InitiallyIntersecting2",
		"Terrain1",
		"Terrain2",
	};

	// Filename of animation to load for this test
	private static string sSceneName = "ObstacleCourse";

	// Scene time (for moving bodies)
	private float mTime = 0.0f;

	// The camera pivot, recorded before the physics update to align with the drawn world
	private RVec3 mCameraPivot = RVec3.sZero();

	// Moving bodies
	private BodyID mRotatingBody = new BodyID();
	private BodyID mRotatingWallBody = new BodyID();
	private BodyID mRotatingAndTranslatingBody = new BodyID();
	private BodyID mSmoothVerticallyMovingBody = new BodyID();
	private BodyID mReversingVerticallyMovingBody = new BodyID();
	private float mReversingVerticallyMovingVelocity = 1.0f;
	private BodyID mHorizontallyMovingBody = new BodyID();

	// Corners and slopes that are hard for the character to navigate
	private struct MovingCorner
	{
		public MovingCorner() { }

		public BodyID mBodyID = new BodyID();
		public RVec3 mPosition;
	}
	private List<MovingCorner> mMovingCorners = new List<MovingCorner>();

	// Moving characters
	private Character mAnimatedCharacter;
	private CharacterVirtual mAnimatedCharacterVirtual;
	private CharacterVirtual mAnimatedCharacterVirtualWithInnerBody;

	// Player input
	private Vec3 mControlInput = Vec3.sZero();
	private bool mJump = false;
	private bool mWasJump = false;
	private bool mSwitchStance = false;
	private bool mWasSwitchStance = false;

	// Scene constants
	private static readonly RVec3 cRotatingPosition = new RVec3(-5, 0.15f, 15);
	private static readonly Quat cRotatingOrientation = Quat.sIdentity();
	private static readonly RVec3 cRotatingWallPosition = new RVec3(5, 1.0f, 25.0f);
	private static readonly Quat cRotatingWallOrientation = Quat.sIdentity();
	private static readonly RVec3 cRotatingAndTranslatingPosition = new RVec3(-10, 0.15f, 27.5f);
	private static readonly Quat cRotatingAndTranslatingOrientation = Quat.sIdentity();
	private static readonly RVec3 cSmoothVerticallyMovingPosition = new RVec3(0, 2.0f, 15);
	private static readonly Quat cSmoothVerticallyMovingOrientation = Quat.sIdentity();
	private static readonly RVec3 cReversingVerticallyMovingPosition = new RVec3(0, 0.15f, 25);
	private static readonly Quat cReversingVerticallyMovingOrientation = Quat.sIdentity();
	private static readonly RVec3 cHorizontallyMovingPosition = new RVec3(5, 1, 15);
	private static readonly Quat cHorizontallyMovingOrientation = Quat.sRotation(Vec3.sAxisZ(), 0.5f * JPH_PI);
	private static readonly RVec3 cConveyorBeltPosition = new RVec3(-10, 0.15f, 15);
	private static readonly RVec3 cRampPosition = new RVec3(15, 2.2f, 15);
	private static readonly Quat cRampOrientation = Quat.sRotation(Vec3.sAxisX(), -0.25f * JPH_PI);
	private static readonly RVec3 cRampBlocksStart = cRampPosition + new Vec3(-3.0f, 3.0f, 1.5f);
	private static readonly Vec3 cRampBlocksDelta = new Vec3(2.0f, 0, 0);
	private const float cRampBlocksTime = 5.0f;
	private static readonly RVec3 cSmallBumpsPosition = new RVec3(-5.0f, 0, 2.5f);
	private const float cSmallBumpHeight = 0.05f;
	private const float cSmallBumpWidth = 0.01f;
	private const float cSmallBumpDelta = 0.5f;
	private static readonly RVec3 cLargeBumpsPosition = new RVec3(-10.0f, 0, 2.5f);
	private const float cLargeBumpHeight = 0.3f;
	private const float cLargeBumpWidth = 0.1f;
	private const float cLargeBumpDelta = 2.0f;
	private static readonly RVec3 cStairsPosition = new RVec3(-15.0f, 0, 2.5f);
	private const float cStairsStepHeight = 0.3f;
	private static readonly RVec3 cMeshStairsPosition = new RVec3(-20.0f, 0, 2.5f);
	private static readonly RVec3 cNoStairsPosition = new RVec3(-15.0f, 0, 10.0f);
	private const float cNoStairsStepHeight = 0.3f;
	private const float cNoStairsStepDelta = 0.05f;
	private static readonly RVec3 cMeshNoStairsPosition = new RVec3(-20.0f, 0, 10.0f);
	private static readonly RVec3 cMeshWallPosition = new RVec3(-25.0f, 0, -27.0f);
	private const float cMeshWallHeight = 3.0f;
	private const float cMeshWallWidth = 2.0f;
	private const float cMeshWallStepStart = 0.5f;
	private const float cMeshWallStepEnd = 4.0f;
	private const int cMeshWallSegments = 25;
	private static readonly RVec3 cHalfCylinderPosition = new RVec3(5.0f, 0, 8.0f);
	private static readonly RVec3 cMeshBoxPosition = new RVec3(30.0f, 1.5f, 5.0f);
	private static readonly RVec3 cSensorPosition = new RVec3(30, 0.9f, -5);
	private static readonly RVec3 cCornersPosition = new RVec3(-20.0f, 0, -35.0f);
	private static readonly RVec3 cMovingCornersPosition = new RVec3(-20.0f, 0, -45.0f);
	private static readonly Vec3 cCornersDelta = new Vec3(7.0f, 0, 0);
	private static readonly Quat cCornersOrientation = Quat.sRotation(Vec3.sAxisY(), -0.5f * JPH_PI);
	private static readonly RVec3 cCharacterPosition = new RVec3(-3.5f, 0, 3.0f);
	private static readonly RVec3 cCharacterVirtualPosition = new RVec3(-5.0f, 0, 3.0f);
	private static readonly RVec3 cCharacterVirtualWithInnerBodyPosition = new RVec3(-6.5f, 0, 3.0f);
	private static readonly Vec3 cCharacterVelocity = new Vec3(0, 0, 2);
}

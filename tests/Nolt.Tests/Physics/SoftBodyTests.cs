// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Linq;

namespace Nolt;

public class SoftBodyTests
{
	// using Vertex = SoftBodySharedSettings::Vertex;
	// using VertexAttributes = SoftBodySharedSettings::VertexAttributes;
	// using EBendType = SoftBodySharedSettings::EBendType;
	// using ELRAType = SoftBodySharedSettings::ELRAType;

	// Create a cloth in the XZ plane with the face normals pointing up
	private static SoftBodySharedSettings sCreateCloth(uint numX, uint numZ, float spacing, Func<uint, uint, float> invMass, in SoftBodySharedSettings.VertexAttributes attributes, SoftBodySharedSettings.EBendType bendType = SoftBodySharedSettings.EBendType.Distance)
	{
		SoftBodySharedSettings settings = new();

		// Create vertices
		Vec3 offset = new(-0.5f * spacing * (numX - 1), 0, -0.5f * spacing * (numZ - 1));
		for (uint z = 0; z < numZ; ++z)
			for (uint x = 0; x < numX; ++x)
			{
				SoftBodySharedSettings.Vertex v = new();
				(offset + spacing * new Vec3((float)x, 0, (float)z)).StoreFloat3(out v.mPosition);
				v.mInvMass = invMass(x, z);
				settings.mVertices.Add(v);
			}

		// Create faces
		var vertexIndex = (uint inX, uint inZ) => inX + inZ * numX;
		for (uint z = 0; z < numZ - 1; ++z)
			for (uint x = 0; x < numX - 1; ++x)
			{
				settings.AddFace(new SoftBodySharedSettings.Face(vertexIndex(x, z), vertexIndex(x, z + 1), vertexIndex(x + 1, z)));
				settings.AddFace(new SoftBodySharedSettings.Face(vertexIndex(x + 1, z), vertexIndex(x, z + 1), vertexIndex(x + 1, z + 1)));
			}

		// Create constraints
		settings.CreateConstraints(new ReadOnlySpan<SoftBodySharedSettings.VertexAttributes>(in attributes), bendType);

		return settings;
	}

	// Create an L shaped chain of Cosserat rods with the first vertex fixed
	private static SoftBodySharedSettings sCreateRodChain()
	{
		SoftBodySharedSettings settings = new();
		foreach (Vec3 position in new[] { new Vec3(0, 0, 0), new Vec3(0, -1, 0), new Vec3(0, -2, 0), new Vec3(1, -2, 0), new Vec3(2, -2, 0) })
		{
			SoftBodySharedSettings.Vertex v = new();
			position.StoreFloat3(out v.mPosition);
			v.mInvMass = settings.mVertices.Count == 0 ? 0.0f : 1.0f;
			settings.mVertices.Add(v);
		}

		// Note that the last rod is specified in the opposite direction
		settings.mRodStretchShearConstraints = [new(0, 1), new(1, 2), new(2, 3), new(4, 3)];
		settings.mRodBendTwistConstraints = [new(0, 1), new(1, 2), new(2, 3)];
		settings.CalculateRodProperties();
		return settings;
	}

	// Get the world space position of a vertex
	private static RVec3 sGetVertexPosition(Body body, uint index)
	{
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
		return body.GetCenterOfMassTransform() * mp.GetVertex(index).mPosition;
	}

	// Check that two sets of shared settings contain the same public data
	private static void sCheckSettingsEqual(SoftBodySharedSettings lhs, SoftBodySharedSettings rhs)
	{
		CHECK(lhs.mVertices.Count == rhs.mVertices.Count);
		for (size_t i = 0; i < (size_t)(rhs.mVertices.Count < lhs.mVertices.Count ? rhs.mVertices.Count : lhs.mVertices.Count); ++i)
		{
			CHECK(lhs.mVertices[(int)i].mPosition == rhs.mVertices[(int)i].mPosition);
			CHECK(lhs.mVertices[(int)i].mVelocity == rhs.mVertices[(int)i].mVelocity);
			CHECK(lhs.mVertices[(int)i].mInvMass == rhs.mVertices[(int)i].mInvMass);
		}

		CHECK(lhs.mFaces.Count == rhs.mFaces.Count);
		for (size_t i = 0; i < (size_t)(rhs.mFaces.Count < lhs.mFaces.Count ? rhs.mFaces.Count : lhs.mFaces.Count); ++i)
		{
			for (int j = 0; j < 3; ++j)
				CHECK(lhs.mFaces[(int)i].mVertex[j] == rhs.mFaces[(int)i].mVertex[j]);
			CHECK(lhs.mFaces[(int)i].mMaterialIndex == rhs.mFaces[(int)i].mMaterialIndex);
		}

		CHECK(lhs.mEdgeConstraints.Count == rhs.mEdgeConstraints.Count);
		for (size_t i = 0; i < (size_t)(rhs.mEdgeConstraints.Count < lhs.mEdgeConstraints.Count ? rhs.mEdgeConstraints.Count : lhs.mEdgeConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Edge l = ref CollectionsMarshal.AsSpan(lhs.mEdgeConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Edge r = ref CollectionsMarshal.AsSpan(rhs.mEdgeConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mRestLength == r.mRestLength && l.mCompliance == r.mCompliance));
		}

		CHECK(lhs.mDihedralBendConstraints.Count == rhs.mDihedralBendConstraints.Count);
		for (size_t i = 0; i < (size_t)(rhs.mDihedralBendConstraints.Count < lhs.mDihedralBendConstraints.Count ? rhs.mDihedralBendConstraints.Count : lhs.mDihedralBendConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.DihedralBend l = ref CollectionsMarshal.AsSpan(lhs.mDihedralBendConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.DihedralBend r = ref CollectionsMarshal.AsSpan(rhs.mDihedralBendConstraints)[(int)i];
			CHECK(l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mVertex[2] == r.mVertex[2] && l.mVertex[3] == r.mVertex[3]);
			CHECK((l.mCompliance == r.mCompliance && l.mInitialAngle == r.mInitialAngle));
		}

		CHECK(lhs.mVolumeConstraints.Count == rhs.mVolumeConstraints.Count);
		for (size_t i = 0; i < (size_t)(rhs.mVolumeConstraints.Count < lhs.mVolumeConstraints.Count ? rhs.mVolumeConstraints.Count : lhs.mVolumeConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Volume l = ref CollectionsMarshal.AsSpan(lhs.mVolumeConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Volume r = ref CollectionsMarshal.AsSpan(rhs.mVolumeConstraints)[(int)i];
			CHECK(l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mVertex[2] == r.mVertex[2] && l.mVertex[3] == r.mVertex[3]);
			CHECK((l.mCompliance == r.mCompliance && l.mSixRestVolume == r.mSixRestVolume));
		}

		CHECK(lhs.mSkinnedConstraints.Count == rhs.mSkinnedConstraints.Count);
		for (size_t i = 0; i < (size_t)(rhs.mSkinnedConstraints.Count < lhs.mSkinnedConstraints.Count ? rhs.mSkinnedConstraints.Count : lhs.mSkinnedConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Skinned l = ref CollectionsMarshal.AsSpan(lhs.mSkinnedConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Skinned r = ref CollectionsMarshal.AsSpan(rhs.mSkinnedConstraints)[(int)i];
			CHECK((l.mVertex == r.mVertex && l.mMaxDistance == r.mMaxDistance && l.mBackStopDistance == r.mBackStopDistance && l.mBackStopRadius == r.mBackStopRadius && l.mNormalInfo == r.mNormalInfo));
			for (uint j = 0; j < SoftBodySharedSettings.Skinned.cMaxSkinWeights; ++j)
				CHECK((l.mWeights[(int)j].mInvBindIndex == r.mWeights[(int)j].mInvBindIndex && l.mWeights[(int)j].mWeight == r.mWeights[(int)j].mWeight));
		}

		CHECK(lhs.mInvBindMatrices.Count == rhs.mInvBindMatrices.Count);
		for (size_t i = 0; i < (size_t)(rhs.mInvBindMatrices.Count < lhs.mInvBindMatrices.Count ? rhs.mInvBindMatrices.Count : lhs.mInvBindMatrices.Count); ++i)
			CHECK((lhs.mInvBindMatrices[(int)i].mJointIndex == rhs.mInvBindMatrices[(int)i].mJointIndex && lhs.mInvBindMatrices[(int)i].mInvBind == rhs.mInvBindMatrices[(int)i].mInvBind));

		CHECK(lhs.mLRAConstraints.Count == rhs.mLRAConstraints.Count);
		for (size_t i = 0; i < (size_t)(rhs.mLRAConstraints.Count < lhs.mLRAConstraints.Count ? rhs.mLRAConstraints.Count : lhs.mLRAConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.LRA l = ref CollectionsMarshal.AsSpan(lhs.mLRAConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.LRA r = ref CollectionsMarshal.AsSpan(rhs.mLRAConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mMaxDistance == r.mMaxDistance));
		}

		CHECK(lhs.mRodStretchShearConstraints.Count == rhs.mRodStretchShearConstraints.Count);
		for (size_t i = 0; i < (size_t)(rhs.mRodStretchShearConstraints.Count < lhs.mRodStretchShearConstraints.Count ? rhs.mRodStretchShearConstraints.Count : lhs.mRodStretchShearConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.RodStretchShear l = ref CollectionsMarshal.AsSpan(lhs.mRodStretchShearConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.RodStretchShear r = ref CollectionsMarshal.AsSpan(rhs.mRodStretchShearConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mLength == r.mLength && l.mInvMass == r.mInvMass && l.mCompliance == r.mCompliance && l.mBishop == r.mBishop));
		}

		CHECK(lhs.mRodBendTwistConstraints.Count == rhs.mRodBendTwistConstraints.Count);
		for (size_t i = 0; i < (size_t)(rhs.mRodBendTwistConstraints.Count < lhs.mRodBendTwistConstraints.Count ? rhs.mRodBendTwistConstraints.Count : lhs.mRodBendTwistConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.RodBendTwist l = ref CollectionsMarshal.AsSpan(lhs.mRodBendTwistConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.RodBendTwist r = ref CollectionsMarshal.AsSpan(rhs.mRodBendTwistConstraints)[(int)i];
			CHECK((l.mRod[0] == r.mRod[0] && l.mRod[1] == r.mRod[1] && l.mCompliance == r.mCompliance && l.mOmega0 == r.mOmega0));
		}

		CHECK(lhs.mMaterials.Count == rhs.mMaterials.Count);
	}

	// Create settings that use all constraint types
	private static SoftBodySharedSettings sCreateSettingsWithAllConstraintTypes()
	{
		// Create a cloth with the first row kinematic and LRA and dihedral bend constraints
		uint numX = 6, numZ = 6;
		SoftBodySharedSettings settings = sCreateCloth(numX, numZ, 0.2f, (_, z) => z == 0 ? 0.0f : 1.0f, new SoftBodySharedSettings.VertexAttributes(1.0e-4f, 1.0e-4f, 1.0e-3f, SoftBodySharedSettings.ELRAType.EuclideanDistance, 1.1f), SoftBodySharedSettings.EBendType.Dihedral);

		// Add a volume constraint
		settings.mVolumeConstraints.Add(new SoftBodySharedSettings.Volume(1, 2, numX + 1, 2 * numX + 1, 1.0e-4f));
		settings.CalculateVolumeConstraintVolumes();

		// Add skinned constraints for the last row
		settings.mInvBindMatrices.Add(new SoftBodySharedSettings.InvBind(0, Mat44.sIdentity()));
		for (uint x = 0; x < numX; ++x)
		{
			SoftBodySharedSettings.Skinned skinned = new(x + (numZ - 1) * numX, 0.1f, 0.05f, 10.0f);
			skinned.mWeights[0] = new SoftBodySharedSettings.SkinWeight(0, 1.0f);
			settings.mSkinnedConstraints.Add(skinned);
		}
		settings.CalculateSkinnedConstraintNormals();

		// Add rods along the second row
		for (uint x = 0; x < numX - 1; ++x)
		{
			settings.mRodStretchShearConstraints.Add(new SoftBodySharedSettings.RodStretchShear(x + numX, x + 1 + numX, 1.0e-4f));
			if (x > 0)
				settings.mRodBendTwistConstraints.Add(new SoftBodySharedSettings.RodBendTwist(x - 1, x, 1.0e-3f));
		}
		settings.CalculateRodProperties();

		settings.Optimize();
		return settings;
	}

	[Fact]
	public void TestBendConstraint()
	{
		// Possible values for x3
		Span<Float3> x3Values = [
			new Float3(0, 0, 1),	// forming flat plane
			new Float3(0, 0, -1),	// overlapping
			new Float3(0, 1, 0),	// 90 degrees concave
			new Float3(0, -1, 0),	// 90 degrees convex
			new Float3(0, 1, 1),	// 45 degrees concave
			new Float3(0, -1, -1)	// 135 degrees convex
		];

		foreach (Float3 x3 in x3Values)
		{
			PhysicsTestContext c = new();
			PhysicsSystem s = c.GetSystem();
			BodyInterface bi = s.GetBodyInterface();

			// Create settings
			SoftBodySharedSettings sharedSettings = new();

			/* Create two triangles with a shared edge, x3 = free, the rest is locked
			   x2
			e1/  \e3
			 /    \
			x0----x1
			 \ e0 /
			e2\  /e4
			   x3
			*/
			SoftBodySharedSettings.Vertex v = new();
			v.mPosition = new Float3(-1, 0, 0);
			v.mInvMass = 0;
			sharedSettings.mVertices.Add(v);
			v.mPosition = new Float3(1, 0, 0);
			sharedSettings.mVertices.Add(v);
			v.mPosition = new Float3(0, 0, -1);
			sharedSettings.mVertices.Add(v);
			v.mPosition = x3;
			v.mInvMass = 1;
			sharedSettings.mVertices.Add(v);

			// Create the 2 triangles
			sharedSettings.AddFace(new SoftBodySharedSettings.Face(0, 1, 2));
			sharedSettings.AddFace(new SoftBodySharedSettings.Face(0, 3, 1));

			// Create edge and dihedral constraints
			SoftBodySharedSettings.VertexAttributes va = new();
			va.mShearCompliance = FLT_MAX;
			va.mBendCompliance = 0;
			sharedSettings.CreateConstraints(new ReadOnlySpan<SoftBodySharedSettings.VertexAttributes>(in va), SoftBodySharedSettings.EBendType.Dihedral);

			// Optimize the settings
			sharedSettings.Optimize();

			// Create the soft body
			SoftBodyCreationSettings sbSettings = new(sharedSettings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
			sbSettings.mGravityFactor = 0.0f;
			sbSettings.mAllowSleeping = false;
			sbSettings.mUpdatePosition = false;
			Body body = bi.CreateSoftBody(sbSettings);
			bi.AddBody(body.GetID(), EActivation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

			// Test 4 angles to see if there are singularities (the dot product between the triangles has the same value for 2 configurations)
			foreach (float angle in new[] { 0.0f, 90.0f, 180.0f, 270.0f })
			{
				// Perturb x3
				Vec3 perturbedX3 = new(x3);
				mp.GetVertex(3).mPosition = 0.5f * (Mat44.sRotationX(DegreesToRadians(angle)) * perturbedX3);

				// Simulate
				c.Simulate(0.25f);

				// Should return to the original position
				CHECK_APPROX_EQUAL(mp.GetVertex(3).mPosition, new Vec3(x3), 1.0e-3f);
			}
		}
	}

	// Test that applying a force to a soft body and rigid body of the same mass has the same effect
	[Fact]
	public void TestApplyForce()
	{
		PhysicsTestContext c = new();
		PhysicsSystem s = c.GetSystem();
		BodyInterface bi = s.GetBodyInterface();

		// Soft body cube
		SoftBodyCreationSettings sbBoxSettings = new(SoftBodySharedSettings.sCreateCube(6, 0.2f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sbBoxSettings.mGravityFactor = 0.0f;
		sbBoxSettings.mLinearDamping = 0.0f;
		Body sbBox = bi.CreateSoftBody(sbBoxSettings);
		BodyID sbId = sbBox.GetID();
		bi.AddBody(sbId, EActivation.Activate);
		float mass = 216; // 6 * 6 * 6 * 1 kg
		CHECK_APPROX_EQUAL(sbBox.GetMotionProperties().GetInverseMass(), 1.0f / mass);

		// Rigid body cube of same size and mass
		RVec3 rbBoxPos = new(0, 2, 0);
		BodyCreationSettings rbBoxSettings = new(new BoxShape(Vec3.sReplicate(0.5f)), rbBoxPos, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		rbBoxSettings.mGravityFactor = 0.0f;
		rbBoxSettings.mLinearDamping = 0.0f;
		rbBoxSettings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		rbBoxSettings.mMassPropertiesOverride.mMass = mass;
		Body rbBox = bi.CreateBody(rbBoxSettings);
		BodyID rbId = rbBox.GetID();
		bi.AddBody(rbId, EActivation.Activate);

		// Simulate for 3 seconds while applying the same force
		int numSteps = 180;
		Vec3 force = new(10000.0f, 0, 0);
		for (int i = 0; i < numSteps; ++i)
		{
			bi.AddForce(sbId, force, EActivation.Activate);
			bi.AddForce(rbId, force, EActivation.Activate);
			c.SimulateSingleStep();
		}

		// Check that the rigid body moved as expected
		float totalTime = numSteps * c.GetStepDeltaTime();
		Vec3 acceleration = force / mass;
		RVec3 expectedPos = c.PredictPosition(rbBoxPos, Vec3.sZero(), acceleration, totalTime);
		CHECK_APPROX_EQUAL(rbBox.GetPosition(), expectedPos);
		Vec3 expectedVel = acceleration * totalTime;
		CHECK_APPROX_EQUAL(rbBox.GetLinearVelocity(), expectedVel, 1.0e-3f);
		CHECK_APPROX_EQUAL(rbBox.GetAngularVelocity(), Vec3.sZero());

		// Check that the soft body moved within 1% of that
		RVec3 expectedPosSB = expectedPos - rbBoxPos;
		CHECK_APPROX_EQUAL(sbBox.GetPosition(), expectedPosSB, 0.01f * expectedPosSB.Length());
		CHECK_APPROX_EQUAL(sbBox.GetLinearVelocity(), expectedVel, 2.0e-3f);
		CHECK_APPROX_EQUAL(sbBox.GetAngularVelocity(), Vec3.sZero(), 0.01f);
	}

	// Test that a rigid body sphere with high speed tunnels through a soft body cube when using discrete motion quality,
	// but collides and transfers momentum correctly when using linear cast motion quality. Test that we can affect
	// this behavior with the soft body contact listener.
	private enum Test
	{
		NoContactListener,
		WithContactListener,
		WithRejectingContactListener
	}

	[Fact]
	public void TestLinearCastSphereVsSoftBody()
	{
		float deltaTime = 1.0f / 60.0f;
		float sphereMass = 200.0f;
		float softBodyMass = 6.0f * 6.0f * 6.0f; // * 1 kg

		// Sphere starts at x = 2 and moves by -5 in one time step, towards the soft body cube at the origin (spans [-0.5, 0.5])
		// Velocity is high enough to tunnel through the cube in one simulation step
		RVec3 sphereStartPos = new(2.0f, 0, 0);
		Vec3 sphereVelocity = new(-5.0f / deltaTime, 0, 0);

		// Expensive to make, create outside of loop
		SoftBodySharedSettings cube = SoftBodySharedSettings.sCreateCube(6, 0.2f);

		foreach (Test test in new[] { Test.NoContactListener, Test.WithContactListener, Test.WithRejectingContactListener })
			foreach (EMotionQuality motionQuality in new[] { EMotionQuality.Discrete, EMotionQuality.LinearCast })
			{
				PhysicsTestContext c = new(deltaTime, 1);
				c.ZeroGravity();
				BodyInterface bi = c.GetBodyInterface();

				// Create rigid body sphere approaching the cube
				BodyCreationSettings sphereSettings = new(new SphereShape(1.0f), sphereStartPos, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				sphereSettings.mMotionQuality = motionQuality;
				sphereSettings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				sphereSettings.mMassPropertiesOverride.mMass = sphereMass;
				sphereSettings.mLinearVelocity = sphereVelocity;
				sphereSettings.mLinearDamping = 0.0f;
				Body sphere = c.CreateBody(sphereSettings, EActivation.Activate);
				CHECK_APPROX_EQUAL(sphere.GetMotionProperties().GetInverseMass(), 1.0f / sphereMass);

				// Create soft body cube at origin (size 1 with 5 subdivisions)
				SoftBodyCreationSettings sbSettings = new(cube, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
				Body softBody = bi.CreateSoftBody(sbSettings);
				bi.AddBody(softBody.GetID(), EActivation.Activate);
				CHECK_APPROX_EQUAL(softBody.GetMotionProperties().GetInverseMass(), 1.0f / softBodyMass);

				LoggingContactListener listener = new();
				c.GetSystem().SetContactListener(listener);

				// Optionally install a soft body contact listener
				LoggingSoftBodyContactListener softBodyListener = new();
				if (test != Test.NoContactListener)
					c.GetSystem().SetSoftBodyContactListener(softBodyListener);
				if (test == Test.WithRejectingContactListener)
					softBodyListener.SetValidateValueToReturn(SoftBodyValidateResult.RejectContact);

				// Simulate one step
				c.SimulateSingleStep();

				// We shouldn't be receiving any contacts on the normal contact listener
				CHECK(listener.GetEntryCount() == 0);

				if (motionQuality == EMotionQuality.Discrete || test == Test.WithRejectingContactListener)
				{
					// With discrete motion  quality / rejected contacts the sphere should have tunneled through the soft body without any collision
					CHECK_APPROX_EQUAL(sphere.GetPosition(), sphereStartPos + deltaTime * sphereVelocity);
					CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), sphereVelocity);
					CHECK(softBody.GetLinearVelocity() == Vec3.sZero());

					// No contacts should have been detected
					if (motionQuality == EMotionQuality.Discrete)
						CHECK(softBodyListener.GetEntryCount() == 0);
					else
					{
						CHECK(softBodyListener.Contains(LoggingSoftBodyContactListener.EType.Validate, softBody.GetID(), sphere.GetID())); // Should have gotten a validate that we rejected
						CHECK(!softBodyListener.Contains(LoggingSoftBodyContactListener.EType.Add, softBody.GetID(), sphere.GetID()));
					}
				}
				else // LinearCast
				{
					// With linear cast motion quality the sphere should have collided with the soft body and stopped there (we do time stealing)
					CHECK_APPROX_EQUAL(sphere.GetPosition(), new RVec3(1.5f, 0, 0), 1.001f * c.GetSystem().GetPhysicsSettings().mPenetrationSlop);

					// The soft body should have gained velocity in the direction the sphere was traveling
					CHECK(softBody.GetLinearVelocity().GetX() < 0.0f);

					// Check that momentum is conserved (GetLinearVelocity returns the center of mass velocity of the soft body)
					// Note that because we apply the collision impulse to a face, some rotational velocity will be introduced and we lose some linear momentum
					float initialMomentum = sphereMass * sphereVelocity.GetX();
					float finalMomentum = sphereMass * sphere.GetLinearVelocity().GetX() + softBodyMass * softBody.GetLinearVelocity().GetX();
					CHECK_APPROX_EQUAL(finalMomentum, initialMomentum, 0.05f * MathF.Abs(initialMomentum));

					if (test == Test.NoContactListener)
						CHECK(softBodyListener.GetEntryCount() == 0);
					else
					{
						// We should have received one contact for the soft body
						CHECK(softBodyListener.Contains(LoggingSoftBodyContactListener.EType.Validate, softBody.GetID(), sphere.GetID()));
						CHECK(softBodyListener.Contains(LoggingSoftBodyContactListener.EType.Add, softBody.GetID(), sphere.GetID()));
					}
				}
			}
	}

	// Test that long range attachment constraints are created correctly and limit the stretch of a cloth
	private const uint TestLRAConstraints_cNumX = 5;
	private const uint TestLRAConstraints_cNumZ = 10;

	[Fact]
	public void TestLRAConstraints()
	{
		float spacing = 0.1f;
		var invMass = (uint _, uint z) => z == 0 ? 0.0f : 1.0f;
		var vertexIndex = (uint inX, uint z) => inX + z * TestLRAConstraints_cNumX;

		// Simulate a hanging cloth and return the biggest distance between the top and bottom row
		Func<SoftBodySharedSettings, float> simulate = (inSettings) =>
		{
			PhysicsTestContext c = new();
			SoftBodyCreationSettings sbSettings = new(inSettings, RVec3.sZero(), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), Layers.MOVING);
			sbSettings.mAllowSleeping = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(body.GetID(), EActivation.Activate);
			c.Simulate(2.0f);

			// Check that the LRA constraints are satisfied
			foreach (SoftBodySharedSettings.LRA lra in inSettings.mLRAConstraints)
			{
				float distance = (float)(sGetVertexPosition(body, lra.mVertex[1]) - sGetVertexPosition(body, lra.mVertex[0])).Length();
				CHECK(distance <= lra.mMaxDistance * 1.001f);
			}

			float maxDistance = 0.0f;
			for (uint x = 0; x < TestLRAConstraints_cNumX; ++x)
				maxDistance = (maxDistance < (float)(sGetVertexPosition(body, vertexIndex(x, TestLRAConstraints_cNumZ - 1)) - sGetVertexPosition(body, vertexIndex(x, 0))).Length() ? (float)(sGetVertexPosition(body, vertexIndex(x, TestLRAConstraints_cNumZ - 1)) - sGetVertexPosition(body, vertexIndex(x, 0))).Length() : maxDistance);
			return maxDistance;
		};

		// Without LRA constraints, a very stretchy cloth should stretch a lot
		float restLength = spacing * (TestLRAConstraints_cNumZ - 1);
		{
			SoftBodySharedSettings settings = sCreateCloth(TestLRAConstraints_cNumX, TestLRAConstraints_cNumZ, spacing, invMass, new SoftBodySharedSettings.VertexAttributes(1.0e-2f, 1.0e-2f, FLT_MAX, SoftBodySharedSettings.ELRAType.None), SoftBodySharedSettings.EBendType.None);
			CHECK(settings.mLRAConstraints.Count == 0);
			settings.Optimize();
			CHECK(simulate(settings) > 1.5f * restLength);
		}

		foreach (SoftBodySharedSettings.ELRAType lraType in new[] { SoftBodySharedSettings.ELRAType.EuclideanDistance, SoftBodySharedSettings.ELRAType.GeodesicDistance })
		{
			SoftBodySharedSettings settings = sCreateCloth(TestLRAConstraints_cNumX, TestLRAConstraints_cNumZ, spacing, invMass, new SoftBodySharedSettings.VertexAttributes(1.0e-2f, 1.0e-2f, FLT_MAX, lraType), SoftBodySharedSettings.EBendType.None);

			// Each dynamic vertex should be attached to the kinematic vertex above it
			CHECK(settings.mLRAConstraints.Count == TestLRAConstraints_cNumX * (TestLRAConstraints_cNumZ - 1));
			foreach (SoftBodySharedSettings.LRA lra in settings.mLRAConstraints)
			{
				CHECK(settings.mVertices[(int)lra.mVertex[0]].mInvMass == 0.0f);
				CHECK(settings.mVertices[(int)lra.mVertex[1]].mInvMass > 0.0f);
				CHECK(lra.mVertex[0] == lra.mVertex[1] % TestLRAConstraints_cNumX);
				CHECK_APPROX_EQUAL(lra.mMaxDistance, spacing * (lra.mVertex[1] / TestLRAConstraints_cNumX), 1.0e-5f);
			}

			// Recalculate the lengths with a multiplier
			settings.CalculateLRALengths(1.1f);
			foreach (SoftBodySharedSettings.LRA lra in settings.mLRAConstraints)
				CHECK_APPROX_EQUAL(lra.mMaxDistance, 1.1f * spacing * (lra.mVertex[1] / TestLRAConstraints_cNumX), 1.0e-5f);
			settings.CalculateLRALengths();

			// With LRA constraints the cloth should not stretch beyond its rest length
			settings.Optimize();
			CHECK(simulate(settings) <= restLength * 1.001f);
		}
	}

	// Test calculating the properties of Cosserat rods and simulating them
	[Fact]
	public void TestCosseratRods()
	{
		SoftBodySharedSettings settings = sCreateRodChain();

		// The last rod should have been flipped so that it points in the same direction as the previous rod
		List<SoftBodySharedSettings.RodStretchShear> rods = settings.mRodStretchShearConstraints;
		CHECK(rods[3].mVertex[0] == 3);
		CHECK(rods[3].mVertex[1] == 4);

		foreach (SoftBodySharedSettings.RodStretchShear r in rods)
		{
			// Check that the length and inverse mass are correct
			CHECK_APPROX_EQUAL(r.mLength, 1.0f);
			CHECK(r.mInvMass == (settings.mVertices[(int)r.mVertex[1]].mInvMass < settings.mVertices[(int)r.mVertex[0]].mInvMass ? settings.mVertices[(int)r.mVertex[1]].mInvMass : settings.mVertices[(int)r.mVertex[0]].mInvMass));

			// The Bishop frame Z axis should point along the rod
			Vec3 tangent = (new Vec3(settings.mVertices[(int)r.mVertex[1]].mPosition) - new Vec3(settings.mVertices[(int)r.mVertex[0]].mPosition)).Normalized();
			CHECK(r.mBishop.IsNormalized());
			CHECK_APPROX_EQUAL(r.mBishop.RotateAxisZ(), tangent, 1.0e-5f);
		}

		// The first two rods are aligned so should have the same Bishop frame
		CHECK_APPROX_EQUAL(rods[0].mBishop, rods[1].mBishop, 1.0e-5f);

		// For the bent rod, the frame should be rotated around the bend axis, so the axis perpendicular to both rods should be the same in both frames
		Vec3 bendAxis = Vec3.sAxisZ();
		CHECK_APPROX_EQUAL(rods[1].mBishop.Conjugated() * bendAxis, rods[2].mBishop.Conjugated() * bendAxis, 1.0e-5f);

		// Check the rest rotation between rods
		foreach (SoftBodySharedSettings.RodBendTwist bt in settings.mRodBendTwistConstraints)
			CHECK_APPROX_EQUAL(bt.mOmega0, (rods[(int)bt.mRod[0]].mBishop.Conjugated() * rods[(int)bt.mRod[1]].mBishop).Normalized(), 1.0e-5f);

		settings.Optimize();

		// Simulate the chain under gravity, the first rod is static because its first vertex is static
		PhysicsTestContext c = new();
		SoftBodyCreationSettings sbSettings = new(settings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sbSettings.mAllowSleeping = false;
		sbSettings.mNumIterations = 20;
		Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
		c.GetBodyInterface().AddBody(body.GetID(), EActivation.Activate);
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

		// Initial state of the rods should match the Bishop frames
		for (uint r = 0; r < rods.Count; ++r)
		{
			CHECK_APPROX_EQUAL(mp.GetRodRotation(r), rods[(int)r].mBishop);
			CHECK(mp.GetRodAngularVelocity(r) == Vec3.sZero());
		}

		c.Simulate(2.0f);

		// The bend twist constraints should prevent the chain from drooping
		CHECK_APPROX_EQUAL(sGetVertexPosition(body, 4), new RVec3(2, -2, 0), 0.1f);

		for (uint r = 0; r < rods.Count; ++r)
		{
			// Rods should keep their length
			Vec3 delta = mp.GetVertex(rods[(int)r].mVertex[1]).mPosition - mp.GetVertex(rods[(int)r].mVertex[0]).mPosition;
			CHECK_APPROX_EQUAL(delta.Length(), 1.0f, 1.0e-2f);

			// The rotation of the rod should follow the vertices
			CHECK(mp.GetRodRotation(r).RotateAxisZ().Dot(delta.Normalized()) > 0.99f);
		}

		// The bend and twist constraints should keep the shape of the chain
		CHECK_APPROX_EQUAL((mp.GetVertex(3).mPosition - mp.GetVertex(1).mPosition).Length(), MathF.Sqrt(2.0f), 0.1f);
		CHECK_APPROX_EQUAL((mp.GetVertex(4).mPosition - mp.GetVertex(2).mPosition).Length(), 2.0f, 0.1f);
	}

	// Test skinned constraints
	[Fact]
	public void TestSkinnedConstraints()
	{
		uint numX = 5, numZ = 5;
		float maxDistance = 0.1f;
		float backStopDistance = 0.05f;

		foreach (bool useBackStop in new[] { false, true })
		{
			PhysicsTestContext c = new();

			// Create a cloth with the first row kinematic
			SoftBodySharedSettings settings = sCreateCloth(numX, numZ, 0.2f, (_, z) => z == 0 ? 0.0f : 1.0f, new SoftBodySharedSettings.VertexAttributes(1.0e-3f, 1.0e-3f, FLT_MAX));

			// Skin all vertices to a single joint
			settings.mInvBindMatrices.Add(new SoftBodySharedSettings.InvBind(0, Mat44.sIdentity()));
			for (uint v = 0; v < settings.mVertices.Count; ++v)
			{
				bool kinematic = settings.mVertices[(int)v].mInvMass == 0.0f;
				SoftBodySharedSettings.Skinned skinned = new(v, kinematic ? 0.0f : maxDistance, useBackStop ? backStopDistance : FLT_MAX, 40.0f);
				skinned.mWeights[0] = new SoftBodySharedSettings.SkinWeight(0, 1.0f);
				settings.mSkinnedConstraints.Add(skinned);
			}
			settings.CalculateSkinnedConstraintNormals();
			settings.Optimize();

			// All vertices are surrounded by faces
			foreach (SoftBodySharedSettings.Skinned s in settings.mSkinnedConstraints)
				CHECK((s.mNormalInfo >> 24) > 0);

			SoftBodyCreationSettings sbSettings = new(settings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
			sbSettings.mAllowSleeping = false;
			sbSettings.mUpdatePosition = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(body.GetID(), EActivation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

			Action<Vec3Arg, bool> skin = (translation, hardSkinAll) =>
			{
				Mat44 joint = Mat44.sTranslation(translation);
				mp.SkinVertices(body.GetCenterOfMassTransform(), new ReadOnlySpan<Mat44>(in joint), hardSkinAll, c.GetTempAllocator());
			};

			// Displace the vertices and hard skin them back
			foreach (ref SoftBodyVertex v in CollectionsMarshal.AsSpan(mp.GetVertices()))
			{
				v.mPosition += new Vec3(0, 1, 0);
				v.mVelocity = new Vec3(1, 2, 3);
			}
			skin(Vec3.sZero(), true);
			for (uint v = 0; v < settings.mVertices.Count; ++v)
			{
				CHECK(mp.GetVertex(v).mPosition == new Vec3(settings.mVertices[(int)v].mPosition));
				CHECK(mp.GetVertex(v).mVelocity == Vec3.sZero());
			}

			// Let the cloth hang under gravity
			for (int i = 0; i < 60; ++i)
			{
				skin(Vec3.sZero(), false);
				c.SimulateSingleStep();
			}

			// Check that the vertices are limited by the max distance and the back stop
			float minY = FLT_MAX;
			for (uint v = 0; v < settings.mVertices.Count; ++v)
			{
				Vec3 delta = mp.GetVertex(v).mPosition - new Vec3(settings.mVertices[(int)v].mPosition);
				CHECK(delta.Length() <= maxDistance + 1.0e-3f);
				minY = (delta.GetY() < minY ? delta.GetY() : minY);
			}
			if (useBackStop)
			{
				// The back stop is a large sphere below the cloth, it should stop the vertices from moving down too much
				CHECK(minY >= -backStopDistance - 1.0e-3f);
				CHECK(minY < -0.5f * backStopDistance);
			}
			else
			{
				// Without back stop, the vertices should hang lower
				CHECK(minY < -0.9f * maxDistance);
			}

			// Move the joint up and check that the cloth follows
			Vec3 cTranslation = new(0, 1, 0);
			for (int i = 1; i <= 60; ++i)
			{
				skin(cTranslation * (i / 30.0f < 1.0f ? i / 30.0f : 1.0f), false);
				c.SimulateSingleStep();
			}
			for (uint v = 0; v < settings.mVertices.Count; ++v)
			{
				Vec3 delta = mp.GetVertex(v).mPosition - (new Vec3(settings.mVertices[(int)v].mPosition) + cTranslation);
				if (settings.mVertices[(int)v].mInvMass == 0.0f)
					CHECK_APPROX_EQUAL(delta, Vec3.sZero(), 1.0e-5f);
				else
					CHECK(delta.Length() <= maxDistance + 1.0e-3f);
			}

			// With a max distance multiplier of 0 all vertices should be hard skinned
			mp.SetSkinnedMaxDistanceMultiplier(0.0f);
			CHECK(mp.GetSkinnedMaxDistanceMultiplier() == 0.0f);
			skin(cTranslation, false);
			c.SimulateSingleStep();
			for (uint v = 0; v < settings.mVertices.Count; ++v)
				CHECK_APPROX_EQUAL(mp.GetVertex(v).mPosition, new Vec3(settings.mVertices[(int)v].mPosition) + cTranslation, 1.0e-5f);
			mp.SetSkinnedMaxDistanceMultiplier(1.0f);

			// When skin constraints are disabled, skinning only moves the kinematic vertices
			mp.SetEnableSkinConstraints(false);
			CHECK(!mp.GetEnableSkinConstraints());
			List<Vec3> positionsBefore = new();
			foreach (SoftBodyVertex v in mp.GetVertices())
				positionsBefore.Add(v.mPosition);
			Vec3 translation2 = new(0, 2, 0);
			skin(translation2, false);
			for (uint v = 0; v < settings.mVertices.Count; ++v)
				if (settings.mVertices[(int)v].mInvMass == 0.0f)
					CHECK(mp.GetVertex(v).mPosition == new Vec3(settings.mVertices[(int)v].mPosition) + translation2);
				else
					CHECK(mp.GetVertex(v).mPosition == positionsBefore[(int)v]);
		}
	}

	// Test that pressure inflates a soft body
	[Fact]
	public void TestPressure()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();

		// Create a cube without volume constraints and with soft edges
		SoftBodySharedSettings cube = SoftBodySharedSettings.sCreateCube(5, 0.25f);
		cube.mVolumeConstraints.Clear();
		foreach (ref SoftBodySharedSettings.Edge e in CollectionsMarshal.AsSpan(cube.mEdgeConstraints))
			e.mCompliance = 1.0e-4f;
		cube.Optimize();

		Body[] bodies = new Body[2];
		for (int i = 0; i < 2; ++i)
		{
			SoftBodyCreationSettings sbSettings = new(cube, new RVec3(i * 3.0f, 0, 0), Quat.sIdentity(), Layers.MOVING);
			sbSettings.mAllowSleeping = false;
			sbSettings.mPressure = i == 0 ? 0.0f : 1000.0f;
			bodies[i] = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(bodies[i].GetID(), EActivation.Activate);

			// Check initial volume
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)bodies[i].GetMotionProperties();
			CHECK_APPROX_EQUAL(mp.GetVolume(), 1.0f, 1.0e-5f);
		}

		c.Simulate(1.0f);

		// Without pressure the volume should not change, with pressure it should increase
		CHECK_APPROX_EQUAL(((SoftBodyMotionProperties)bodies[0].GetMotionProperties()).GetVolume(), 1.0f, 1.0e-3f);
		CHECK(((SoftBodyMotionProperties)bodies[1].GetMotionProperties()).GetVolume() > 1.05f);
	}

	// Test serializing shared settings
	[Fact]
	public void TestSharedSettingsSaveRestore()
	{
		SoftBodySharedSettings settings = sCreateSettingsWithAllConstraintTypes();
		CHECK(!(settings.mEdgeConstraints.Count == 0));
		CHECK(!(settings.mDihedralBendConstraints.Count == 0));
		CHECK(!(settings.mVolumeConstraints.Count == 0));
		CHECK(!(settings.mSkinnedConstraints.Count == 0));
		CHECK(!(settings.mLRAConstraints.Count == 0));
		CHECK(!(settings.mRodStretchShearConstraints.Count == 0));
		CHECK(!(settings.mRodBendTwistConstraints.Count == 0));

		// Clone should be identical
		SoftBodySharedSettings clone = settings.Clone();
		sCheckSettingsEqual(settings, clone);

		// Save / restore should be identical
		SoftBodySharedSettings restored = new();
		{
			MemoryStream data = new();
			StreamOutWrapper streamOut = new(data);
			settings.SaveBinaryState(streamOut);
			data.Position = 0;
			StreamInWrapper streamIn = new(data);
			restored.RestoreBinaryState(streamIn);
			CHECK(!streamIn.IsFailed());
		}
		sCheckSettingsEqual(settings, restored);

		// Save / restore with materials, saving the same settings twice should only store it once
		{
			PhysicsMaterial material = new();
			settings.mMaterials = [material];

			MemoryStream data = new();
			StreamOutWrapper streamOut = new(data);
			Dictionary<SoftBodySharedSettings, uint32> settingsMap = new();
			Dictionary<PhysicsMaterial, uint32> materialMap = new();
			settings.SaveWithMaterials(streamOut, settingsMap, materialMap);
			settings.SaveWithMaterials(streamOut, settingsMap, materialMap);
			CHECK(settingsMap.Count == 1);
			CHECK(materialMap.Count == 1);

			data.Position = 0;
			StreamInWrapper streamIn = new(data);
			List<SoftBodySharedSettings> idToSettings = new();
			List<PhysicsMaterial> idToMaterial = new();
			Result<SoftBodySharedSettings> result1 = SoftBodySharedSettings.sRestoreWithMaterials(streamIn, idToSettings, idToMaterial);
			CHECK(result1.IsValid());
			Result<SoftBodySharedSettings> result2 = SoftBodySharedSettings.sRestoreWithMaterials(streamIn, idToSettings, idToMaterial);
			CHECK(result2.IsValid());
			CHECK(result1.Get() == result2.Get());
			sCheckSettingsEqual(settings, result1.Get());
			CHECK(result1.Get().mMaterials.Count == 1);
			CHECK(result1.Get().mMaterials[0] != null);

			// Reading past the end should fail
			Result<SoftBodySharedSettings> result3 = SoftBodySharedSettings.sRestoreWithMaterials(streamIn, idToSettings, idToMaterial);
			CHECK(result3.HasError());
		}

		// Simulate the original and the restored settings, they should behave identically (this also checks the private data)
		List<Vec3>[] positions = [new List<Vec3>(), new List<Vec3>()];
		SoftBodySharedSettings[] toSimulate = [settings, restored];
		for (int i = 0; i < 2; ++i)
		{
			PhysicsTestContext c = new();
			SoftBodyCreationSettings sbSettings = new(toSimulate[i], RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
			sbSettings.mAllowSleeping = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(body.GetID(), EActivation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
			Mat44 joint = Mat44.sIdentity();
			mp.SkinVertices(body.GetCenterOfMassTransform(), new ReadOnlySpan<Mat44>(in joint), true, c.GetTempAllocator());
			c.Simulate(0.5f);
			foreach (SoftBodyVertex v in mp.GetVertices())
			{
				CHECK(!v.mPosition.IsNaN());
				positions[i].Add(v.mPosition);
			}
		}
		CHECK(positions[0].SequenceEqual(positions[1]));
	}

	// Test saving and restoring the state of soft bodies
	[Fact]
	public void TestSoftBodySaveRestoreState()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		// Create a soft body with all constraint types and a rod chain
		SoftBodySharedSettings[] settings = [sCreateSettingsWithAllConstraintTypes(), sCreateRodChain()];
		settings[1].Optimize();
		Body[] bodies = new Body[2];
		for (int i = 0; i < 2; ++i)
		{
			SoftBodyCreationSettings sbSettings = new(settings[i], new RVec3(i * 5.0f, 0, 0), Quat.sIdentity(), Layers.MOVING);
			sbSettings.mAllowSleeping = false;
			bodies[i] = bi.CreateSoftBody(sbSettings);
			bi.AddBody(bodies[i].GetID(), EActivation.Activate);
		}

		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)bodies[0].GetMotionProperties();
		Action<int> skin = (step) =>
		{
			Mat44 joint = Mat44.sTranslation(new Vec3(0, 0.01f * step, 0));
			mp.SkinVertices(bodies[0].GetCenterOfMassTransform(), new ReadOnlySpan<Mat44>(in joint), step == 0, c.GetTempAllocator());
		};
		skin(0);

		// Simulate a bit and save the state
		for (int i = 0; i < 10; ++i)
		{
			skin(i);
			c.SimulateSingleStep();
		}
		StateRecorderImpl state = new();
		c.GetSystem().SaveState(state);

		// Simulate further and record the result
		Func<List<Vec3>> simulateAndRecord = () =>
		{
			List<Vec3> result = new();
			for (int i = 10; i < 30; ++i)
			{
				skin(i);
				c.SimulateSingleStep();
			}
			foreach (Body b in bodies)
			{
				SoftBodyMotionProperties bmp = (SoftBodyMotionProperties)b.GetMotionProperties();
				foreach (SoftBodyVertex v in bmp.GetVertices())
				{
					result.Add(v.mPosition);
					result.Add(v.mVelocity);
				}
				for (uint r = 0; r < (uint)bmp.GetSettings().mRodStretchShearConstraints.Count; ++r)
				{
					result.Add(bmp.GetRodRotation(r).GetXYZ());
					result.Add(bmp.GetRodAngularVelocity(r));
				}
			}
			return result;
		};
		List<Vec3> expected = simulateAndRecord();

		// Restore the state and simulate again, the result should be the same
		state.Rewind();
		CHECK(c.GetSystem().RestoreState(state));
		List<Vec3> actual = simulateAndRecord();
		CHECK(expected.SequenceEqual(actual));
	}

	// Test updating a soft body that is not part of the physics system
	[Fact]
	public void TestCustomUpdate()
	{
		PhysicsTestContext c = new();
		BodyInterface bi = c.GetBodyInterface();

		SoftBodyCreationSettings sbSettings = new(SoftBodySharedSettings.sCreateCube(4, 0.25f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sbSettings.mLinearDamping = 0.0f;
		Body body = bi.CreateSoftBody(sbSettings);
		CHECK(!body.IsInBroadPhase());
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

		// Update the body manually for 1 second
		const int NumSteps = 60;
		for (int i = 0; i < NumSteps; ++i)
			mp.CustomUpdate(c.GetDeltaTime(), body, c.GetSystem());

		// The body should have fallen
		float totalTime = NumSteps * c.GetDeltaTime();
		RVec3 expectedPosition = c.PredictPosition(RVec3.sZero(), Vec3.sZero(), c.GetSystem().GetGravity(), totalTime);
		CHECK_APPROX_EQUAL(body.GetPosition(), expectedPosition, 0.05f * (float)expectedPosition.Length());
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), c.GetSystem().GetGravity() * totalTime, 0.05f * 9.81f * totalTime);

		bi.DestroyBody(body.GetID());
	}

	// Test a soft body interacting with sensors
	[Fact]
	public void TestSoftBodyVsSensor()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();
		BodyInterface bi = c.GetBodyInterface();

		LoggingSoftBodyContactListener listener = new();
		c.GetSystem().SetSoftBodyContactListener(listener);

		// Soft body cube at the origin, spans [-0.5, 0.5]
		SoftBodyCreationSettings sbSettings = new(SoftBodySharedSettings.sCreateCube(5, 0.25f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sbSettings.mAllowSleeping = false;
		Body softBody = bi.CreateSoftBody(sbSettings);
		bi.AddBody(softBody.GetID(), EActivation.Activate);

		// Sensor that overlaps with the soft body
		BodyCreationSettings sensorSettings = new(new BoxShape(Vec3.sReplicate(0.3f)), new RVec3(0.5f, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensorSettings.mIsSensor = true;
		BodyID sensorId = bi.CreateAndAddBody(sensorSettings, EActivation.DontActivate);

		// Sensor whose bounding box overlaps with the soft body but that doesn't contain any vertices
		BodyCreationSettings sensor2Settings = new(new SphereShape(0.05f), new RVec3(0.125f, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensor2Settings.mIsSensor = true;
		BodyID sensor2Id = bi.CreateAndAddBody(sensor2Settings, EActivation.DontActivate);

		c.SimulateSingleStep();

		// Both sensors should have been validated, but only the first one should be in contact
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Validate, softBody.GetID(), sensorId));
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Add, softBody.GetID(), sensorId));
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Validate, softBody.GetID(), sensor2Id));
		CHECK(!listener.Contains(LoggingSoftBodyContactListener.EType.Add, softBody.GetID(), sensor2Id));

		// Sensors should not affect the soft body
		foreach (SoftBodyVertex v in ((SoftBodyMotionProperties)softBody.GetMotionProperties()).GetVertices())
			CHECK(v.mVelocity == Vec3.sZero());
	}

	// Test a soft body resting on a (scaled) convex hull
	[Fact]
	public void TestSoftBodyVsConvexHull()
	{
		Vec3 halfExtent = new(2.5f, 0.25f, 2.5f);
		List<Vec3> points = new();
		for (int i = 0; i < 8; ++i)
			points.Add(halfExtent * new Vec3((i & 1) != 0 ? 1.0f : -1.0f, (i & 2) != 0 ? 1.0f : -1.0f, (i & 4) != 0 ? 1.0f : -1.0f));
		Shape hull = new ConvexHullShapeSettings(points).Create().Get();

		// Unscaled hull with twice the size, scaled hull and inside out scaled hull should all give the same result
		List<Vec3> bigPoints = new();
		foreach (Vec3 p in points)
			bigPoints.Add(2.0f * p);
		Shape[] shapes = [new ConvexHullShapeSettings(bigPoints).Create().Get(), new ScaledShape(hull, Vec3.sReplicate(2.0f)), new ScaledShape(hull, new Vec3(-2, 2, 2))];

		foreach (Shape shape in shapes)
		{
			PhysicsTestContext c = new();
			BodyInterface bi = c.GetBodyInterface();

			// Floor with top at y = 0
			bi.CreateAndAddBody(new BodyCreationSettings(shape, new RVec3(0, -0.5f, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Drop a soft body cube on it
			SoftBodyCreationSettings sbSettings = new(SoftBodySharedSettings.sCreateCube(5, 0.25f), new RVec3(0, 1, 0), Quat.sIdentity(), Layers.MOVING);
			Body softBody = bi.CreateSoftBody(sbSettings);
			bi.AddBody(softBody.GetID(), EActivation.Activate);

			c.Simulate(2.0f);

			// Check that the soft body rests on the floor
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)softBody.GetMotionProperties();
			float minY = FLT_MAX;
			for (uint v = 0; v < mp.GetVertices().Count; ++v)
				minY = (float)(sGetVertexPosition(softBody, v).GetY()) < minY ? (float)(sGetVertexPosition(softBody, v).GetY()) : minY;
			CHECK_APPROX_EQUAL(minY, 0.0f, 1.0e-5f);
		}
	}
}

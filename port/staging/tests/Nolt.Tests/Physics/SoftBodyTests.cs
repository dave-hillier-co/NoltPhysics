// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class SoftBodyTests
{
	// using Vertex = SoftBodySharedSettings::Vertex;
	// using VertexAttributes = SoftBodySharedSettings::VertexAttributes;
	// using EBendType = SoftBodySharedSettings::EBendType;
	// using ELRAType = SoftBodySharedSettings::ELRAType;

	// Create a cloth in the XZ plane with the face normals pointing up
	private static SoftBodySharedSettings sCreateCloth(uint inNumX, uint inNumZ, float inSpacing, Func<uint, uint, float> inInvMass, in SoftBodySharedSettings.VertexAttributes inAttributes, SoftBodySharedSettings.EBendType inBendType = SoftBodySharedSettings.EBendType.Distance)
	{
		SoftBodySharedSettings settings = new SoftBodySharedSettings();

		// Create vertices
		Vec3 offset = new Vec3(-0.5f * inSpacing * (inNumX - 1), 0, -0.5f * inSpacing * (inNumZ - 1));
		for (uint z = 0; z < inNumZ; ++z)
			for (uint x = 0; x < inNumX; ++x)
			{
				SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
				(offset + inSpacing * new Vec3((float)x, 0, (float)z)).StoreFloat3(v.mPosition);
				v.mInvMass = inInvMass(x, z);
				settings.mVertices.Add(v);
			}

		// Create faces
		var vertex_index = (uint inX, uint inZ) => inX + inZ * inNumX;
		for (uint z = 0; z < inNumZ - 1; ++z)
			for (uint x = 0; x < inNumX - 1; ++x)
			{
				settings.AddFace(new SoftBodySharedSettings.Face(vertex_index(x, z), vertex_index(x, z + 1), vertex_index(x + 1, z)));
				settings.AddFace(new SoftBodySharedSettings.Face(vertex_index(x + 1, z), vertex_index(x, z + 1), vertex_index(x + 1, z + 1)));
			}

		// Create constraints
		settings.CreateConstraints(new ReadOnlySpan<SoftBodySharedSettings.VertexAttributes>(in inAttributes), inBendType);

		return settings;
	}

	// Create an L shaped chain of Cosserat rods with the first vertex fixed
	private static SoftBodySharedSettings sCreateRodChain()
	{
		SoftBodySharedSettings settings = new SoftBodySharedSettings();
		foreach (Vec3 position in new[] { new Vec3(0, 0, 0), new Vec3(0, -1, 0), new Vec3(0, -2, 0), new Vec3(1, -2, 0), new Vec3(2, -2, 0) })
		{
			SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
			position.StoreFloat3(v.mPosition);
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
	private static RVec3 sGetVertexPosition(Body inBody, uint inIndex)
	{
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)inBody.GetMotionProperties();
		return inBody.GetCenterOfMassTransform() * mp.GetVertex(inIndex).mPosition;
	}

	// Check that two sets of shared settings contain the same public data
	private static void sCheckSettingsEqual(SoftBodySharedSettings inLHS, SoftBodySharedSettings inRHS)
	{
		CHECK(inLHS.mVertices.Count == inRHS.mVertices.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mVertices.Count < inLHS.mVertices.Count ? inRHS.mVertices.Count : inLHS.mVertices.Count); ++i)
		{
			CHECK(inLHS.mVertices[(int)i].mPosition == inRHS.mVertices[(int)i].mPosition);
			CHECK(inLHS.mVertices[(int)i].mVelocity == inRHS.mVertices[(int)i].mVelocity);
			CHECK(inLHS.mVertices[(int)i].mInvMass == inRHS.mVertices[(int)i].mInvMass);
		}

		CHECK(inLHS.mFaces.Count == inRHS.mFaces.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mFaces.Count < inLHS.mFaces.Count ? inRHS.mFaces.Count : inLHS.mFaces.Count); ++i)
		{
			for (int j = 0; j < 3; ++j)
				CHECK(inLHS.mFaces[(int)i].mVertex[j] == inRHS.mFaces[(int)i].mVertex[j]);
			CHECK(inLHS.mFaces[(int)i].mMaterialIndex == inRHS.mFaces[(int)i].mMaterialIndex);
		}

		CHECK(inLHS.mEdgeConstraints.Count == inRHS.mEdgeConstraints.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mEdgeConstraints.Count < inLHS.mEdgeConstraints.Count ? inRHS.mEdgeConstraints.Count : inLHS.mEdgeConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Edge l = ref CollectionsMarshal.AsSpan(inLHS.mEdgeConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Edge r = ref CollectionsMarshal.AsSpan(inRHS.mEdgeConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mRestLength == r.mRestLength && l.mCompliance == r.mCompliance));
		}

		CHECK(inLHS.mDihedralBendConstraints.Count == inRHS.mDihedralBendConstraints.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mDihedralBendConstraints.Count < inLHS.mDihedralBendConstraints.Count ? inRHS.mDihedralBendConstraints.Count : inLHS.mDihedralBendConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.DihedralBend l = ref CollectionsMarshal.AsSpan(inLHS.mDihedralBendConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.DihedralBend r = ref CollectionsMarshal.AsSpan(inRHS.mDihedralBendConstraints)[(int)i];
			// PORT-TODO(memory): memcmp over an inline array member has no mapping in the conventions
			CHECK(memcmp(l.mVertex, r.mVertex, sizeof(l.mVertex)) == 0);
			CHECK((l.mCompliance == r.mCompliance && l.mInitialAngle == r.mInitialAngle));
		}

		CHECK(inLHS.mVolumeConstraints.Count == inRHS.mVolumeConstraints.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mVolumeConstraints.Count < inLHS.mVolumeConstraints.Count ? inRHS.mVolumeConstraints.Count : inLHS.mVolumeConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Volume l = ref CollectionsMarshal.AsSpan(inLHS.mVolumeConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Volume r = ref CollectionsMarshal.AsSpan(inRHS.mVolumeConstraints)[(int)i];
			// PORT-TODO(memory): memcmp over an inline array member has no mapping in the conventions
			CHECK(memcmp(l.mVertex, r.mVertex, sizeof(l.mVertex)) == 0);
			CHECK((l.mCompliance == r.mCompliance && l.mSixRestVolume == r.mSixRestVolume));
		}

		CHECK(inLHS.mSkinnedConstraints.Count == inRHS.mSkinnedConstraints.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mSkinnedConstraints.Count < inLHS.mSkinnedConstraints.Count ? inRHS.mSkinnedConstraints.Count : inLHS.mSkinnedConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Skinned l = ref CollectionsMarshal.AsSpan(inLHS.mSkinnedConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Skinned r = ref CollectionsMarshal.AsSpan(inRHS.mSkinnedConstraints)[(int)i];
			CHECK((l.mVertex == r.mVertex && l.mMaxDistance == r.mMaxDistance && l.mBackStopDistance == r.mBackStopDistance && l.mBackStopRadius == r.mBackStopRadius && l.mNormalInfo == r.mNormalInfo));
			for (uint j = 0; j < SoftBodySharedSettings.Skinned.cMaxSkinWeights; ++j)
				CHECK((l.mWeights[(int)j].mInvBindIndex == r.mWeights[(int)j].mInvBindIndex && l.mWeights[(int)j].mWeight == r.mWeights[(int)j].mWeight));
		}

		CHECK(inLHS.mInvBindMatrices.Count == inRHS.mInvBindMatrices.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mInvBindMatrices.Count < inLHS.mInvBindMatrices.Count ? inRHS.mInvBindMatrices.Count : inLHS.mInvBindMatrices.Count); ++i)
			CHECK((inLHS.mInvBindMatrices[(int)i].mJointIndex == inRHS.mInvBindMatrices[(int)i].mJointIndex && inLHS.mInvBindMatrices[(int)i].mInvBind == inRHS.mInvBindMatrices[(int)i].mInvBind));

		CHECK(inLHS.mLRAConstraints.Count == inRHS.mLRAConstraints.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mLRAConstraints.Count < inLHS.mLRAConstraints.Count ? inRHS.mLRAConstraints.Count : inLHS.mLRAConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.LRA l = ref CollectionsMarshal.AsSpan(inLHS.mLRAConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.LRA r = ref CollectionsMarshal.AsSpan(inRHS.mLRAConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mMaxDistance == r.mMaxDistance));
		}

		CHECK(inLHS.mRodStretchShearConstraints.Count == inRHS.mRodStretchShearConstraints.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mRodStretchShearConstraints.Count < inLHS.mRodStretchShearConstraints.Count ? inRHS.mRodStretchShearConstraints.Count : inLHS.mRodStretchShearConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.RodStretchShear l = ref CollectionsMarshal.AsSpan(inLHS.mRodStretchShearConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.RodStretchShear r = ref CollectionsMarshal.AsSpan(inRHS.mRodStretchShearConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mLength == r.mLength && l.mInvMass == r.mInvMass && l.mCompliance == r.mCompliance && l.mBishop == r.mBishop));
		}

		CHECK(inLHS.mRodBendTwistConstraints.Count == inRHS.mRodBendTwistConstraints.Count);
		for (size_t i = 0; i < (size_t)(inRHS.mRodBendTwistConstraints.Count < inLHS.mRodBendTwistConstraints.Count ? inRHS.mRodBendTwistConstraints.Count : inLHS.mRodBendTwistConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.RodBendTwist l = ref CollectionsMarshal.AsSpan(inLHS.mRodBendTwistConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.RodBendTwist r = ref CollectionsMarshal.AsSpan(inRHS.mRodBendTwistConstraints)[(int)i];
			CHECK((l.mRod[0] == r.mRod[0] && l.mRod[1] == r.mRod[1] && l.mCompliance == r.mCompliance && l.mOmega0 == r.mOmega0));
		}

		CHECK(inLHS.mMaterials.Count == inRHS.mMaterials.Count);
	}

	// Create settings that use all constraint types
	private static SoftBodySharedSettings sCreateSettingsWithAllConstraintTypes()
	{
		// Create a cloth with the first row kinematic and LRA and dihedral bend constraints
		uint cNumX = 6, cNumZ = 6;
		SoftBodySharedSettings settings = sCreateCloth(cNumX, cNumZ, 0.2f, (_, inZ) => inZ == 0 ? 0.0f : 1.0f, new SoftBodySharedSettings.VertexAttributes(1.0e-4f, 1.0e-4f, 1.0e-3f, SoftBodySharedSettings.ELRAType.EuclideanDistance, 1.1f), SoftBodySharedSettings.EBendType.Dihedral);

		// Add a volume constraint
		settings.mVolumeConstraints.Add(new SoftBodySharedSettings.Volume(1, 2, cNumX + 1, 2 * cNumX + 1, 1.0e-4f));
		settings.CalculateVolumeConstraintVolumes();

		// Add skinned constraints for the last row
		settings.mInvBindMatrices.Add(new SoftBodySharedSettings.InvBind(0, Mat44.sIdentity()));
		for (uint x = 0; x < cNumX; ++x)
		{
			SoftBodySharedSettings.Skinned skinned = new SoftBodySharedSettings.Skinned(x + (cNumZ - 1) * cNumX, 0.1f, 0.05f, 10.0f);
			skinned.mWeights[0] = new SoftBodySharedSettings.SkinWeight(0, 1.0f);
			settings.mSkinnedConstraints.Add(skinned);
		}
		settings.CalculateSkinnedConstraintNormals();

		// Add rods along the second row
		for (uint x = 0; x < cNumX - 1; ++x)
		{
			settings.mRodStretchShearConstraints.Add(new SoftBodySharedSettings.RodStretchShear(x + cNumX, x + 1 + cNumX, 1.0e-4f));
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
		Span<Float3> x3_values = [
			new Float3(0, 0, 1),	// forming flat plane
			new Float3(0, 0, -1),	// overlapping
			new Float3(0, 1, 0),	// 90 degrees concave
			new Float3(0, -1, 0),	// 90 degrees convex
			new Float3(0, 1, 1),	// 45 degrees concave
			new Float3(0, -1, -1)	// 135 degrees convex
		];

		foreach (Float3 x3 in x3_values)
		{
			PhysicsTestContext c = new PhysicsTestContext();
			PhysicsSystem s = c.GetSystem();
			BodyInterface bi = s.GetBodyInterface();

			// Create settings
			SoftBodySharedSettings shared_settings = new SoftBodySharedSettings();

			/* Create two triangles with a shared edge, x3 = free, the rest is locked
			   x2
			e1/  \e3
			 /    \
			x0----x1
			 \ e0 /
			e2\  /e4
			   x3
			*/
			SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
			v.mPosition = new Float3(-1, 0, 0);
			v.mInvMass = 0;
			shared_settings.mVertices.Add(v);
			v.mPosition = new Float3(1, 0, 0);
			shared_settings.mVertices.Add(v);
			v.mPosition = new Float3(0, 0, -1);
			shared_settings.mVertices.Add(v);
			v.mPosition = x3;
			v.mInvMass = 1;
			shared_settings.mVertices.Add(v);

			// Create the 2 triangles
			shared_settings.AddFace(new SoftBodySharedSettings.Face(0, 1, 2));
			shared_settings.AddFace(new SoftBodySharedSettings.Face(0, 3, 1));

			// Create edge and dihedral constraints
			SoftBodySharedSettings.VertexAttributes va = new SoftBodySharedSettings.VertexAttributes();
			va.mShearCompliance = FLT_MAX;
			va.mBendCompliance = 0;
			shared_settings.CreateConstraints(new ReadOnlySpan<SoftBodySharedSettings.VertexAttributes>(in va), SoftBodySharedSettings.EBendType.Dihedral);

			// Optimize the settings
			shared_settings.Optimize();

			// Create the soft body
			SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(shared_settings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
			sb_settings.mGravityFactor = 0.0f;
			sb_settings.mAllowSleeping = false;
			sb_settings.mUpdatePosition = false;
			Body body = bi.CreateSoftBody(sb_settings);
			bi.AddBody(body.GetID(), EActivation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

			// Test 4 angles to see if there are singularities (the dot product between the triangles has the same value for 2 configurations)
			foreach (float angle in new[] { 0.0f, 90.0f, 180.0f, 270.0f })
			{
				// Perturb x3
				Vec3 perturbed_x3 = new Vec3(x3);
				mp.GetVertex(3).mPosition = 0.5f * (Mat44.sRotationX(DegreesToRadians(angle)) * perturbed_x3);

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
		PhysicsTestContext c = new PhysicsTestContext();
		PhysicsSystem s = c.GetSystem();
		BodyInterface bi = s.GetBodyInterface();

		// Soft body cube
		SoftBodyCreationSettings sb_box_settings = new SoftBodyCreationSettings(SoftBodySharedSettings.sCreateCube(6, 0.2f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sb_box_settings.mGravityFactor = 0.0f;
		sb_box_settings.mLinearDamping = 0.0f;
		Body sb_box = bi.CreateSoftBody(sb_box_settings);
		BodyID sb_id = sb_box.GetID();
		bi.AddBody(sb_id, EActivation.Activate);
		float cMass = 216; // 6 * 6 * 6 * 1 kg
		CHECK_APPROX_EQUAL(sb_box.GetMotionProperties().GetInverseMass(), 1.0f / cMass);

		// Rigid body cube of same size and mass
		RVec3 cRBBoxPos = new RVec3(0, 2, 0);
		BodyCreationSettings rb_box_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.5f)), cRBBoxPos, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
		rb_box_settings.mGravityFactor = 0.0f;
		rb_box_settings.mLinearDamping = 0.0f;
		rb_box_settings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
		rb_box_settings.mMassPropertiesOverride.mMass = cMass;
		Body rb_box = bi.CreateBody(rb_box_settings);
		BodyID rb_id = rb_box.GetID();
		bi.AddBody(rb_id, EActivation.Activate);

		// Simulate for 3 seconds while applying the same force
		int cNumSteps = 180;
		Vec3 cForce = new Vec3(10000.0f, 0, 0);
		for (int i = 0; i < cNumSteps; ++i)
		{
			bi.AddForce(sb_id, cForce, EActivation.Activate);
			bi.AddForce(rb_id, cForce, EActivation.Activate);
			c.SimulateSingleStep();
		}

		// Check that the rigid body moved as expected
		float cTotalTime = cNumSteps * c.GetStepDeltaTime();
		Vec3 cAcceleration = cForce / cMass;
		RVec3 cExpectedPos = c.PredictPosition(cRBBoxPos, Vec3.sZero(), cAcceleration, cTotalTime);
		CHECK_APPROX_EQUAL(rb_box.GetPosition(), cExpectedPos);
		Vec3 cExpectedVel = cAcceleration * cTotalTime;
		CHECK_APPROX_EQUAL(rb_box.GetLinearVelocity(), cExpectedVel, 1.0e-3f);
		CHECK_APPROX_EQUAL(rb_box.GetAngularVelocity(), Vec3.sZero());

		// Check that the soft body moved within 1% of that
		RVec3 cExpectedPosSB = cExpectedPos - cRBBoxPos;
		CHECK_APPROX_EQUAL(sb_box.GetPosition(), cExpectedPosSB, 0.01f * cExpectedPosSB.Length());
		CHECK_APPROX_EQUAL(sb_box.GetLinearVelocity(), cExpectedVel, 2.0e-3f);
		CHECK_APPROX_EQUAL(sb_box.GetAngularVelocity(), Vec3.sZero(), 0.01f);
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
		float cDeltaTime = 1.0f / 60.0f;
		float cSphereMass = 200.0f;
		float cSoftBodyMass = 6.0f * 6.0f * 6.0f; // * 1 kg

		// Sphere starts at x = 2 and moves by -5 in one time step, towards the soft body cube at the origin (spans [-0.5, 0.5])
		// Velocity is high enough to tunnel through the cube in one simulation step
		RVec3 cSphereStartPos = new RVec3(2.0f, 0, 0);
		Vec3 cSphereVelocity = new Vec3(-5.0f / cDeltaTime, 0, 0);

		// Expensive to make, create outside of loop
		SoftBodySharedSettings cube = SoftBodySharedSettings.sCreateCube(6, 0.2f);

		foreach (Test test in new[] { Test.NoContactListener, Test.WithContactListener, Test.WithRejectingContactListener })
			foreach (EMotionQuality motion_quality in new[] { EMotionQuality.Discrete, EMotionQuality.LinearCast })
			{
				PhysicsTestContext c = new PhysicsTestContext(cDeltaTime, 1);
				c.ZeroGravity();
				BodyInterface bi = c.GetBodyInterface();

				// Create rigid body sphere approaching the cube
				BodyCreationSettings sphere_settings = new BodyCreationSettings(new SphereShape(1.0f), cSphereStartPos, Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING);
				sphere_settings.mMotionQuality = motion_quality;
				sphere_settings.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				sphere_settings.mMassPropertiesOverride.mMass = cSphereMass;
				sphere_settings.mLinearVelocity = cSphereVelocity;
				sphere_settings.mLinearDamping = 0.0f;
				Body sphere = c.CreateBody(sphere_settings, EActivation.Activate);
				CHECK_APPROX_EQUAL(sphere.GetMotionProperties().GetInverseMass(), 1.0f / cSphereMass);

				// Create soft body cube at origin (size 1 with 5 subdivisions)
				SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(cube, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
				Body soft_body = bi.CreateSoftBody(sb_settings);
				bi.AddBody(soft_body.GetID(), EActivation.Activate);
				CHECK_APPROX_EQUAL(soft_body.GetMotionProperties().GetInverseMass(), 1.0f / cSoftBodyMass);

				LoggingContactListener listener = new LoggingContactListener();
				c.GetSystem().SetContactListener(listener);

				// Optionally install a soft body contact listener
				LoggingSoftBodyContactListener soft_body_listener = new LoggingSoftBodyContactListener();
				if (test != Test.NoContactListener)
					c.GetSystem().SetSoftBodyContactListener(soft_body_listener);
				if (test == Test.WithRejectingContactListener)
					soft_body_listener.SetValidateValueToReturn(SoftBodyValidateResult.RejectContact);

				// Simulate one step
				c.SimulateSingleStep();

				// We shouldn't be receiving any contacts on the normal contact listener
				CHECK(listener.GetEntryCount() == 0);

				if (motion_quality == EMotionQuality.Discrete || test == Test.WithRejectingContactListener)
				{
					// With discrete motion  quality / rejected contacts the sphere should have tunneled through the soft body without any collision
					CHECK_APPROX_EQUAL(sphere.GetPosition(), cSphereStartPos + cDeltaTime * cSphereVelocity);
					CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), cSphereVelocity);
					CHECK(soft_body.GetLinearVelocity() == Vec3.sZero());

					// No contacts should have been detected
					if (motion_quality == EMotionQuality.Discrete)
						CHECK(soft_body_listener.GetEntryCount() == 0);
					else
					{
						CHECK(soft_body_listener.Contains(LoggingSoftBodyContactListener.EType.Validate, soft_body.GetID(), sphere.GetID())); // Should have gotten a validate that we rejected
						CHECK(!soft_body_listener.Contains(LoggingSoftBodyContactListener.EType.Add, soft_body.GetID(), sphere.GetID()));
					}
				}
				else // LinearCast
				{
					// With linear cast motion quality the sphere should have collided with the soft body and stopped there (we do time stealing)
					CHECK_APPROX_EQUAL(sphere.GetPosition(), new RVec3(1.5f, 0, 0), 1.001f * c.GetSystem().GetPhysicsSettings().mPenetrationSlop);

					// The soft body should have gained velocity in the direction the sphere was traveling
					CHECK(soft_body.GetLinearVelocity().GetX() < 0.0f);

					// Check that momentum is conserved (GetLinearVelocity returns the center of mass velocity of the soft body)
					// Note that because we apply the collision impulse to a face, some rotational velocity will be introduced and we lose some linear momentum
					float initial_momentum = cSphereMass * cSphereVelocity.GetX();
					float final_momentum = cSphereMass * sphere.GetLinearVelocity().GetX() + cSoftBodyMass * soft_body.GetLinearVelocity().GetX();
					CHECK_APPROX_EQUAL(final_momentum, initial_momentum, 0.05f * MathF.Abs(initial_momentum));

					if (test == Test.NoContactListener)
						CHECK(soft_body_listener.GetEntryCount() == 0);
					else
					{
						// We should have received one contact for the soft body
						CHECK(soft_body_listener.Contains(LoggingSoftBodyContactListener.EType.Validate, soft_body.GetID(), sphere.GetID()));
						CHECK(soft_body_listener.Contains(LoggingSoftBodyContactListener.EType.Add, soft_body.GetID(), sphere.GetID()));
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
		float cSpacing = 0.1f;
		var inv_mass = (uint _, uint inZ) => inZ == 0 ? 0.0f : 1.0f;
		var vertex_index = (uint inX, uint inZ) => inX + inZ * TestLRAConstraints_cNumX;

		// Simulate a hanging cloth and return the biggest distance between the top and bottom row
		Func<SoftBodySharedSettings, float> simulate = (inSettings) =>
		{
			PhysicsTestContext c = new PhysicsTestContext();
			SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(inSettings, RVec3.sZero(), Quat.sRotation(Vec3.sAxisX(), 0.5f * JPH_PI), Layers.MOVING);
			sb_settings.mAllowSleeping = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sb_settings);
			c.GetBodyInterface().AddBody(body.GetID(), EActivation.Activate);
			c.Simulate(2.0f);

			// Check that the LRA constraints are satisfied
			foreach (SoftBodySharedSettings.LRA lra in inSettings.mLRAConstraints)
			{
				float distance = (float)(sGetVertexPosition(body, lra.mVertex[1]) - sGetVertexPosition(body, lra.mVertex[0])).Length();
				CHECK(distance <= lra.mMaxDistance * 1.001f);
			}

			float max_distance = 0.0f;
			for (uint x = 0; x < TestLRAConstraints_cNumX; ++x)
				max_distance = (max_distance < (float)(sGetVertexPosition(body, vertex_index(x, TestLRAConstraints_cNumZ - 1)) - sGetVertexPosition(body, vertex_index(x, 0))).Length() ? (float)(sGetVertexPosition(body, vertex_index(x, TestLRAConstraints_cNumZ - 1)) - sGetVertexPosition(body, vertex_index(x, 0))).Length() : max_distance);
			return max_distance;
		};

		// Without LRA constraints, a very stretchy cloth should stretch a lot
		float cRestLength = cSpacing * (TestLRAConstraints_cNumZ - 1);
		{
			SoftBodySharedSettings settings = sCreateCloth(TestLRAConstraints_cNumX, TestLRAConstraints_cNumZ, cSpacing, inv_mass, new SoftBodySharedSettings.VertexAttributes(1.0e-2f, 1.0e-2f, FLT_MAX, SoftBodySharedSettings.ELRAType.None), SoftBodySharedSettings.EBendType.None);
			CHECK(settings.mLRAConstraints.Count == 0);
			settings.Optimize();
			CHECK(simulate(settings) > 1.5f * cRestLength);
		}

		foreach (SoftBodySharedSettings.ELRAType lra_type in new[] { SoftBodySharedSettings.ELRAType.EuclideanDistance, SoftBodySharedSettings.ELRAType.GeodesicDistance })
		{
			SoftBodySharedSettings settings = sCreateCloth(TestLRAConstraints_cNumX, TestLRAConstraints_cNumZ, cSpacing, inv_mass, new SoftBodySharedSettings.VertexAttributes(1.0e-2f, 1.0e-2f, FLT_MAX, lra_type), SoftBodySharedSettings.EBendType.None);

			// Each dynamic vertex should be attached to the kinematic vertex above it
			CHECK(settings.mLRAConstraints.Count == TestLRAConstraints_cNumX * (TestLRAConstraints_cNumZ - 1));
			foreach (SoftBodySharedSettings.LRA lra in settings.mLRAConstraints)
			{
				CHECK(settings.mVertices[(int)lra.mVertex[0]].mInvMass == 0.0f);
				CHECK(settings.mVertices[(int)lra.mVertex[1]].mInvMass > 0.0f);
				CHECK(lra.mVertex[0] == lra.mVertex[1] % TestLRAConstraints_cNumX);
				CHECK_APPROX_EQUAL(lra.mMaxDistance, cSpacing * (lra.mVertex[1] / TestLRAConstraints_cNumX), 1.0e-5f);
			}

			// Recalculate the lengths with a multiplier
			settings.CalculateLRALengths(1.1f);
			foreach (SoftBodySharedSettings.LRA lra in settings.mLRAConstraints)
				CHECK_APPROX_EQUAL(lra.mMaxDistance, 1.1f * cSpacing * (lra.mVertex[1] / TestLRAConstraints_cNumX), 1.0e-5f);
			settings.CalculateLRALengths();

			// With LRA constraints the cloth should not stretch beyond its rest length
			settings.Optimize();
			CHECK(simulate(settings) <= cRestLength * 1.001f);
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
		Vec3 bend_axis = Vec3.sAxisZ();
		CHECK_APPROX_EQUAL(rods[1].mBishop.Conjugated() * bend_axis, rods[2].mBishop.Conjugated() * bend_axis, 1.0e-5f);

		// Check the rest rotation between rods
		foreach (SoftBodySharedSettings.RodBendTwist bt in settings.mRodBendTwistConstraints)
			CHECK_APPROX_EQUAL(bt.mOmega0, (rods[(int)bt.mRod[0]].mBishop.Conjugated() * rods[(int)bt.mRod[1]].mBishop).Normalized(), 1.0e-5f);

		settings.Optimize();

		// Simulate the chain under gravity, the first rod is static because its first vertex is static
		PhysicsTestContext c = new PhysicsTestContext();
		SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(settings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sb_settings.mAllowSleeping = false;
		sb_settings.mNumIterations = 20;
		Body body = c.GetBodyInterface().CreateSoftBody(sb_settings);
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
		uint cNumX = 5, cNumZ = 5;
		float cMaxDistance = 0.1f;
		float cBackStopDistance = 0.05f;

		foreach (bool use_back_stop in new[] { false, true })
		{
			PhysicsTestContext c = new PhysicsTestContext();

			// Create a cloth with the first row kinematic
			SoftBodySharedSettings settings = sCreateCloth(cNumX, cNumZ, 0.2f, (_, inZ) => inZ == 0 ? 0.0f : 1.0f, new SoftBodySharedSettings.VertexAttributes(1.0e-3f, 1.0e-3f, FLT_MAX));

			// Skin all vertices to a single joint
			settings.mInvBindMatrices.Add(new SoftBodySharedSettings.InvBind(0, Mat44.sIdentity()));
			for (uint v = 0; v < settings.mVertices.Count; ++v)
			{
				bool kinematic = settings.mVertices[(int)v].mInvMass == 0.0f;
				SoftBodySharedSettings.Skinned skinned = new SoftBodySharedSettings.Skinned(v, kinematic ? 0.0f : cMaxDistance, use_back_stop ? cBackStopDistance : FLT_MAX, 40.0f);
				skinned.mWeights[0] = new SoftBodySharedSettings.SkinWeight(0, 1.0f);
				settings.mSkinnedConstraints.Add(skinned);
			}
			settings.CalculateSkinnedConstraintNormals();
			settings.Optimize();

			// All vertices are surrounded by faces
			foreach (SoftBodySharedSettings.Skinned s in settings.mSkinnedConstraints)
				CHECK((s.mNormalInfo >> 24) > 0);

			SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(settings, RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
			sb_settings.mAllowSleeping = false;
			sb_settings.mUpdatePosition = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sb_settings);
			c.GetBodyInterface().AddBody(body.GetID(), EActivation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

			Action<Vec3Arg, bool> skin = (inTranslation, inHardSkinAll) =>
			{
				Mat44 joint = Mat44.sTranslation(inTranslation);
				mp.SkinVertices(body.GetCenterOfMassTransform(), new ReadOnlySpan<Mat44>(in joint), inHardSkinAll, c.GetTempAllocator());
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
			float min_y = FLT_MAX;
			for (uint v = 0; v < settings.mVertices.Count; ++v)
			{
				Vec3 delta = mp.GetVertex(v).mPosition - new Vec3(settings.mVertices[(int)v].mPosition);
				CHECK(delta.Length() <= cMaxDistance + 1.0e-3f);
				min_y = (delta.GetY() < min_y ? delta.GetY() : min_y);
			}
			if (use_back_stop)
			{
				// The back stop is a large sphere below the cloth, it should stop the vertices from moving down too much
				CHECK(min_y >= -cBackStopDistance - 1.0e-3f);
				CHECK(min_y < -0.5f * cBackStopDistance);
			}
			else
			{
				// Without back stop, the vertices should hang lower
				CHECK(min_y < -0.9f * cMaxDistance);
			}

			// Move the joint up and check that the cloth follows
			Vec3 cTranslation = new Vec3(0, 1, 0);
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
					CHECK(delta.Length() <= cMaxDistance + 1.0e-3f);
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
			List<Vec3> positions_before = new List<Vec3>();
			foreach (SoftBodyVertex v in mp.GetVertices())
				positions_before.Add(v.mPosition);
			Vec3 cTranslation2 = new Vec3(0, 2, 0);
			skin(cTranslation2, false);
			for (uint v = 0; v < settings.mVertices.Count; ++v)
				if (settings.mVertices[(int)v].mInvMass == 0.0f)
					CHECK(mp.GetVertex(v).mPosition == new Vec3(settings.mVertices[(int)v].mPosition) + cTranslation2);
				else
					CHECK(mp.GetVertex(v).mPosition == positions_before[(int)v]);
		}
	}

	// Test that pressure inflates a soft body
	[Fact]
	public void TestPressure()
	{
		PhysicsTestContext c = new PhysicsTestContext();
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
			SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(cube, new RVec3(i * 3.0f, 0, 0), Quat.sIdentity(), Layers.MOVING);
			sb_settings.mAllowSleeping = false;
			sb_settings.mPressure = i == 0 ? 0.0f : 1000.0f;
			bodies[i] = c.GetBodyInterface().CreateSoftBody(sb_settings);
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
		SoftBodySharedSettings restored = new SoftBodySharedSettings();
		{
			MemoryStream data = new MemoryStream();
			StreamOutWrapper stream_out = new StreamOutWrapper(data);
			settings.SaveBinaryState(stream_out);
			// PORT-TODO(other): the C++ stringstream is read from its start after writing; the MemoryStream position must be rewound before reading
			StreamInWrapper stream_in = new StreamInWrapper(data);
			restored.RestoreBinaryState(stream_in);
			CHECK(!stream_in.IsFailed());
		}
		sCheckSettingsEqual(settings, restored);

		// Save / restore with materials, saving the same settings twice should only store it once
		{
			PhysicsMaterial material = new PhysicsMaterial();
			settings.mMaterials = [material];

			MemoryStream data = new MemoryStream();
			StreamOutWrapper stream_out = new StreamOutWrapper(data);
			StreamUtils.ObjectToIDMap<SoftBodySharedSettings> settings_map = new StreamUtils.ObjectToIDMap<SoftBodySharedSettings>();
			StreamUtils.ObjectToIDMap<PhysicsMaterial> material_map = new StreamUtils.ObjectToIDMap<PhysicsMaterial>();
			settings.SaveWithMaterials(stream_out, settings_map, material_map);
			settings.SaveWithMaterials(stream_out, settings_map, material_map);
			CHECK(settings_map.Count == 1);
			CHECK(material_map.Count == 1);

			// PORT-TODO(other): the C++ stringstream is read from its start after writing; the MemoryStream position must be rewound before reading
			StreamInWrapper stream_in = new StreamInWrapper(data);
			StreamUtils.IDToObjectMap<SoftBodySharedSettings> id_to_settings = new StreamUtils.IDToObjectMap<SoftBodySharedSettings>();
			StreamUtils.IDToObjectMap<PhysicsMaterial> id_to_material = new StreamUtils.IDToObjectMap<PhysicsMaterial>();
			Result<SoftBodySharedSettings> result1 = SoftBodySharedSettings.sRestoreWithMaterials(stream_in, id_to_settings, id_to_material);
			CHECK(result1.IsValid());
			Result<SoftBodySharedSettings> result2 = SoftBodySharedSettings.sRestoreWithMaterials(stream_in, id_to_settings, id_to_material);
			CHECK(result2.IsValid());
			CHECK(result1.Get() == result2.Get());
			sCheckSettingsEqual(settings, result1.Get());
			CHECK(result1.Get().mMaterials.Count == 1);
			CHECK(result1.Get().mMaterials[0] != null);

			// Reading past the end should fail
			Result<SoftBodySharedSettings> result3 = SoftBodySharedSettings.sRestoreWithMaterials(stream_in, id_to_settings, id_to_material);
			CHECK(result3.HasError());
		}

		// Simulate the original and the restored settings, they should behave identically (this also checks the private data)
		List<Vec3>[] positions = [new List<Vec3>(), new List<Vec3>()];
		SoftBodySharedSettings[] to_simulate = [settings, restored];
		for (int i = 0; i < 2; ++i)
		{
			PhysicsTestContext c = new PhysicsTestContext();
			SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(to_simulate[i], RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
			sb_settings.mAllowSleeping = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sb_settings);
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
		// PORT-TODO(other): Array<Vec3> equality compares elements in C++; List<T> == compares references
		CHECK(positions[0] == positions[1]);
	}

	// Test saving and restoring the state of soft bodies
	[Fact]
	public void TestSoftBodySaveRestoreState()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		BodyInterface bi = c.GetBodyInterface();

		// Create a soft body with all constraint types and a rod chain
		SoftBodySharedSettings[] settings = [sCreateSettingsWithAllConstraintTypes(), sCreateRodChain()];
		settings[1].Optimize();
		Body[] bodies = new Body[2];
		for (int i = 0; i < 2; ++i)
		{
			SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(settings[i], new RVec3(i * 5.0f, 0, 0), Quat.sIdentity(), Layers.MOVING);
			sb_settings.mAllowSleeping = false;
			bodies[i] = bi.CreateSoftBody(sb_settings);
			bi.AddBody(bodies[i].GetID(), EActivation.Activate);
		}

		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)bodies[0].GetMotionProperties();
		Action<int> skin = (inStep) =>
		{
			Mat44 joint = Mat44.sTranslation(new Vec3(0, 0.01f * inStep, 0));
			mp.SkinVertices(bodies[0].GetCenterOfMassTransform(), new ReadOnlySpan<Mat44>(in joint), inStep == 0, c.GetTempAllocator());
		};
		skin(0);

		// Simulate a bit and save the state
		for (int i = 0; i < 10; ++i)
		{
			skin(i);
			c.SimulateSingleStep();
		}
		StateRecorderImpl state = new StateRecorderImpl();
		c.GetSystem().SaveState(state);

		// Simulate further and record the result
		Func<List<Vec3>> simulate_and_record = () =>
		{
			List<Vec3> result = new List<Vec3>();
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
		List<Vec3> expected = simulate_and_record();

		// Restore the state and simulate again, the result should be the same
		state.Rewind();
		CHECK(c.GetSystem().RestoreState(state));
		List<Vec3> actual = simulate_and_record();
		// PORT-TODO(other): Array<Vec3> equality compares elements in C++; List<T> == compares references
		CHECK(expected == actual);
	}

	// Test updating a soft body that is not part of the physics system
	[Fact]
	public void TestCustomUpdate()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		BodyInterface bi = c.GetBodyInterface();

		SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(SoftBodySharedSettings.sCreateCube(4, 0.25f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sb_settings.mLinearDamping = 0.0f;
		Body body = bi.CreateSoftBody(sb_settings);
		CHECK(!body.IsInBroadPhase());
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

		// Update the body manually for 1 second
		const int cNumSteps = 60;
		for (int i = 0; i < cNumSteps; ++i)
			mp.CustomUpdate(c.GetDeltaTime(), body, c.GetSystem());

		// The body should have fallen
		float total_time = cNumSteps * c.GetDeltaTime();
		RVec3 expected_position = c.PredictPosition(RVec3.sZero(), Vec3.sZero(), c.GetSystem().GetGravity(), total_time);
		CHECK_APPROX_EQUAL(body.GetPosition(), expected_position, 0.05f * (float)expected_position.Length());
		CHECK_APPROX_EQUAL(body.GetLinearVelocity(), c.GetSystem().GetGravity() * total_time, 0.05f * 9.81f * total_time);

		bi.DestroyBody(body.GetID());
	}

	// Test a soft body interacting with sensors
	[Fact]
	public void TestSoftBodyVsSensor()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();
		BodyInterface bi = c.GetBodyInterface();

		LoggingSoftBodyContactListener listener = new LoggingSoftBodyContactListener();
		c.GetSystem().SetSoftBodyContactListener(listener);

		// Soft body cube at the origin, spans [-0.5, 0.5]
		SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(SoftBodySharedSettings.sCreateCube(5, 0.25f), RVec3.sZero(), Quat.sIdentity(), Layers.MOVING);
		sb_settings.mAllowSleeping = false;
		Body soft_body = bi.CreateSoftBody(sb_settings);
		bi.AddBody(soft_body.GetID(), EActivation.Activate);

		// Sensor that overlaps with the soft body
		BodyCreationSettings sensor_settings = new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.3f)), new RVec3(0.5f, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensor_settings.mIsSensor = true;
		BodyID sensor_id = bi.CreateAndAddBody(sensor_settings, EActivation.DontActivate);

		// Sensor whose bounding box overlaps with the soft body but that doesn't contain any vertices
		BodyCreationSettings sensor2_settings = new BodyCreationSettings(new SphereShape(0.05f), new RVec3(0.125f, 0, 0), Quat.sIdentity(), EMotionType.Static, Layers.SENSOR);
		sensor2_settings.mIsSensor = true;
		BodyID sensor2_id = bi.CreateAndAddBody(sensor2_settings, EActivation.DontActivate);

		c.SimulateSingleStep();

		// Both sensors should have been validated, but only the first one should be in contact
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Validate, soft_body.GetID(), sensor_id));
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Add, soft_body.GetID(), sensor_id));
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Validate, soft_body.GetID(), sensor2_id));
		CHECK(!listener.Contains(LoggingSoftBodyContactListener.EType.Add, soft_body.GetID(), sensor2_id));

		// Sensors should not affect the soft body
		foreach (SoftBodyVertex v in ((SoftBodyMotionProperties)soft_body.GetMotionProperties()).GetVertices())
			CHECK(v.mVelocity == Vec3.sZero());
	}

	// Test a soft body resting on a (scaled) convex hull
	[Fact]
	public void TestSoftBodyVsConvexHull()
	{
		Vec3 cHalfExtent = new Vec3(2.5f, 0.25f, 2.5f);
		List<Vec3> points = new List<Vec3>();
		for (int i = 0; i < 8; ++i)
			points.Add(cHalfExtent * new Vec3((i & 1) != 0 ? 1.0f : -1.0f, (i & 2) != 0 ? 1.0f : -1.0f, (i & 4) != 0 ? 1.0f : -1.0f));
		Shape hull = new ConvexHullShapeSettings(points).Create().Get();

		// Unscaled hull with twice the size, scaled hull and inside out scaled hull should all give the same result
		List<Vec3> big_points = new List<Vec3>();
		foreach (Vec3 p in points)
			big_points.Add(2.0f * p);
		Shape[] shapes = [new ConvexHullShapeSettings(big_points).Create().Get(), new ScaledShape(hull, Vec3.sReplicate(2.0f)), new ScaledShape(hull, new Vec3(-2, 2, 2))];

		foreach (Shape shape in shapes)
		{
			PhysicsTestContext c = new PhysicsTestContext();
			BodyInterface bi = c.GetBodyInterface();

			// Floor with top at y = 0
			bi.CreateAndAddBody(new BodyCreationSettings(shape, new RVec3(0, -0.5f, 0), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING), EActivation.DontActivate);

			// Drop a soft body cube on it
			SoftBodyCreationSettings sb_settings = new SoftBodyCreationSettings(SoftBodySharedSettings.sCreateCube(5, 0.25f), new RVec3(0, 1, 0), Quat.sIdentity(), Layers.MOVING);
			Body soft_body = bi.CreateSoftBody(sb_settings);
			bi.AddBody(soft_body.GetID(), EActivation.Activate);

			c.Simulate(2.0f);

			// Check that the soft body rests on the floor
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)soft_body.GetMotionProperties();
			float min_y = FLT_MAX;
			for (uint v = 0; v < mp.GetVertices().Count; ++v)
				min_y = (float)(sGetVertexPosition(soft_body, v).GetY()) < min_y ? (float)(sGetVertexPosition(soft_body, v).GetY()) : min_y;
			CHECK_APPROX_EQUAL(min_y, 0.0f, 1.0e-5f);
		}
	}
}

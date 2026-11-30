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
	private static SoftBodySharedSettings CreateCloth(uint numX, uint numZ, float spacing, Func<uint, uint, float> invMass, in SoftBodySharedSettings.VertexAttributes attributes, SoftBodySharedSettings.BendType bendType = SoftBodySharedSettings.BendType.Distance)
	{
		SoftBodySharedSettings settings = new();

		// Create vertices
		Vec3 offset = new(-0.5f * spacing * (numX - 1), 0, -0.5f * spacing * (numZ - 1));
		for (uint z = 0; z < numZ; ++z)
			for (uint x = 0; x < numX; ++x)
			{
				SoftBodySharedSettings.Vertex v = new();
				(offset + spacing * new Vec3((float)x, 0, (float)z)).StoreFloat3(out v.Position);
				v.InvMass = invMass(x, z);
				settings.Vertices.Add(v);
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
	private static SoftBodySharedSettings CreateRodChain()
	{
		SoftBodySharedSettings settings = new();
		foreach (Vec3 position in new[] { new Vec3(0, 0, 0), new Vec3(0, -1, 0), new Vec3(0, -2, 0), new Vec3(1, -2, 0), new Vec3(2, -2, 0) })
		{
			SoftBodySharedSettings.Vertex v = new();
			position.StoreFloat3(out v.Position);
			v.InvMass = settings.Vertices.Count == 0 ? 0.0f : 1.0f;
			settings.Vertices.Add(v);
		}

		// Note that the last rod is specified in the opposite direction
		settings.RodStretchShearConstraints = [new(0, 1), new(1, 2), new(2, 3), new(4, 3)];
		settings.RodBendTwistConstraints = [new(0, 1), new(1, 2), new(2, 3)];
		settings.CalculateRodProperties();
		return settings;
	}

	// Get the world space position of a vertex
	private static RVec3 GetVertexPosition(Body body, uint index)
	{
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
		return body.GetCenterOfMassTransform() * mp.GetVertex(index).Position;
	}

	// Check that two sets of shared settings contain the same public data
	private static void CheckSettingsEqual(SoftBodySharedSettings lhs, SoftBodySharedSettings rhs)
	{
		CHECK(lhs.Vertices.Count == rhs.Vertices.Count);
		for (nuint i = 0; i < (nuint)(rhs.Vertices.Count < lhs.Vertices.Count ? rhs.Vertices.Count : lhs.Vertices.Count); ++i)
		{
			CHECK(lhs.Vertices[(int)i].Position == rhs.Vertices[(int)i].Position);
			CHECK(lhs.Vertices[(int)i].Velocity == rhs.Vertices[(int)i].Velocity);
			CHECK(lhs.Vertices[(int)i].InvMass == rhs.Vertices[(int)i].InvMass);
		}

		CHECK(lhs.Faces.Count == rhs.Faces.Count);
		for (nuint i = 0; i < (nuint)(rhs.Faces.Count < lhs.Faces.Count ? rhs.Faces.Count : lhs.Faces.Count); ++i)
		{
			for (int j = 0; j < 3; ++j)
				CHECK(lhs.Faces[(int)i].mVertex[j] == rhs.Faces[(int)i].mVertex[j]);
			CHECK(lhs.Faces[(int)i].MaterialIndex == rhs.Faces[(int)i].MaterialIndex);
		}

		CHECK(lhs.EdgeConstraints.Count == rhs.EdgeConstraints.Count);
		for (nuint i = 0; i < (nuint)(rhs.EdgeConstraints.Count < lhs.EdgeConstraints.Count ? rhs.EdgeConstraints.Count : lhs.EdgeConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Edge l = ref CollectionsMarshal.AsSpan(lhs.EdgeConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Edge r = ref CollectionsMarshal.AsSpan(rhs.EdgeConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.RestLength == r.RestLength && l.Compliance == r.Compliance));
		}

		CHECK(lhs.DihedralBendConstraints.Count == rhs.DihedralBendConstraints.Count);
		for (nuint i = 0; i < (nuint)(rhs.DihedralBendConstraints.Count < lhs.DihedralBendConstraints.Count ? rhs.DihedralBendConstraints.Count : lhs.DihedralBendConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.DihedralBend l = ref CollectionsMarshal.AsSpan(lhs.DihedralBendConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.DihedralBend r = ref CollectionsMarshal.AsSpan(rhs.DihedralBendConstraints)[(int)i];
			CHECK(l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mVertex[2] == r.mVertex[2] && l.mVertex[3] == r.mVertex[3]);
			CHECK((l.Compliance == r.Compliance && l.InitialAngle == r.InitialAngle));
		}

		CHECK(lhs.VolumeConstraints.Count == rhs.VolumeConstraints.Count);
		for (nuint i = 0; i < (nuint)(rhs.VolumeConstraints.Count < lhs.VolumeConstraints.Count ? rhs.VolumeConstraints.Count : lhs.VolumeConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Volume l = ref CollectionsMarshal.AsSpan(lhs.VolumeConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Volume r = ref CollectionsMarshal.AsSpan(rhs.VolumeConstraints)[(int)i];
			CHECK(l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.mVertex[2] == r.mVertex[2] && l.mVertex[3] == r.mVertex[3]);
			CHECK((l.Compliance == r.Compliance && l.SixRestVolume == r.SixRestVolume));
		}

		CHECK(lhs.SkinnedConstraints.Count == rhs.SkinnedConstraints.Count);
		for (nuint i = 0; i < (nuint)(rhs.SkinnedConstraints.Count < lhs.SkinnedConstraints.Count ? rhs.SkinnedConstraints.Count : lhs.SkinnedConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.Skinned l = ref CollectionsMarshal.AsSpan(lhs.SkinnedConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.Skinned r = ref CollectionsMarshal.AsSpan(rhs.SkinnedConstraints)[(int)i];
			CHECK((l.mVertex == r.mVertex && l.MaxDistance == r.MaxDistance && l.BackStopDistance == r.BackStopDistance && l.BackStopRadius == r.BackStopRadius && l.NormalInfo == r.NormalInfo));
			for (uint j = 0; j < SoftBodySharedSettings.Skinned.MaxSkinWeights; ++j)
				CHECK((l.Weights[(int)j].InvBindIndex == r.Weights[(int)j].InvBindIndex && l.Weights[(int)j].Weight == r.Weights[(int)j].Weight));
		}

		CHECK(lhs.InvBindMatrices.Count == rhs.InvBindMatrices.Count);
		for (nuint i = 0; i < (nuint)(rhs.InvBindMatrices.Count < lhs.InvBindMatrices.Count ? rhs.InvBindMatrices.Count : lhs.InvBindMatrices.Count); ++i)
			CHECK((lhs.InvBindMatrices[(int)i].JointIndex == rhs.InvBindMatrices[(int)i].JointIndex && lhs.InvBindMatrices[(int)i].mInvBind == rhs.InvBindMatrices[(int)i].mInvBind));

		CHECK(lhs.LRAConstraints.Count == rhs.LRAConstraints.Count);
		for (nuint i = 0; i < (nuint)(rhs.LRAConstraints.Count < lhs.LRAConstraints.Count ? rhs.LRAConstraints.Count : lhs.LRAConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.LRA l = ref CollectionsMarshal.AsSpan(lhs.LRAConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.LRA r = ref CollectionsMarshal.AsSpan(rhs.LRAConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.MaxDistance == r.MaxDistance));
		}

		CHECK(lhs.RodStretchShearConstraints.Count == rhs.RodStretchShearConstraints.Count);
		for (nuint i = 0; i < (nuint)(rhs.RodStretchShearConstraints.Count < lhs.RodStretchShearConstraints.Count ? rhs.RodStretchShearConstraints.Count : lhs.RodStretchShearConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.RodStretchShear l = ref CollectionsMarshal.AsSpan(lhs.RodStretchShearConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.RodStretchShear r = ref CollectionsMarshal.AsSpan(rhs.RodStretchShearConstraints)[(int)i];
			CHECK((l.mVertex[0] == r.mVertex[0] && l.mVertex[1] == r.mVertex[1] && l.Length == r.Length && l.InvMass == r.InvMass && l.Compliance == r.Compliance && l.Bishop == r.Bishop));
		}

		CHECK(lhs.RodBendTwistConstraints.Count == rhs.RodBendTwistConstraints.Count);
		for (nuint i = 0; i < (nuint)(rhs.RodBendTwistConstraints.Count < lhs.RodBendTwistConstraints.Count ? rhs.RodBendTwistConstraints.Count : lhs.RodBendTwistConstraints.Count); ++i)
		{
			ref readonly SoftBodySharedSettings.RodBendTwist l = ref CollectionsMarshal.AsSpan(lhs.RodBendTwistConstraints)[(int)i];
			ref readonly SoftBodySharedSettings.RodBendTwist r = ref CollectionsMarshal.AsSpan(rhs.RodBendTwistConstraints)[(int)i];
			CHECK((l.Rod[0] == r.Rod[0] && l.Rod[1] == r.Rod[1] && l.Compliance == r.Compliance && l.Omega0 == r.Omega0));
		}

		CHECK(lhs.Materials.Count == rhs.Materials.Count);
	}

	// Create settings that use all constraint types
	private static SoftBodySharedSettings CreateSettingsWithAllConstraintTypes()
	{
		// Create a cloth with the first row kinematic and LRA and dihedral bend constraints
		uint numX = 6, numZ = 6;
		SoftBodySharedSettings settings = CreateCloth(numX, numZ, 0.2f, (_, z) => z == 0 ? 0.0f : 1.0f, new SoftBodySharedSettings.VertexAttributes(1.0e-4f, 1.0e-4f, 1.0e-3f, SoftBodySharedSettings.LRAType.EuclideanDistance, 1.1f), SoftBodySharedSettings.BendType.Dihedral);

		// Add a volume constraint
		settings.VolumeConstraints.Add(new SoftBodySharedSettings.Volume(1, 2, numX + 1, 2 * numX + 1, 1.0e-4f));
		settings.CalculateVolumeConstraintVolumes();

		// Add skinned constraints for the last row
		settings.InvBindMatrices.Add(new SoftBodySharedSettings.InvBind(0, Mat44.Identity()));
		for (uint x = 0; x < numX; ++x)
		{
			SoftBodySharedSettings.Skinned skinned = new(x + (numZ - 1) * numX, 0.1f, 0.05f, 10.0f);
			skinned.Weights[0] = new SoftBodySharedSettings.SkinWeight(0, 1.0f);
			settings.SkinnedConstraints.Add(skinned);
		}
		settings.CalculateSkinnedConstraintNormals();

		// Add rods along the second row
		for (uint x = 0; x < numX - 1; ++x)
		{
			settings.RodStretchShearConstraints.Add(new SoftBodySharedSettings.RodStretchShear(x + numX, x + 1 + numX, 1.0e-4f));
			if (x > 0)
				settings.RodBendTwistConstraints.Add(new SoftBodySharedSettings.RodBendTwist(x - 1, x, 1.0e-3f));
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
			v.Position = new Float3(-1, 0, 0);
			v.InvMass = 0;
			sharedSettings.Vertices.Add(v);
			v.Position = new Float3(1, 0, 0);
			sharedSettings.Vertices.Add(v);
			v.Position = new Float3(0, 0, -1);
			sharedSettings.Vertices.Add(v);
			v.Position = x3;
			v.InvMass = 1;
			sharedSettings.Vertices.Add(v);

			// Create the 2 triangles
			sharedSettings.AddFace(new SoftBodySharedSettings.Face(0, 1, 2));
			sharedSettings.AddFace(new SoftBodySharedSettings.Face(0, 3, 1));

			// Create edge and dihedral constraints
			SoftBodySharedSettings.VertexAttributes va = new();
			va.ShearCompliance = FLT_MAX;
			va.BendCompliance = 0;
			sharedSettings.CreateConstraints(new ReadOnlySpan<SoftBodySharedSettings.VertexAttributes>(in va), SoftBodySharedSettings.BendType.Dihedral);

			// Optimize the settings
			sharedSettings.Optimize();

			// Create the soft body
			SoftBodyCreationSettings sbSettings = new(sharedSettings, RVec3.Zero(), Quat.Identity(), Layers.MOVING);
			sbSettings.GravityFactor = 0.0f;
			sbSettings.AllowSleeping = false;
			sbSettings.UpdatePosition = false;
			Body body = bi.CreateSoftBody(sbSettings);
			bi.AddBody(body.GetID(), Activation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

			// Test 4 angles to see if there are singularities (the dot product between the triangles has the same value for 2 configurations)
			foreach (float angle in new[] { 0.0f, 90.0f, 180.0f, 270.0f })
			{
				// Perturb x3
				Vec3 perturbedX3 = new(x3);
				mp.GetVertex(3).Position = 0.5f * (Mat44.RotationX(DegreesToRadians(angle)) * perturbedX3);

				// Simulate
				c.Simulate(0.25f);

				// Should return to the original position
				CHECK_APPROX_EQUAL(mp.GetVertex(3).Position, new Vec3(x3), 1.0e-3f);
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
		SoftBodyCreationSettings sbBoxSettings = new(SoftBodySharedSettings.CreateCube(6, 0.2f), RVec3.Zero(), Quat.Identity(), Layers.MOVING);
		sbBoxSettings.GravityFactor = 0.0f;
		sbBoxSettings.LinearDamping = 0.0f;
		Body sbBox = bi.CreateSoftBody(sbBoxSettings);
		BodyID sbId = sbBox.GetID();
		bi.AddBody(sbId, Activation.Activate);
		float mass = 216; // 6 * 6 * 6 * 1 kg
		CHECK_APPROX_EQUAL(sbBox.GetMotionProperties().GetInverseMass(), 1.0f / mass);

		// Rigid body cube of same size and mass
		RVec3 rbBoxPos = new(0, 2, 0);
		BodyCreationSettings rbBoxSettings = new(new BoxShape(Vec3.Replicate(0.5f)), rbBoxPos, Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
		rbBoxSettings.GravityFactor = 0.0f;
		rbBoxSettings.LinearDamping = 0.0f;
		rbBoxSettings.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
		rbBoxSettings.MassPropertiesOverride.Mass = mass;
		Body rbBox = bi.CreateBody(rbBoxSettings);
		BodyID rbId = rbBox.GetID();
		bi.AddBody(rbId, Activation.Activate);

		// Simulate for 3 seconds while applying the same force
		int numSteps = 180;
		Vec3 force = new(10000.0f, 0, 0);
		for (int i = 0; i < numSteps; ++i)
		{
			bi.AddForce(sbId, force, Activation.Activate);
			bi.AddForce(rbId, force, Activation.Activate);
			c.SimulateSingleStep();
		}

		// Check that the rigid body moved as expected
		float totalTime = numSteps * c.GetStepDeltaTime();
		Vec3 acceleration = force / mass;
		RVec3 expectedPos = c.PredictPosition(rbBoxPos, Vec3.Zero(), acceleration, totalTime);
		CHECK_APPROX_EQUAL(rbBox.GetPosition(), expectedPos);
		Vec3 expectedVel = acceleration * totalTime;
		CHECK_APPROX_EQUAL(rbBox.GetLinearVelocity(), expectedVel, 1.0e-3f);
		CHECK_APPROX_EQUAL(rbBox.GetAngularVelocity(), Vec3.Zero());

		// Check that the soft body moved within 1% of that
		RVec3 expectedPosSB = expectedPos - rbBoxPos;
		CHECK_APPROX_EQUAL(sbBox.GetPosition(), expectedPosSB, 0.01f * expectedPosSB.Length());
		CHECK_APPROX_EQUAL(sbBox.GetLinearVelocity(), expectedVel, 2.0e-3f);
		CHECK_APPROX_EQUAL(sbBox.GetAngularVelocity(), Vec3.Zero(), 0.01f);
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
		SoftBodySharedSettings cube = SoftBodySharedSettings.CreateCube(6, 0.2f);

		foreach (Test test in new[] { Test.NoContactListener, Test.WithContactListener, Test.WithRejectingContactListener })
			foreach (MotionQuality motionQuality in new[] { MotionQuality.Discrete, MotionQuality.LinearCast })
			{
				PhysicsTestContext c = new(deltaTime, 1);
				c.ZeroGravity();
				BodyInterface bi = c.GetBodyInterface();

				// Create rigid body sphere approaching the cube
				BodyCreationSettings sphereSettings = new(new SphereShape(1.0f), sphereStartPos, Quat.Identity(), MotionType.Dynamic, Layers.MOVING);
				sphereSettings.MotionQuality = motionQuality;
				sphereSettings.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
				sphereSettings.MassPropertiesOverride.Mass = sphereMass;
				sphereSettings.LinearVelocity = sphereVelocity;
				sphereSettings.LinearDamping = 0.0f;
				Body sphere = c.CreateBody(sphereSettings, Activation.Activate);
				CHECK_APPROX_EQUAL(sphere.GetMotionProperties().GetInverseMass(), 1.0f / sphereMass);

				// Create soft body cube at origin (size 1 with 5 subdivisions)
				SoftBodyCreationSettings sbSettings = new(cube, RVec3.Zero(), Quat.Identity(), Layers.MOVING);
				Body softBody = bi.CreateSoftBody(sbSettings);
				bi.AddBody(softBody.GetID(), Activation.Activate);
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

				if (motionQuality == MotionQuality.Discrete || test == Test.WithRejectingContactListener)
				{
					// With discrete motion  quality / rejected contacts the sphere should have tunneled through the soft body without any collision
					CHECK_APPROX_EQUAL(sphere.GetPosition(), sphereStartPos + deltaTime * sphereVelocity);
					CHECK_APPROX_EQUAL(sphere.GetLinearVelocity(), sphereVelocity);
					CHECK(softBody.GetLinearVelocity() == Vec3.Zero());

					// No contacts should have been detected
					if (motionQuality == MotionQuality.Discrete)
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
					CHECK_APPROX_EQUAL(sphere.GetPosition(), new RVec3(1.5f, 0, 0), 1.001f * c.GetSystem().GetPhysicsSettings().PenetrationSlop);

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
			SoftBodyCreationSettings sbSettings = new(inSettings, RVec3.Zero(), Quat.Rotation(Vec3.AxisX(), 0.5f * JPH_PI), Layers.MOVING);
			sbSettings.AllowSleeping = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(body.GetID(), Activation.Activate);
			c.Simulate(2.0f);

			// Check that the LRA constraints are satisfied
			foreach (SoftBodySharedSettings.LRA lra in inSettings.LRAConstraints)
			{
				float distance = (float)(GetVertexPosition(body, lra.mVertex[1]) - GetVertexPosition(body, lra.mVertex[0])).Length();
				CHECK(distance <= lra.MaxDistance * 1.001f);
			}

			float maxDistance = 0.0f;
			for (uint x = 0; x < TestLRAConstraints_cNumX; ++x)
				maxDistance = (maxDistance < (float)(GetVertexPosition(body, vertexIndex(x, TestLRAConstraints_cNumZ - 1)) - GetVertexPosition(body, vertexIndex(x, 0))).Length() ? (float)(GetVertexPosition(body, vertexIndex(x, TestLRAConstraints_cNumZ - 1)) - GetVertexPosition(body, vertexIndex(x, 0))).Length() : maxDistance);
			return maxDistance;
		};

		// Without LRA constraints, a very stretchy cloth should stretch a lot
		float restLength = spacing * (TestLRAConstraints_cNumZ - 1);
		{
			SoftBodySharedSettings settings = CreateCloth(TestLRAConstraints_cNumX, TestLRAConstraints_cNumZ, spacing, invMass, new SoftBodySharedSettings.VertexAttributes(1.0e-2f, 1.0e-2f, FLT_MAX, SoftBodySharedSettings.LRAType.None), SoftBodySharedSettings.BendType.None);
			CHECK(settings.LRAConstraints.Count == 0);
			settings.Optimize();
			CHECK(simulate(settings) > 1.5f * restLength);
		}

		foreach (SoftBodySharedSettings.LRAType lraType in new[] { SoftBodySharedSettings.LRAType.EuclideanDistance, SoftBodySharedSettings.LRAType.GeodesicDistance })
		{
			SoftBodySharedSettings settings = CreateCloth(TestLRAConstraints_cNumX, TestLRAConstraints_cNumZ, spacing, invMass, new SoftBodySharedSettings.VertexAttributes(1.0e-2f, 1.0e-2f, FLT_MAX, lraType), SoftBodySharedSettings.BendType.None);

			// Each dynamic vertex should be attached to the kinematic vertex above it
			CHECK(settings.LRAConstraints.Count == TestLRAConstraints_cNumX * (TestLRAConstraints_cNumZ - 1));
			foreach (SoftBodySharedSettings.LRA lra in settings.LRAConstraints)
			{
				CHECK(settings.Vertices[(int)lra.mVertex[0]].InvMass == 0.0f);
				CHECK(settings.Vertices[(int)lra.mVertex[1]].InvMass > 0.0f);
				CHECK(lra.mVertex[0] == lra.mVertex[1] % TestLRAConstraints_cNumX);
				CHECK_APPROX_EQUAL(lra.MaxDistance, spacing * (lra.mVertex[1] / TestLRAConstraints_cNumX), 1.0e-5f);
			}

			// Recalculate the lengths with a multiplier
			settings.CalculateLRALengths(1.1f);
			foreach (SoftBodySharedSettings.LRA lra in settings.LRAConstraints)
				CHECK_APPROX_EQUAL(lra.MaxDistance, 1.1f * spacing * (lra.mVertex[1] / TestLRAConstraints_cNumX), 1.0e-5f);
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
		SoftBodySharedSettings settings = CreateRodChain();

		// The last rod should have been flipped so that it points in the same direction as the previous rod
		List<SoftBodySharedSettings.RodStretchShear> rods = settings.RodStretchShearConstraints;
		CHECK(rods[3].mVertex[0] == 3);
		CHECK(rods[3].mVertex[1] == 4);

		foreach (SoftBodySharedSettings.RodStretchShear r in rods)
		{
			// Check that the length and inverse mass are correct
			CHECK_APPROX_EQUAL(r.Length, 1.0f);
			CHECK(r.InvMass == (settings.Vertices[(int)r.mVertex[1]].InvMass < settings.Vertices[(int)r.mVertex[0]].InvMass ? settings.Vertices[(int)r.mVertex[1]].InvMass : settings.Vertices[(int)r.mVertex[0]].InvMass));

			// The Bishop frame Z axis should point along the rod
			Vec3 tangent = (new Vec3(settings.Vertices[(int)r.mVertex[1]].Position) - new Vec3(settings.Vertices[(int)r.mVertex[0]].Position)).Normalized();
			CHECK(r.Bishop.IsNormalized());
			CHECK_APPROX_EQUAL(r.Bishop.RotateAxisZ(), tangent, 1.0e-5f);
		}

		// The first two rods are aligned so should have the same Bishop frame
		CHECK_APPROX_EQUAL(rods[0].Bishop, rods[1].Bishop, 1.0e-5f);

		// For the bent rod, the frame should be rotated around the bend axis, so the axis perpendicular to both rods should be the same in both frames
		Vec3 bendAxis = Vec3.AxisZ();
		CHECK_APPROX_EQUAL(rods[1].Bishop.Conjugated() * bendAxis, rods[2].Bishop.Conjugated() * bendAxis, 1.0e-5f);

		// Check the rest rotation between rods
		foreach (SoftBodySharedSettings.RodBendTwist bt in settings.RodBendTwistConstraints)
			CHECK_APPROX_EQUAL(bt.Omega0, (rods[(int)bt.Rod[0]].Bishop.Conjugated() * rods[(int)bt.Rod[1]].Bishop).Normalized(), 1.0e-5f);

		settings.Optimize();

		// Simulate the chain under gravity, the first rod is static because its first vertex is static
		PhysicsTestContext c = new();
		SoftBodyCreationSettings sbSettings = new(settings, RVec3.Zero(), Quat.Identity(), Layers.MOVING);
		sbSettings.AllowSleeping = false;
		sbSettings.NumIterations = 20;
		Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
		c.GetBodyInterface().AddBody(body.GetID(), Activation.Activate);
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

		// Initial state of the rods should match the Bishop frames
		for (uint r = 0; r < rods.Count; ++r)
		{
			CHECK_APPROX_EQUAL(mp.GetRodRotation(r), rods[(int)r].Bishop);
			CHECK(mp.GetRodAngularVelocity(r) == Vec3.Zero());
		}

		c.Simulate(2.0f);

		// The bend twist constraints should prevent the chain from drooping
		CHECK_APPROX_EQUAL(GetVertexPosition(body, 4), new RVec3(2, -2, 0), 0.1f);

		for (uint r = 0; r < rods.Count; ++r)
		{
			// Rods should keep their length
			Vec3 delta = mp.GetVertex(rods[(int)r].mVertex[1]).Position - mp.GetVertex(rods[(int)r].mVertex[0]).Position;
			CHECK_APPROX_EQUAL(delta.Length(), 1.0f, 1.0e-2f);

			// The rotation of the rod should follow the vertices
			CHECK(mp.GetRodRotation(r).RotateAxisZ().Dot(delta.Normalized()) > 0.99f);
		}

		// The bend and twist constraints should keep the shape of the chain
		CHECK_APPROX_EQUAL((mp.GetVertex(3).Position - mp.GetVertex(1).Position).Length(), MathF.Sqrt(2.0f), 0.1f);
		CHECK_APPROX_EQUAL((mp.GetVertex(4).Position - mp.GetVertex(2).Position).Length(), 2.0f, 0.1f);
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
			SoftBodySharedSettings settings = CreateCloth(numX, numZ, 0.2f, (_, z) => z == 0 ? 0.0f : 1.0f, new SoftBodySharedSettings.VertexAttributes(1.0e-3f, 1.0e-3f, FLT_MAX));

			// Skin all vertices to a single joint
			settings.InvBindMatrices.Add(new SoftBodySharedSettings.InvBind(0, Mat44.Identity()));
			for (uint v = 0; v < settings.Vertices.Count; ++v)
			{
				bool kinematic = settings.Vertices[(int)v].InvMass == 0.0f;
				SoftBodySharedSettings.Skinned skinned = new(v, kinematic ? 0.0f : maxDistance, useBackStop ? backStopDistance : FLT_MAX, 40.0f);
				skinned.Weights[0] = new SoftBodySharedSettings.SkinWeight(0, 1.0f);
				settings.SkinnedConstraints.Add(skinned);
			}
			settings.CalculateSkinnedConstraintNormals();
			settings.Optimize();

			// All vertices are surrounded by faces
			foreach (SoftBodySharedSettings.Skinned s in settings.SkinnedConstraints)
				CHECK((s.NormalInfo >> 24) > 0);

			SoftBodyCreationSettings sbSettings = new(settings, RVec3.Zero(), Quat.Identity(), Layers.MOVING);
			sbSettings.AllowSleeping = false;
			sbSettings.UpdatePosition = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(body.GetID(), Activation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

			Action<Vec3, bool> skin = (translation, hardSkinAll) =>
			{
				Mat44 joint = Mat44.Translation(translation);
				mp.SkinVertices(body.GetCenterOfMassTransform(), new ReadOnlySpan<Mat44>(in joint), hardSkinAll, c.GetTempAllocator());
			};

			// Displace the vertices and hard skin them back
			foreach (ref SoftBodyVertex v in CollectionsMarshal.AsSpan(mp.GetVertices()))
			{
				v.Position += new Vec3(0, 1, 0);
				v.Velocity = new Vec3(1, 2, 3);
			}
			skin(Vec3.Zero(), true);
			for (uint v = 0; v < settings.Vertices.Count; ++v)
			{
				CHECK(mp.GetVertex(v).Position == new Vec3(settings.Vertices[(int)v].Position));
				CHECK(mp.GetVertex(v).Velocity == Vec3.Zero());
			}

			// Let the cloth hang under gravity
			for (int i = 0; i < 60; ++i)
			{
				skin(Vec3.Zero(), false);
				c.SimulateSingleStep();
			}

			// Check that the vertices are limited by the max distance and the back stop
			float minY = FLT_MAX;
			for (uint v = 0; v < settings.Vertices.Count; ++v)
			{
				Vec3 delta = mp.GetVertex(v).Position - new Vec3(settings.Vertices[(int)v].Position);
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
			for (uint v = 0; v < settings.Vertices.Count; ++v)
			{
				Vec3 delta = mp.GetVertex(v).Position - (new Vec3(settings.Vertices[(int)v].Position) + cTranslation);
				if (settings.Vertices[(int)v].InvMass == 0.0f)
					CHECK_APPROX_EQUAL(delta, Vec3.Zero(), 1.0e-5f);
				else
					CHECK(delta.Length() <= maxDistance + 1.0e-3f);
			}

			// With a max distance multiplier of 0 all vertices should be hard skinned
			mp.SetSkinnedMaxDistanceMultiplier(0.0f);
			CHECK(mp.GetSkinnedMaxDistanceMultiplier() == 0.0f);
			skin(cTranslation, false);
			c.SimulateSingleStep();
			for (uint v = 0; v < settings.Vertices.Count; ++v)
				CHECK_APPROX_EQUAL(mp.GetVertex(v).Position, new Vec3(settings.Vertices[(int)v].Position) + cTranslation, 1.0e-5f);
			mp.SetSkinnedMaxDistanceMultiplier(1.0f);

			// When skin constraints are disabled, skinning only moves the kinematic vertices
			mp.SetEnableSkinConstraints(false);
			CHECK(!mp.GetEnableSkinConstraints());
			List<Vec3> positionsBefore = new();
			foreach (SoftBodyVertex v in mp.GetVertices())
				positionsBefore.Add(v.Position);
			Vec3 translation2 = new(0, 2, 0);
			skin(translation2, false);
			for (uint v = 0; v < settings.Vertices.Count; ++v)
				if (settings.Vertices[(int)v].InvMass == 0.0f)
					CHECK(mp.GetVertex(v).Position == new Vec3(settings.Vertices[(int)v].Position) + translation2);
				else
					CHECK(mp.GetVertex(v).Position == positionsBefore[(int)v]);
		}
	}

	// Test that pressure inflates a soft body
	[Fact]
	public void TestPressure()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();

		// Create a cube without volume constraints and with soft edges
		SoftBodySharedSettings cube = SoftBodySharedSettings.CreateCube(5, 0.25f);
		cube.VolumeConstraints.Clear();
		foreach (ref SoftBodySharedSettings.Edge e in CollectionsMarshal.AsSpan(cube.EdgeConstraints))
			e.Compliance = 1.0e-4f;
		cube.Optimize();

		Body[] bodies = new Body[2];
		for (int i = 0; i < 2; ++i)
		{
			SoftBodyCreationSettings sbSettings = new(cube, new RVec3(i * 3.0f, 0, 0), Quat.Identity(), Layers.MOVING);
			sbSettings.AllowSleeping = false;
			sbSettings.Pressure = i == 0 ? 0.0f : 1000.0f;
			bodies[i] = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(bodies[i].GetID(), Activation.Activate);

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
		SoftBodySharedSettings settings = CreateSettingsWithAllConstraintTypes();
		CHECK(!(settings.EdgeConstraints.Count == 0));
		CHECK(!(settings.DihedralBendConstraints.Count == 0));
		CHECK(!(settings.VolumeConstraints.Count == 0));
		CHECK(!(settings.SkinnedConstraints.Count == 0));
		CHECK(!(settings.LRAConstraints.Count == 0));
		CHECK(!(settings.RodStretchShearConstraints.Count == 0));
		CHECK(!(settings.RodBendTwistConstraints.Count == 0));

		// Clone should be identical
		SoftBodySharedSettings clone = settings.Clone();
		CheckSettingsEqual(settings, clone);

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
		CheckSettingsEqual(settings, restored);

		// Save / restore with materials, saving the same settings twice should only store it once
		{
			PhysicsMaterial material = new();
			settings.Materials = [material];

			MemoryStream data = new();
			StreamOutWrapper streamOut = new(data);
			Dictionary<SoftBodySharedSettings, uint> settingsMap = new();
			Dictionary<PhysicsMaterial, uint> materialMap = new();
			settings.SaveWithMaterials(streamOut, settingsMap, materialMap);
			settings.SaveWithMaterials(streamOut, settingsMap, materialMap);
			CHECK(settingsMap.Count == 1);
			CHECK(materialMap.Count == 1);

			data.Position = 0;
			StreamInWrapper streamIn = new(data);
			List<SoftBodySharedSettings> idToSettings = new();
			List<PhysicsMaterial> idToMaterial = new();
			Result<SoftBodySharedSettings> result1 = SoftBodySharedSettings.RestoreWithMaterials(streamIn, idToSettings, idToMaterial);
			CHECK(result1.IsValid());
			Result<SoftBodySharedSettings> result2 = SoftBodySharedSettings.RestoreWithMaterials(streamIn, idToSettings, idToMaterial);
			CHECK(result2.IsValid());
			CHECK(result1.Get() == result2.Get());
			CheckSettingsEqual(settings, result1.Get());
			CHECK(result1.Get().Materials.Count == 1);
			CHECK(result1.Get().Materials[0] != null);

			// Reading past the end should fail
			Result<SoftBodySharedSettings> result3 = SoftBodySharedSettings.RestoreWithMaterials(streamIn, idToSettings, idToMaterial);
			CHECK(result3.HasError());
		}

		// Simulate the original and the restored settings, they should behave identically (this also checks the private data)
		List<Vec3>[] positions = [new List<Vec3>(), new List<Vec3>()];
		SoftBodySharedSettings[] toSimulate = [settings, restored];
		for (int i = 0; i < 2; ++i)
		{
			PhysicsTestContext c = new();
			SoftBodyCreationSettings sbSettings = new(toSimulate[i], RVec3.Zero(), Quat.Identity(), Layers.MOVING);
			sbSettings.AllowSleeping = false;
			Body body = c.GetBodyInterface().CreateSoftBody(sbSettings);
			c.GetBodyInterface().AddBody(body.GetID(), Activation.Activate);
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();
			Mat44 joint = Mat44.Identity();
			mp.SkinVertices(body.GetCenterOfMassTransform(), new ReadOnlySpan<Mat44>(in joint), true, c.GetTempAllocator());
			c.Simulate(0.5f);
			foreach (SoftBodyVertex v in mp.GetVertices())
			{
				CHECK(!v.Position.IsNaN());
				positions[i].Add(v.Position);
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
		SoftBodySharedSettings[] settings = [CreateSettingsWithAllConstraintTypes(), CreateRodChain()];
		settings[1].Optimize();
		Body[] bodies = new Body[2];
		for (int i = 0; i < 2; ++i)
		{
			SoftBodyCreationSettings sbSettings = new(settings[i], new RVec3(i * 5.0f, 0, 0), Quat.Identity(), Layers.MOVING);
			sbSettings.AllowSleeping = false;
			bodies[i] = bi.CreateSoftBody(sbSettings);
			bi.AddBody(bodies[i].GetID(), Activation.Activate);
		}

		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)bodies[0].GetMotionProperties();
		Action<int> skin = (step) =>
		{
			Mat44 joint = Mat44.Translation(new Vec3(0, 0.01f * step, 0));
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
					result.Add(v.Position);
					result.Add(v.Velocity);
				}
				for (uint r = 0; r < (uint)bmp.GetSettings().RodStretchShearConstraints.Count; ++r)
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

		SoftBodyCreationSettings sbSettings = new(SoftBodySharedSettings.CreateCube(4, 0.25f), RVec3.Zero(), Quat.Identity(), Layers.MOVING);
		sbSettings.LinearDamping = 0.0f;
		Body body = bi.CreateSoftBody(sbSettings);
		CHECK(!body.IsInBroadPhase());
		SoftBodyMotionProperties mp = (SoftBodyMotionProperties)body.GetMotionProperties();

		// Update the body manually for 1 second
		const int NumSteps = 60;
		for (int i = 0; i < NumSteps; ++i)
			mp.CustomUpdate(c.GetDeltaTime(), body, c.GetSystem());

		// The body should have fallen
		float totalTime = NumSteps * c.GetDeltaTime();
		RVec3 expectedPosition = c.PredictPosition(RVec3.Zero(), Vec3.Zero(), c.GetSystem().GetGravity(), totalTime);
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
		SoftBodyCreationSettings sbSettings = new(SoftBodySharedSettings.CreateCube(5, 0.25f), RVec3.Zero(), Quat.Identity(), Layers.MOVING);
		sbSettings.AllowSleeping = false;
		Body softBody = bi.CreateSoftBody(sbSettings);
		bi.AddBody(softBody.GetID(), Activation.Activate);

		// Sensor that overlaps with the soft body
		BodyCreationSettings sensorSettings = new(new BoxShape(Vec3.Replicate(0.3f)), new RVec3(0.5f, 0, 0), Quat.Identity(), MotionType.Static, Layers.SENSOR);
		sensorSettings.IsSensor = true;
		BodyID sensorId = bi.CreateAndAddBody(sensorSettings, Activation.DontActivate);

		// Sensor whose bounding box overlaps with the soft body but that doesn't contain any vertices
		BodyCreationSettings sensor2Settings = new(new SphereShape(0.05f), new RVec3(0.125f, 0, 0), Quat.Identity(), MotionType.Static, Layers.SENSOR);
		sensor2Settings.IsSensor = true;
		BodyID sensor2Id = bi.CreateAndAddBody(sensor2Settings, Activation.DontActivate);

		c.SimulateSingleStep();

		// Both sensors should have been validated, but only the first one should be in contact
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Validate, softBody.GetID(), sensorId));
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Add, softBody.GetID(), sensorId));
		CHECK(listener.Contains(LoggingSoftBodyContactListener.EType.Validate, softBody.GetID(), sensor2Id));
		CHECK(!listener.Contains(LoggingSoftBodyContactListener.EType.Add, softBody.GetID(), sensor2Id));

		// Sensors should not affect the soft body
		foreach (SoftBodyVertex v in ((SoftBodyMotionProperties)softBody.GetMotionProperties()).GetVertices())
			CHECK(v.Velocity == Vec3.Zero());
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
		Shape[] shapes = [new ConvexHullShapeSettings(bigPoints).Create().Get(), new ScaledShape(hull, Vec3.Replicate(2.0f)), new ScaledShape(hull, new Vec3(-2, 2, 2))];

		foreach (Shape shape in shapes)
		{
			PhysicsTestContext c = new();
			BodyInterface bi = c.GetBodyInterface();

			// Floor with top at y = 0
			bi.CreateAndAddBody(new BodyCreationSettings(shape, new RVec3(0, -0.5f, 0), Quat.Identity(), MotionType.Static, Layers.NON_MOVING), Activation.DontActivate);

			// Drop a soft body cube on it
			SoftBodyCreationSettings sbSettings = new(SoftBodySharedSettings.CreateCube(5, 0.25f), new RVec3(0, 1, 0), Quat.Identity(), Layers.MOVING);
			Body softBody = bi.CreateSoftBody(sbSettings);
			bi.AddBody(softBody.GetID(), Activation.Activate);

			c.Simulate(2.0f);

			// Check that the soft body rests on the floor
			SoftBodyMotionProperties mp = (SoftBodyMotionProperties)softBody.GetMotionProperties();
			float minY = FLT_MAX;
			for (uint v = 0; v < mp.GetVertices().Count; ++v)
				minY = (float)(GetVertexPosition(softBody, v).GetY()) < minY ? (float)(GetVertexPosition(softBody, v).GetY()) : minY;
			CHECK_APPROX_EQUAL(minY, 0.0f, 1.0e-5f);
		}
	}
}

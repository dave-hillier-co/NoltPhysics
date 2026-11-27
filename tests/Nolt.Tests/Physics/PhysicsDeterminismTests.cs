// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class PhysicsDeterminismTests
{
	private struct BodyProperties
	{
		public BodyProperties() { }

		public RVec3	mPositionCOM;
		public Quat	mRotation;
		public Vec3	mLinearVelocity;
		public Vec3	mAngularVelocity;
		public AABox	mBounds = new AABox();
		public bool	mIsActive;
	}

	/// <summary>
	/// Extract all relevant properties of a body for the test
	/// </summary>
	private static void GetBodyProperties(ref PhysicsTestContext ioContext, in BodyID inBodyID, out BodyProperties outProperties)
	{
		outProperties = default;
		using var @lock = new BodyLockRead(ioContext.GetSystem().GetBodyLockInterface(), inBodyID);
		if (@lock.SucceededAndIsInBroadPhase())
		{
			Body body = @lock.GetBody();
			outProperties.mIsActive = body.IsActive();
			outProperties.mPositionCOM = body.GetCenterOfMassPosition();
			outProperties.mRotation = body.GetRotation();
			outProperties.mLinearVelocity = body.GetLinearVelocity();
			outProperties.mAngularVelocity = body.GetAngularVelocity();
			outProperties.mBounds = body.GetWorldSpaceBounds();
		}
		else
		{
			CHECK(false);
		}
	}

	/// <summary>
	/// Step two physics simulations for inTotalTime and check after each step that the simulations are identical
	/// </summary>
	private static void CompareSimulations(ref PhysicsTestContext ioContext1, ref PhysicsTestContext ioContext2, float inTotalTime)
	{
		CHECK(ioContext1.GetDeltaTime() == ioContext2.GetDeltaTime());

		// Step until we've stepped for inTotalTime
		for (float t = 0; t <= inTotalTime; t += ioContext1.GetDeltaTime())
		{
			// Step the simulation
			ioContext1.SimulateSingleStep();
			ioContext2.SimulateSingleStep();

			// Get all bodies
			BodyIDVector bodies1 = new BodyIDVector(), bodies2 = new BodyIDVector();
			ioContext1.GetSystem().GetBodies(ref bodies1);
			ioContext2.GetSystem().GetBodies(ref bodies2);
			CHECK(bodies1.Count == bodies2.Count);

			// Loop over all bodies
			for (size_t b = 0; b < (size_t)(bodies2.Count < bodies1.Count ? bodies2.Count : bodies1.Count); ++b)
			{
				// Check that the body ID's match
				BodyID b1_id = bodies1[(int)b];
				BodyID b2_id = bodies2[(int)b];
				CHECK(b1_id == b2_id);

				// Get the properties of the body
				BodyProperties properties1 = new BodyProperties(), properties2 = new BodyProperties();
				GetBodyProperties(ref ioContext1, b1_id, out properties1);
				GetBodyProperties(ref ioContext2, b2_id, out properties2);
				CHECK(properties1.mIsActive == properties2.mIsActive);
				CHECK(properties1.mPositionCOM == properties2.mPositionCOM);
				CHECK(properties1.mRotation == properties2.mRotation);
				CHECK(properties1.mLinearVelocity == properties2.mLinearVelocity);
				CHECK(properties1.mAngularVelocity == properties2.mAngularVelocity);
				CHECK(properties1.mBounds.mMin == properties2.mBounds.mMin);
				CHECK(properties1.mBounds.mMax == properties2.mBounds.mMax);
			}
		}
	}

	private static void CreateGridOfBoxesDiscrete(ref PhysicsTestContext ioContext)
	{
		UnitTestRandom random = new UnitTestRandom();
		var restitution = new UniformRealDistribution<float>(0.0f, 1.0f);

		ioContext.CreateFloor();

		for (int x = 0; x < 5; ++x)
			for (int z = 0; z < 5; ++z)
			{
				Body body = ioContext.CreateBox(new RVec3((float)x, 5.0f, (float)z), Quat.sRandom(random), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.1f));
				body.SetRestitution(restitution.Invoke(random));
				body.SetLinearVelocity(Vec3.sRandom(random));
			}
	}

	[Fact]
	public void TestGridOfBoxesDiscrete()
	{
		PhysicsTestContext c1 = new PhysicsTestContext(1.0f / 60.0f, 1, 0);
		CreateGridOfBoxesDiscrete(ref c1);

		PhysicsTestContext c2 = new PhysicsTestContext(1.0f / 60.0f, 1, 15);
		CreateGridOfBoxesDiscrete(ref c2);

		CompareSimulations(ref c1, ref c2, 5.0f);
	}

	private static void CreateGridOfBoxesLinearCast(ref PhysicsTestContext ioContext)
	{
		UnitTestRandom random = new UnitTestRandom();
		var restitution = new UniformRealDistribution<float>(0.0f, 1.0f);

		ioContext.CreateFloor();

		for (int x = 0; x < 5; ++x)
			for (int z = 0; z < 5; ++z)
			{
				Body body = ioContext.CreateBox(new RVec3((float)x, 5.0f, (float)z), Quat.sRandom(random), EMotionType.Dynamic, EMotionQuality.LinearCast, Layers.MOVING, Vec3.sReplicate(0.1f));
				body.SetRestitution(restitution.Invoke(random));
				body.SetLinearVelocity(Vec3.sRandom(random) - new Vec3(0, -5.0f, 0));
			}
	}

	[Fact]
	public void TestGridOfBoxesLinearCast()
	{
		PhysicsTestContext c1 = new PhysicsTestContext(1.0f / 60.0f, 1, 0);
		CreateGridOfBoxesLinearCast(ref c1);

		PhysicsTestContext c2 = new PhysicsTestContext(1.0f / 60.0f, 1, 15);
		CreateGridOfBoxesLinearCast(ref c2);

		CompareSimulations(ref c1, ref c2, 5.0f);
	}

	private static void CreateGridOfBoxesConstrained(ref PhysicsTestContext ioContext)
	{
		UnitTestRandom random = new UnitTestRandom();
		var restitution = new UniformRealDistribution<float>(0.0f, 1.0f);

		ioContext.CreateFloor();

		const int cNumPerAxis = 5;

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable group_filter = new GroupFilterTable(cNumPerAxis);
		for (uint32 i = 0; i < cNumPerAxis - 1; ++i)
			group_filter.DisableCollision(i, i + 1);

		// Create a number of chains
		for (int x = 0; x < cNumPerAxis; ++x)
		{
			// Create a chain of bodies connected with swing twist constraints
			Body? prev_body = null;
			for (int z = 0; z < cNumPerAxis; ++z)
			{
				RVec3 body_pos = new RVec3((float)x, 5.0f, 0.2f * (float)z);
				Body body = ioContext.CreateBox(body_pos, Quat.sRandom(random), EMotionType.Dynamic, EMotionQuality.Discrete, Layers.MOVING, Vec3.sReplicate(0.1f));
				body.SetRestitution(restitution.Invoke(random));
				body.SetLinearVelocity(Vec3.sRandom(random));
				body.SetCollisionGroup(new CollisionGroup(group_filter, (uint32)x, (uint32)z));

				// Constrain the body to the previous body
				if (prev_body != null)
				{
					SwingTwistConstraintSettings st = new SwingTwistConstraintSettings();
					st.mPosition1 = st.mPosition2 = body_pos - new Vec3(0, 0, 0.1f);
					st.mTwistAxis1 = st.mTwistAxis2 = Vec3.sAxisZ();
					st.mPlaneAxis1 = st.mPlaneAxis2 = Vec3.sAxisX();
					st.mNormalHalfConeAngle = DegreesToRadians(45.0f);
					st.mPlaneHalfConeAngle = DegreesToRadians(30.0f);
					st.mTwistMinAngle = DegreesToRadians(-15.0f);
					st.mTwistMaxAngle = DegreesToRadians(15.0f);
					Constraint constraint = st.Create(prev_body, body);
					ioContext.GetSystem().AddConstraint(constraint);
				}

				prev_body = body;
			}
		}
	}

	[Fact]
	public void TestGridOfBoxesConstrained()
	{
		PhysicsTestContext c1 = new PhysicsTestContext(1.0f / 60.0f, 1, 0);
		CreateGridOfBoxesConstrained(ref c1);

		PhysicsTestContext c2 = new PhysicsTestContext(1.0f / 60.0f, 1, 15);
		CreateGridOfBoxesConstrained(ref c2);

		CompareSimulations(ref c1, ref c2, 5.0f);
	}
}

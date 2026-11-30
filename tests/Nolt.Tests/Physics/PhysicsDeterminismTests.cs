// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class PhysicsDeterminismTests
{
	private struct BodyProperties
	{
		public BodyProperties() { }

		public RVec3	PositionCOM;
		public Quat	Rotation;
		public Vec3	LinearVelocity;
		public Vec3	AngularVelocity;
		public AABox	Bounds = new();
		public bool	IsActive;
	}

	/// <summary>
	/// Extract all relevant properties of a body for the test
	/// </summary>
	private static void GetBodyProperties(ref PhysicsTestContext context, in BodyID bodyID, out BodyProperties properties)
	{
		properties = default;
		using var @lock = new BodyLockRead(context.GetSystem().GetBodyLockInterface(), bodyID);
		if (@lock.SucceededAndIsInBroadPhase())
		{
			Body body = @lock.GetBody();
			properties.IsActive = body.IsActive();
			properties.PositionCOM = body.GetCenterOfMassPosition();
			properties.Rotation = body.GetRotation();
			properties.LinearVelocity = body.GetLinearVelocity();
			properties.AngularVelocity = body.GetAngularVelocity();
			properties.Bounds = body.GetWorldSpaceBounds();
		}
		else
		{
			CHECK(false);
		}
	}

	/// <summary>
	/// Step two physics simulations for inTotalTime and check after each step that the simulations are identical
	/// </summary>
	private static void CompareSimulations(ref PhysicsTestContext context1, ref PhysicsTestContext context2, float totalTime)
	{
		CHECK(context1.GetDeltaTime() == context2.GetDeltaTime());

		// Step until we've stepped for inTotalTime
		for (float t = 0; t <= totalTime; t += context1.GetDeltaTime())
		{
			// Step the simulation
			context1.SimulateSingleStep();
			context2.SimulateSingleStep();

			// Get all bodies
			BodyIDVector bodies1 = new(), bodies2 = new();
			context1.GetSystem().GetBodies(ref bodies1);
			context2.GetSystem().GetBodies(ref bodies2);
			CHECK(bodies1.Count == bodies2.Count);

			// Loop over all bodies
			for (nuint b = 0; b < (nuint)(bodies2.Count < bodies1.Count ? bodies2.Count : bodies1.Count); ++b)
			{
				// Check that the body ID's match
				BodyID b1Id = bodies1[(int)b];
				BodyID b2Id = bodies2[(int)b];
				CHECK(b1Id == b2Id);

				// Get the properties of the body
				BodyProperties properties1 = new(), properties2 = new();
				GetBodyProperties(ref context1, b1Id, out properties1);
				GetBodyProperties(ref context2, b2Id, out properties2);
				CHECK(properties1.IsActive == properties2.IsActive);
				CHECK(properties1.PositionCOM == properties2.PositionCOM);
				CHECK(properties1.Rotation == properties2.Rotation);
				CHECK(properties1.LinearVelocity == properties2.LinearVelocity);
				CHECK(properties1.AngularVelocity == properties2.AngularVelocity);
				CHECK(properties1.Bounds.Min == properties2.Bounds.Min);
				CHECK(properties1.Bounds.Max == properties2.Bounds.Max);
			}
		}
	}

	private static void CreateGridOfBoxesDiscrete(ref PhysicsTestContext context)
	{
		UnitTestRandom random = new();
		var restitution = new UniformRealDistribution<float>(0.0f, 1.0f);

		context.CreateFloor();

		for (int x = 0; x < 5; ++x)
			for (int z = 0; z < 5; ++z)
			{
				Body body = context.CreateBox(new RVec3((float)x, 5.0f, (float)z), Quat.Random(random), MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING, Vec3.Replicate(0.1f));
				body.SetRestitution(restitution.Invoke(random));
				body.SetLinearVelocity(Vec3.Random(random));
			}
	}

	[Fact]
	public void TestGridOfBoxesDiscrete()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1, 0);
		CreateGridOfBoxesDiscrete(ref c1);

		PhysicsTestContext c2 = new(1.0f / 60.0f, 1, 15);
		CreateGridOfBoxesDiscrete(ref c2);

		CompareSimulations(ref c1, ref c2, 5.0f);
	}

	private static void CreateGridOfBoxesLinearCast(ref PhysicsTestContext context)
	{
		UnitTestRandom random = new();
		var restitution = new UniformRealDistribution<float>(0.0f, 1.0f);

		context.CreateFloor();

		for (int x = 0; x < 5; ++x)
			for (int z = 0; z < 5; ++z)
			{
				Body body = context.CreateBox(new RVec3((float)x, 5.0f, (float)z), Quat.Random(random), MotionType.Dynamic, MotionQuality.LinearCast, Layers.MOVING, Vec3.Replicate(0.1f));
				body.SetRestitution(restitution.Invoke(random));
				body.SetLinearVelocity(Vec3.Random(random) - new Vec3(0, -5.0f, 0));
			}
	}

	[Fact]
	public void TestGridOfBoxesLinearCast()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1, 0);
		CreateGridOfBoxesLinearCast(ref c1);

		PhysicsTestContext c2 = new(1.0f / 60.0f, 1, 15);
		CreateGridOfBoxesLinearCast(ref c2);

		CompareSimulations(ref c1, ref c2, 5.0f);
	}

	private static void CreateGridOfBoxesConstrained(ref PhysicsTestContext context)
	{
		UnitTestRandom random = new();
		var restitution = new UniformRealDistribution<float>(0.0f, 1.0f);

		context.CreateFloor();

		const int NumPerAxis = 5;

		// Build a collision group filter that disables collision between adjacent bodies
		GroupFilterTable groupFilter = new(NumPerAxis);
		for (uint i = 0; i < NumPerAxis - 1; ++i)
			groupFilter.DisableCollision(i, i + 1);

		// Create a number of chains
		for (int x = 0; x < NumPerAxis; ++x)
		{
			// Create a chain of bodies connected with swing twist constraints
			Body? prevBody = null;
			for (int z = 0; z < NumPerAxis; ++z)
			{
				RVec3 bodyPos = new((float)x, 5.0f, 0.2f * (float)z);
				Body body = context.CreateBox(bodyPos, Quat.Random(random), MotionType.Dynamic, MotionQuality.Discrete, Layers.MOVING, Vec3.Replicate(0.1f));
				body.SetRestitution(restitution.Invoke(random));
				body.SetLinearVelocity(Vec3.Random(random));
				body.SetCollisionGroup(new CollisionGroup(groupFilter, (uint)x, (uint)z));

				// Constrain the body to the previous body
				if (prevBody != null)
				{
					SwingTwistConstraintSettings st = new();
					st.Position1 = st.Position2 = bodyPos - new Vec3(0, 0, 0.1f);
					st.TwistAxis1 = st.TwistAxis2 = Vec3.AxisZ();
					st.PlaneAxis1 = st.PlaneAxis2 = Vec3.AxisX();
					st.NormalHalfConeAngle = DegreesToRadians(45.0f);
					st.PlaneHalfConeAngle = DegreesToRadians(30.0f);
					st.TwistMinAngle = DegreesToRadians(-15.0f);
					st.TwistMaxAngle = DegreesToRadians(15.0f);
					Constraint constraint = st.Create(prevBody, body);
					context.GetSystem().AddConstraint(constraint);
				}

				prevBody = body;
			}
		}
	}

	[Fact]
	public void TestGridOfBoxesConstrained()
	{
		PhysicsTestContext c1 = new(1.0f / 60.0f, 1, 0);
		CreateGridOfBoxesConstrained(ref c1);

		PhysicsTestContext c2 = new(1.0f / 60.0f, 1, 15);
		CreateGridOfBoxesConstrained(ref c2);

		CompareSimulations(ref c1, ref c2, 5.0f);
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Linq;

namespace Nolt;

public class RagdollTests
{
	public const int NumParts = 4;
	public const float HalfExtent = 0.25f;

	// Rest pose positions of the parts
	public static readonly Vec3[] Positions = [new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 0, 0), new Vec3(-1, 0, 0)];

	// Create a ragdoll with the following structure:
	//
	// 3 -- 0 -- 1 -- 2
	//
	// 0 is the root, 1 and 3 are connected to 0 with a swing twist constraint, 2 is connected to 1 with a hinge constraint
	private static RagdollSettings CreateRagdollSettings(MotionType motionType, ReadOnlySpan<float> densities = default)
	{
		Skeleton skeleton = new();
		skeleton.AddJoint("Root");
		skeleton.AddJoint("Child1", 0);
		skeleton.AddJoint("Child2", 1);
		skeleton.AddJoint("Child3", 0);

		RagdollSettings settings = new();
		settings.Skeleton = skeleton;
		settings.Parts.Resize(NumParts);
		for (int p = 0; p < NumParts; ++p)
		{
			RagdollSettings.Part part = settings.Parts[p];
			part.SetShape(new BoxShape(Vec3.Replicate(HalfExtent), 0.05f));
			part.Position = (RVec3)Positions[p];
			part.MotionType = motionType;
			part.mObjectLayer = Layers.MOVING;
			if (!densities.IsEmpty)
			{
				part.OverrideMassProperties = OverrideMassProperties.CalculateInertia;
				part.MassPropertiesOverride.Mass = densities[p] * Cubed(2.0f * HalfExtent);
			}
		}

		// Swing twist constraints between 0 - 1 and 0 - 3
		foreach (int p in new int[] { 1, 3 })
		{
			SwingTwistConstraintSettings constraint = new();
			constraint.Position1 = constraint.Position2 = (RVec3)(0.5f * (Positions[0] + Positions[p]));
			constraint.TwistAxis1 = constraint.TwistAxis2 = (Positions[p] - Positions[0]).Normalized();
			constraint.PlaneAxis1 = constraint.PlaneAxis2 = Vec3.AxisY();
			constraint.NormalHalfConeAngle = DegreesToRadians(80.0f);
			constraint.PlaneHalfConeAngle = DegreesToRadians(80.0f);
			constraint.TwistMinAngle = DegreesToRadians(-80.0f);
			constraint.TwistMaxAngle = DegreesToRadians(80.0f);
			settings.Parts[p].ToParent = constraint;
		}

		// Hinge constraint between 1 - 2
		HingeConstraintSettings hinge = new();
		hinge.Point1 = hinge.Point2 = (RVec3)(0.5f * (Positions[1] + Positions[2]));
		hinge.HingeAxis1 = hinge.HingeAxis2 = Vec3.AxisZ();
		hinge.NormalAxis1 = hinge.NormalAxis2 = Vec3.AxisX();
		settings.Parts[2].ToParent = hinge;

		settings.CalculateBodyIndexToConstraintIndex();
		settings.CalculateConstraintIndexToBodyIdxPair();

		return settings;
	}

	[Fact]
	public void TestRagdollStabilizeNoJoints()
	{
		RagdollSettings settings = new();
		settings.Skeleton = new Skeleton();
		CHECK(settings.Stabilize());
	}

	[Fact]
	public void TestRagdollStabilize()
	{
		// Create a ragdoll with large mass differences
		Span<float> densities = [1000.0f, 10.0f, 1000.0f, 500.0f];
		RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic, densities);

		// Calculate the original mass properties
		float originalTotalMass = 0.0f;
		Span<MassProperties> original = stackalloc MassProperties[NumParts];
		for (int p = 0; p < NumParts; ++p)
		{
			original[p] = settings.Parts[p].GetMassProperties();
			originalTotalMass += original[p].Mass;
		}

		CHECK(settings.Stabilize());

		// Check that mass properties are now provided
		float totalMass = 0.0f;
		foreach (RagdollSettings.Part p in settings.Parts)
		{
			CHECK(p.OverrideMassProperties == OverrideMassProperties.MassAndInertiaProvided);
			totalMass += p.MassPropertiesOverride.Mass;
		}

		// Total mass should be preserved
		CHECK_APPROX_EQUAL(totalMass, originalTotalMass, 1.0e-3f * originalTotalMass);

		// The mass ratio between parent and child should be limited
		for (int p = 1; p < NumParts; ++p)
		{
			int parent = settings.Skeleton.GetJoint(p).ParentJointIndex;
			float ratio = settings.Parts[p].MassPropertiesOverride.Mass / settings.Parts[parent].MassPropertiesOverride.Mass;
			CHECK(ratio >= 0.8f - 1.0e-5f); // cMinMassRatio
			CHECK(ratio <= 1.2f + 1.0e-5f); // cMaxMassRatio
		}

		// Inertia should be at least the inertia scaled by the new mass, for the leaves it should be equal to that
		for (int p = 0; p < NumParts; ++p)
		{
			RagdollSettings.Part part = settings.Parts[p];
			Vec3 scaledInertia = original[p].Inertia.GetDiagonal3() * (part.MassPropertiesOverride.Mass / original[p].Mass);
			Vec3 inertia = part.MassPropertiesOverride.Inertia.GetDiagonal3();
			if (p == 2 || p == 3)
				CHECK_APPROX_EQUAL(inertia, scaledInertia, 1.0e-3f * scaledInertia.Length());
			else
				CHECK(Vec3.GreaterOrEqual(inertia, scaledInertia * (1.0f - 1.0e-5f)).TestAllXYZTrue());
		}

		// The root has 2 children, its inertia should have been increased
		Vec3 rootScaledInertia = original[0].Inertia.GetDiagonal3() * (settings.Parts[0].MassPropertiesOverride.Mass / original[0].Mass);
		CHECK(Vec3.Greater(settings.Parts[0].MassPropertiesOverride.Inertia.GetDiagonal3(), 1.1f * rootScaledInertia).TestAllXYZTrue());
	}

	[Fact]
	public void TestRagdollStabilizeStaticRoot()
	{
		Span<float> densities = [1000.0f, 10.0f, 1000.0f, 500.0f];
		RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic, densities);
		settings.Parts[0].MotionType = MotionType.Static;
		MassProperties part3 = settings.Parts[3].GetMassProperties();

		CHECK(settings.Stabilize());

		// The static root should not have been touched
		CHECK(settings.Parts[0].OverrideMassProperties == OverrideMassProperties.CalculateInertia);

		// Part 3 forms a chain on its own and cannot redistribute mass
		CHECK(settings.Parts[3].OverrideMassProperties == OverrideMassProperties.MassAndInertiaProvided);
		CHECK_APPROX_EQUAL(settings.Parts[3].MassPropertiesOverride.Mass, part3.Mass);
		CHECK_APPROX_EQUAL(settings.Parts[3].MassPropertiesOverride.Inertia, part3.Inertia);

		// Part 1 and 2 form a chain, the mass ratio should be limited
		float ratio = settings.Parts[2].MassPropertiesOverride.Mass / settings.Parts[1].MassPropertiesOverride.Mass;
		CHECK_APPROX_EQUAL(ratio, 1.2f, 1.0e-5f);
	}

	[Fact]
	public void TestRagdollCalculateConstraintPriorities()
	{
		RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
		settings.AdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(1, 3, new DistanceConstraintSettings()));

		uint basePriority = 10;
		settings.CalculateConstraintPriorities(basePriority);

		// Constraints closer to the root should have a higher priority
		CHECK(settings.Parts[1].ToParent.ConstraintPriority == basePriority + 1);
		CHECK(settings.Parts[2].ToParent.ConstraintPriority == basePriority);
		CHECK(settings.Parts[3].ToParent.ConstraintPriority == basePriority);

		// Additional constraint takes the minimum of the connected bodies
		CHECK(settings.AdditionalConstraints[0].Constraint.ConstraintPriority == basePriority);
	}

	[Fact]
	public void TestRagdollDisableParentChildCollisions()
	{
		Func<RagdollSettings, GroupFilterTable> getFilter = inSettings =>
		{
			GroupFilterTable filter = (GroupFilterTable)inSettings.Parts[0].CollisionGroup.GetGroupFilter();
			for (int p = 0; p < NumParts; ++p)
			{
				// All parts should share the same filter and have their joint index as sub group ID
				CHECK(inSettings.Parts[p].CollisionGroup.GetGroupFilter() == filter);
				CHECK(inSettings.Parts[p].CollisionGroup.GetSubGroupID() == (uint)p);
			}
			return filter;
		};

		{
			// Without a pose, only parent / child collisions should be disabled
			RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
			settings.DisableParentChildCollisions();
			GroupFilterTable filter = getFilter(settings);
			CHECK(!filter.IsCollisionEnabled(0, 1));
			CHECK(!filter.IsCollisionEnabled(1, 2));
			CHECK(!filter.IsCollisionEnabled(0, 3));
			CHECK(filter.IsCollisionEnabled(0, 2));
			CHECK(filter.IsCollisionEnabled(1, 3));
			CHECK(filter.IsCollisionEnabled(2, 3));
		}

		// Create a pose where 2 overlaps with 0 and 3 is close to 1
		Span<Mat44> jointMatrices =
		[
			Mat44.Translation(new Vec3(0, 0, 0)),
			Mat44.Translation(new Vec3(1, 0, 0)),
			Mat44.Translation(new Vec3(0, 0.4f, 0)),
			Mat44.Translation(new Vec3(1, 2.0f * HalfExtent + 0.1f, 0))
		];

		{
			// Overlapping parts should get their collision disabled
			RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
			settings.DisableParentChildCollisions(jointMatrices, 0.0f);
			GroupFilterTable filter = getFilter(settings);
			CHECK(!filter.IsCollisionEnabled(0, 1));
			CHECK(!filter.IsCollisionEnabled(1, 2));
			CHECK(!filter.IsCollisionEnabled(0, 3));
			CHECK(!filter.IsCollisionEnabled(0, 2));
			CHECK(filter.IsCollisionEnabled(1, 3));
			CHECK(filter.IsCollisionEnabled(2, 3));
		}

		{
			// Parts that are closer than the separation distance should get their collision disabled too.
			// Make the root static to test static vs dynamic.
			RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
			settings.Parts[0].MotionType = MotionType.Static;
			settings.DisableParentChildCollisions(jointMatrices, 0.2f);
			GroupFilterTable filter = getFilter(settings);
			CHECK(!filter.IsCollisionEnabled(0, 1));
			CHECK(!filter.IsCollisionEnabled(1, 2));
			CHECK(!filter.IsCollisionEnabled(0, 3));
			CHECK(!filter.IsCollisionEnabled(0, 2));
			CHECK(!filter.IsCollisionEnabled(1, 3));
			CHECK(filter.IsCollisionEnabled(2, 3));
		}

		{
			// When both parts are static, no collision test is done
			RagdollSettings settings = CreateRagdollSettings(MotionType.Static);
			settings.DisableParentChildCollisions(jointMatrices, 0.2f);
			GroupFilterTable filter = getFilter(settings);
			CHECK(filter.IsCollisionEnabled(0, 2));
			CHECK(filter.IsCollisionEnabled(1, 3));
		}
	}

	[Fact]
	public void TestRagdollSaveRestore()
	{
		RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
		settings.AdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(2, 3, new DistanceConstraintSettings()));
		settings.DisableParentChildCollisions();

		// stringstream in C++ is a string stream; binary state needs a byte stream here
		MemoryStream data = new();

		// Write the ragdoll
		StreamOutWrapper streamOut = new(data);
		settings.SaveBinaryState(streamOut, true, true);

		// Read it back
		data.Seek(0, SeekOrigin.Begin);
		StreamInWrapper streamIn = new(data);
		Result<RagdollSettings> result = RagdollSettings.RestoreFromBinaryState(streamIn);
		CHECK(result.IsValid());
		RagdollSettings restored = result.Get();

		// Check skeleton
		CHECK(restored.GetSkeleton().GetJointCount() == NumParts);
		for (int j = 0; j < NumParts; ++j)
		{
			CHECK(restored.GetSkeleton().GetJoint(j).Name == settings.GetSkeleton().GetJoint(j).Name);
			CHECK(restored.GetSkeleton().GetJoint(j).ParentJointIndex == settings.GetSkeleton().GetJoint(j).ParentJointIndex);
		}

		// Check parts
		CHECK(restored.Parts.Count == NumParts);
		for (int p = 0; p < NumParts; ++p)
		{
			RagdollSettings.Part originalPart = settings.Parts[p];
			RagdollSettings.Part restoredPart = restored.Parts[p];
			CHECK(restoredPart.Position == originalPart.Position);
			CHECK(restoredPart.MotionType == originalPart.MotionType);
			CHECK(restoredPart.GetShape().GetSubType() == ShapeSubType.Box);
			CHECK(restoredPart.CollisionGroup.GetSubGroupID() == originalPart.CollisionGroup.GetSubGroupID());
			CHECK(restoredPart.CollisionGroup.GetGroupFilter() != null);
			CHECK(restoredPart.CollisionGroup.GetGroupFilter() == restored.Parts[0].CollisionGroup.GetGroupFilter());
			if (originalPart.ToParent == null)
				CHECK(restoredPart.ToParent == null);
			else
				CHECK(restoredPart.ToParent.GetType() == originalPart.ToParent.GetType());
		}

		// Check that the group filter was restored correctly
		GroupFilterTable filter = (GroupFilterTable)restored.Parts[0].CollisionGroup.GetGroupFilter();
		CHECK(!filter.IsCollisionEnabled(0, 1));
		CHECK(!filter.IsCollisionEnabled(1, 2));
		CHECK(!filter.IsCollisionEnabled(0, 3));
		CHECK(filter.IsCollisionEnabled(0, 2));

		// Check additional constraints
		CHECK(restored.AdditionalConstraints.Count == 1);
		CHECK(restored.AdditionalConstraints[0].BodyIdx[0] == 2);
		CHECK(restored.AdditionalConstraints[0].BodyIdx[1] == 3);
		CHECK(restored.AdditionalConstraints[0].Constraint.GetType() == typeof(DistanceConstraintSettings));

		// Check that mapping tables were calculated
		CHECK(restored.GetBodyIndexToConstraintIndex().SequenceEqual(new int[] { -1, 0, 1, 2 }));
		CHECK(restored.GetConstraintIndexToBodyIdxPair().SequenceEqual(new ValueTuple<int, int>[] { (0, 1), (1, 2), (0, 3), (2, 3) }));
		CHECK(restored.GetConstraintIndexForBodyIndex(2) == 1);
		CHECK(restored.GetBodyIndicesForConstraintIndex(3) == new ValueTuple<int, int>(2, 3));
	}

	[Fact]
	public void TestRagdollOutOfBodies()
	{
		// Create a system that can only hold 2 bodies
		PhysicsTestContext c = new(1.0f / 60.0f, 1, 0, 2);

		// Creating a ragdoll with 4 bodies should fail
		RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
		Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
		CHECK(ragdoll == null);
		CHECK(c.GetSystem().GetNumBodies() == 0);
	}

	[Fact]
	public void TestRagdollLifeCycle()
	{
		PhysicsTestContext c = new();
		c.ZeroGravity();
		PhysicsSystem system = c.GetSystem();
		BodyInterface bi = c.GetBodyInterface();

		RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
		settings.AdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(2, 3, new DistanceConstraintSettings()));
		settings.CalculateConstraintIndexToBodyIdxPair();

		ulong userData = 0x1234567890abcdefUL;
		Ragdoll ragdoll = settings.CreateRagdoll(5, userData, system);
		CHECK(ragdoll.GetRagdollSettings() == settings);
		CHECK(ragdoll.GetBodyCount() == NumParts);
		CHECK(ragdoll.GetBodyIDs().Count == NumParts);
		CHECK(ragdoll.GetConstraintCount() == NumParts);
		CHECK(system.GetNumBodies() == NumParts);

		// Check that the bodies were set up correctly
		for (int p = 0; p < NumParts; ++p)
		{
			BodyID id = ragdoll.GetBodyID(p);
			CHECK(bi.GetUserData(id) == userData);
			CHECK(bi.GetPosition(id) == (RVec3)Positions[p]);
			CHECK(!bi.IsAdded(id));
		}

		// Check that the constraints connect the right bodies
		for (int i = 0; i < (int)ragdoll.GetConstraintCount(); ++i)
		{
			ValueTuple<int, int> pair = settings.GetBodyIndicesForConstraintIndex(i);
			TwoBodyConstraint constraint = ragdoll.GetConstraint(i);
			CHECK(constraint.GetBody1().GetID() == ragdoll.GetBodyID(pair.Item1));
			CHECK(constraint.GetBody2().GetID() == ragdoll.GetBodyID(pair.Item2));
		}
		CHECK(ragdoll.GetConstraint(1).GetSubType() == ConstraintSubType.Hinge);

		// Check group ID
		{
			using var @lock = new BodyLockRead(system.GetBodyLockInterface(), ragdoll.GetBodyID(2));
			CHECK(@lock.GetBody().GetCollisionGroup().GetGroupID() == 5);
		}
		ragdoll.SetGroupID(6);
		foreach (BodyID id in ragdoll.GetBodyIDs())
		{
			using var @lock = new BodyLockRead(system.GetBodyLockInterface(), id);
			CHECK(@lock.GetBody().GetCollisionGroup().GetGroupID() == 6);
		}
		ragdoll.SetGroupID(7, false);
		{
			using var @lock = new BodyLockRead(system.GetBodyLockInterface(), ragdoll.GetBodyID(3));
			CHECK(@lock.GetBody().GetCollisionGroup().GetGroupID() == 7);
		}

		// Add without activating
		ragdoll.AddToPhysicsSystem(Activation.DontActivate);
		foreach (BodyID id in ragdoll.GetBodyIDs())
			CHECK(bi.IsAdded(id));
		CHECK(system.GetConstraints().Count == NumParts);
		CHECK(!ragdoll.IsActive(true)); // locking
		CHECK(!ragdoll.IsActive(false)); // non-locking

		// Activate
		ragdoll.Activate();
		CHECK(ragdoll.IsActive(true));
		CHECK(ragdoll.IsActive(false));

		// Check root transform
		RVec3 rootPos = default;
		Quat rootRot = default;
		ragdoll.GetRootTransform(out rootPos, out rootRot);
		CHECK(rootPos == (RVec3)Positions[0]);
		CHECK(rootRot == Quat.Identity());

		// Check bounds
		AABox bounds = ragdoll.GetWorldSpaceBounds();
		CHECK_APPROX_EQUAL(bounds.Min, new Vec3(-1.0f - HalfExtent, -HalfExtent, -HalfExtent));
		CHECK_APPROX_EQUAL(bounds.Max, new Vec3(2.0f + HalfExtent, HalfExtent, HalfExtent));

		// Set velocities
		Vec3 linearVelocity = new(1, 2, 3);
		Vec3 angularVelocity = new(0.1f, 0.2f, 0.3f);
		ragdoll.SetLinearAndAngularVelocity(linearVelocity, angularVelocity);
		foreach (BodyID id in ragdoll.GetBodyIDs())
		{
			CHECK(bi.GetLinearVelocity(id) == linearVelocity);
			CHECK(bi.GetAngularVelocity(id) == angularVelocity);
		}
		ragdoll.SetLinearVelocity(2.0f * linearVelocity);
		foreach (BodyID id in ragdoll.GetBodyIDs())
			CHECK(bi.GetLinearVelocity(id) == 2.0f * linearVelocity);
		ragdoll.AddLinearVelocity(linearVelocity);
		foreach (BodyID id in ragdoll.GetBodyIDs())
			CHECK_APPROX_EQUAL(bi.GetLinearVelocity(id), 3.0f * linearVelocity);
		ragdoll.SetLinearVelocity(Vec3.Zero());
		Vec3 impulse = new(10, 0, 0);
		ragdoll.AddImpulse(impulse);
		foreach (BodyID id in ragdoll.GetBodyIDs())
		{
			using var @lock = new BodyLockRead(system.GetBodyLockInterface(), id);
			CHECK_APPROX_EQUAL(@lock.GetBody().GetLinearVelocity(), impulse * @lock.GetBody().GetMotionProperties().GetInverseMass());
		}

		// Reset warm start and simulate a step to see that nothing breaks
		ragdoll.ResetWarmStart();
		c.SimulateSingleStep();

		// Remove from the system
		ragdoll.RemoveFromPhysicsSystem();
		foreach (BodyID id in ragdoll.GetBodyIDs())
			CHECK(!bi.IsAdded(id));
		CHECK(system.GetConstraints().Count == 0);

		// Add and remove again without locking
		ragdoll.AddToPhysicsSystem(Activation.Activate, false);
		CHECK(ragdoll.IsActive());
		ragdoll.RemoveFromPhysicsSystem(false);
		CHECK(system.GetConstraints().Count == 0);

		// Destroying the ragdoll should destroy the bodies
		ragdoll.Dispose();
		ragdoll = null;
		CHECK(system.GetNumBodies() == 0);
	}

	[Fact]
	public void TestRagdollSetGetPose()
	{
		PhysicsTestContext c = new();
		RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
		Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
		ragdoll.AddToPhysicsSystem(Activation.DontActivate);

		// Create a pose
		SkeletonPose pose = new();
		pose.SetSkeleton(settings.GetSkeleton());
		pose.SetRootOffset(new RVec3(5, 6, 7));
		pose.GetJoint(0).Rotation = Quat.Rotation(Vec3.AxisY(), 0.1f * JPH_PI);
		pose.GetJoint(1).Translation = new Vec3(1, 0, 0);
		pose.GetJoint(1).Rotation = Quat.Rotation(Vec3.AxisZ(), 0.2f * JPH_PI);
		pose.GetJoint(2).Translation = new Vec3(1, 0, 0);
		pose.GetJoint(2).Rotation = Quat.Rotation(Vec3.AxisZ(), 0.3f * JPH_PI);
		pose.GetJoint(3).Translation = new Vec3(-1, 0, 0);
		pose.GetJoint(3).Rotation = Quat.Rotation(Vec3.AxisX(), 0.4f * JPH_PI);
		pose.CalculateJointMatrices();

		foreach (bool lockBodies in new bool[] { true, false })
		{
			// Set the pose
			ragdoll.SetPose(pose, lockBodies);
			for (int p = 0; p < NumParts; ++p)
			{
				RVec3 position = default;
				Quat rotation = default;
				c.GetBodyInterface().GetPositionAndRotation(ragdoll.GetBodyID(p), out position, out rotation);
				CHECK_APPROX_EQUAL(position, pose.GetRootOffset() + pose.GetJointMatrix(p).GetTranslation(), 1.0e-5f);
				CHECK_APPROX_EQUAL(rotation, pose.GetJointMatrix(p).GetQuaternion(), 1.0e-5f);
			}

			// Get the pose back
			SkeletonPose result = new();
			result.SetSkeleton(settings.GetSkeleton());
			ragdoll.GetPose(ref result, lockBodies);
			CHECK_APPROX_EQUAL(result.GetRootOffset(), pose.GetRootOffset(), 1.0e-5f);
			for (int p = 0; p < NumParts; ++p)
				CHECK_APPROX_EQUAL(result.GetJointMatrix(p), pose.GetJointMatrix(p), 1.0e-5f);

			// Reset the pose
			List<Mat44> identity = new();
			identity.Resize(NumParts, Mat44.Identity());
			ragdoll.SetPose(RVec3.Zero(), CollectionsMarshal.AsSpan(identity), lockBodies);
			RVec3 rootPos = default;
			Quat rootRot = default;
			ragdoll.GetRootTransform(out rootPos, out rootRot, lockBodies);
			CHECK(rootPos == RVec3.Zero());
			CHECK(rootRot == Quat.Identity());
		}

		ragdoll.RemoveFromPhysicsSystem();
	}

	[Fact]
	public void TestRagdollDriveToPoseUsingKinematics()
	{
		PhysicsTestContext c = new();
		RagdollSettings settings = CreateRagdollSettings(MotionType.Kinematic);
		Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
		ragdoll.AddToPhysicsSystem(Activation.Activate);

		// Create a pose that moves and rotates the ragdoll
		SkeletonPose pose = new();
		pose.SetSkeleton(settings.GetSkeleton());
		pose.SetRootOffset(new RVec3(1, 2, 3));
		pose.GetJoint(0).Rotation = Quat.Rotation(Vec3.AxisY(), 0.1f * JPH_PI);
		for (int p = 1; p < NumParts; ++p)
			pose.GetJoint(p).Translation = Positions[p] - Positions[settings.GetSkeleton().GetJoint(p).ParentJointIndex];
		pose.GetJoint(2).Rotation = Quat.Rotation(Vec3.AxisZ(), 0.25f * JPH_PI);
		pose.CalculateJointMatrices();

		foreach (bool lockBodies in new bool[] { true, false })
		{
			// Drive to the pose in a single step
			if (lockBodies)
				ragdoll.DriveToPoseUsingKinematics(pose, c.GetDeltaTime());
			else
				ragdoll.DriveToPoseUsingKinematics(pose.GetRootOffset(), CollectionsMarshal.AsSpan(pose.GetJointMatrices()), c.GetDeltaTime(), false);
			c.SimulateSingleStep();

			// Check that we reached the pose
			for (int p = 0; p < NumParts; ++p)
			{
				RVec3 position = default;
				Quat rotation = default;
				c.GetBodyInterface().GetPositionAndRotation(ragdoll.GetBodyID(p), out position, out rotation);
				CHECK_APPROX_EQUAL(position, pose.GetRootOffset() + pose.GetJointMatrix(p).GetTranslation(), 1.0e-4f);
				CHECK_APPROX_EQUAL(rotation, pose.GetJointMatrix(p).GetQuaternion(), 1.0e-4f);
			}

			// Move the pose for the next iteration
			pose.SetRootOffset(pose.GetRootOffset() + new RVec3(0, 1, 0));
		}

		ragdoll.RemoveFromPhysicsSystem();
	}

	[Fact]
	public void TestRagdollDriveToPoseUsingMotors()
	{
		foreach (bool useVelocity in new bool[] { false, true })
		{
			PhysicsTestContext c = new();
			c.ZeroGravity();

			// Create ragdoll with a static root
			RagdollSettings settings = CreateRagdollSettings(MotionType.Dynamic);
			settings.Parts[0].MotionType = MotionType.Static;
			settings.DisableParentChildCollisions();

			// Default motor settings are too weak to drive the ragdoll to the target pose, so we increase them
			MotorSettings motorSettings = new(10.0f, 1.0f);
			foreach (RagdollSettings.Part part in settings.Parts)
			{
				part.AllowSleeping = false;
				if (part.ToParent is SwingTwistConstraintSettings st)
					st.SwingMotorSettings = st.TwistMotorSettings = motorSettings;
				else
				{
					if (part.ToParent is HingeConstraintSettings h)
						h.MotorSettings = motorSettings;
				}
			}

			Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
			ragdoll.AddToPhysicsSystem(Activation.Activate);

			// Create the target pose
			SkeletonPose target = new();
			target.SetSkeleton(settings.GetSkeleton());
			target.GetJoint(1).Rotation = Quat.Rotation(Vec3.AxisY(), DegreesToRadians(30.0f));
			target.GetJoint(2).Rotation = Quat.Rotation(Vec3.AxisZ(), DegreesToRadians(45.0f));
			target.GetJoint(3).Rotation = Quat.Rotation(Vec3.AxisX(), DegreesToRadians(20.0f));

			if (useVelocity)
			{
				// Interpolate from the rest pose to the target pose over 1 second, then simulate another second to allow the system to settle
				SkeletonPose prevPose = new();
				prevPose.SetSkeleton(settings.GetSkeleton());
				int numSteps = (int)Math.Round(1.0f / c.GetDeltaTime(), MidpointRounding.AwayFromZero);
				for (int step = 1; step <= 2 * numSteps; ++step)
				{
					SkeletonPose pose = new();
					pose.SetSkeleton(settings.GetSkeleton());
					float fraction = ((float)step / numSteps < 1.0f ? (float)step / numSteps : 1.0f);
					for (int p = 0; p < NumParts; ++p)
						pose.GetJoint(p).Rotation = Quat.Identity().SLERP(target.GetJoint(p).Rotation, fraction);
					ragdoll.DriveToPoseUsingMotors(prevPose, pose, c.GetDeltaTime());
					c.SimulateSingleStep();
					prevPose = pose;
				}
			}
			else
			{
				// Drive directly to the target pose
				ragdoll.DriveToPoseUsingMotors(target);
				c.Simulate(3.0f);
			}

			// Check that the motors have been turned on
			SwingTwistConstraint swingTwist = (SwingTwistConstraint)ragdoll.GetConstraint(settings.GetConstraintIndexForBodyIndex(1));
			MotorState expectedState = useVelocity ? MotorState.PositionAndVelocity : MotorState.Position;
			CHECK(swingTwist.GetSwingMotorState() == expectedState);
			CHECK(swingTwist.GetTwistMotorState() == expectedState);
			HingeConstraint hinge = (HingeConstraint)ragdoll.GetConstraint(settings.GetConstraintIndexForBodyIndex(2));
			CHECK(hinge.GetMotorState() == expectedState);

			// Check that we reached the target pose
			SkeletonPose result = new();
			result.SetSkeleton(settings.GetSkeleton());
			ragdoll.GetPose(ref result);
			result.CalculateJointStates();
			for (int p = 1; p < NumParts; ++p)
				CHECK_APPROX_EQUAL(result.GetJoint(p).Rotation, target.GetJoint(p).Rotation, 1.0e-2f);

			ragdoll.RemoveFromPhysicsSystem();
		}
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2026 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Linq;

namespace Nolt;

public class RagdollTests
{
	public const int cNumParts = 4;
	public const float cHalfExtent = 0.25f;

	// Rest pose positions of the parts
	public static readonly Vec3[] cPositions = [new Vec3(0, 0, 0), new Vec3(1, 0, 0), new Vec3(2, 0, 0), new Vec3(-1, 0, 0)];

	// Create a ragdoll with the following structure:
	//
	// 3 -- 0 -- 1 -- 2
	//
	// 0 is the root, 1 and 3 are connected to 0 with a swing twist constraint, 2 is connected to 1 with a hinge constraint
	private static RagdollSettings sCreateRagdollSettings(EMotionType inMotionType, ReadOnlySpan<float> inDensities = default)
	{
		Skeleton skeleton = new Skeleton();
		skeleton.AddJoint("Root");
		skeleton.AddJoint("Child1", 0);
		skeleton.AddJoint("Child2", 1);
		skeleton.AddJoint("Child3", 0);

		RagdollSettings settings = new RagdollSettings();
		settings.mSkeleton = skeleton;
		settings.mParts.Resize(cNumParts);
		for (int p = 0; p < cNumParts; ++p)
		{
			RagdollSettings.Part part = settings.mParts[p];
			part.SetShape(new BoxShape(Vec3.sReplicate(cHalfExtent), 0.05f));
			part.mPosition = (RVec3)cPositions[p];
			part.mMotionType = inMotionType;
			part.mObjectLayer = Layers.MOVING;
			// PORT-TODO(type): the source tests the pointer against nullptr; a span cannot be null, so IsEmpty stands in
			if (!inDensities.IsEmpty)
			{
				part.mOverrideMassProperties = EOverrideMassProperties.CalculateInertia;
				part.mMassPropertiesOverride.mMass = inDensities[p] * Cubed(2.0f * cHalfExtent);
			}
		}

		// Swing twist constraints between 0 - 1 and 0 - 3
		foreach (int p in new int[] { 1, 3 })
		{
			SwingTwistConstraintSettings constraint = new SwingTwistConstraintSettings();
			constraint.mPosition1 = constraint.mPosition2 = (RVec3)(0.5f * (cPositions[0] + cPositions[p]));
			constraint.mTwistAxis1 = constraint.mTwistAxis2 = (cPositions[p] - cPositions[0]).Normalized();
			constraint.mPlaneAxis1 = constraint.mPlaneAxis2 = Vec3.sAxisY();
			constraint.mNormalHalfConeAngle = DegreesToRadians(80.0f);
			constraint.mPlaneHalfConeAngle = DegreesToRadians(80.0f);
			constraint.mTwistMinAngle = DegreesToRadians(-80.0f);
			constraint.mTwistMaxAngle = DegreesToRadians(80.0f);
			settings.mParts[p].mToParent = constraint;
		}

		// Hinge constraint between 1 - 2
		HingeConstraintSettings hinge = new HingeConstraintSettings();
		hinge.mPoint1 = hinge.mPoint2 = (RVec3)(0.5f * (cPositions[1] + cPositions[2]));
		hinge.mHingeAxis1 = hinge.mHingeAxis2 = Vec3.sAxisZ();
		hinge.mNormalAxis1 = hinge.mNormalAxis2 = Vec3.sAxisX();
		settings.mParts[2].mToParent = hinge;

		settings.CalculateBodyIndexToConstraintIndex();
		settings.CalculateConstraintIndexToBodyIdxPair();

		return settings;
	}

	[Fact]
	public void TestRagdollStabilizeNoJoints()
	{
		RagdollSettings settings = new RagdollSettings();
		settings.mSkeleton = new Skeleton();
		CHECK(settings.Stabilize());
	}

	[Fact]
	public void TestRagdollStabilize()
	{
		// Create a ragdoll with large mass differences
		Span<float> cDensities = [1000.0f, 10.0f, 1000.0f, 500.0f];
		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic, cDensities);

		// Calculate the original mass properties
		float original_total_mass = 0.0f;
		Span<MassProperties> original = stackalloc MassProperties[cNumParts];
		for (int p = 0; p < cNumParts; ++p)
		{
			original[p] = settings.mParts[p].GetMassProperties();
			original_total_mass += original[p].mMass;
		}

		CHECK(settings.Stabilize());

		// Check that mass properties are now provided
		float total_mass = 0.0f;
		foreach (RagdollSettings.Part p in settings.mParts)
		{
			CHECK(p.mOverrideMassProperties == EOverrideMassProperties.MassAndInertiaProvided);
			total_mass += p.mMassPropertiesOverride.mMass;
		}

		// Total mass should be preserved
		CHECK_APPROX_EQUAL(total_mass, original_total_mass, 1.0e-3f * original_total_mass);

		// The mass ratio between parent and child should be limited
		for (int p = 1; p < cNumParts; ++p)
		{
			int parent = settings.mSkeleton.GetJoint(p).mParentJointIndex;
			float ratio = settings.mParts[p].mMassPropertiesOverride.mMass / settings.mParts[parent].mMassPropertiesOverride.mMass;
			CHECK(ratio >= 0.8f - 1.0e-5f); // cMinMassRatio
			CHECK(ratio <= 1.2f + 1.0e-5f); // cMaxMassRatio
		}

		// Inertia should be at least the inertia scaled by the new mass, for the leaves it should be equal to that
		for (int p = 0; p < cNumParts; ++p)
		{
			RagdollSettings.Part part = settings.mParts[p];
			Vec3 scaled_inertia = original[p].mInertia.GetDiagonal3() * (part.mMassPropertiesOverride.mMass / original[p].mMass);
			Vec3 inertia = part.mMassPropertiesOverride.mInertia.GetDiagonal3();
			if (p == 2 || p == 3)
				CHECK_APPROX_EQUAL(inertia, scaled_inertia, 1.0e-3f * scaled_inertia.Length());
			else
				CHECK(Vec3.sGreaterOrEqual(inertia, scaled_inertia * (1.0f - 1.0e-5f)).TestAllXYZTrue());
		}

		// The root has 2 children, its inertia should have been increased
		Vec3 root_scaled_inertia = original[0].mInertia.GetDiagonal3() * (settings.mParts[0].mMassPropertiesOverride.mMass / original[0].mMass);
		CHECK(Vec3.sGreater(settings.mParts[0].mMassPropertiesOverride.mInertia.GetDiagonal3(), 1.1f * root_scaled_inertia).TestAllXYZTrue());
	}

	[Fact]
	public void TestRagdollStabilizeStaticRoot()
	{
		Span<float> cDensities = [1000.0f, 10.0f, 1000.0f, 500.0f];
		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic, cDensities);
		settings.mParts[0].mMotionType = EMotionType.Static;
		MassProperties part3 = settings.mParts[3].GetMassProperties();

		CHECK(settings.Stabilize());

		// The static root should not have been touched
		CHECK(settings.mParts[0].mOverrideMassProperties == EOverrideMassProperties.CalculateInertia);

		// Part 3 forms a chain on its own and cannot redistribute mass
		CHECK(settings.mParts[3].mOverrideMassProperties == EOverrideMassProperties.MassAndInertiaProvided);
		CHECK_APPROX_EQUAL(settings.mParts[3].mMassPropertiesOverride.mMass, part3.mMass);
		CHECK_APPROX_EQUAL(settings.mParts[3].mMassPropertiesOverride.mInertia, part3.mInertia);

		// Part 1 and 2 form a chain, the mass ratio should be limited
		float ratio = settings.mParts[2].mMassPropertiesOverride.mMass / settings.mParts[1].mMassPropertiesOverride.mMass;
		CHECK_APPROX_EQUAL(ratio, 1.2f, 1.0e-5f);
	}

	[Fact]
	public void TestRagdollCalculateConstraintPriorities()
	{
		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
		// PORT-TODO(type): the element type of mAdditionalConstraints is not in the struct table; RagdollSettings.AdditionalConstraint is assumed from emplace_back
		settings.mAdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(1, 3, new DistanceConstraintSettings()));

		uint32 cBasePriority = 10;
		settings.CalculateConstraintPriorities(cBasePriority);

		// Constraints closer to the root should have a higher priority
		CHECK(settings.mParts[1].mToParent.mConstraintPriority == cBasePriority + 1);
		CHECK(settings.mParts[2].mToParent.mConstraintPriority == cBasePriority);
		CHECK(settings.mParts[3].mToParent.mConstraintPriority == cBasePriority);

		// Additional constraint takes the minimum of the connected bodies
		CHECK(settings.mAdditionalConstraints[0].mConstraint.mConstraintPriority == cBasePriority);
	}

	[Fact]
	public void TestRagdollDisableParentChildCollisions()
	{
		Func<RagdollSettings, GroupFilterTable> get_filter = inSettings =>
		{
			GroupFilterTable filter = (GroupFilterTable)inSettings.mParts[0].mCollisionGroup.GetGroupFilter();
			for (int p = 0; p < cNumParts; ++p)
			{
				// All parts should share the same filter and have their joint index as sub group ID
				CHECK(inSettings.mParts[p].mCollisionGroup.GetGroupFilter() == filter);
				CHECK(inSettings.mParts[p].mCollisionGroup.GetSubGroupID() == (uint32)p);
			}
			return filter;
		};

		{
			// Without a pose, only parent / child collisions should be disabled
			RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
			settings.DisableParentChildCollisions();
			GroupFilterTable filter = get_filter(settings);
			CHECK(!filter.IsCollisionEnabled(0, 1));
			CHECK(!filter.IsCollisionEnabled(1, 2));
			CHECK(!filter.IsCollisionEnabled(0, 3));
			CHECK(filter.IsCollisionEnabled(0, 2));
			CHECK(filter.IsCollisionEnabled(1, 3));
			CHECK(filter.IsCollisionEnabled(2, 3));
		}

		// Create a pose where 2 overlaps with 0 and 3 is close to 1
		Span<Mat44> cJointMatrices =
		[
			Mat44.sTranslation(new Vec3(0, 0, 0)),
			Mat44.sTranslation(new Vec3(1, 0, 0)),
			Mat44.sTranslation(new Vec3(0, 0.4f, 0)),
			Mat44.sTranslation(new Vec3(1, 2.0f * cHalfExtent + 0.1f, 0))
		];

		{
			// Overlapping parts should get their collision disabled
			RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
			settings.DisableParentChildCollisions(cJointMatrices, 0.0f);
			GroupFilterTable filter = get_filter(settings);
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
			RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
			settings.mParts[0].mMotionType = EMotionType.Static;
			settings.DisableParentChildCollisions(cJointMatrices, 0.2f);
			GroupFilterTable filter = get_filter(settings);
			CHECK(!filter.IsCollisionEnabled(0, 1));
			CHECK(!filter.IsCollisionEnabled(1, 2));
			CHECK(!filter.IsCollisionEnabled(0, 3));
			CHECK(!filter.IsCollisionEnabled(0, 2));
			CHECK(!filter.IsCollisionEnabled(1, 3));
			CHECK(filter.IsCollisionEnabled(2, 3));
		}

		{
			// When both parts are static, no collision test is done
			RagdollSettings settings = sCreateRagdollSettings(EMotionType.Static);
			settings.DisableParentChildCollisions(cJointMatrices, 0.2f);
			GroupFilterTable filter = get_filter(settings);
			CHECK(filter.IsCollisionEnabled(0, 2));
			CHECK(filter.IsCollisionEnabled(1, 3));
		}
	}

	[Fact]
	public void TestRagdollSaveRestore()
	{
		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
		// PORT-TODO(type): the element type of mAdditionalConstraints is not in the struct table; RagdollSettings.AdditionalConstraint is assumed from emplace_back
		settings.mAdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(2, 3, new DistanceConstraintSettings()));
		settings.DisableParentChildCollisions();

		// stringstream in C++ is a string stream; binary state needs a byte stream here
		MemoryStream data = new MemoryStream();

		// Write the ragdoll
		StreamOutWrapper stream_out = new StreamOutWrapper(data);
		settings.SaveBinaryState(stream_out, true, true);

		// Read it back
		// PORT-TODO(other): the C++ stream read position starts at the beginning after writing; the MemoryStream position is left at the end, so the reader must start at 0
		StreamInWrapper stream_in = new StreamInWrapper(data);
		Result<RagdollSettings> result = RagdollSettings.sRestoreFromBinaryState(stream_in);
		CHECK(result.IsValid());
		RagdollSettings restored = result.Get();

		// Check skeleton
		CHECK(restored.GetSkeleton().GetJointCount() == cNumParts);
		for (int j = 0; j < cNumParts; ++j)
		{
			CHECK(restored.GetSkeleton().GetJoint(j).mName == settings.GetSkeleton().GetJoint(j).mName);
			CHECK(restored.GetSkeleton().GetJoint(j).mParentJointIndex == settings.GetSkeleton().GetJoint(j).mParentJointIndex);
		}

		// Check parts
		CHECK(restored.mParts.Count == cNumParts);
		for (int p = 0; p < cNumParts; ++p)
		{
			RagdollSettings.Part original_part = settings.mParts[p];
			RagdollSettings.Part restored_part = restored.mParts[p];
			CHECK(restored_part.mPosition == original_part.mPosition);
			CHECK(restored_part.mMotionType == original_part.mMotionType);
			CHECK(restored_part.GetShape().GetSubType() == EShapeSubType.Box);
			CHECK(restored_part.mCollisionGroup.GetSubGroupID() == original_part.mCollisionGroup.GetSubGroupID());
			CHECK(restored_part.mCollisionGroup.GetGroupFilter() != null);
			CHECK(restored_part.mCollisionGroup.GetGroupFilter() == restored.mParts[0].mCollisionGroup.GetGroupFilter());
			if (original_part.mToParent == null)
				CHECK(restored_part.mToParent == null);
			else
				CHECK(restored_part.mToParent.GetType() == original_part.mToParent.GetType());
		}

		// Check that the group filter was restored correctly
		GroupFilterTable filter = (GroupFilterTable)restored.mParts[0].mCollisionGroup.GetGroupFilter();
		CHECK(!filter.IsCollisionEnabled(0, 1));
		CHECK(!filter.IsCollisionEnabled(1, 2));
		CHECK(!filter.IsCollisionEnabled(0, 3));
		CHECK(filter.IsCollisionEnabled(0, 2));

		// Check additional constraints
		CHECK(restored.mAdditionalConstraints.Count == 1);
		CHECK(restored.mAdditionalConstraints[0].mBodyIdx[0] == 2);
		CHECK(restored.mAdditionalConstraints[0].mBodyIdx[1] == 3);
		CHECK(restored.mAdditionalConstraints[0].mConstraint.GetType() == typeof(DistanceConstraintSettings));

		// Check that mapping tables were calculated
		// PORT-TODO(other): Array<T> == compares elements in C++; no Array equality is in the type map, so SequenceEqual stands in
		CHECK(restored.GetBodyIndexToConstraintIndex().SequenceEqual(new int[] { -1, 0, 1, 2 }));
		CHECK(restored.GetConstraintIndexToBodyIdxPair().SequenceEqual(new ValueTuple<int, int>[] { (0, 1), (1, 2), (0, 3), (2, 3) }));
		CHECK(restored.GetConstraintIndexForBodyIndex(2) == 1);
		CHECK(restored.GetBodyIndicesForConstraintIndex(3) == new ValueTuple<int, int>(2, 3));
	}

	[Fact]
	public void TestRagdollOutOfBodies()
	{
		// Create a system that can only hold 2 bodies
		PhysicsTestContext c = new PhysicsTestContext(1.0f / 60.0f, 1, 0, 2);

		// Creating a ragdoll with 4 bodies should fail
		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
		Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
		CHECK(ragdoll == null);
		CHECK(c.GetSystem().GetNumBodies() == 0);
	}

	[Fact]
	public void TestRagdollLifeCycle()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		c.ZeroGravity();
		PhysicsSystem system = c.GetSystem();
		BodyInterface bi = c.GetBodyInterface();

		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
		// PORT-TODO(type): the element type of mAdditionalConstraints is not in the struct table; RagdollSettings.AdditionalConstraint is assumed from emplace_back
		settings.mAdditionalConstraints.Add(new RagdollSettings.AdditionalConstraint(2, 3, new DistanceConstraintSettings()));
		settings.CalculateConstraintIndexToBodyIdxPair();

		uint64 cUserData = 0x1234567890abcdefUL;
		Ragdoll ragdoll = settings.CreateRagdoll(5, cUserData, system);
		CHECK(ragdoll.GetRagdollSettings() == settings);
		CHECK(ragdoll.GetBodyCount() == cNumParts);
		CHECK(ragdoll.GetBodyIDs().Count == cNumParts);
		CHECK(ragdoll.GetConstraintCount() == cNumParts);
		CHECK(system.GetNumBodies() == cNumParts);

		// Check that the bodies were set up correctly
		for (int p = 0; p < cNumParts; ++p)
		{
			BodyID id = ragdoll.GetBodyID(p);
			CHECK(bi.GetUserData(id) == cUserData);
			CHECK(bi.GetPosition(id) == (RVec3)cPositions[p]);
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
		CHECK(ragdoll.GetConstraint(1).GetSubType() == EConstraintSubType.Hinge);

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
		ragdoll.AddToPhysicsSystem(EActivation.DontActivate);
		foreach (BodyID id in ragdoll.GetBodyIDs())
			CHECK(bi.IsAdded(id));
		CHECK(system.GetConstraints().Count == cNumParts);
		CHECK(!ragdoll.IsActive(true)); // locking
		CHECK(!ragdoll.IsActive(false)); // non-locking

		// Activate
		ragdoll.Activate();
		CHECK(ragdoll.IsActive(true));
		CHECK(ragdoll.IsActive(false));

		// Check root transform
		RVec3 root_pos = default;
		Quat root_rot = default;
		ragdoll.GetRootTransform(root_pos, root_rot);
		CHECK(root_pos == (RVec3)cPositions[0]);
		CHECK(root_rot == Quat.sIdentity());

		// Check bounds
		AABox bounds = ragdoll.GetWorldSpaceBounds();
		CHECK_APPROX_EQUAL(bounds.mMin, new Vec3(-1.0f - cHalfExtent, -cHalfExtent, -cHalfExtent));
		CHECK_APPROX_EQUAL(bounds.mMax, new Vec3(2.0f + cHalfExtent, cHalfExtent, cHalfExtent));

		// Set velocities
		Vec3 cLinearVelocity = new Vec3(1, 2, 3);
		Vec3 cAngularVelocity = new Vec3(0.1f, 0.2f, 0.3f);
		ragdoll.SetLinearAndAngularVelocity(cLinearVelocity, cAngularVelocity);
		foreach (BodyID id in ragdoll.GetBodyIDs())
		{
			CHECK(bi.GetLinearVelocity(id) == cLinearVelocity);
			CHECK(bi.GetAngularVelocity(id) == cAngularVelocity);
		}
		ragdoll.SetLinearVelocity(2.0f * cLinearVelocity);
		foreach (BodyID id in ragdoll.GetBodyIDs())
			CHECK(bi.GetLinearVelocity(id) == 2.0f * cLinearVelocity);
		ragdoll.AddLinearVelocity(cLinearVelocity);
		foreach (BodyID id in ragdoll.GetBodyIDs())
			CHECK_APPROX_EQUAL(bi.GetLinearVelocity(id), 3.0f * cLinearVelocity);
		ragdoll.SetLinearVelocity(Vec3.sZero());
		Vec3 cImpulse = new Vec3(10, 0, 0);
		ragdoll.AddImpulse(cImpulse);
		foreach (BodyID id in ragdoll.GetBodyIDs())
		{
			using var @lock = new BodyLockRead(system.GetBodyLockInterface(), id);
			CHECK_APPROX_EQUAL(@lock.GetBody().GetLinearVelocity(), cImpulse * @lock.GetBody().GetMotionProperties().GetInverseMass());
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
		ragdoll.AddToPhysicsSystem(EActivation.Activate, false);
		CHECK(ragdoll.IsActive());
		ragdoll.RemoveFromPhysicsSystem(false);
		CHECK(system.GetConstraints().Count == 0);

		// Destroying the ragdoll should destroy the bodies
		ragdoll = null;
		CHECK(system.GetNumBodies() == 0);
	}

	[Fact]
	public void TestRagdollSetGetPose()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
		Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
		ragdoll.AddToPhysicsSystem(EActivation.DontActivate);

		// Create a pose
		SkeletonPose pose = new SkeletonPose();
		pose.SetSkeleton(settings.GetSkeleton());
		pose.SetRootOffset(new RVec3(5, 6, 7));
		pose.GetJoint(0).mRotation = Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI);
		pose.GetJoint(1).mTranslation = new Vec3(1, 0, 0);
		pose.GetJoint(1).mRotation = Quat.sRotation(Vec3.sAxisZ(), 0.2f * JPH_PI);
		pose.GetJoint(2).mTranslation = new Vec3(1, 0, 0);
		pose.GetJoint(2).mRotation = Quat.sRotation(Vec3.sAxisZ(), 0.3f * JPH_PI);
		pose.GetJoint(3).mTranslation = new Vec3(-1, 0, 0);
		pose.GetJoint(3).mRotation = Quat.sRotation(Vec3.sAxisX(), 0.4f * JPH_PI);
		pose.CalculateJointMatrices();

		foreach (bool lock_bodies in new bool[] { true, false })
		{
			// Set the pose
			ragdoll.SetPose(pose, lock_bodies);
			for (int p = 0; p < cNumParts; ++p)
			{
				RVec3 position = default;
				Quat rotation = default;
				c.GetBodyInterface().GetPositionAndRotation(ragdoll.GetBodyID(p), position, rotation);
				CHECK_APPROX_EQUAL(position, pose.GetRootOffset() + pose.GetJointMatrix(p).GetTranslation(), 1.0e-5f);
				CHECK_APPROX_EQUAL(rotation, pose.GetJointMatrix(p).GetQuaternion(), 1.0e-5f);
			}

			// Get the pose back
			SkeletonPose result = new SkeletonPose();
			result.SetSkeleton(settings.GetSkeleton());
			ragdoll.GetPose(result, lock_bodies);
			CHECK_APPROX_EQUAL(result.GetRootOffset(), pose.GetRootOffset(), 1.0e-5f);
			for (int p = 0; p < cNumParts; ++p)
				CHECK_APPROX_EQUAL(result.GetJointMatrix(p), pose.GetJointMatrix(p), 1.0e-5f);

			// Reset the pose
			// PORT-TODO(other): Array<T>(n, value) constructor is not in the type map; Resize with a value fills the list
			List<Mat44> identity = new List<Mat44>();
			identity.Resize(cNumParts, Mat44.sIdentity());
			ragdoll.SetPose(RVec3.sZero(), CollectionsMarshal.AsSpan(identity), lock_bodies);
			RVec3 root_pos = default;
			Quat root_rot = default;
			ragdoll.GetRootTransform(root_pos, root_rot, lock_bodies);
			CHECK(root_pos == RVec3.sZero());
			CHECK(root_rot == Quat.sIdentity());
		}

		ragdoll.RemoveFromPhysicsSystem();
	}

	[Fact]
	public void TestRagdollDriveToPoseUsingKinematics()
	{
		PhysicsTestContext c = new PhysicsTestContext();
		RagdollSettings settings = sCreateRagdollSettings(EMotionType.Kinematic);
		Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
		ragdoll.AddToPhysicsSystem(EActivation.Activate);

		// Create a pose that moves and rotates the ragdoll
		SkeletonPose pose = new SkeletonPose();
		pose.SetSkeleton(settings.GetSkeleton());
		pose.SetRootOffset(new RVec3(1, 2, 3));
		pose.GetJoint(0).mRotation = Quat.sRotation(Vec3.sAxisY(), 0.1f * JPH_PI);
		for (int p = 1; p < cNumParts; ++p)
			pose.GetJoint(p).mTranslation = cPositions[p] - cPositions[settings.GetSkeleton().GetJoint(p).mParentJointIndex];
		pose.GetJoint(2).mRotation = Quat.sRotation(Vec3.sAxisZ(), 0.25f * JPH_PI);
		pose.CalculateJointMatrices();

		foreach (bool lock_bodies in new bool[] { true, false })
		{
			// Drive to the pose in a single step
			if (lock_bodies)
				ragdoll.DriveToPoseUsingKinematics(pose, c.GetDeltaTime());
			else
				ragdoll.DriveToPoseUsingKinematics(pose.GetRootOffset(), CollectionsMarshal.AsSpan(pose.GetJointMatrices()), c.GetDeltaTime(), false);
			c.SimulateSingleStep();

			// Check that we reached the pose
			for (int p = 0; p < cNumParts; ++p)
			{
				RVec3 position = default;
				Quat rotation = default;
				c.GetBodyInterface().GetPositionAndRotation(ragdoll.GetBodyID(p), position, rotation);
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
		foreach (bool use_velocity in new bool[] { false, true })
		{
			PhysicsTestContext c = new PhysicsTestContext();
			c.ZeroGravity();

			// Create ragdoll with a static root
			RagdollSettings settings = sCreateRagdollSettings(EMotionType.Dynamic);
			settings.mParts[0].mMotionType = EMotionType.Static;
			settings.DisableParentChildCollisions();

			// Default motor settings are too weak to drive the ragdoll to the target pose, so we increase them
			MotorSettings cMotorSettings = new MotorSettings(10.0f, 1.0f);
			foreach (RagdollSettings.Part part in settings.mParts)
			{
				part.mAllowSleeping = false;
				SwingTwistConstraintSettings st = part.mToParent as SwingTwistConstraintSettings;
				if (st != null)
					st.mSwingMotorSettings = st.mTwistMotorSettings = cMotorSettings;
				else
				{
					HingeConstraintSettings h = part.mToParent as HingeConstraintSettings;
					if (h != null)
						h.mMotorSettings = cMotorSettings;
				}
			}

			Ragdoll ragdoll = settings.CreateRagdoll(0, 0, c.GetSystem());
			ragdoll.AddToPhysicsSystem(EActivation.Activate);

			// Create the target pose
			SkeletonPose target = new SkeletonPose();
			target.SetSkeleton(settings.GetSkeleton());
			target.GetJoint(1).mRotation = Quat.sRotation(Vec3.sAxisY(), DegreesToRadians(30.0f));
			target.GetJoint(2).mRotation = Quat.sRotation(Vec3.sAxisZ(), DegreesToRadians(45.0f));
			target.GetJoint(3).mRotation = Quat.sRotation(Vec3.sAxisX(), DegreesToRadians(20.0f));

			if (use_velocity)
			{
				// Interpolate from the rest pose to the target pose over 1 second, then simulate another second to allow the system to settle
				SkeletonPose prev_pose = new SkeletonPose();
				prev_pose.SetSkeleton(settings.GetSkeleton());
				int cNumSteps = (int)Math.Round(1.0f / c.GetDeltaTime(), MidpointRounding.AwayFromZero);
				for (int step = 1; step <= 2 * cNumSteps; ++step)
				{
					SkeletonPose pose = new SkeletonPose();
					pose.SetSkeleton(settings.GetSkeleton());
					float fraction = ((float)step / cNumSteps < 1.0f ? (float)step / cNumSteps : 1.0f);
					for (int p = 0; p < cNumParts; ++p)
						pose.GetJoint(p).mRotation = Quat.sIdentity().SLERP(target.GetJoint(p).mRotation, fraction);
					ragdoll.DriveToPoseUsingMotors(prev_pose, pose, c.GetDeltaTime());
					c.SimulateSingleStep();
					prev_pose = pose;
				}
			}
			else
			{
				// Drive directly to the target pose
				ragdoll.DriveToPoseUsingMotors(target);
				c.Simulate(3.0f);
			}

			// Check that the motors have been turned on
			SwingTwistConstraint swing_twist = (SwingTwistConstraint)ragdoll.GetConstraint(settings.GetConstraintIndexForBodyIndex(1));
			EMotorState expected_state = use_velocity ? EMotorState.PositionAndVelocity : EMotorState.Position;
			CHECK(swing_twist.GetSwingMotorState() == expected_state);
			CHECK(swing_twist.GetTwistMotorState() == expected_state);
			HingeConstraint hinge = (HingeConstraint)ragdoll.GetConstraint(settings.GetConstraintIndexForBodyIndex(2));
			CHECK(hinge.GetMotorState() == expected_state);

			// Check that we reached the target pose
			SkeletonPose result = new SkeletonPose();
			result.SetSkeleton(settings.GetSkeleton());
			ragdoll.GetPose(result);
			result.CalculateJointStates();
			for (int p = 1; p < cNumParts; ++p)
				CHECK_APPROX_EQUAL(result.GetJoint(p).mRotation, target.GetJoint(p).mRotation, 1.0e-2f);

			ragdoll.RemoveFromPhysicsSystem();
		}
	}
}

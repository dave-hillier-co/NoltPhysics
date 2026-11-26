// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Contains the structure of a ragdoll
/// </summary>
public class RagdollSettings
{
	private static T min<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> { return (b < a ? b : a); }
	private static T max<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> { return (a < b ? b : a); }

	/// <summary>
	/// Principal moments of inertia of one part, hoisted from the local struct Principal in Stabilize.
	/// </summary>
	private struct Stabilize_Principal
	{
		public Mat44 mRotation;
		public Vec3 mDiagonal;
		public float mChildSum;

		public Stabilize_Principal()
		{
			mChildSum = 0.0f;
		}
	}

	/// <summary>
	/// Stabilize the constraints of the ragdoll
	/// @return True on success, false on failure.
	/// </summary>
	public bool Stabilize()
	{
		// Based on: Stop my Constraints from Blowing Up! - Oliver Strunk (Havok)
		// Do 2 things:
		// 1. Limit the mass ratios between parents and children (slide 16)
		// 2. Increase the inertia of parents so that they're bigger or equal to the sum of their children (slide 34)

		// If we don't have any joints there's nothing to stabilize
		if (mSkeleton.GetJointCount() == 0)
			return true;

		// The skeleton can contain one or more static bodies. We can't modify the mass for those so we start a new stabilization chain for each joint under a static body until we reach the next static body.
		// This array keeps track of which joints have been processed.
		List<bool> visited = new List<bool>();
		visited.Resize(mSkeleton.GetJointCount());
		for (size_t v = 0; v < (size_t)visited.Count; ++v)
		{
			// Mark static bodies as visited so we won't process these
			Part p = mParts[(int)v];
			bool has_mass_properties = p.HasMassProperties();
			visited[(int)v] = !has_mass_properties;

			if (has_mass_properties && p.mOverrideMassProperties != EOverrideMassProperties.MassAndInertiaProvided)
			{
				// Mass properties not yet calculated, do it now
				p.mMassPropertiesOverride = p.GetMassProperties();
				p.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
			}
		}

		// Find first unvisited part that either has no parent or that has a parent that was visited
		for (int first_idx = 0; first_idx < mSkeleton.GetJointCount(); ++first_idx)
		{
			int first_idx_parent = mSkeleton.GetJoint(first_idx).mParentJointIndex;
			if (!visited[first_idx] && (first_idx_parent == -1 || visited[first_idx_parent]))
			{
				// Find all children of first_idx and their children up to the next static part
				int next_to_process = 0;
				List<int> indices = new List<int>();
				indices.EnsureCapacity(mSkeleton.GetJointCount());
				visited[first_idx] = true;
				indices.Add(first_idx);
				do
				{
					int parent_idx = indices[next_to_process++];
					for (int child_idx = 0; child_idx < mSkeleton.GetJointCount(); ++child_idx)
						if (!visited[child_idx] && mSkeleton.GetJoint(child_idx).mParentJointIndex == parent_idx)
						{
							visited[child_idx] = true;
							indices.Add(child_idx);
						}
				} while (next_to_process < (int)indices.Count);

				// If there's only 1 body, we can't redistribute mass
				if (indices.Count == 1)
					continue;

				const float cMinMassRatio = 0.8f;
				const float cMaxMassRatio = 1.2f;

				// Ensure that the mass ratio from parent to child is within a range
				float total_mass_ratio = 1.0f;
				List<float> mass_ratios = new List<float>();
				mass_ratios.Resize(mSkeleton.GetJointCount());
				mass_ratios[indices[0]] = 1.0f;
				for (int i = 1; i < (int)indices.Count; ++i)
				{
					int child_idx = indices[i];
					int parent_idx = mSkeleton.GetJoint(child_idx).mParentJointIndex;
					float ratio = mParts[child_idx].mMassPropertiesOverride.mMass / mParts[parent_idx].mMassPropertiesOverride.mMass;
					mass_ratios[child_idx] = mass_ratios[parent_idx] * Clamp(ratio, cMinMassRatio, cMaxMassRatio);
					total_mass_ratio += mass_ratios[child_idx];
				}

				// Calculate total mass of this chain
				float total_mass = 0.0f;
				foreach (int idx in indices)
					total_mass += mParts[idx].mMassPropertiesOverride.mMass;

				// Calculate how much mass belongs to a ratio of 1
				float ratio_to_mass = total_mass / total_mass_ratio;

				// Adjust all masses and inertia tensors for the new mass
				foreach (int i in indices)
				{
					Part p = mParts[i];
					float old_mass = p.mMassPropertiesOverride.mMass;
					float new_mass = mass_ratios[i] * ratio_to_mass;
					p.mMassPropertiesOverride.mMass = new_mass;
					p.mMassPropertiesOverride.mInertia *= new_mass / old_mass;
					p.mMassPropertiesOverride.mInertia.SetColumn4(3, new Vec4(0, 0, 0, 1));
				}

				const float cMaxInertiaIncrease = 2.0f;

				// Get the principal moments of inertia for all parts
				List<Stabilize_Principal> principals = new List<Stabilize_Principal>();
				principals.Resize(mParts.Count);
				foreach (int i in indices)
					if (!mParts[i].mMassPropertiesOverride.DecomposePrincipalMomentsOfInertia(out CollectionsMarshal.AsSpan(principals)[i].mRotation, ref CollectionsMarshal.AsSpan(principals)[i].mDiagonal))
					{
						JPH.Assert(false, "Failed to decompose the inertia tensor!");
						return false;
					}

				// Calculate sum of child inertias
				// Walk backwards so we sum the leaves first
				for (int i = (int)indices.Count - 1; i > 0; --i)
				{
					int child_idx = indices[i];
					int parent_idx = mSkeleton.GetJoint(child_idx).mParentJointIndex;
					CollectionsMarshal.AsSpan(principals)[parent_idx].mChildSum += principals[child_idx].mDiagonal[0] + principals[child_idx].mChildSum;
				}

				// Adjust inertia tensors for all parts
				foreach (int i in indices)
				{
					Part p = mParts[i];
					ref Stabilize_Principal principal = ref CollectionsMarshal.AsSpan(principals)[i];
					if (principal.mChildSum != 0.0f)
					{
						// Calculate minimum inertia this object should have based on it children
						float minimum = min(cMaxInertiaIncrease * principal.mDiagonal[0], principal.mChildSum);
						principal.mDiagonal = Vec3.sMax(principal.mDiagonal, Vec3.sReplicate(minimum));

						// Recalculate moment of inertia in body space
						p.mMassPropertiesOverride.mInertia = principal.mRotation * Mat44.sScale(principal.mDiagonal) * principal.mRotation.Inversed3x3();
					}
				}
			}
		}

		return true;
	}

	/// <summary>
	/// Initializes the constraint priorities so that constraints near the leaves of the ragdoll have a lower priority
	/// than constraints near the root of the ragdoll.
	/// @param inBasePriority The lowest priority that will be used in the ragdoll.
	/// </summary>
	public void CalculateConstraintPriorities(uint32 inBasePriority = 0)
	{
		JPH.Assert(inBasePriority + (uint32)mParts.Count > inBasePriority, "Base priority is too high and will cause overflows");
		JPH.Assert(mSkeleton.AreJointsCorrectlyOrdered());

		// Calculate priority for each part. Start with the base priority and increment towards the root
		List<uint32> priorities = new List<uint32>();
		priorities.Resize(mParts.Count, inBasePriority);
		for (int i = (int)mParts.Count - 1; i >= 0; --i)
		{
			uint32 cur_priority = inBasePriority;
			int j = i;
			do
			{
				priorities[j] = max(priorities[j], cur_priority);
				cur_priority++;

				j = mSkeleton.GetJoint(j).mParentJointIndex;
			}
			while (j != -1);
		}

		// Copy the priorities to the constraints
		for (uint i = 0, n = (uint)mParts.Count; i < n; ++i)
			if (mParts[(int)i].mToParent != null)
				mParts[(int)i].mToParent.mConstraintPriority = priorities[(int)i];

		// Use the minimum of the priorities of connected bodies for additional constraints
		foreach (ref AdditionalConstraint constraint in CollectionsMarshal.AsSpan(mAdditionalConstraints))
			constraint.mConstraint.mConstraintPriority = min(priorities[constraint.mBodyIdx[0]], priorities[constraint.mBodyIdx[1]]);
	}

	/// <summary>
	/// After the ragdoll has been fully configured, call this function to automatically create and add a GroupFilterTable collision filter to all bodies
	/// and configure them so that parent and children don't collide.
	///
	/// This will:
	/// - Create a GroupFilterTable and assign it to all of the bodies in a ragdoll.
	/// - Each body in your ragdoll will get a SubGroupID that is equal to the joint index in the Skeleton that it is attached to.
	/// - Loop over all joints in the Skeleton and call GroupFilterTable::DisableCollision(joint index, parent joint index).
	/// - When a pose is provided through inJointMatrices the function will detect collisions between joints
	/// (they must be separated by more than inMinSeparationDistance to be treated as not colliding) and automatically disable collisions.
	///
	/// When you create an instance using Ragdoll::CreateRagdoll pass in a unique GroupID for each ragdoll (e.g. a simple counter), note that this number
	/// should be unique throughout the PhysicsSystem, so if you have different types of ragdolls they should not share the same GroupID.
	/// </summary>
	public void DisableParentChildCollisions(ReadOnlySpan<Mat44> inJointMatrices = default, float inMinSeparationDistance = 0.0f)
	{
		int joint_count = mSkeleton.GetJointCount();
		JPH.Assert(joint_count == (int)mParts.Count);

		// Create a group filter table that disables collisions between parent and child
		GroupFilterTable group_filter = new GroupFilterTable((uint)joint_count);
		for (int joint_idx = 0; joint_idx < joint_count; ++joint_idx)
		{
			int parent_joint = mSkeleton.GetJoint(joint_idx).mParentJointIndex;
			if (parent_joint >= 0)
				group_filter.DisableCollision((uint)joint_idx, (uint)parent_joint);
		}

		// If joint matrices are provided
		if (!inJointMatrices.IsEmpty)
		{
			// Loop over all joints
			for (int j1 = 0; j1 < joint_count; ++j1)
			{
				// Shape and transform for joint 1
				Part part1 = mParts[j1];
				Shape shape1 = part1.GetShape();
				Vec3 scale1;
				Mat44 com1 = (inJointMatrices[j1].PreTranslated(shape1.GetCenterOfMass())).Decompose(out scale1);

				// Loop over all other joints
				for (int j2 = j1 + 1; j2 < joint_count; ++j2)
					if (group_filter.IsCollisionEnabled((uint)j1, (uint)j2)) // Only if collision is still enabled we need to test
					{
						// Shape and transform for joint 2
						Part part2 = mParts[j2];
						Shape shape2 = part2.GetShape();
						Vec3 scale2;
						Mat44 com2 = (inJointMatrices[j2].PreTranslated(shape2.GetCenterOfMass())).Decompose(out scale2);

						// Collision settings
						CollideShapeSettings settings = new CollideShapeSettings();
						settings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
						settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
						settings.mMaxSeparationDistance = inMinSeparationDistance;

						// Only check if one of the two bodies can become dynamic
						if (part1.HasMassProperties() || part2.HasMassProperties())
						{
							// If there is a collision, disable the collision between the joints
							AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape>();
							if (part1.HasMassProperties()) // Ensure that the first shape is always a dynamic one (we can't check mesh vs convex but we can check convex vs mesh)
								CollisionDispatch.sCollideShapeVsShape(shape1, shape2, scale1, scale2, com1, com2, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
							else
								CollisionDispatch.sCollideShapeVsShape(shape2, shape1, scale2, scale1, com2, com1, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
							if (collector.HadHit())
								group_filter.DisableCollision((uint)j1, (uint)j2);
						}
					}
			}
		}

		// Loop over the body parts and assign them a sub group ID and the group filter
		for (int joint_idx = 0; joint_idx < joint_count; ++joint_idx)
		{
			Part part = mParts[joint_idx];
			part.mCollisionGroup.SetSubGroupID((uint)joint_idx);
			part.mCollisionGroup.SetGroupFilter(group_filter);
		}
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// @param inStream The stream to save the state to
	/// @param inSaveShapes If the shapes should be saved as well (these could be shared between ragdolls, in which case the calling application may want to write custom code to restore them)
	/// @param inSaveGroupFilter If the group filter should be saved as well (these could be shared)
	/// </summary>
	public void SaveBinaryState(StreamOut inStream, bool inSaveShapes, bool inSaveGroupFilter)
	{
		Dictionary<Shape, uint32> shape_to_id = new Dictionary<Shape, uint32>();
		Dictionary<PhysicsMaterial, uint32> material_to_id = new Dictionary<PhysicsMaterial, uint32>();
		Dictionary<GroupFilter, uint32> group_filter_to_id = new Dictionary<GroupFilter, uint32>();

		// Save skeleton
		mSkeleton.SaveBinaryState(inStream);

		// Save parts
		inStream.Write((uint32)mParts.Count);
		foreach (Part p in mParts)
		{
			// Write body creation settings
			p.SaveWithChildren(inStream, inSaveShapes ? shape_to_id : null, inSaveShapes ? material_to_id : null, inSaveGroupFilter ? group_filter_to_id : null);

			// Save constraint
			inStream.Write(p.mToParent != null);
			if (p.mToParent != null)
				p.mToParent.SaveBinaryState(inStream);
		}

		// Save additional constraints
		inStream.Write((uint32)mAdditionalConstraints.Count);
		foreach (AdditionalConstraint c in mAdditionalConstraints)
		{
			// Save bodies indices
			inStream.Write(c.mBodyIdx);

			// Save constraint
			c.mConstraint.SaveBinaryState(inStream);
		}
	}

	// using RagdollResult = Result<Ref<RagdollSettings>>;

	/// <summary>
	/// Restore a saved ragdoll from inStream
	/// </summary>
	public static Result<RagdollSettings> sRestoreFromBinaryState(StreamIn inStream)
	{
		Result<RagdollSettings> result = new Result<RagdollSettings>();

		// Restore skeleton
		Result<Skeleton> skeleton_result = Skeleton.sRestoreFromBinaryState(inStream);
		if (skeleton_result.HasError())
		{
			result.SetError(skeleton_result.GetError());
			return result;
		}

		// Create ragdoll
		RagdollSettings ragdoll = new RagdollSettings();
		ragdoll.mSkeleton = skeleton_result.Get();

		List<Shape> id_to_shape = new List<Shape>();
		List<PhysicsMaterial> id_to_material = new List<PhysicsMaterial>();
		List<GroupFilter> id_to_group_filter = new List<GroupFilter>();

		// Reserve some memory to avoid frequent reallocations
		id_to_shape.EnsureCapacity(1024);
		id_to_material.EnsureCapacity(128);
		id_to_group_filter.EnsureCapacity(128);

		// Read parts
		uint32 len = 0;
		inStream.Read(ref len);
		ragdoll.mParts.Resize((int)len);
		foreach (Part p in ragdoll.mParts)
		{
			// Read creation settings
			Result<BodyCreationSettings> bcs_result = BodyCreationSettings.sRestoreWithChildren(inStream, ref id_to_shape, ref id_to_material, ref id_to_group_filter);
			if (bcs_result.HasError())
			{
				result.SetError(bcs_result.GetError());
				return result;
			}
			// static_cast<BodyCreationSettings &>(p) = bcs_result.Get();
			p.CopyFrom(bcs_result.Get());

			// Read constraint
			bool has_constraint = false;
			inStream.Read(ref has_constraint);
			if (has_constraint)
			{
				Result<ConstraintSettings> constraint_result = ConstraintSettings.sRestoreFromBinaryState(inStream);
				if (constraint_result.HasError())
				{
					result.SetError(constraint_result.GetError());
					return result;
				}
				p.mToParent = constraint_result.Get() as TwoBodyConstraintSettings;
			}
		}

		// Read additional constraints
		len = 0;
		inStream.Read(ref len);
		ragdoll.mAdditionalConstraints.Resize((int)len);
		foreach (ref AdditionalConstraint c in CollectionsMarshal.AsSpan(ragdoll.mAdditionalConstraints))
		{
			// Read body indices
			inStream.Read(ref c.mBodyIdx);

			// Read constraint
			Result<ConstraintSettings> constraint_result = ConstraintSettings.sRestoreFromBinaryState(inStream);
			if (constraint_result.HasError())
			{
				result.SetError(constraint_result.GetError());
				return result;
			}
			c.mConstraint = constraint_result.Get() as TwoBodyConstraintSettings;
		}

		// Create mapping tables
		ragdoll.CalculateBodyIndexToConstraintIndex();
		ragdoll.CalculateConstraintIndexToBodyIdxPair();

		result.Set(ragdoll);
		return result;
	}

	/// <summary>
	/// Create ragdoll instance from these settings
	/// @return Newly created ragdoll or null when out of bodies
	/// </summary>
	public Ragdoll CreateRagdoll(uint32 inCollisionGroup, uint64 inUserData, PhysicsSystem inSystem)
	{
		Ragdoll r = new Ragdoll(inSystem);
		r.mRagdollSettings = this;
		r.mBodyIDs.EnsureCapacity(mParts.Count);
		r.mConstraints.EnsureCapacity(mParts.Count + mAdditionalConstraints.Count);

		// Create bodies and constraints
		BodyInterface bi = inSystem.GetBodyInterface();
		Body[] bodies = System.Buffers.ArrayPool<Body>.Shared.Rent(mParts.Count);
		try
		{
			int joint_idx = 0;
			foreach (Part p in mParts)
			{
				Body body2 = bi.CreateBody(p);
				if (body2 == null)
				{
					// Out of bodies, failed to create ragdoll
					r.Dispose();
					return null;
				}
				body2.GetCollisionGroup().SetGroupID(inCollisionGroup);
				body2.SetUserData(inUserData);

				// Temporarily store body pointer for hooking up constraints
				bodies[joint_idx] = body2;

				// Create constraint
				if (p.mToParent != null)
				{
					Body body1 = bodies[mSkeleton.GetJoint(joint_idx).mParentJointIndex];
					r.mConstraints.Add(p.mToParent.Create(body1, body2));
				}

				// Store body ID and constraint in parallel arrays
				r.mBodyIDs.Add(body2.GetID());

				++joint_idx;
			}

			// Add additional constraints
			foreach (AdditionalConstraint c in mAdditionalConstraints)
			{
				Body body1 = bodies[c.mBodyIdx[0]];
				Body body2 = bodies[c.mBodyIdx[1]];
				r.mConstraints.Add(c.mConstraint.Create(body1, body2));
			}

			return r;
		}
		finally
		{
			System.Buffers.ArrayPool<Body>.Shared.Return(bodies, clearArray: true);
		}
	}

	/// <summary>
	/// Calculate the map needed for GetBodyIndexToConstraintIndex()
	/// </summary>
	public void CalculateBodyIndexToConstraintIndex()
	{
		mBodyIndexToConstraintIndex.Clear();
		mBodyIndexToConstraintIndex.EnsureCapacity(mParts.Count);

		int constraint_index = 0;
		foreach (Part p in mParts)
		{
			if (p.mToParent != null)
				mBodyIndexToConstraintIndex.Add(constraint_index++);
			else
				mBodyIndexToConstraintIndex.Add(-1);
		}
	}

	/// <summary>
	/// Access to the skeleton of this ragdoll
	/// </summary>
	public Skeleton GetSkeleton()
	{
		return mSkeleton;
	}

	// Skeleton * GetSkeleton() { return mSkeleton; }

	/// <summary>
	/// Get table that maps a body index to the constraint index with which it is connected to its parent. -1 if there is no constraint associated with the body.
	/// Note that this will only tell you which constraint connects the body to its parent, it will not look in the additional constraint list.
	/// </summary>
	public List<int> GetBodyIndexToConstraintIndex()
	{
		return mBodyIndexToConstraintIndex;
	}

	/// <summary>
	/// Map a single body index to a constraint index
	/// </summary>
	public int GetConstraintIndexForBodyIndex(int inBodyIndex)
	{
		return mBodyIndexToConstraintIndex[inBodyIndex];
	}

	/// <summary>
	/// Calculate the map needed for GetConstraintIndexToBodyIdxPair()
	/// </summary>
	public void CalculateConstraintIndexToBodyIdxPair()
	{
		mConstraintIndexToBodyIdxPair.Clear();
		mConstraintIndexToBodyIdxPair.EnsureCapacity(mParts.Count + mAdditionalConstraints.Count);

		// Add constraints between parts
		int joint_idx = 0;
		foreach (Part p in mParts)
		{
			if (p.mToParent != null)
			{
				int parent_joint_idx = mSkeleton.GetJoint(joint_idx).mParentJointIndex;
				mConstraintIndexToBodyIdxPair.Add(new System.ValueTuple<int, int>(parent_joint_idx, joint_idx));
			}

			++joint_idx;
		}

		// Add additional constraints
		foreach (AdditionalConstraint c in mAdditionalConstraints)
			mConstraintIndexToBodyIdxPair.Add(new System.ValueTuple<int, int>(c.mBodyIdx[0], c.mBodyIdx[1]));
	}

	// using BodyIdxPair = std::pair<int, int>;

	/// <summary>
	/// Table that maps a constraint index (index in mConstraints) to the indices of the bodies that the constraint is connected to (index in mBodyIDs)
	/// </summary>
	public List<System.ValueTuple<int, int>> GetConstraintIndexToBodyIdxPair()
	{
		return mConstraintIndexToBodyIdxPair;
	}

	/// <summary>
	/// Map a single constraint index (index in mConstraints) to the indices of the bodies that the constraint is connected to (index in mBodyIDs)
	/// </summary>
	public System.ValueTuple<int, int> GetBodyIndicesForConstraintIndex(int inConstraintIndex)
	{
		return mConstraintIndexToBodyIdxPair[inConstraintIndex];
	}

	/// <summary>
	/// A single rigid body sub part of the ragdoll
	/// </summary>
	public class Part : BodyCreationSettings
	{
		[Serialize(0)]
		public TwoBodyConstraintSettings mToParent;
	}

	/// <summary>
	/// Array<Part>: Part is a class, so growing must default construct each new element like std::vector::resize does
	/// </summary>
	public class PartVector : List<Part>
	{
		public void Resize(int inNewSize)
		{
			if (inNewSize < Count)
				RemoveRange(inNewSize, Count - inNewSize);
			else
				while (Count < inNewSize)
					Add(new Part());
		}
	}

	// using PartVector = Array<Part>;   // The constraint that connects this part to its parent part (should be null for the root)

	/// <summary>
	/// A constraint that connects two bodies in a ragdoll (for non parent child related constraints)
	/// </summary>
	public struct AdditionalConstraint
	{
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mBodyIdx_Array
		{
			private int mElement0;
		}

		/// <summary>
		/// Constructors
		/// </summary>
		public AdditionalConstraint(int inBodyIdx1, int inBodyIdx2, TwoBodyConstraintSettings inConstraint)
		{
			mBodyIdx = default;
			mBodyIdx[0] = inBodyIdx1;
			mBodyIdx[1] = inBodyIdx2;
			mConstraint = inConstraint;
		}

		[Serialize(0)]
		public mBodyIdx_Array mBodyIdx; // Indices of the bodies that this constraint connects

		[Serialize(1)]
		public TwoBodyConstraintSettings mConstraint; // The constraint that connects these bodies
	}

	// using AdditionalConstraintVector = Array<AdditionalConstraint>;

	/// <summary>
	/// The skeleton for this ragdoll
	/// </summary>
	[Serialize(0)]
	public Skeleton mSkeleton;

	/// <summary>
	/// For each of the joints, the body and constraint attaching it to its parent body (1-on-1 with mSkeleton.GetJoints())
	/// </summary>
	[SerializeInstance]
	[Serialize(1)]
	public PartVector mParts = new PartVector();

	/// <summary>
	/// A list of constraints that connects two bodies in a ragdoll (for non parent child related constraints)
	/// </summary>
	[Serialize(2)]
	public List<AdditionalConstraint> mAdditionalConstraints = new List<AdditionalConstraint>();

	/// <summary>
	/// Table that maps a body index (index in mBodyIDs) to the constraint index with which it is connected to its parent. -1 if there is no constraint associated with the body.
	/// </summary>
	private List<int> mBodyIndexToConstraintIndex = new List<int>();

	/// <summary>
	/// Table that maps a constraint index (index in mConstraints) to the indices of the bodies that the constraint is connected to (index in mBodyIDs)
	/// </summary>
	private List<System.ValueTuple<int, int>> mConstraintIndexToBodyIdxPair = new List<System.ValueTuple<int, int>>();
}

/// <summary>
/// Runtime ragdoll information
/// </summary>
public class Ragdoll : IDisposable
{
	/// <summary>
	/// Access the body interface, locked or unlocked
	/// </summary>
	private static BodyInterface sRagdollGetBodyInterface(PhysicsSystem inSystem, bool inLockBodies)
	{
		return inLockBodies ? inSystem.GetBodyInterface() : inSystem.GetBodyInterfaceNoLock();
	}

	/// <summary>
	/// Access the body lock interface, locked or unlocked
	/// </summary>
	private static BodyLockInterface sRagdollGetBodyLockInterface(PhysicsSystem inSystem, bool inLockBodies)
	{
		return inLockBodies ? (BodyLockInterface)inSystem.GetBodyLockInterface() : (BodyLockInterface)inSystem.GetBodyLockInterfaceNoLock();
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public Ragdoll(PhysicsSystem inSystem)
	{
		mSystem = inSystem;
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		// Destroy all bodies
		mSystem.GetBodyInterface().DestroyBodies(CollectionsMarshal.AsSpan(mBodyIDs));
	}

	/// <summary>
	/// Add bodies and constraints to the system and optionally activate the bodies
	/// </summary>
	public void AddToPhysicsSystem(EActivation inActivationMode, bool inLockBodies = true)
	{
		// Scope for JPH_STACK_ALLOC
		{
			// Create copy of body ids since they will be shuffled
			int num_bodies = (int)mBodyIDs.Count;
			Span<BodyID> bodies = stackalloc BodyID[num_bodies];
			CollectionsMarshal.AsSpan(mBodyIDs).CopyTo(bodies);

			// Insert bodies as a batch
			BodyInterface bi = sRagdollGetBodyInterface(mSystem, inLockBodies);
			object add_state = bi.AddBodiesPrepare(bodies);
			bi.AddBodiesFinalize(bodies, add_state, inActivationMode);
		}

		// Add all constraints
		// The C++ (Constraint **) cast passes the same constraint references; copy them into an array of the base type
		Constraint[] constraints = new Constraint[mConstraints.Count];
		for (int i = 0; i < constraints.Length; ++i)
			constraints[i] = mConstraints[i];
		mSystem.AddConstraints(constraints);
	}

	/// <summary>
	/// Remove bodies and constraints from the system
	/// </summary>
	public void RemoveFromPhysicsSystem(bool inLockBodies = true)
	{
		// Remove all constraints before removing the bodies
		// The C++ (Constraint **) cast passes the same constraint references; copy them into an array of the base type
		Constraint[] constraints = new Constraint[mConstraints.Count];
		for (int i = 0; i < constraints.Length; ++i)
			constraints[i] = mConstraints[i];
		mSystem.RemoveConstraints(constraints);

		// Scope for JPH_STACK_ALLOC
		{
			// Create copy of body ids since they will be shuffled
			int num_bodies = (int)mBodyIDs.Count;
			Span<BodyID> bodies = stackalloc BodyID[num_bodies];
			CollectionsMarshal.AsSpan(mBodyIDs).CopyTo(bodies);

			// Remove all bodies as a batch
			sRagdollGetBodyInterface(mSystem, inLockBodies).RemoveBodies(bodies);
		}
	}

	/// <summary>
	/// Wake up all bodies in the ragdoll
	/// </summary>
	public void Activate(bool inLockBodies = true)
	{
		sRagdollGetBodyInterface(mSystem, inLockBodies).ActivateBodies(CollectionsMarshal.AsSpan(mBodyIDs));
	}

	/// <summary>
	/// Check if one or more of the bodies in the ragdoll are active.
	/// Note that this involves locking the bodies (if inLockBodies is true) and looping over them. An alternative and possibly faster
	/// way could be to install a BodyActivationListener and count the number of active bodies of a ragdoll as they're activated / deactivated
	/// (basically check if the body that activates / deactivates is in GetBodyIDs() and increment / decrement a counter).
	/// </summary>
	public bool IsActive(bool inLockBodies = true)
	{
		// Lock the bodies
		int body_count = (int)mBodyIDs.Count;
		using var @lock = new BodyLockMultiRead(sRagdollGetBodyLockInterface(mSystem, inLockBodies), CollectionsMarshal.AsSpan(mBodyIDs));

		// Test if any body is active
		for (int b = 0; b < body_count; ++b)
		{
			Body body = @lock.GetBody(b);
			if (body.IsActive())
				return true;
		}

		return false;
	}

	/// <summary>
	/// Set the group ID on all bodies in the ragdoll
	/// </summary>
	public void SetGroupID(uint32 inGroupID, bool inLockBodies = true)
	{
		// Lock the bodies
		int body_count = (int)mBodyIDs.Count;
		using var @lock = new BodyLockMultiWrite(sRagdollGetBodyLockInterface(mSystem, inLockBodies), CollectionsMarshal.AsSpan(mBodyIDs));

		// Update group ID
		for (int b = 0; b < body_count; ++b)
		{
			Body body = @lock.GetBody(b);
			body.GetCollisionGroup().SetGroupID(inGroupID);
		}
	}

	/// <summary>
	/// Set the ragdoll to a pose (calls BodyInterface::SetPositionAndRotation to instantly move the ragdoll)
	/// </summary>
	public void SetPose(in SkeletonPose inPose, bool inLockBodies = true)
	{
		JPH.Assert(inPose.GetSkeleton() == mRagdollSettings.mSkeleton);

		SetPose(inPose.GetRootOffset(), CollectionsMarshal.AsSpan(inPose.GetJointMatrices()), inLockBodies);
	}

	/// <summary>
	/// Lower level version of SetPose that directly takes the world space joint matrices
	/// </summary>
	public void SetPose(RVec3Arg inRootOffset, ReadOnlySpan<Mat44> inJointMatrices, bool inLockBodies = true)
	{
		// Move bodies instantly into the correct position
		BodyInterface bi = sRagdollGetBodyInterface(mSystem, inLockBodies);
		for (int i = 0; i < (int)mBodyIDs.Count; ++i)
		{
			ref readonly Mat44 joint = ref inJointMatrices[i];
			bi.SetPositionAndRotation(mBodyIDs[i], inRootOffset + joint.GetTranslation(), joint.GetQuaternion(), EActivation.DontActivate);
		}
	}

	/// <summary>
	/// Get the ragdoll pose (uses the world transform of the bodies to calculate the pose)
	/// </summary>
	public void GetPose(ref SkeletonPose outPose, bool inLockBodies = true)
	{
		JPH.Assert(outPose.GetSkeleton() == mRagdollSettings.mSkeleton);

		RVec3 root_offset;
		GetPose(out root_offset, CollectionsMarshal.AsSpan(outPose.GetJointMatrices()), inLockBodies);
		outPose.SetRootOffset(root_offset);
	}

	/// <summary>
	/// Lower level version of GetPose that directly returns the world space joint matrices
	/// </summary>
	public void GetPose(out RVec3 outRootOffset, Span<Mat44> outJointMatrices, bool inLockBodies = true)
	{
		// Lock the bodies
		int body_count = (int)mBodyIDs.Count;
		if (body_count == 0)
		{
			outRootOffset = default;
			return;
		}
		using var @lock = new BodyLockMultiRead(sRagdollGetBodyLockInterface(mSystem, inLockBodies), CollectionsMarshal.AsSpan(mBodyIDs));

		// Get root matrix
		Body root = @lock.GetBody(0);
		RMat44 root_transform = root.GetWorldTransform();
		outRootOffset = root_transform.GetTranslation();
		outJointMatrices[0] = new Mat44(root_transform.GetColumn4(0), root_transform.GetColumn4(1), root_transform.GetColumn4(2), new Vec4(0, 0, 0, 1));

		// Get other matrices
		for (int b = 1; b < body_count; ++b)
		{
			Body body = @lock.GetBody(b);
			RMat44 transform = body.GetWorldTransform();
			outJointMatrices[b] = new Mat44(transform.GetColumn4(0), transform.GetColumn4(1), transform.GetColumn4(2), new Vec4(transform.GetTranslation() - outRootOffset, 1));
		}
	}

	/// <summary>
	/// This function calls ResetWarmStart on all constraints. It can be used after calling SetPose to reset previous frames impulses. See: Constraint::ResetWarmStart.
	/// </summary>
	public void ResetWarmStart()
	{
		foreach (TwoBodyConstraint c in mConstraints)
			c.ResetWarmStart();
	}

	/// <summary>
	/// Drive the ragdoll to a specific pose by setting velocities on each of the bodies so that it will reach inPose in inDeltaTime
	/// </summary>
	public void DriveToPoseUsingKinematics(in SkeletonPose inPose, float inDeltaTime, bool inLockBodies = true)
	{
		JPH.Assert(inPose.GetSkeleton() == mRagdollSettings.mSkeleton);

		DriveToPoseUsingKinematics(inPose.GetRootOffset(), CollectionsMarshal.AsSpan(inPose.GetJointMatrices()), inDeltaTime, inLockBodies);
	}

	/// <summary>
	/// Lower level version of DriveToPoseUsingKinematics that directly takes the world space joint matrices
	/// </summary>
	public void DriveToPoseUsingKinematics(RVec3Arg inRootOffset, ReadOnlySpan<Mat44> inJointMatrices, float inDeltaTime, bool inLockBodies = true)
	{
		// Move bodies into the correct position using kinematics
		BodyInterface bi = sRagdollGetBodyInterface(mSystem, inLockBodies);
		for (int i = 0; i < (int)mBodyIDs.Count; ++i)
		{
			ref readonly Mat44 joint = ref inJointMatrices[i];
			bi.MoveKinematic(mBodyIDs[i], inRootOffset + joint.GetTranslation(), joint.GetQuaternion(), inDeltaTime);
		}
	}

	/// <summary>
	/// Drive the ragdoll to a specific pose by activating the motors on each constraint.
	/// </summary>
	public void DriveToPoseUsingMotors(in SkeletonPose inPose)
	{
		JPH.Assert(inPose.GetSkeleton() == mRagdollSettings.mSkeleton);

		// Move bodies into the correct position using constraints
		for (int i = 0; i < (int)inPose.GetJointMatrices().Count; ++i)
		{
			int constraint_idx = mRagdollSettings.GetConstraintIndexForBodyIndex(i);
			if (constraint_idx >= 0)
			{
				// Get desired rotation of this body relative to its parent
				SkeletalAnimation.JointState joint_state = inPose.GetJoint(i);

				// Drive constraint to target
				TwoBodyConstraint constraint = mConstraints[constraint_idx];
				EConstraintSubType sub_type = constraint.GetSubType();
				if (sub_type == EConstraintSubType.SwingTwist)
				{
					SwingTwistConstraint st_constraint = (SwingTwistConstraint)constraint;
					st_constraint.SetSwingMotorState(EMotorState.Position);
					st_constraint.SetTwistMotorState(EMotorState.Position);
					st_constraint.SetTargetOrientationBS(joint_state.mRotation);
				}
				else if (sub_type == EConstraintSubType.Hinge)
				{
					HingeConstraint h_constraint = (HingeConstraint)constraint;
					h_constraint.SetMotorState(EMotorState.Position);
					h_constraint.SetTargetOrientationBS(joint_state.mRotation);
				}
				else
					JPH.Assert(false, "Constraint type not implemented!");
			}
		}
	}

	/// <summary>
	/// Drive the ragdoll to a specific pose by activating the motors on each constraint. Drives both to target position and velocity.
	/// @param inPrevPose The previous pose of the ragdoll, used to calculate the target velocity for each motor
	/// @param inPose The target pose of the ragdoll, used to calculate the target position for each motor
	/// @param inDeltaTime The time between inPrevPose and inPose, used to calculate the target velocity for each motor
	/// </summary>
	public void DriveToPoseUsingMotors(in SkeletonPose inPrevPose, in SkeletonPose inPose, float inDeltaTime)
	{
		JPH.Assert(inPrevPose.GetSkeleton() == mRagdollSettings.mSkeleton);
		JPH.Assert(inPose.GetSkeleton() == mRagdollSettings.mSkeleton);
		JPH.Assert(inDeltaTime > 0.0f);

		// Move bodies into the correct position using constraints
		for (int i = 0; i < (int)inPose.GetJointMatrices().Count; ++i)
		{
			int constraint_idx = mRagdollSettings.GetConstraintIndexForBodyIndex(i);
			if (constraint_idx >= 0)
			{
				// Get desired rotation of this body relative to its parent
				SkeletalAnimation.JointState prev_joint_state = inPrevPose.GetJoint(i);
				SkeletalAnimation.JointState joint_state = inPose.GetJoint(i);

				// Calculate the angular velocity needed to get from the previous pose to the current pose in the given delta time in body 1 space
				Vec3 angular_velocity = (joint_state.mRotation * prev_joint_state.mRotation.Conjugated()).GetAngularVelocity(inDeltaTime);

				// Drive constraint to target
				TwoBodyConstraint constraint = mConstraints[constraint_idx];
				EConstraintSubType sub_type = constraint.GetSubType();
				if (sub_type == EConstraintSubType.SwingTwist)
				{
					SwingTwistConstraint st_constraint = (SwingTwistConstraint)constraint;
					st_constraint.SetSwingMotorState(EMotorState.PositionAndVelocity);
					st_constraint.SetTwistMotorState(EMotorState.PositionAndVelocity);
					Quat body1_to_body2 = constraint.GetBody2().GetRotation().Conjugated() * constraint.GetBody1().GetRotation();
					st_constraint.SetTargetAngularVelocityBS(body1_to_body2 * angular_velocity);
					st_constraint.SetTargetOrientationBS(joint_state.mRotation);
				}
				else if (sub_type == EConstraintSubType.Hinge)
				{
					HingeConstraint h_constraint = (HingeConstraint)constraint;
					h_constraint.SetMotorState(EMotorState.PositionAndVelocity);
					h_constraint.SetTargetAngularVelocity(h_constraint.GetLocalSpaceHingeAxis1().Dot(angular_velocity));
					h_constraint.SetTargetOrientationBS(joint_state.mRotation);
				}
				else
					JPH.Assert(false, "Constraint type not implemented!");
			}
		}
	}

	/// <summary>
	/// Control the linear and velocity of all bodies in the ragdoll
	/// </summary>
	public void SetLinearAndAngularVelocity(Vec3Arg inLinearVelocity, Vec3Arg inAngularVelocity, bool inLockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(mSystem, inLockBodies);
		foreach (BodyID body_id in mBodyIDs)
			bi.SetLinearAndAngularVelocity(body_id, inLinearVelocity, inAngularVelocity);
	}

	/// <summary>
	/// Set the world space linear velocity of all bodies in the ragdoll.
	/// </summary>
	public void SetLinearVelocity(Vec3Arg inLinearVelocity, bool inLockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(mSystem, inLockBodies);
		foreach (BodyID body_id in mBodyIDs)
			bi.SetLinearVelocity(body_id, inLinearVelocity);
	}

	/// <summary>
	/// Add a world space velocity (in m/s) to all bodies in the ragdoll.
	/// </summary>
	public void AddLinearVelocity(Vec3Arg inLinearVelocity, bool inLockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(mSystem, inLockBodies);
		foreach (BodyID body_id in mBodyIDs)
			bi.AddLinearVelocity(body_id, inLinearVelocity);
	}

	/// <summary>
	/// Add impulse to all bodies of the ragdoll (center of mass of each of them)
	/// </summary>
	public void AddImpulse(Vec3Arg inImpulse, bool inLockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(mSystem, inLockBodies);
		foreach (BodyID body_id in mBodyIDs)
			bi.AddImpulse(body_id, inImpulse);
	}

	/// <summary>
	/// Get the position and orientation of the root of the ragdoll
	/// </summary>
	public void GetRootTransform(out RVec3 outPosition, out Quat outRotation, bool inLockBodies = true)
	{
		using var @lock = new BodyLockRead(sRagdollGetBodyLockInterface(mSystem, inLockBodies), mBodyIDs[0]);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			outPosition = body.GetPosition();
			outRotation = body.GetRotation();
		}
		else
		{
			outPosition = RVec3.sZero();
			outRotation = Quat.sIdentity();
		}
	}

	/// <summary>
	/// Get number of bodies in the ragdoll
	/// </summary>
	public size_t GetBodyCount()
	{
		return (size_t)mBodyIDs.Count;
	}

	/// <summary>
	/// Access a body ID
	/// </summary>
	public BodyID GetBodyID(int inBodyIndex)
	{
		return mBodyIDs[inBodyIndex];
	}

	/// <summary>
	/// Access to the array of body IDs
	/// </summary>
	public List<BodyID> GetBodyIDs()
	{
		return mBodyIDs;
	}

	/// <summary>
	/// Get number of constraints in the ragdoll
	/// </summary>
	public size_t GetConstraintCount()
	{
		return (size_t)mConstraints.Count;
	}

	/// <summary>
	/// Access a constraint by index
	/// </summary>
	public TwoBodyConstraint GetConstraint(int inConstraintIndex)
	{
		return mConstraints[inConstraintIndex];
	}

	// const TwoBodyConstraint *GetConstraint(int inConstraintIndex) const { return mConstraints[inConstraintIndex]; }

	/// <summary>
	/// Get world space bounding box for all bodies of the ragdoll
	/// </summary>
	public AABox GetWorldSpaceBounds(bool inLockBodies = true)
	{
		// Lock the bodies
		int body_count = (int)mBodyIDs.Count;
		using var @lock = new BodyLockMultiRead(sRagdollGetBodyLockInterface(mSystem, inLockBodies), CollectionsMarshal.AsSpan(mBodyIDs));

		// Encapsulate all bodies
		AABox bounds = new AABox();
		for (int b = 0; b < body_count; ++b)
		{
			Body body = @lock.GetBody(b);
			if (body != null)
				bounds.Encapsulate(body.GetWorldSpaceBounds());
		}
		return bounds;
	}

	/// <summary>
	/// Get the settings object that created this ragdoll
	/// </summary>
	public RagdollSettings GetRagdollSettings()
	{
		return mRagdollSettings;
	}

	// For RagdollSettings::CreateRagdoll function
	// (the friend declaration is removed; the private members below are internal)

	/// <summary>
	/// The settings that created this ragdoll
	/// </summary>
	internal RagdollSettings mRagdollSettings;

	/// <summary>
	/// The bodies and constraints that this ragdoll consists of (1-on-1 with mRagdollSettings->mParts)
	/// </summary>
	internal List<BodyID> mBodyIDs = new List<BodyID>();

	/// <summary>
	/// Array of constraints that connect the bodies together
	/// </summary>
	internal List<TwoBodyConstraint> mConstraints = new List<TwoBodyConstraint>();

	/// <summary>
	/// Cached physics system
	/// </summary>
	internal PhysicsSystem mSystem;
}

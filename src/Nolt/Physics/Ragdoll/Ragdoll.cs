// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Contains the structure of a ragdoll
/// </summary>
public class RagdollSettings
{
	private static T min<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> => (b < a ? b : a);
	private static T max<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> => (a < b ? b : a);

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
		List<bool> visited = new();
		visited.Resize(mSkeleton.GetJointCount());
		for (size_t v = 0; v < (size_t)visited.Count; ++v)
		{
			// Mark static bodies as visited so we won't process these
			Part p = mParts[(int)v];
			bool hasMassProperties = p.HasMassProperties();
			visited[(int)v] = !hasMassProperties;

			if (hasMassProperties && p.mOverrideMassProperties != EOverrideMassProperties.MassAndInertiaProvided)
			{
				// Mass properties not yet calculated, do it now
				p.mMassPropertiesOverride = p.GetMassProperties();
				p.mOverrideMassProperties = EOverrideMassProperties.MassAndInertiaProvided;
			}
		}

		// Find first unvisited part that either has no parent or that has a parent that was visited
		for (int firstIdx = 0; firstIdx < mSkeleton.GetJointCount(); ++firstIdx)
		{
			int firstIdxParent = mSkeleton.GetJoint(firstIdx).mParentJointIndex;
			if (!visited[firstIdx] && (firstIdxParent == -1 || visited[firstIdxParent]))
			{
				// Find all children of first_idx and their children up to the next static part
				int nextToProcess = 0;
				List<int> indices = new();
				indices.EnsureCapacity(mSkeleton.GetJointCount());
				visited[firstIdx] = true;
				indices.Add(firstIdx);
				do
				{
					int parentIdx = indices[nextToProcess++];
					for (int childIdx = 0; childIdx < mSkeleton.GetJointCount(); ++childIdx)
						if (!visited[childIdx] && mSkeleton.GetJoint(childIdx).mParentJointIndex == parentIdx)
						{
							visited[childIdx] = true;
							indices.Add(childIdx);
						}
				} while (nextToProcess < (int)indices.Count);

				// If there's only 1 body, we can't redistribute mass
				if (indices.Count == 1)
					continue;

				const float MinMassRatio = 0.8f;
				const float MaxMassRatio = 1.2f;

				// Ensure that the mass ratio from parent to child is within a range
				float totalMassRatio = 1.0f;
				List<float> massRatios = new();
				massRatios.Resize(mSkeleton.GetJointCount());
				massRatios[indices[0]] = 1.0f;
				for (int i = 1; i < (int)indices.Count; ++i)
				{
					int childIdx = indices[i];
					int parentIdx = mSkeleton.GetJoint(childIdx).mParentJointIndex;
					float ratio = mParts[childIdx].mMassPropertiesOverride.mMass / mParts[parentIdx].mMassPropertiesOverride.mMass;
					massRatios[childIdx] = massRatios[parentIdx] * Clamp(ratio, MinMassRatio, MaxMassRatio);
					totalMassRatio += massRatios[childIdx];
				}

				// Calculate total mass of this chain
				float totalMass = 0.0f;
				foreach (int idx in indices)
					totalMass += mParts[idx].mMassPropertiesOverride.mMass;

				// Calculate how much mass belongs to a ratio of 1
				float ratioToMass = totalMass / totalMassRatio;

				// Adjust all masses and inertia tensors for the new mass
				foreach (int i in indices)
				{
					Part p = mParts[i];
					float oldMass = p.mMassPropertiesOverride.mMass;
					float newMass = massRatios[i] * ratioToMass;
					p.mMassPropertiesOverride.mMass = newMass;
					p.mMassPropertiesOverride.mInertia *= newMass / oldMass;
					p.mMassPropertiesOverride.mInertia.SetColumn4(3, new Vec4(0, 0, 0, 1));
				}

				const float MaxInertiaIncrease = 2.0f;

				// Get the principal moments of inertia for all parts
				List<Stabilize_Principal> principals = new();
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
					int childIdx = indices[i];
					int parentIdx = mSkeleton.GetJoint(childIdx).mParentJointIndex;
					CollectionsMarshal.AsSpan(principals)[parentIdx].mChildSum += principals[childIdx].mDiagonal[0] + principals[childIdx].mChildSum;
				}

				// Adjust inertia tensors for all parts
				foreach (int i in indices)
				{
					Part p = mParts[i];
					ref Stabilize_Principal principal = ref CollectionsMarshal.AsSpan(principals)[i];
					if (principal.mChildSum != 0.0f)
					{
						// Calculate minimum inertia this object should have based on it children
						float minimum = min(MaxInertiaIncrease * principal.mDiagonal[0], principal.mChildSum);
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
	public void CalculateConstraintPriorities(uint32 basePriority = 0)
	{
		JPH.Assert(basePriority + (uint32)mParts.Count > basePriority, "Base priority is too high and will cause overflows");
		JPH.Assert(mSkeleton.AreJointsCorrectlyOrdered());

		// Calculate priority for each part. Start with the base priority and increment towards the root
		List<uint32> priorities = new();
		priorities.Resize(mParts.Count, basePriority);
		for (int i = (int)mParts.Count - 1; i >= 0; --i)
		{
			uint32 curPriority = basePriority;
			int j = i;
			do
			{
				priorities[j] = max(priorities[j], curPriority);
				curPriority++;

				j = mSkeleton.GetJoint(j).mParentJointIndex;
			}
			while (j != -1);
		}

		// Copy the priorities to the constraints
		for (uint i = 0, n = (uint)mParts.Count; i < n; ++i)
			mParts[(int)i].mToParent?.mConstraintPriority = priorities[(int)i];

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
	public void DisableParentChildCollisions(ReadOnlySpan<Mat44> jointMatrices = default, float minSeparationDistance = 0.0f)
	{
		int jointCount = mSkeleton.GetJointCount();
		JPH.Assert(jointCount == (int)mParts.Count);

		// Create a group filter table that disables collisions between parent and child
		GroupFilterTable groupFilter = new((uint)jointCount);
		for (int jointIdx = 0; jointIdx < jointCount; ++jointIdx)
		{
			int parentJoint = mSkeleton.GetJoint(jointIdx).mParentJointIndex;
			if (parentJoint >= 0)
				groupFilter.DisableCollision((uint)jointIdx, (uint)parentJoint);
		}

		// If joint matrices are provided
		if (!jointMatrices.IsEmpty)
		{
			// Loop over all joints
			for (int j1 = 0; j1 < jointCount; ++j1)
			{
				// Shape and transform for joint 1
				Part part1 = mParts[j1];
				Shape shape1 = part1.GetShape();
				Vec3 scale1;
				Mat44 com1 = (jointMatrices[j1].PreTranslated(shape1.GetCenterOfMass())).Decompose(out scale1);

				// Loop over all other joints
				for (int j2 = j1 + 1; j2 < jointCount; ++j2)
					if (groupFilter.IsCollisionEnabled((uint)j1, (uint)j2)) // Only if collision is still enabled we need to test
					{
						// Shape and transform for joint 2
						Part part2 = mParts[j2];
						Shape shape2 = part2.GetShape();
						Vec3 scale2;
						Mat44 com2 = (jointMatrices[j2].PreTranslated(shape2.GetCenterOfMass())).Decompose(out scale2);

						// Collision settings
						CollideShapeSettings settings = new();
						settings.mActiveEdgeMode = EActiveEdgeMode.CollideWithAll;
						settings.mBackFaceMode = EBackFaceMode.CollideWithBackFaces;
						settings.mMaxSeparationDistance = minSeparationDistance;

						// Only check if one of the two bodies can become dynamic
						if (part1.HasMassProperties() || part2.HasMassProperties())
						{
							// If there is a collision, disable the collision between the joints
							AnyHitCollisionCollector<CollideShapeResult, CollisionCollectorTraitsCollideShape> collector = new();
							if (part1.HasMassProperties()) // Ensure that the first shape is always a dynamic one (we can't check mesh vs convex but we can check convex vs mesh)
								CollisionDispatch.sCollideShapeVsShape(shape1, shape2, scale1, scale2, com1, com2, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
							else
								CollisionDispatch.sCollideShapeVsShape(shape2, shape1, scale2, scale1, com2, com1, new SubShapeIDCreator(), new SubShapeIDCreator(), settings, collector);
							if (collector.HadHit())
								groupFilter.DisableCollision((uint)j1, (uint)j2);
						}
					}
			}
		}

		// Loop over the body parts and assign them a sub group ID and the group filter
		for (int jointIdx = 0; jointIdx < jointCount; ++jointIdx)
		{
			Part part = mParts[jointIdx];
			part.mCollisionGroup.SetSubGroupID((uint)jointIdx);
			part.mCollisionGroup.SetGroupFilter(groupFilter);
		}
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream.
	/// @param inStream The stream to save the state to
	/// @param inSaveShapes If the shapes should be saved as well (these could be shared between ragdolls, in which case the calling application may want to write custom code to restore them)
	/// @param inSaveGroupFilter If the group filter should be saved as well (these could be shared)
	/// </summary>
	public void SaveBinaryState(StreamOut stream, bool saveShapes, bool saveGroupFilter)
	{
		Dictionary<Shape, uint32> shapeToId = new();
		Dictionary<PhysicsMaterial, uint32> materialToId = new();
		Dictionary<GroupFilter, uint32> groupFilterToId = new();

		// Save skeleton
		mSkeleton.SaveBinaryState(stream);

		// Save parts
		stream.Write((uint32)mParts.Count);
		foreach (Part p in mParts)
		{
			// Write body creation settings
			p.SaveWithChildren(stream, saveShapes ? shapeToId : null, saveShapes ? materialToId : null, saveGroupFilter ? groupFilterToId : null);

			// Save constraint
			stream.Write(p.mToParent != null);
			p.mToParent?.SaveBinaryState(stream);
		}

		// Save additional constraints
		stream.Write((uint32)mAdditionalConstraints.Count);
		foreach (AdditionalConstraint c in mAdditionalConstraints)
		{
			// Save bodies indices
			stream.Write(c.mBodyIdx);

			// Save constraint
			c.mConstraint.SaveBinaryState(stream);
		}
	}

	// using RagdollResult = Result<Ref<RagdollSettings>>;

	/// <summary>
	/// Restore a saved ragdoll from inStream
	/// </summary>
	public static Result<RagdollSettings> sRestoreFromBinaryState(StreamIn stream)
	{
		Result<RagdollSettings> result = new();

		// Restore skeleton
		Result<Skeleton> skeletonResult = Skeleton.sRestoreFromBinaryState(stream);
		if (skeletonResult.HasError())
		{
			result.SetError(skeletonResult.GetError());
			return result;
		}

		// Create ragdoll
		RagdollSettings ragdoll = new();
		ragdoll.mSkeleton = skeletonResult.Get();

		List<Shape> idToShape = new();
		List<PhysicsMaterial> idToMaterial = new();
		List<GroupFilter> idToGroupFilter = new();

		// Reserve some memory to avoid frequent reallocations
		idToShape.EnsureCapacity(1024);
		idToMaterial.EnsureCapacity(128);
		idToGroupFilter.EnsureCapacity(128);

		// Read parts
		uint32 len = 0;
		stream.Read(ref len);
		ragdoll.mParts.Resize((int)len);
		foreach (Part p in ragdoll.mParts)
		{
			// Read creation settings
			Result<BodyCreationSettings> bcsResult = BodyCreationSettings.sRestoreWithChildren(stream, ref idToShape, ref idToMaterial, ref idToGroupFilter);
			if (bcsResult.HasError())
			{
				result.SetError(bcsResult.GetError());
				return result;
			}
			// static_cast<BodyCreationSettings &>(p) = bcs_result.Get();
			p.CopyFrom(bcsResult.Get());

			// Read constraint
			bool hasConstraint = false;
			stream.Read(ref hasConstraint);
			if (hasConstraint)
			{
				Result<ConstraintSettings> constraintResult = ConstraintSettings.sRestoreFromBinaryState(stream);
				if (constraintResult.HasError())
				{
					result.SetError(constraintResult.GetError());
					return result;
				}
				p.mToParent = constraintResult.Get() as TwoBodyConstraintSettings;
			}
		}

		// Read additional constraints
		len = 0;
		stream.Read(ref len);
		ragdoll.mAdditionalConstraints.Resize((int)len);
		foreach (ref AdditionalConstraint c in CollectionsMarshal.AsSpan(ragdoll.mAdditionalConstraints))
		{
			// Read body indices
			stream.Read(ref c.mBodyIdx);

			// Read constraint
			Result<ConstraintSettings> constraintResult = ConstraintSettings.sRestoreFromBinaryState(stream);
			if (constraintResult.HasError())
			{
				result.SetError(constraintResult.GetError());
				return result;
			}
			c.mConstraint = constraintResult.Get() as TwoBodyConstraintSettings;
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
	public Ragdoll CreateRagdoll(uint32 collisionGroup, uint64 userData, PhysicsSystem system)
	{
		Ragdoll r = new(system);
		r._ragdollSettings = this;
		r._bodyIDs.EnsureCapacity(mParts.Count);
		r._constraints.EnsureCapacity(mParts.Count + mAdditionalConstraints.Count);

		// Create bodies and constraints
		BodyInterface bi = system.GetBodyInterface();
		Body[] bodies = System.Buffers.ArrayPool<Body>.Shared.Rent(mParts.Count);
		try
		{
			int jointIdx = 0;
			foreach (Part p in mParts)
			{
				Body body2 = bi.CreateBody(p);
				if (body2 == null)
				{
					// Out of bodies, failed to create ragdoll
					r.Dispose();
					return null;
				}
				body2.GetCollisionGroup().SetGroupID(collisionGroup);
				body2.SetUserData(userData);

				// Temporarily store body pointer for hooking up constraints
				bodies[jointIdx] = body2;

				// Create constraint
				if (p.mToParent != null)
				{
					Body body1 = bodies[mSkeleton.GetJoint(jointIdx).mParentJointIndex];
					r._constraints.Add(p.mToParent.Create(body1, body2));
				}

				// Store body ID and constraint in parallel arrays
				r._bodyIDs.Add(body2.GetID());

				++jointIdx;
			}

			// Add additional constraints
			foreach (AdditionalConstraint c in mAdditionalConstraints)
			{
				Body body1 = bodies[c.mBodyIdx[0]];
				Body body2 = bodies[c.mBodyIdx[1]];
				r._constraints.Add(c.mConstraint.Create(body1, body2));
			}

			return r;
		}
		finally
		{
			System.Buffers.ArrayPool<Body>.Shared.Return(bodies);
		}
	}

	/// <summary>
	/// Calculate the map needed for GetBodyIndexToConstraintIndex()
	/// </summary>
	public void CalculateBodyIndexToConstraintIndex()
	{
		_bodyIndexToConstraintIndex.Clear();
		_bodyIndexToConstraintIndex.EnsureCapacity(mParts.Count);

		int constraintIndex = 0;
		foreach (Part p in mParts)
		{
			if (p.mToParent != null)
				_bodyIndexToConstraintIndex.Add(constraintIndex++);
			else
				_bodyIndexToConstraintIndex.Add(-1);
		}
	}

	/// <summary>
	/// Access to the skeleton of this ragdoll
	/// </summary>
	public Skeleton GetSkeleton() => mSkeleton;

	// Skeleton * GetSkeleton() { return mSkeleton; }

	/// <summary>
	/// Get table that maps a body index to the constraint index with which it is connected to its parent. -1 if there is no constraint associated with the body.
	/// Note that this will only tell you which constraint connects the body to its parent, it will not look in the additional constraint list.
	/// </summary>
	public List<int> GetBodyIndexToConstraintIndex() => _bodyIndexToConstraintIndex;

	/// <summary>
	/// Map a single body index to a constraint index
	/// </summary>
	public int GetConstraintIndexForBodyIndex(int bodyIndex) => _bodyIndexToConstraintIndex[bodyIndex];

	/// <summary>
	/// Calculate the map needed for GetConstraintIndexToBodyIdxPair()
	/// </summary>
	public void CalculateConstraintIndexToBodyIdxPair()
	{
		_constraintIndexToBodyIdxPair.Clear();
		_constraintIndexToBodyIdxPair.EnsureCapacity(mParts.Count + mAdditionalConstraints.Count);

		// Add constraints between parts
		int jointIdx = 0;
		foreach (Part p in mParts)
		{
			if (p.mToParent != null)
			{
				int parentJointIdx = mSkeleton.GetJoint(jointIdx).mParentJointIndex;
				_constraintIndexToBodyIdxPair.Add(new System.ValueTuple<int, int>(parentJointIdx, jointIdx));
			}

			++jointIdx;
		}

		// Add additional constraints
		foreach (AdditionalConstraint c in mAdditionalConstraints)
			_constraintIndexToBodyIdxPair.Add(new System.ValueTuple<int, int>(c.mBodyIdx[0], c.mBodyIdx[1]));
	}

	// using BodyIdxPair = std::pair<int, int>;

	/// <summary>
	/// Table that maps a constraint index (index in mConstraints) to the indices of the bodies that the constraint is connected to (index in mBodyIDs)
	/// </summary>
	public List<System.ValueTuple<int, int>> GetConstraintIndexToBodyIdxPair() => _constraintIndexToBodyIdxPair;

	/// <summary>
	/// Map a single constraint index (index in mConstraints) to the indices of the bodies that the constraint is connected to (index in mBodyIDs)
	/// </summary>
	public System.ValueTuple<int, int> GetBodyIndicesForConstraintIndex(int constraintIndex) => _constraintIndexToBodyIdxPair[constraintIndex];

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
		public void Resize(int newSize)
		{
			if (newSize < Count)
				RemoveRange(newSize, Count - newSize);
			else
				while (Count < newSize)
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
			private int _element0;
		}

		/// <summary>
		/// Constructors
		/// </summary>
		public AdditionalConstraint(int bodyIdx1, int bodyIdx2, TwoBodyConstraintSettings constraint)
		{
			mBodyIdx = default;
			mBodyIdx[0] = bodyIdx1;
			mBodyIdx[1] = bodyIdx2;
			mConstraint = constraint;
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
	public PartVector mParts = new();

	/// <summary>
	/// A list of constraints that connects two bodies in a ragdoll (for non parent child related constraints)
	/// </summary>
	[Serialize(2)]
	public List<AdditionalConstraint> mAdditionalConstraints = new();

	/// <summary>
	/// Table that maps a body index (index in mBodyIDs) to the constraint index with which it is connected to its parent. -1 if there is no constraint associated with the body.
	/// </summary>
	private readonly List<int> _bodyIndexToConstraintIndex = new();

	/// <summary>
	/// Table that maps a constraint index (index in mConstraints) to the indices of the bodies that the constraint is connected to (index in mBodyIDs)
	/// </summary>
	private readonly List<System.ValueTuple<int, int>> _constraintIndexToBodyIdxPair = new();
}

/// <summary>
/// Runtime ragdoll information
/// </summary>
public class Ragdoll : IDisposable
{
	/// <summary>
	/// Access the body interface, locked or unlocked
	/// </summary>
	private static BodyInterface sRagdollGetBodyInterface(PhysicsSystem system, bool lockBodies) => lockBodies ? system.GetBodyInterface() : system.GetBodyInterfaceNoLock();

	/// <summary>
	/// Access the body lock interface, locked or unlocked
	/// </summary>
	private static BodyLockInterface sRagdollGetBodyLockInterface(PhysicsSystem system, bool lockBodies) => lockBodies ? (BodyLockInterface)system.GetBodyLockInterface() : (BodyLockInterface)system.GetBodyLockInterfaceNoLock();

	/// <summary>
	/// Constructor
	/// </summary>
	public Ragdoll(PhysicsSystem system)
	{
		_system = system;
	}

	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose() =>
		// Destroy all bodies
		_system.GetBodyInterface().DestroyBodies(CollectionsMarshal.AsSpan(_bodyIDs));

	/// <summary>
	/// Add bodies and constraints to the system and optionally activate the bodies
	/// </summary>
	public void AddToPhysicsSystem(EActivation activationMode, bool lockBodies = true)
	{
		// Scope for JPH_STACK_ALLOC
		{
			// Create copy of body ids since they will be shuffled
			int numBodies = (int)_bodyIDs.Count;
			Span<BodyID> bodies = stackalloc BodyID[numBodies];
			CollectionsMarshal.AsSpan(_bodyIDs).CopyTo(bodies);

			// Insert bodies as a batch
			BodyInterface bi = sRagdollGetBodyInterface(_system, lockBodies);
			object addState = bi.AddBodiesPrepare(bodies);
			bi.AddBodiesFinalize(bodies, addState, activationMode);
		}

		// Add all constraints
		// The C++ (Constraint **) cast passes the same constraint references; copy them into an array of the base type
		Constraint[] constraints = new Constraint[_constraints.Count];
		for (int i = 0; i < constraints.Length; ++i)
			constraints[i] = _constraints[i];
		_system.AddConstraints(constraints);
	}

	/// <summary>
	/// Remove bodies and constraints from the system
	/// </summary>
	public void RemoveFromPhysicsSystem(bool lockBodies = true)
	{
		// Remove all constraints before removing the bodies
		// The C++ (Constraint **) cast passes the same constraint references; copy them into an array of the base type
		Constraint[] constraints = new Constraint[_constraints.Count];
		for (int i = 0; i < constraints.Length; ++i)
			constraints[i] = _constraints[i];
		_system.RemoveConstraints(constraints);

		// Scope for JPH_STACK_ALLOC
		{
			// Create copy of body ids since they will be shuffled
			int numBodies = (int)_bodyIDs.Count;
			Span<BodyID> bodies = stackalloc BodyID[numBodies];
			CollectionsMarshal.AsSpan(_bodyIDs).CopyTo(bodies);

			// Remove all bodies as a batch
			sRagdollGetBodyInterface(_system, lockBodies).RemoveBodies(bodies);
		}
	}

	/// <summary>
	/// Wake up all bodies in the ragdoll
	/// </summary>
	public void Activate(bool lockBodies = true) => sRagdollGetBodyInterface(_system, lockBodies).ActivateBodies(CollectionsMarshal.AsSpan(_bodyIDs));

	/// <summary>
	/// Check if one or more of the bodies in the ragdoll are active.
	/// Note that this involves locking the bodies (if inLockBodies is true) and looping over them. An alternative and possibly faster
	/// way could be to install a BodyActivationListener and count the number of active bodies of a ragdoll as they're activated / deactivated
	/// (basically check if the body that activates / deactivates is in GetBodyIDs() and increment / decrement a counter).
	/// </summary>
	public bool IsActive(bool lockBodies = true)
	{
		// Lock the bodies
		int bodyCount = (int)_bodyIDs.Count;
		using var @lock = new BodyLockMultiRead(sRagdollGetBodyLockInterface(_system, lockBodies), CollectionsMarshal.AsSpan(_bodyIDs));

		// Test if any body is active
		for (int b = 0; b < bodyCount; ++b)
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
	public void SetGroupID(uint32 groupID, bool lockBodies = true)
	{
		// Lock the bodies
		int bodyCount = (int)_bodyIDs.Count;
		using var @lock = new BodyLockMultiWrite(sRagdollGetBodyLockInterface(_system, lockBodies), CollectionsMarshal.AsSpan(_bodyIDs));

		// Update group ID
		for (int b = 0; b < bodyCount; ++b)
		{
			Body body = @lock.GetBody(b);
			body.GetCollisionGroup().SetGroupID(groupID);
		}
	}

	/// <summary>
	/// Set the ragdoll to a pose (calls BodyInterface::SetPositionAndRotation to instantly move the ragdoll)
	/// </summary>
	public void SetPose(in SkeletonPose pose, bool lockBodies = true)
	{
		JPH.Assert(pose.GetSkeleton() == _ragdollSettings.mSkeleton);

		SetPose(pose.GetRootOffset(), CollectionsMarshal.AsSpan(pose.GetJointMatrices()), lockBodies);
	}

	/// <summary>
	/// Lower level version of SetPose that directly takes the world space joint matrices
	/// </summary>
	public void SetPose(RVec3Arg rootOffset, ReadOnlySpan<Mat44> jointMatrices, bool lockBodies = true)
	{
		// Move bodies instantly into the correct position
		BodyInterface bi = sRagdollGetBodyInterface(_system, lockBodies);
		for (int i = 0; i < (int)_bodyIDs.Count; ++i)
		{
			ref readonly Mat44 joint = ref jointMatrices[i];
			bi.SetPositionAndRotation(_bodyIDs[i], rootOffset + joint.GetTranslation(), joint.GetQuaternion(), EActivation.DontActivate);
		}
	}

	/// <summary>
	/// Get the ragdoll pose (uses the world transform of the bodies to calculate the pose)
	/// </summary>
	public void GetPose(ref SkeletonPose pose, bool lockBodies = true)
	{
		JPH.Assert(pose.GetSkeleton() == _ragdollSettings.mSkeleton);

		RVec3 rootOffset;
		GetPose(out rootOffset, CollectionsMarshal.AsSpan(pose.GetJointMatrices()), lockBodies);
		pose.SetRootOffset(rootOffset);
	}

	/// <summary>
	/// Lower level version of GetPose that directly returns the world space joint matrices
	/// </summary>
	public void GetPose(out RVec3 rootOffset, Span<Mat44> jointMatrices, bool lockBodies = true)
	{
		// Lock the bodies
		int bodyCount = (int)_bodyIDs.Count;
		if (bodyCount == 0)
		{
			rootOffset = default;
			return;
		}
		using var @lock = new BodyLockMultiRead(sRagdollGetBodyLockInterface(_system, lockBodies), CollectionsMarshal.AsSpan(_bodyIDs));

		// Get root matrix
		Body root = @lock.GetBody(0);
		RMat44 rootTransform = root.GetWorldTransform();
		rootOffset = rootTransform.GetTranslation();
		jointMatrices[0] = new Mat44(rootTransform.GetColumn4(0), rootTransform.GetColumn4(1), rootTransform.GetColumn4(2), new Vec4(0, 0, 0, 1));

		// Get other matrices
		for (int b = 1; b < bodyCount; ++b)
		{
			Body body = @lock.GetBody(b);
			RMat44 transform = body.GetWorldTransform();
			jointMatrices[b] = new Mat44(transform.GetColumn4(0), transform.GetColumn4(1), transform.GetColumn4(2), new Vec4(transform.GetTranslation() - rootOffset, 1));
		}
	}

	/// <summary>
	/// This function calls ResetWarmStart on all constraints. It can be used after calling SetPose to reset previous frames impulses. See: Constraint::ResetWarmStart.
	/// </summary>
	public void ResetWarmStart()
	{
		foreach (TwoBodyConstraint c in _constraints)
			c.ResetWarmStart();
	}

	/// <summary>
	/// Drive the ragdoll to a specific pose by setting velocities on each of the bodies so that it will reach inPose in inDeltaTime
	/// </summary>
	public void DriveToPoseUsingKinematics(in SkeletonPose pose, float deltaTime, bool lockBodies = true)
	{
		JPH.Assert(pose.GetSkeleton() == _ragdollSettings.mSkeleton);

		DriveToPoseUsingKinematics(pose.GetRootOffset(), CollectionsMarshal.AsSpan(pose.GetJointMatrices()), deltaTime, lockBodies);
	}

	/// <summary>
	/// Lower level version of DriveToPoseUsingKinematics that directly takes the world space joint matrices
	/// </summary>
	public void DriveToPoseUsingKinematics(RVec3Arg rootOffset, ReadOnlySpan<Mat44> jointMatrices, float deltaTime, bool lockBodies = true)
	{
		// Move bodies into the correct position using kinematics
		BodyInterface bi = sRagdollGetBodyInterface(_system, lockBodies);
		for (int i = 0; i < (int)_bodyIDs.Count; ++i)
		{
			ref readonly Mat44 joint = ref jointMatrices[i];
			bi.MoveKinematic(_bodyIDs[i], rootOffset + joint.GetTranslation(), joint.GetQuaternion(), deltaTime);
		}
	}

	/// <summary>
	/// Drive the ragdoll to a specific pose by activating the motors on each constraint.
	/// </summary>
	public void DriveToPoseUsingMotors(in SkeletonPose pose)
	{
		JPH.Assert(pose.GetSkeleton() == _ragdollSettings.mSkeleton);

		// Move bodies into the correct position using constraints
		for (int i = 0; i < (int)pose.GetJointMatrices().Count; ++i)
		{
			int constraintIdx = _ragdollSettings.GetConstraintIndexForBodyIndex(i);
			if (constraintIdx >= 0)
			{
				// Get desired rotation of this body relative to its parent
				SkeletalAnimation.JointState jointState = pose.GetJoint(i);

				// Drive constraint to target
				TwoBodyConstraint constraint = _constraints[constraintIdx];
				EConstraintSubType subType = constraint.GetSubType();
				if (subType == EConstraintSubType.SwingTwist)
				{
					SwingTwistConstraint stConstraint = (SwingTwistConstraint)constraint;
					stConstraint.SetSwingMotorState(EMotorState.Position);
					stConstraint.SetTwistMotorState(EMotorState.Position);
					stConstraint.SetTargetOrientationBS(jointState.mRotation);
				}
				else if (subType == EConstraintSubType.Hinge)
				{
					HingeConstraint hConstraint = (HingeConstraint)constraint;
					hConstraint.SetMotorState(EMotorState.Position);
					hConstraint.SetTargetOrientationBS(jointState.mRotation);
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
	public void DriveToPoseUsingMotors(in SkeletonPose prevPose, in SkeletonPose pose, float deltaTime)
	{
		JPH.Assert(prevPose.GetSkeleton() == _ragdollSettings.mSkeleton);
		JPH.Assert(pose.GetSkeleton() == _ragdollSettings.mSkeleton);
		JPH.Assert(deltaTime > 0.0f);

		// Move bodies into the correct position using constraints
		for (int i = 0; i < (int)pose.GetJointMatrices().Count; ++i)
		{
			int constraintIdx = _ragdollSettings.GetConstraintIndexForBodyIndex(i);
			if (constraintIdx >= 0)
			{
				// Get desired rotation of this body relative to its parent
				SkeletalAnimation.JointState prevJointState = prevPose.GetJoint(i);
				SkeletalAnimation.JointState jointState = pose.GetJoint(i);

				// Calculate the angular velocity needed to get from the previous pose to the current pose in the given delta time in body 1 space
				Vec3 angularVelocity = (jointState.mRotation * prevJointState.mRotation.Conjugated()).GetAngularVelocity(deltaTime);

				// Drive constraint to target
				TwoBodyConstraint constraint = _constraints[constraintIdx];
				EConstraintSubType subType = constraint.GetSubType();
				if (subType == EConstraintSubType.SwingTwist)
				{
					SwingTwistConstraint stConstraint = (SwingTwistConstraint)constraint;
					stConstraint.SetSwingMotorState(EMotorState.PositionAndVelocity);
					stConstraint.SetTwistMotorState(EMotorState.PositionAndVelocity);
					Quat body1ToBody2 = constraint.GetBody2().GetRotation().Conjugated() * constraint.GetBody1().GetRotation();
					stConstraint.SetTargetAngularVelocityBS(body1ToBody2 * angularVelocity);
					stConstraint.SetTargetOrientationBS(jointState.mRotation);
				}
				else if (subType == EConstraintSubType.Hinge)
				{
					HingeConstraint hConstraint = (HingeConstraint)constraint;
					hConstraint.SetMotorState(EMotorState.PositionAndVelocity);
					hConstraint.SetTargetAngularVelocity(hConstraint.GetLocalSpaceHingeAxis1().Dot(angularVelocity));
					hConstraint.SetTargetOrientationBS(jointState.mRotation);
				}
				else
					JPH.Assert(false, "Constraint type not implemented!");
			}
		}
	}

	/// <summary>
	/// Control the linear and velocity of all bodies in the ragdoll
	/// </summary>
	public void SetLinearAndAngularVelocity(Vec3Arg linearVelocity, Vec3Arg angularVelocity, bool lockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(_system, lockBodies);
		foreach (BodyID bodyId in _bodyIDs)
			bi.SetLinearAndAngularVelocity(bodyId, linearVelocity, angularVelocity);
	}

	/// <summary>
	/// Set the world space linear velocity of all bodies in the ragdoll.
	/// </summary>
	public void SetLinearVelocity(Vec3Arg linearVelocity, bool lockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(_system, lockBodies);
		foreach (BodyID bodyId in _bodyIDs)
			bi.SetLinearVelocity(bodyId, linearVelocity);
	}

	/// <summary>
	/// Add a world space velocity (in m/s) to all bodies in the ragdoll.
	/// </summary>
	public void AddLinearVelocity(Vec3Arg linearVelocity, bool lockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(_system, lockBodies);
		foreach (BodyID bodyId in _bodyIDs)
			bi.AddLinearVelocity(bodyId, linearVelocity);
	}

	/// <summary>
	/// Add impulse to all bodies of the ragdoll (center of mass of each of them)
	/// </summary>
	public void AddImpulse(Vec3Arg impulse, bool lockBodies = true)
	{
		BodyInterface bi = sRagdollGetBodyInterface(_system, lockBodies);
		foreach (BodyID bodyId in _bodyIDs)
			bi.AddImpulse(bodyId, impulse);
	}

	/// <summary>
	/// Get the position and orientation of the root of the ragdoll
	/// </summary>
	public void GetRootTransform(out RVec3 position, out Quat rotation, bool lockBodies = true)
	{
		using var @lock = new BodyLockRead(sRagdollGetBodyLockInterface(_system, lockBodies), _bodyIDs[0]);
		if (@lock.Succeeded())
		{
			Body body = @lock.GetBody();
			position = body.GetPosition();
			rotation = body.GetRotation();
		}
		else
		{
			position = RVec3.sZero();
			rotation = Quat.sIdentity();
		}
	}

	/// <summary>
	/// Get number of bodies in the ragdoll
	/// </summary>
	public size_t GetBodyCount() => (size_t)_bodyIDs.Count;

	/// <summary>
	/// Access a body ID
	/// </summary>
	public BodyID GetBodyID(int bodyIndex) => _bodyIDs[bodyIndex];

	/// <summary>
	/// Access to the array of body IDs
	/// </summary>
	public List<BodyID> GetBodyIDs() => _bodyIDs;

	/// <summary>
	/// Get number of constraints in the ragdoll
	/// </summary>
	public size_t GetConstraintCount() => (size_t)_constraints.Count;

	/// <summary>
	/// Access a constraint by index
	/// </summary>
	public TwoBodyConstraint GetConstraint(int constraintIndex) => _constraints[constraintIndex];

	// const TwoBodyConstraint *GetConstraint(int inConstraintIndex) const { return mConstraints[inConstraintIndex]; }

	/// <summary>
	/// Get world space bounding box for all bodies of the ragdoll
	/// </summary>
	public AABox GetWorldSpaceBounds(bool lockBodies = true)
	{
		// Lock the bodies
		int bodyCount = (int)_bodyIDs.Count;
		using var @lock = new BodyLockMultiRead(sRagdollGetBodyLockInterface(_system, lockBodies), CollectionsMarshal.AsSpan(_bodyIDs));

		// Encapsulate all bodies
		AABox bounds = new();
		for (int b = 0; b < bodyCount; ++b)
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
	public RagdollSettings GetRagdollSettings() => _ragdollSettings;

	// For RagdollSettings::CreateRagdoll function
	// (the friend declaration is removed; the private members below are internal)

	/// <summary>
	/// The settings that created this ragdoll
	/// </summary>
	internal RagdollSettings _ragdollSettings;

	/// <summary>
	/// The bodies and constraints that this ragdoll consists of (1-on-1 with mRagdollSettings->mParts)
	/// </summary>
	internal List<BodyID> _bodyIDs = new();

	/// <summary>
	/// Array of constraints that connect the bodies together
	/// </summary>
	internal List<TwoBodyConstraint> _constraints = new();

	/// <summary>
	/// Cached physics system
	/// </summary>
	internal PhysicsSystem _system;
}

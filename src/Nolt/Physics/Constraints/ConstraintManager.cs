// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A list of constraints
/// </summary>
// using Constraints = Array<Ref<Constraint>>;

/// <summary>
/// A constraint manager manages all constraints of the same type
///
/// WARNING: This class is an internal part of PhysicsSystem, it has no functions that can be called by users of the library.
/// Its functionality is exposed through PhysicsSystem and BodyInterface.
/// </summary>
public class ConstraintManager
{
#if JPH_ENABLE_ASSERTS
	/// <summary>
	/// Constructor
	/// </summary>
	public ConstraintManager(PhysicsLockContext inContext)
	{
		mLockContext = inContext;
	}
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// Add a new constraint. This is thread safe.
	/// </summary>
	public void Add(Span<Constraint> inConstraints)
	{
		using var @lock = mConstraintsMutex.EnterScope();

		mConstraints.EnsureCapacity(mConstraints.Count + inConstraints.Length);

		for (int c = 0, c_end = inConstraints.Length; c < c_end; ++c)
		{
			Constraint constraint = inConstraints[c];

			// Assume this constraint has not been added yet
			JPH.Assert(constraint.mConstraintIndex == Constraint.cInvalidConstraintIndex);

			// Add to the list
			constraint.mConstraintIndex = (uint32)mConstraints.Count;
			mConstraints.Add(constraint);
		}
	}

	/// <summary>
	/// Remove a constraint. This is thread safe.
	/// </summary>
	public void Remove(Span<Constraint> inConstraints)
	{
		using var @lock = mConstraintsMutex.EnterScope();

		for (int c = 0, c_end = inConstraints.Length; c < c_end; ++c)
		{
			Constraint constraint = inConstraints[c];

			// Reset constraint index for this constraint
			uint32 this_constraint_idx = constraint.mConstraintIndex;
			constraint.mConstraintIndex = Constraint.cInvalidConstraintIndex;
			JPH.Assert(this_constraint_idx != Constraint.cInvalidConstraintIndex);

			// Check if this constraint is somewhere in the middle of the constraints, in this case we need to move the last constraint to this position
			uint32 last_constraint_idx = (uint32)(mConstraints.Count - 1);
			if (this_constraint_idx < last_constraint_idx)
			{
				Constraint last_constraint = mConstraints[(int)last_constraint_idx];
				last_constraint.mConstraintIndex = this_constraint_idx;
				mConstraints[(int)this_constraint_idx] = last_constraint;
			}

			// Pop last constraint
			mConstraints.RemoveAt(mConstraints.Count - 1);
		}
	}

	/// <summary>
	/// Get a list of all constraints
	/// </summary>
	public Constraints GetConstraints()
	{
		using var @lock = mConstraintsMutex.EnterScope();

		Constraints copy = new Constraints(mConstraints);
		return copy;
	}

	/// <summary>
	/// Get total number of constraints
	/// </summary>
	public uint32 GetNumConstraints()
	{
		return (uint32)mConstraints.Count;
	}

	/// <summary>
	/// Determine the active constraints of a subset of the constraints
	/// </summary>
	public void GetActiveConstraints(uint32 inStartConstraintIdx, uint32 inEndConstraintIdx, Span<Constraint> outActiveConstraints, out uint32 outNumActiveConstraints)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("GetActiveConstraints");
#endif

		JPH.Assert(inEndConstraintIdx <= (uint32)mConstraints.Count);

		uint32 num_active_constraints = 0;
		int out_idx = 0;
		for (uint32 constraint_idx = inStartConstraintIdx; constraint_idx < inEndConstraintIdx; ++constraint_idx)
		{
			Constraint c = mConstraints[(int)constraint_idx];
			JPH.Assert(c.mConstraintIndex == constraint_idx);
			if (c.IsActive())
			{
				outActiveConstraints[out_idx++] = c;
				num_active_constraints++;
			}
		}

		outNumActiveConstraints = num_active_constraints;
	}

	/// <summary>
	/// Link bodies to form islands
	/// </summary>
	public static void sBuildIslands(Span<Constraint> inActiveConstraints, ref IslandBuilder ioBuilder, BodyManager inBodyManager)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sBuildIslands");
#endif

		for (uint32 constraint_idx = 0; constraint_idx < (uint32)inActiveConstraints.Length; ++constraint_idx)
		{
			Constraint c = inActiveConstraints[(int)constraint_idx];
			c.BuildIslands(constraint_idx, ref ioBuilder, inBodyManager);
		}
	}

	/// <summary>
	/// In order to have a deterministic simulation, we need to sort the constraints of an island before solving them
	/// </summary>
	public static void sSortConstraints(Span<Constraint> inActiveConstraints, Span<uint> inConstraintIdxBegin)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sSortConstraints");
#endif

		QuickSort(inConstraintIdxBegin, 0, inConstraintIdxBegin.Length, new SortConstraints_Less(inActiveConstraints));
	}

	/// <summary>
	/// Prior to solving the velocity constraints, you must call SetupVelocityConstraints once to precalculate values that are independent of velocity
	/// </summary>
	public static void sSetupVelocityConstraints(Span<Constraint> inActiveConstraints, float inDeltaTime)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sSetupVelocityConstraints");
#endif

		for (int c = 0, c_end = inActiveConstraints.Length; c < c_end; ++c)
			inActiveConstraints[c].SetupVelocityConstraint(inDeltaTime);
	}

	/// <summary>
	/// Apply last frame's impulses, must be called prior to SolveVelocityConstraints
	/// </summary>
	public static void sWarmStartVelocityConstraints<ConstraintCallback>(Span<Constraint> inActiveConstraints, ReadOnlySpan<uint> inConstraintIdxBegin, float inWarmStartImpulseRatio, ref ConstraintCallback ioCallback)
		where ConstraintCallback : struct, IConstraintCallback
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sWarmStartVelocityConstraints");
#endif

		for (int constraint_idx = 0, constraint_idx_end = inConstraintIdxBegin.Length; constraint_idx < constraint_idx_end; ++constraint_idx)
		{
			Constraint c = inActiveConstraints[(int)inConstraintIdxBegin[constraint_idx]];
			ioCallback.Invoke(c);
			c.WarmStartVelocityConstraint(inWarmStartImpulseRatio);
		}
	}
	// Specialize for the two constraint callback types

	/// <summary>
	/// This function is called multiple times to iteratively come to a solution that meets all velocity constraints
	/// </summary>
	public static bool sSolveVelocityConstraints(Span<Constraint> inActiveConstraints, ReadOnlySpan<uint> inConstraintIdxBegin, float inDeltaTime)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sSolveVelocityConstraints");
#endif

		bool any_impulse_applied = false;

		for (int constraint_idx = 0, constraint_idx_end = inConstraintIdxBegin.Length; constraint_idx < constraint_idx_end; ++constraint_idx)
		{
			Constraint c = inActiveConstraints[(int)inConstraintIdxBegin[constraint_idx]];
			any_impulse_applied |= c.SolveVelocityConstraint(inDeltaTime);
		}

		return any_impulse_applied;
	}

	/// <summary>
	/// This function is called multiple times to iteratively come to a solution that meets all position constraints
	/// </summary>
	public static bool sSolvePositionConstraints(Span<Constraint> inActiveConstraints, ReadOnlySpan<uint> inConstraintIdxBegin, float inDeltaTime, float inBaumgarte)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sSolvePositionConstraints");
#endif

		bool any_impulse_applied = false;

		for (int constraint_idx = 0, constraint_idx_end = inConstraintIdxBegin.Length; constraint_idx < constraint_idx_end; ++constraint_idx)
		{
			Constraint c = inActiveConstraints[(int)inConstraintIdxBegin[constraint_idx]];
			any_impulse_applied |= c.SolvePositionConstraint(inDeltaTime, inBaumgarte);
		}

		return any_impulse_applied;
	}

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Draw all constraints
	/// </summary>
	public void DrawConstraints(DebugRenderer inRenderer)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawConstraints");
#endif

		using var @lock = mConstraintsMutex.EnterScope();

		foreach (Constraint c in mConstraints)
			c.DrawConstraint(inRenderer);
	}

	/// <summary>
	/// Draw all constraint limits
	/// </summary>
	public void DrawConstraintLimits(DebugRenderer inRenderer)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawConstraintLimits");
#endif

		using var @lock = mConstraintsMutex.EnterScope();

		foreach (Constraint c in mConstraints)
			c.DrawConstraintLimits(inRenderer);
	}

	/// <summary>
	/// Draw all constraint reference frames
	/// </summary>
	public void DrawConstraintReferenceFrame(DebugRenderer inRenderer)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("DrawConstraintReferenceFrame");
#endif

		using var @lock = mConstraintsMutex.EnterScope();

		foreach (Constraint c in mConstraints)
			c.DrawConstraintReferenceFrame(inRenderer);
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Save state of constraints
	/// </summary>
	public void SaveState(StateRecorder inStream, StateRecorderFilter? inFilter)
	{
		using var @lock = mConstraintsMutex.EnterScope();

		// Write state of constraints
		if (inFilter != null)
		{
			// Determine which constraints to save
			List<Constraint> constraints = new List<Constraint>();
			constraints.EnsureCapacity(mConstraints.Count);
			foreach (Constraint c in mConstraints)
				if (inFilter.ShouldSaveConstraint(c))
					constraints.Add(c);

			// Save them
			uint32 num_constraints = (uint32)constraints.Count;
			inStream.Write(num_constraints);
			foreach (Constraint c in constraints)
			{
				inStream.Write(c.mConstraintIndex);
				c.SaveState(inStream);
			}
		}
		else
		{
			// Save all constraints
			uint32 num_constraints = (uint32)mConstraints.Count;
			inStream.Write(num_constraints);
			foreach (Constraint c in mConstraints)
			{
				inStream.Write(c.mConstraintIndex);
				c.SaveState(inStream);
			}
		}
	}

	/// <summary>
	/// Restore the state of constraints. Returns false if failed.
	/// </summary>
	public bool RestoreState(StateRecorder inStream)
	{
		using var @lock = mConstraintsMutex.EnterScope();

		if (inStream.IsValidating())
		{
			// Read state of constraints
			uint32 num_constraints = (uint32)mConstraints.Count; // Initialize to current value for validation
			inStream.Read(ref num_constraints);
			if (num_constraints != (uint32)mConstraints.Count)
			{
				JPH.Assert(false, "Cannot handle adding/removing constraints");
				return false;
			}
			foreach (Constraint c in mConstraints)
			{
				uint32 constraint_index = c.mConstraintIndex;
				inStream.Read(ref constraint_index);
				if (constraint_index != c.mConstraintIndex)
				{
					JPH.Assert(false, "Unexpected constraint index");
					return false;
				}
				c.RestoreState(inStream);
			}
		}
		else
		{
			// Not validating, use more flexible reading, read number of constraints
			uint32 num_constraints = 0;
			inStream.Read(ref num_constraints);

			for (uint32 idx = 0; idx < num_constraints; ++idx)
			{
				uint32 constraint_index = 0;
				inStream.Read(ref constraint_index);
				if ((uint32)mConstraints.Count <= constraint_index)
				{
					JPH.Assert(false, "Restoring state for non-existing constraint");
					return false;
				}
				mConstraints[(int)constraint_index].RestoreState(inStream);
			}
		}

		return true;
	}

	/// <summary>
	/// Lock all constraints. This should only be done during PhysicsSystem::Update().
	/// </summary>
	public void LockAllConstraints()
	{
		PhysicsLock.sLock(mConstraintsMutex
#if JPH_ENABLE_ASSERTS
			, mLockContext, EPhysicsLockTypes.ConstraintsList
#endif
		);
	}

	public void UnlockAllConstraints()
	{
		PhysicsLock.sUnlock(mConstraintsMutex
#if JPH_ENABLE_ASSERTS
			, mLockContext, EPhysicsLockTypes.ConstraintsList
#endif
		);
	}

#if JPH_ENABLE_ASSERTS
	private PhysicsLockContext mLockContext;
#endif // JPH_ENABLE_ASSERTS
	private Constraints mConstraints = new Constraints();
	private Lock mConstraintsMutex = new Lock();

	// The lambda of sSortConstraints, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly ref struct SortConstraints_Less : ILess<uint>
	{
		private readonly Span<Constraint> mActiveConstraints;
		public SortConstraints_Less(Span<Constraint> inActiveConstraints) { mActiveConstraints = inActiveConstraints; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(uint inLHS, uint inRHS)
		{
			Constraint lhs = mActiveConstraints[(int)inLHS];
			Constraint rhs = mActiveConstraints[(int)inRHS];

			if (lhs.GetConstraintPriority() != rhs.GetConstraintPriority())
				return lhs.GetConstraintPriority() < rhs.GetConstraintPriority();

			return lhs.mConstraintIndex < rhs.mConstraintIndex;
		}
	}
}

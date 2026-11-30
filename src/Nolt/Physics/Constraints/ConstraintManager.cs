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
	public ConstraintManager(PhysicsLockContext context)
	{
		_lockContext = context;
	}
#endif // JPH_ENABLE_ASSERTS

	/// <summary>
	/// Add a new constraint. This is thread safe.
	/// </summary>
	public void Add(Span<Constraint> constraints)
	{
		using var @lock = _constraintsMutex.EnterScope();

		_constraints.EnsureCapacity(_constraints.Count + constraints.Length);

		for (int c = 0, cEnd = constraints.Length; c < cEnd; ++c)
		{
			Constraint constraint = constraints[c];

			// Assume this constraint has not been added yet
			JPH.Assert(constraint._constraintIndex == Constraint.cInvalidConstraintIndex);

			// Add to the list
			constraint._constraintIndex = (uint32)_constraints.Count;
			_constraints.Add(constraint);
		}
	}

	/// <summary>
	/// Remove a constraint. This is thread safe.
	/// </summary>
	public void Remove(Span<Constraint> constraints)
	{
		using var @lock = _constraintsMutex.EnterScope();

		for (int c = 0, cEnd = constraints.Length; c < cEnd; ++c)
		{
			Constraint constraint = constraints[c];

			// Reset constraint index for this constraint
			uint32 thisConstraintIdx = constraint._constraintIndex;
			constraint._constraintIndex = Constraint.cInvalidConstraintIndex;
			JPH.Assert(thisConstraintIdx != Constraint.cInvalidConstraintIndex);

			// Check if this constraint is somewhere in the middle of the constraints, in this case we need to move the last constraint to this position
			uint32 lastConstraintIdx = (uint32)(_constraints.Count - 1);
			if (thisConstraintIdx < lastConstraintIdx)
			{
				Constraint lastConstraint = _constraints[(int)lastConstraintIdx];
				lastConstraint._constraintIndex = thisConstraintIdx;
				_constraints[(int)thisConstraintIdx] = lastConstraint;
			}

			// Pop last constraint
			_constraints.RemoveAt(_constraints.Count - 1);
		}
	}

	/// <summary>
	/// Get a list of all constraints
	/// </summary>
	public Constraints GetConstraints()
	{
		using var @lock = _constraintsMutex.EnterScope();

		Constraints copy = new(_constraints);
		return copy;
	}

	/// <summary>
	/// Get total number of constraints
	/// </summary>
	public uint32 GetNumConstraints() => (uint32)_constraints.Count;

	/// <summary>
	/// Determine the active constraints of a subset of the constraints
	/// </summary>
	public void GetActiveConstraints(uint32 startConstraintIdx, uint32 endConstraintIdx, Span<Constraint> activeConstraints, out uint32 numActiveConstraints)
	{
		JPH.Assert(endConstraintIdx <= (uint32)_constraints.Count);

		uint32 num_active_constraints = 0;
		int outIdx = 0;
		for (uint32 constraintIdx = startConstraintIdx; constraintIdx < endConstraintIdx; ++constraintIdx)
		{
			Constraint c = _constraints[(int)constraintIdx];
			JPH.Assert(c._constraintIndex == constraintIdx);
			if (c.IsActive())
			{
				activeConstraints[outIdx++] = c;
				num_active_constraints++;
			}
		}

		numActiveConstraints = num_active_constraints;
	}

	/// <summary>
	/// Link bodies to form islands
	/// </summary>
	public static void sBuildIslands(Span<Constraint> activeConstraints, ref IslandBuilder builder, BodyManager bodyManager)
	{
		for (uint32 constraintIdx = 0; constraintIdx < (uint32)activeConstraints.Length; ++constraintIdx)
		{
			Constraint c = activeConstraints[(int)constraintIdx];
			c.BuildIslands(constraintIdx, ref builder, bodyManager);
		}
	}

	/// <summary>
	/// In order to have a deterministic simulation, we need to sort the constraints of an island before solving them
	/// </summary>
	public static void sSortConstraints(Span<Constraint> activeConstraints, Span<uint> constraintIdxBegin) => QuickSort(constraintIdxBegin, 0, constraintIdxBegin.Length, new SortConstraints_Less(activeConstraints));

	/// <summary>
	/// Prior to solving the velocity constraints, you must call SetupVelocityConstraints once to precalculate values that are independent of velocity
	/// </summary>
	public static void sSetupVelocityConstraints(Span<Constraint> activeConstraints, float deltaTime)
	{
		for (int c = 0, cEnd = activeConstraints.Length; c < cEnd; ++c)
			activeConstraints[c].SetupVelocityConstraint(deltaTime);
	}

	/// <summary>
	/// Apply last frame's impulses, must be called prior to SolveVelocityConstraints
	/// </summary>
	public static void sWarmStartVelocityConstraints<ConstraintCallback>(Span<Constraint> activeConstraints, ReadOnlySpan<uint> constraintIdxBegin, float warmStartImpulseRatio, ref ConstraintCallback callback)
		where ConstraintCallback : struct, IConstraintCallback
	{
		for (int constraintIdx = 0, constraintIdxEnd = constraintIdxBegin.Length; constraintIdx < constraintIdxEnd; ++constraintIdx)
		{
			Constraint c = activeConstraints[(int)constraintIdxBegin[constraintIdx]];
			callback.Invoke(c);
			c.WarmStartVelocityConstraint(warmStartImpulseRatio);
		}
	}
	// Specialize for the two constraint callback types

	/// <summary>
	/// This function is called multiple times to iteratively come to a solution that meets all velocity constraints
	/// </summary>
	public static bool sSolveVelocityConstraints(Span<Constraint> activeConstraints, ReadOnlySpan<uint> constraintIdxBegin, float deltaTime)
	{
		bool anyImpulseApplied = false;

		for (int constraintIdx = 0, constraintIdxEnd = constraintIdxBegin.Length; constraintIdx < constraintIdxEnd; ++constraintIdx)
		{
			Constraint c = activeConstraints[(int)constraintIdxBegin[constraintIdx]];
			anyImpulseApplied |= c.SolveVelocityConstraint(deltaTime);
		}

		return anyImpulseApplied;
	}

	/// <summary>
	/// This function is called multiple times to iteratively come to a solution that meets all position constraints
	/// </summary>
	public static bool sSolvePositionConstraints(Span<Constraint> activeConstraints, ReadOnlySpan<uint> constraintIdxBegin, float deltaTime, float baumgarte)
	{
		bool anyImpulseApplied = false;

		for (int constraintIdx = 0, constraintIdxEnd = constraintIdxBegin.Length; constraintIdx < constraintIdxEnd; ++constraintIdx)
		{
			Constraint c = activeConstraints[(int)constraintIdxBegin[constraintIdx]];
			anyImpulseApplied |= c.SolvePositionConstraint(deltaTime, baumgarte);
		}

		return anyImpulseApplied;
	}

#if JPH_DEBUG_RENDERER
	/// <summary>
	/// Draw all constraints
	/// </summary>
	public void DrawConstraints(DebugRenderer renderer)
	{
		using var @lock = _constraintsMutex.EnterScope();

		foreach (Constraint c in _constraints)
			c.DrawConstraint(renderer);
	}

	/// <summary>
	/// Draw all constraint limits
	/// </summary>
	public void DrawConstraintLimits(DebugRenderer renderer)
	{
		using var @lock = _constraintsMutex.EnterScope();

		foreach (Constraint c in _constraints)
			c.DrawConstraintLimits(renderer);
	}

	/// <summary>
	/// Draw all constraint reference frames
	/// </summary>
	public void DrawConstraintReferenceFrame(DebugRenderer renderer)
	{
		using var @lock = _constraintsMutex.EnterScope();

		foreach (Constraint c in _constraints)
			c.DrawConstraintReferenceFrame(renderer);
	}
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// Save state of constraints
	/// </summary>
	public void SaveState(StateRecorder stream, StateRecorderFilter? filter)
	{
		using var @lock = _constraintsMutex.EnterScope();

		// Write state of constraints
		if (filter != null)
		{
			// Determine which constraints to save
			List<Constraint> constraints = new();
			constraints.EnsureCapacity(_constraints.Count);
			foreach (Constraint c in _constraints)
				if (filter.ShouldSaveConstraint(c))
					constraints.Add(c);

			// Save them
			uint32 numConstraints = (uint32)constraints.Count;
			stream.Write(numConstraints);
			foreach (Constraint c in constraints)
			{
				stream.Write(c._constraintIndex);
				c.SaveState(stream);
			}
		}
		else
		{
			// Save all constraints
			uint32 numConstraints = (uint32)_constraints.Count;
			stream.Write(numConstraints);
			foreach (Constraint c in _constraints)
			{
				stream.Write(c._constraintIndex);
				c.SaveState(stream);
			}
		}
	}

	/// <summary>
	/// Restore the state of constraints. Returns false if failed.
	/// </summary>
	public bool RestoreState(StateRecorder stream)
	{
		using var @lock = _constraintsMutex.EnterScope();

		if (stream.IsValidating())
		{
			// Read state of constraints
			uint32 numConstraints = (uint32)_constraints.Count; // Initialize to current value for validation
			stream.Read(ref numConstraints);
			if (numConstraints != (uint32)_constraints.Count)
			{
				JPH.Assert(false, "Cannot handle adding/removing constraints");
				return false;
			}
			foreach (Constraint c in _constraints)
			{
				uint32 constraintIndex = c._constraintIndex;
				stream.Read(ref constraintIndex);
				if (constraintIndex != c._constraintIndex)
				{
					JPH.Assert(false, "Unexpected constraint index");
					return false;
				}
				c.RestoreState(stream);
			}
		}
		else
		{
			// Not validating, use more flexible reading, read number of constraints
			uint32 numConstraints = 0;
			stream.Read(ref numConstraints);

			for (uint32 idx = 0; idx < numConstraints; ++idx)
			{
				uint32 constraintIndex = 0;
				stream.Read(ref constraintIndex);
				if ((uint32)_constraints.Count <= constraintIndex)
				{
					JPH.Assert(false, "Restoring state for non-existing constraint");
					return false;
				}
				_constraints[(int)constraintIndex].RestoreState(stream);
			}
		}

		return true;
	}

	/// <summary>
	/// Lock all constraints. This should only be done during PhysicsSystem::Update().
	/// </summary>
	public void LockAllConstraints()
	{
		PhysicsLock.sLock(_constraintsMutex
#if JPH_ENABLE_ASSERTS
			, _lockContext, EPhysicsLockTypes.ConstraintsList
#endif
		);
	}

	public void UnlockAllConstraints()
	{
		PhysicsLock.sUnlock(_constraintsMutex
#if JPH_ENABLE_ASSERTS
			, _lockContext, EPhysicsLockTypes.ConstraintsList
#endif
		);
	}

#if JPH_ENABLE_ASSERTS
	private readonly PhysicsLockContext _lockContext;
#endif // JPH_ENABLE_ASSERTS
	private readonly Constraints _constraints = new();
	private readonly Lock _constraintsMutex = new();

	// The lambda of sSortConstraints, as a struct so that QuickSort is compiled for it (see ILess)
	private readonly ref struct SortConstraints_Less : ILess<uint>
	{
		private readonly Span<Constraint> _activeConstraints;
		public SortConstraints_Less(Span<Constraint> activeConstraints) { _activeConstraints = activeConstraints; }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public bool Invoke(uint inLHS, uint inRHS)
		{
			Constraint lhs = _activeConstraints[(int)inLHS];
			Constraint rhs = _activeConstraints[(int)inRHS];

			if (lhs.GetConstraintPriority() != rhs.GetConstraintPriority())
				return lhs.GetConstraintPriority() < rhs.GetConstraintPriority();

			return lhs._constraintIndex < rhs._constraintIndex;
		}
	}
}

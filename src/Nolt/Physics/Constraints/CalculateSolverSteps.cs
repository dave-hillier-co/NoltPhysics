// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// @cond INTERNAL
/// <summary>
/// Internal class used to calculate the total number of velocity and position steps
/// </summary>
public struct CalculateSolverSteps : IConstraintCallback, IMotionPropertiesCallback
{
	/// <summary>
	/// Constructor
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public CalculateSolverSteps(in PhysicsSettings settings)
	{
		mSettings = settings;
	}

	// Required by C#: not in the source
	public CalculateSolverSteps()
	{
	}

	/// <summary>
	/// Combine the number of velocity and position steps for this body/constraint with the current values
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Invoke(MotionProperties inObject)
	{
		uint numVelocitySteps = inObject.GetNumVelocityStepsOverride();
		mNumVelocitySteps = (mNumVelocitySteps < numVelocitySteps ? numVelocitySteps : mNumVelocitySteps);
		mApplyDefaultVelocity |= numVelocitySteps == 0;

		uint numPositionSteps = inObject.GetNumPositionStepsOverride();
		mNumPositionSteps = (mNumPositionSteps < numPositionSteps ? numPositionSteps : mNumPositionSteps);
		mApplyDefaultPosition |= numPositionSteps == 0;
	}

	/// <summary>
	/// Combine the number of velocity and position steps for this body/constraint with the current values
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Invoke(Constraint inObject)
	{
		uint numVelocitySteps = inObject.GetNumVelocityStepsOverride();
		mNumVelocitySteps = (mNumVelocitySteps < numVelocitySteps ? numVelocitySteps : mNumVelocitySteps);
		mApplyDefaultVelocity |= numVelocitySteps == 0;

		uint numPositionSteps = inObject.GetNumPositionStepsOverride();
		mNumPositionSteps = (mNumPositionSteps < numPositionSteps ? numPositionSteps : mNumPositionSteps);
		mApplyDefaultPosition |= numPositionSteps == 0;
	}

	/// <summary>
	/// Must be called after all bodies/constraints have been processed
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Finalize()
	{
		// If we have a default velocity/position step count, take the max of the default and the overrides
		if (mApplyDefaultVelocity)
			mNumVelocitySteps = (mNumVelocitySteps < mSettings.mNumVelocitySteps ? mSettings.mNumVelocitySteps : mNumVelocitySteps);
		if (mApplyDefaultPosition)
			mNumPositionSteps = (mNumPositionSteps < mSettings.mNumPositionSteps ? mSettings.mNumPositionSteps : mNumPositionSteps);
	}

	/// <summary>
	/// Get the results of the calculation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint GetNumPositionSteps() => mNumPositionSteps;
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint GetNumVelocitySteps() => mNumVelocitySteps;

	private PhysicsSettings mSettings;

	private uint mNumVelocitySteps = 0;
	private uint mNumPositionSteps = 0;

	private bool mApplyDefaultVelocity = false;
	private bool mApplyDefaultPosition = false;
}
// @endcond

// @cond INTERNAL
/// <summary>
/// Dummy class to replace the steps calculator when we don't need the result
/// </summary>
public struct DummyCalculateSolverSteps : IConstraintCallback, IMotionPropertiesCallback
{
	/// <summary>
	/// Combine the number of velocity and position steps for this body/constraint with the current values
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void Invoke(MotionProperties inObject)
	{
		/* Nothing to do */
	}

	/// <summary>
	/// Combine the number of velocity and position steps for this body/constraint with the current values
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly void Invoke(Constraint inObject)
	{
		/* Nothing to do */
	}
}
// @endcond

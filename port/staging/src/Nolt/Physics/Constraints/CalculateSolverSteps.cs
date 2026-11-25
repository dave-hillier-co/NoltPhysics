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
	public CalculateSolverSteps(in PhysicsSettings inSettings)
	{
		mSettings = inSettings;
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
		uint num_velocity_steps = inObject.GetNumVelocityStepsOverride();
		mNumVelocitySteps = (mNumVelocitySteps < num_velocity_steps ? num_velocity_steps : mNumVelocitySteps);
		mApplyDefaultVelocity |= num_velocity_steps == 0;

		uint num_position_steps = inObject.GetNumPositionStepsOverride();
		mNumPositionSteps = (mNumPositionSteps < num_position_steps ? num_position_steps : mNumPositionSteps);
		mApplyDefaultPosition |= num_position_steps == 0;
	}

	/// <summary>
	/// Combine the number of velocity and position steps for this body/constraint with the current values
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Invoke(Constraint inObject)
	{
		uint num_velocity_steps = inObject.GetNumVelocityStepsOverride();
		mNumVelocitySteps = (mNumVelocitySteps < num_velocity_steps ? num_velocity_steps : mNumVelocitySteps);
		mApplyDefaultVelocity |= num_velocity_steps == 0;

		uint num_position_steps = inObject.GetNumPositionStepsOverride();
		mNumPositionSteps = (mNumPositionSteps < num_position_steps ? num_position_steps : mNumPositionSteps);
		mApplyDefaultPosition |= num_position_steps == 0;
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
	public readonly uint GetNumPositionSteps() { return mNumPositionSteps; }
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint GetNumVelocitySteps() { return mNumVelocitySteps; }

	// PORT-TODO(other): source is a const reference to PhysicsSettings; a struct field cannot hold a reference here, so this is a copy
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

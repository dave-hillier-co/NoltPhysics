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
		_settings = settings;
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
		_numVelocitySteps = (_numVelocitySteps < numVelocitySteps ? numVelocitySteps : _numVelocitySteps);
		_applyDefaultVelocity |= numVelocitySteps == 0;

		uint numPositionSteps = inObject.GetNumPositionStepsOverride();
		_numPositionSteps = (_numPositionSteps < numPositionSteps ? numPositionSteps : _numPositionSteps);
		_applyDefaultPosition |= numPositionSteps == 0;
	}

	/// <summary>
	/// Combine the number of velocity and position steps for this body/constraint with the current values
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Invoke(Constraint inObject)
	{
		uint numVelocitySteps = inObject.GetNumVelocityStepsOverride();
		_numVelocitySteps = (_numVelocitySteps < numVelocitySteps ? numVelocitySteps : _numVelocitySteps);
		_applyDefaultVelocity |= numVelocitySteps == 0;

		uint numPositionSteps = inObject.GetNumPositionStepsOverride();
		_numPositionSteps = (_numPositionSteps < numPositionSteps ? numPositionSteps : _numPositionSteps);
		_applyDefaultPosition |= numPositionSteps == 0;
	}

	/// <summary>
	/// Must be called after all bodies/constraints have been processed
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public void Finalize()
	{
		// If we have a default velocity/position step count, take the max of the default and the overrides
		if (_applyDefaultVelocity)
			_numVelocitySteps = (_numVelocitySteps < _settings.mNumVelocitySteps ? _settings.mNumVelocitySteps : _numVelocitySteps);
		if (_applyDefaultPosition)
			_numPositionSteps = (_numPositionSteps < _settings.mNumPositionSteps ? _settings.mNumPositionSteps : _numPositionSteps);
	}

	/// <summary>
	/// Get the results of the calculation
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint GetNumPositionSteps() => _numPositionSteps;
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	public readonly uint GetNumVelocitySteps() => _numVelocitySteps;

	private PhysicsSettings _settings;

	private uint _numVelocitySteps = 0;
	private uint _numPositionSteps = 0;

	private bool _applyDefaultVelocity = false;
	private bool _applyDefaultPosition = false;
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

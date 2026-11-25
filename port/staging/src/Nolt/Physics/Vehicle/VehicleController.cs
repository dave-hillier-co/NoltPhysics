// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Basic settings object for interface that controls acceleration / deceleration of the vehicle
/// </summary>
public abstract class VehicleControllerSettings : SerializableObject
{
	/// <summary>
	/// Saves the contents of the controller settings in binary form to inStream.
	/// </summary>
	public abstract void SaveBinaryState(StreamOut inStream);

	/// <summary>
	/// Restore the contents of the controller settings in binary form from inStream.
	/// </summary>
	public abstract void RestoreBinaryState(StreamIn inStream);

	/// <summary>
	/// Create an instance of the vehicle controller class
	/// </summary>
	public abstract VehicleController ConstructController(VehicleConstraint inConstraint);
}

/// <summary>
/// Runtime data for interface that controls acceleration / deceleration of the vehicle
/// </summary>
public abstract class VehicleController
{
	/// <summary>
	/// Constructor / destructor
	/// </summary>
	public VehicleController(VehicleConstraint inConstraint)
	{
		mConstraint = inConstraint;
	}

	/// <summary>
	/// Access the vehicle constraint that this controller is part of
	/// </summary>
	public VehicleConstraint GetConstraint()
	{
		return mConstraint;
	}

	// PORT-TODO(other): the const overload of GetConstraint has the same C# signature once const is dropped for a class kind, so it is kept as a comment
	// public VehicleConstraint GetConstraint() { return mConstraint; }

	/// <summary>
	/// Recreate the settings for this controller
	/// </summary>
	public abstract VehicleControllerSettings GetSettings();

	// The functions below are only for the VehicleConstraint

	// Create a new instance of wheel
	internal abstract Wheel ConstructWheel(WheelSettings inWheel);

	// If the vehicle is allowed to go to sleep
	internal abstract bool AllowSleep();

	// Called before the wheel probes have been done
	internal abstract void PreCollide(float inDeltaTime, PhysicsSystem inPhysicsSystem);

	// Called after the wheel probes have been done
	internal abstract void PostCollide(float inDeltaTime, PhysicsSystem inPhysicsSystem);

	// Solve longitudinal and lateral constraint parts for all of the wheels
	internal abstract bool SolveLongitudinalAndLateralConstraints(float inDeltaTime);

	// Saving state for replay
	internal abstract void SaveState(StateRecorder inStream);
	internal abstract void RestoreState(StateRecorder inStream);

#if JPH_DEBUG_RENDERER
	// Drawing interface
	internal abstract void Draw(DebugRenderer inRenderer);
#endif // JPH_DEBUG_RENDERER

	/// <summary>
	/// The vehicle constraint we belong to
	/// </summary>
	internal VehicleConstraint mConstraint;
}

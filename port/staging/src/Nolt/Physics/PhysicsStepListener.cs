// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class PhysicsSystem;

/// <summary>
/// Context information for the step listener
/// </summary>
public struct PhysicsStepListenerContext
{
	/// <summary>
	/// Delta time of the current step
	/// </summary>
	public float mDeltaTime;

	/// <summary>
	/// True if this is the first step
	/// </summary>
	public bool mIsFirstStep;

	/// <summary>
	/// True if this is the last step
	/// </summary>
	public bool mIsLastStep;

	/// <summary>
	/// The physics system that is being stepped
	/// </summary>
	public PhysicsSystem mPhysicsSystem;
}

/// <summary>
/// A listener class that receives a callback before every physics simulation step
/// </summary>
public abstract class PhysicsStepListener
{
	// Ensure virtual destructor

	/// <summary>
	/// Called before every simulation step (received inCollisionSteps times for every PhysicsSystem::Update(...) call)
	/// This is called while all body and constraint mutexes are locked. You can read/write bodies and constraints but not add/remove them.
	/// Multiple listeners can be executed in parallel and it is the responsibility of the listener to avoid race conditions.
	/// The best way to do this is to have each step listener operate on a subset of the bodies and constraints
	/// and making sure that these bodies and constraints are not touched by any other step listener.
	/// Note that this function is not called if there aren't any active bodies or when the physics system is updated with 0 delta time.
	/// </summary>
	public abstract void OnStep(in PhysicsStepListenerContext inContext);
}

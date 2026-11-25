// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A listener class that receives events when a body activates or deactivates.
/// It can be registered with the BodyManager (or PhysicsSystem).
/// </summary>
public abstract class BodyActivationListener
{
	/// <summary>
	/// Ensure virtual destructor
	/// </summary>

	/// <summary>
	/// Called whenever a body activates, note this can be called from any thread so make sure your code is thread safe.
	/// At the time of the callback the body inBodyID will be locked and no bodies can be written/activated/deactivated from the callback.
	/// </summary>
	public abstract void OnBodyActivated(in BodyID inBodyID, uint64 inBodyUserData);

	/// <summary>
	/// Called whenever a body deactivates, note this can be called from any thread so make sure your code is thread safe.
	/// At the time of the callback the body inBodyID will be locked and no bodies can be written/activated/deactivated from the callback.
	/// </summary>
	public abstract void OnBodyDeactivated(in BodyID inBodyID, uint64 inBodyUserData);
}

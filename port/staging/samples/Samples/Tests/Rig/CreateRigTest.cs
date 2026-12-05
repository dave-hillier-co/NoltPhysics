// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2022 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CreateRigTest : Test, IDisposable
{
	// Description of the test
	public override string GetDescription()
	{
		return "Demonstrates how to create a ragdoll from code.";
	}

	// Destructor
	// PORT-TODO(destructor): the destructor is now Dispose(); the owner must call it to remove the ragdoll from the physics system
	public void Dispose()
	{
		mRagdoll.RemoveFromPhysicsSystem();
	}

	// Number used to scale the terrain and camera movement to the scene
	public override float GetWorldScale() { return 0.2f; }

	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// Create ragdoll
		RagdollSettings settings = RagdollLoader.sCreate();
		mRagdoll = settings.CreateRagdoll(0, 0, mPhysicsSystem);
		mRagdoll.AddToPhysicsSystem(EActivation.Activate);
	}

	// Our ragdoll
	private Ragdoll mRagdoll;
}

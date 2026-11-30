// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Base class for a test scene to test performance
public abstract class PerformanceTestScene
{
	// Virtual destructor

	// Get name of test for debug purposes
	public abstract string GetName();

	// Get the number of MB that the temp allocator should preallocate
	public virtual size_t GetTempAllocatorSizeMB() => 32;

	// Get the max number of bodies to support in the physics system
	public virtual uint GetMaxBodies() => 10240;

	// Get the max number of body pairs to support in the physics system
	public virtual uint GetMaxBodyPairs() => 65536;

	// Get the max number of contact constraints to support in the physics system
	public virtual uint GetMaxContactConstraints() => 20480;

	// Load assets for the scene
	public virtual bool Load(string assetPath) => true;

	// Start a new test by adding objects to inPhysicsSystem
	public abstract void StartTest(PhysicsSystem physicsSystem, EMotionQuality motionQuality);

	// Step the test
	public virtual void UpdateTest(PhysicsSystem physicsSystem, TempAllocator tempAllocator, float deltaTime) { }

	// Update the hash with the state of the scene
	public virtual void UpdateHash(ref uint64 hash) { }

	// Stop a test and remove objects from inPhysicsSystem
	public virtual void StopTest(PhysicsSystem physicsSystem) { }
}

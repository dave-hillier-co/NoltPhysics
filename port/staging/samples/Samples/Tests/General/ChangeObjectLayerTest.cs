// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class ChangeObjectLayerTest : Test
{
	// Description of the test
	public override string GetDescription()
	{
		return	"Demonstrates how to use layers to disable collisions with other objects and how to change layers on the fly.\n" +
				"The small cubes will switch between the MOVING layer and the DEBRIS layer (debris only collides with the static floor).";
	}

	// Initialize the test
	public override void Initialize()
	{
		// Floor
		CreateFloor();

		// A dynamic box in the MOVING layer
		mMoving = mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(new Vec3(5, 0.1f, 5)), new RVec3(0, 1.5f, 0), Quat.sIdentity(), EMotionType.Dynamic, Layers.MOVING), EActivation.Activate);

		// Lots of dynamic objects in the DEBRIS layer
		var random = new Mt19937();
		var position_variation = new UniformRealDistribution<float>(-10, 10);
		for (int i = 0; i < 50; ++i)
		{
			RVec3 position = new RVec3(position_variation.Invoke(random), 2.0f, position_variation.Invoke(random));
			Quat rotation = Quat.sRandom(random);
			mDebris.push_back(mBodyInterface.CreateAndAddBody(new BodyCreationSettings(new BoxShape(Vec3.sReplicate(0.1f)), position, rotation, EMotionType.Dynamic, Layers.DEBRIS), EActivation.Activate));
		}
	}

	// Update the test, called before the physics update
	public override void PrePhysicsUpdate(in PreUpdateParams inParams)
	{
		const float cSwitchTime = 2.0f;

		// Increment time
		mTime += inParams.mDeltaTime;

		if (mTime >= cSwitchTime)
		{
			mIsDebris = !mIsDebris;

			// Reposition moving object
			mBodyInterface.SetPosition(mMoving, new RVec3(0, 1.5f, 0), EActivation.Activate);

			var random = new Mt19937();
			var position_variation = new UniformRealDistribution<float>(-7.5f, 7.5f);
			foreach (BodyID id in mDebris)
			{
				// Reposition debris
				RVec3 position = new RVec3(position_variation.Invoke(random), 2.0f, position_variation.Invoke(random));
				Quat rotation = Quat.sRandom(random);
				mBodyInterface.SetPositionAndRotation(id, position, rotation, EActivation.Activate);

				// And update layer
				mBodyInterface.SetObjectLayer(id, mIsDebris ? Layers.DEBRIS : Layers.MOVING);
			}

			mTime = 0;
		}
	}

	// Saving / restoring state for replay
	public override void SaveState(StateRecorder inStream)
	{
		inStream.Write(mTime);
		inStream.Write(mIsDebris);
	}

	public override void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mTime);
		inStream.Read(ref mIsDebris);

		// Restore layer
		foreach (BodyID id in mDebris)
			mBodyInterface.SetObjectLayer(id, mIsDebris ? Layers.DEBRIS : Layers.MOVING);
	}

	private BodyID mMoving = new BodyID();
	private BodyIDVector mDebris = new BodyIDVector();
	private bool mIsDebris = true;
	private float mTime = 0.0f;
}

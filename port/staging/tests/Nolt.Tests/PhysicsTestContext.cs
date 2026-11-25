// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Helper class used in test cases for creating and manipulating physics objects
public struct PhysicsTestContext : IDisposable
{
	// Constructor / destructor
	public PhysicsTestContext(float inDeltaTime = 1.0f / 60.0f, int inCollisionSteps = 1, int inWorkerThreads = 0, uint inMaxBodies = 1024, uint inMaxBodyPairs = 4096, uint inMaxContactConstraints = 1024)
	{
		mTempAllocator = new TempAllocatorImpl(4 * 1024 * 1024);
		mJobSystem = new JobSystemThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, inWorkerThreads);
		mBroadPhaseLayerInterface = new BPLayerInterfaceImpl();
		mObjectVsBroadPhaseLayerFilter = new ObjectVsBroadPhaseLayerFilterImpl();
		mObjectVsObjectLayerFilter = new ObjectLayerPairFilterImpl();
		mDeltaTime = inDeltaTime;
		mCollisionSteps = inCollisionSteps;

		// Create physics system
		mSystem = new PhysicsSystem();
		mSystem.Init(inMaxBodies, 0, inMaxBodyPairs, inMaxContactConstraints, mBroadPhaseLayerInterface, mObjectVsBroadPhaseLayerFilter, mObjectVsObjectLayerFilter);
	}

#if JPH_DEBUG_RENDERER
	public PhysicsTestContext() : this(1.0f / 60.0f, 1, 0, 1024, 4096, 1024) { }
#endif

	// PORT-TODO(destructor): C++ destructor with a body; its deletes are removed by the memory rule and kept as comments
	public void Dispose()
	{
#if JPH_DEBUG_RENDERER
		// delete mDebugRenderer;
		// delete mStreamWrapper;
		// delete mStream;
#endif // JPH_DEBUG_RENDERER
		// delete mSystem;
		// delete mJobSystem;
		// delete mTempAllocator;
	}

	// Set the gravity to zero
	public void ZeroGravity()
	{
		mSystem.SetGravity(Vec3.sZero());
	}

	// Create a floor at Y = 0
	public Body CreateFloor()
	{
		BodyCreationSettings settings = new BodyCreationSettings();
		settings.SetShape(new BoxShape(new Vec3(100.0f, 1.0f, 100.0f), 0.0f));
		settings.mPosition = new RVec3(0.0f, -1.0f, 0.0f);
		settings.mMotionType = EMotionType.Static;
		settings.mObjectLayer = Layers.NON_MOVING;

		Body floor = mSystem.GetBodyInterface().CreateBody(settings);
		mSystem.GetBodyInterface().AddBody(floor.GetID(), EActivation.DontActivate);
		return floor;
	}

	/// <summary>
	/// Create a body and add it to the world
	/// </summary>
	public Body CreateBody(BodyCreationSettings inSettings, EActivation inActivation)
	{
		Body body = mSystem.GetBodyInterface().CreateBody(inSettings);
		mSystem.GetBodyInterface().AddBody(body.GetID(), inActivation);
		return body;
	}

	/// <summary>
	/// Create a body and add it to the world
	/// </summary>
	public Body CreateBody(ShapeSettings inShapeSettings, RVec3Arg inPosition, QuatArg inRotation, EMotionType inMotionType, EMotionQuality inMotionQuality, ObjectLayer inLayer, EActivation inActivation)
	{
		BodyCreationSettings settings = new BodyCreationSettings();
		settings.SetShapeSettings(inShapeSettings);
		settings.mPosition = inPosition;
		settings.mRotation = inRotation;
		settings.mMotionType = inMotionType;
		settings.mMotionQuality = inMotionQuality;
		settings.mObjectLayer = inLayer;
		settings.mLinearDamping = 0.0f;
		settings.mAngularDamping = 0.0f;
		settings.mCollisionGroup.SetGroupID(0);
		return CreateBody(settings, inActivation);
	}

	// Create a box and add it to the world
	public Body CreateBox(RVec3Arg inPosition, QuatArg inRotation, EMotionType inMotionType, EMotionQuality inMotionQuality, ObjectLayer inLayer, Vec3Arg inHalfExtent, EActivation inActivation = EActivation.Activate)
	{
		return CreateBody(new BoxShapeSettings(inHalfExtent), inPosition, inRotation, inMotionType, inMotionQuality, inLayer, inActivation);
	}

	// Create a sphere and add it to the world
	public Body CreateSphere(RVec3Arg inPosition, float inRadius, EMotionType inMotionType, EMotionQuality inMotionQuality, ObjectLayer inLayer, EActivation inActivation = EActivation.Activate)
	{
		return CreateBody(new SphereShapeSettings(inRadius), inPosition, Quat.sIdentity(), inMotionType, inMotionQuality, inLayer, inActivation);
	}

	// Create a constraint and add it to the world
	// PORT-TODO(template): T is passed to AddConstraint, which needs a constraint type; the brief gives no contract for T
	public T CreateConstraint<T>(Body inBody1, Body inBody2, TwoBodyConstraintSettings inSettings)
	{
		T constraint = (T)inSettings.Create(inBody1, inBody2);
		mSystem.AddConstraint(constraint);
		return constraint;
	}

	// Call the update with zero delta time
	public EPhysicsUpdateError SimulateNoDeltaTime()
	{
		EPhysicsUpdateError errors = mSystem.Update(0.0f, mCollisionSteps, mTempAllocator, mJobSystem);
		JPH.Assert(((TempAllocatorImpl)mTempAllocator).IsEmpty());
		return errors;
	}

	// Simulate only for one delta time step
	public EPhysicsUpdateError SimulateSingleStep()
	{
		EPhysicsUpdateError errors = mSystem.Update(mDeltaTime, mCollisionSteps, mTempAllocator, mJobSystem);
		JPH.Assert(((TempAllocatorImpl)mTempAllocator).IsEmpty());
#if JPH_DEBUG_RENDERER
		if (mDebugRenderer != null)
		{
			mSystem.DrawBodies(new BodyManager.DrawSettings(), mDebugRenderer);
			mSystem.DrawConstraints(mDebugRenderer);
			mDebugRenderer.EndFrame();
		}
#endif // JPH_DEBUG_RENDERER
		return errors;
	}

	// Simulate the world for inTotalTime time
	// PORT-TODO(other): the C++ default argument is a lambda; C# default values must be constants, so the default is an overload
	public EPhysicsUpdateError Simulate(float inTotalTime)
	{
		return Simulate(inTotalTime, () => { });
	}

	// Simulate the world for inTotalTime time
	public EPhysicsUpdateError Simulate(float inTotalTime, Action inPreStepCallback)
	{
		EPhysicsUpdateError errors = EPhysicsUpdateError.None;

		int cNumSteps = (int)Math.Round(inTotalTime / mDeltaTime, MidpointRounding.AwayFromZero);
		for (int s = 0; s < cNumSteps; ++s)
		{
			inPreStepCallback();
			errors |= SimulateSingleStep();
		}

		return errors;
	}

	// Predict position assuming ballistic motion using initial position, velocity acceleration and time
	public readonly RVec3 PredictPosition(RVec3Arg inPosition, Vec3Arg inVelocity, Vec3Arg inAcceleration, float inTotalTime)
	{
		// Integrate position using a Symplectic Euler step (just like the PhysicsSystem)
		RVec3 pos = inPosition;
		Vec3 vel = inVelocity;

		float delta_time = GetStepDeltaTime();
		int cNumSteps = (int)Math.Round(inTotalTime / delta_time, MidpointRounding.AwayFromZero);
		for (int s = 0; s < cNumSteps; ++s)
		{
			vel += inAcceleration * delta_time;
			pos += vel * delta_time;
		}
		return pos;
	}

	// Predict rotation assuming ballistic motion using initial orientation, angular velocity angular acceleration and time
	public readonly Quat PredictOrientation(QuatArg inRotation, Vec3Arg inAngularVelocity, Vec3Arg inAngularAcceleration, float inTotalTime)
	{
		// Integrate position using a Symplectic Euler step (just like the PhysicsSystem)
		Quat rot = inRotation;
		Vec3 vel = inAngularVelocity;

		float delta_time = GetStepDeltaTime();
		int cNumSteps = (int)Math.Round(inTotalTime / delta_time, MidpointRounding.AwayFromZero);
		for (int s = 0; s < cNumSteps; ++s)
		{
			vel += inAngularAcceleration * delta_time;
			float vel_len = vel.Length();
			if (vel_len != 0.0f)
				rot = Quat.sRotation(vel / vel_len, vel_len * delta_time) * rot;
		}
		return rot;
	}

	// Access to the physics system
	public readonly PhysicsSystem GetSystem()
	{
		return mSystem;
	}

	// Access to the body interface
	public readonly BodyInterface GetBodyInterface()
	{
		return mSystem.GetBodyInterface();
	}

	// Get delta time for simulation step
	public readonly float GetDeltaTime()
	{
		return mDeltaTime;
	}

	// Get delta time for a simulation collision step
	public readonly float GetStepDeltaTime()
	{
		return mDeltaTime / mCollisionSteps;
	}

	// Get the temporary allocator
	public readonly TempAllocator GetTempAllocator()
	{
		return mTempAllocator;
	}

	// Get the job system
	public readonly JobSystem GetJobSystem()
	{
		return mJobSystem;
	}

#if JPH_DEBUG_RENDERER

	// Write the debug output to a file to be able to replay it with JoltViewer
	public void RecordDebugOutput(string inFileName)
	{
		// PORT-TODO(type): ofstream::open reports failure through is_open; File.Open throws instead of returning a failed stream
		mStream = File.Open(inFileName, FileMode.Create, FileAccess.Write);
		if (mStream != null)
		{
			mStreamWrapper = new StreamOutWrapper(mStream);
			mDebugRenderer = new DebugRendererRecorder(mStreamWrapper);
		}
		else
		{
			// delete mStream;
			mStream = null;
		}
	}

#endif // JPH_DEBUG_RENDERER

	private TempAllocator mTempAllocator;
	private JobSystem mJobSystem;
	private BPLayerInterfaceImpl mBroadPhaseLayerInterface;
	private ObjectVsBroadPhaseLayerFilterImpl mObjectVsBroadPhaseLayerFilter;
	private ObjectLayerPairFilterImpl mObjectVsObjectLayerFilter;
	private PhysicsSystem mSystem;
#if JPH_DEBUG_RENDERER
	private DebugRendererRecorder? mDebugRenderer = null;
	private Stream? mStream = null;
	private StreamOutWrapper? mStreamWrapper = null;
#endif // JPH_DEBUG_RENDERER
	private float mDeltaTime;
	private int mCollisionSteps;
}

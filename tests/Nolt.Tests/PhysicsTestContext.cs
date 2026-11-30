// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Helper class used in test cases for creating and manipulating physics objects
public struct PhysicsTestContext : IDisposable
{
	// Constructor / destructor
	public PhysicsTestContext(float deltaTime = 1.0f / 60.0f, int collisionSteps = 1, int workerThreads = 0, uint maxBodies = 1024, uint maxBodyPairs = 4096, uint maxContactConstraints = 1024)
	{
		_tempAllocator = new TempAllocatorImpl(4 * 1024 * 1024);
		_jobSystem = new JobSystemThreadPool(cMaxPhysicsJobs, cMaxPhysicsBarriers, workerThreads);
		_broadPhaseLayerInterface = new BPLayerInterfaceImpl();
		_objectVsBroadPhaseLayerFilter = new ObjectVsBroadPhaseLayerFilterImpl();
		_objectVsObjectLayerFilter = new ObjectLayerPairFilterImpl();
		_deltaTime = deltaTime;
		_collisionSteps = collisionSteps;

		// Create physics system
		_system = new PhysicsSystem();
		_system.Init(maxBodies, 0, maxBodyPairs, maxContactConstraints, _broadPhaseLayerInterface, _objectVsBroadPhaseLayerFilter, _objectVsObjectLayerFilter);
	}

	// Port: the source's default arguments; a struct needs this constructor for `new PhysicsTestContext()` to use them
	public PhysicsTestContext() : this(1.0f / 60.0f, 1, 0, 1024, 4096, 1024) { }

	public readonly void Dispose()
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
	public readonly void ZeroGravity() => _system.SetGravity(Vec3.sZero());

	// Create a floor at Y = 0
	public readonly Body CreateFloor()
	{
		BodyCreationSettings settings = new();
		settings.SetShape(new BoxShape(new Vec3(100.0f, 1.0f, 100.0f), 0.0f));
		settings.mPosition = new RVec3(0.0f, -1.0f, 0.0f);
		settings.mMotionType = EMotionType.Static;
		settings.mObjectLayer = Layers.NON_MOVING;

		Body floor = _system.GetBodyInterface().CreateBody(settings);
		_system.GetBodyInterface().AddBody(floor.GetID(), EActivation.DontActivate);
		return floor;
	}

	/// <summary>
	/// Create a body and add it to the world
	/// </summary>
	public readonly Body CreateBody(BodyCreationSettings settings, EActivation activation)
	{
		Body body = _system.GetBodyInterface().CreateBody(settings);
		_system.GetBodyInterface().AddBody(body.GetID(), activation);
		return body;
	}

	/// <summary>
	/// Create a body and add it to the world
	/// </summary>
	public Body CreateBody(ShapeSettings shapeSettings, RVec3Arg position, QuatArg rotation, EMotionType motionType, EMotionQuality motionQuality, ObjectLayer layer, EActivation activation)
	{
		BodyCreationSettings settings = new();
		settings.SetShapeSettings(shapeSettings);
		settings.mPosition = position;
		settings.mRotation = rotation;
		settings.mMotionType = motionType;
		settings.mMotionQuality = motionQuality;
		settings.mObjectLayer = layer;
		settings.mLinearDamping = 0.0f;
		settings.mAngularDamping = 0.0f;
		settings.mCollisionGroup.SetGroupID(0);
		return CreateBody(settings, activation);
	}

	// Create a box and add it to the world
	public Body CreateBox(RVec3Arg position, QuatArg rotation, EMotionType motionType, EMotionQuality motionQuality, ObjectLayer layer, Vec3Arg halfExtent, EActivation activation = EActivation.Activate) => CreateBody(new BoxShapeSettings(halfExtent), position, rotation, motionType, motionQuality, layer, activation);

	// Create a sphere and add it to the world
	public Body CreateSphere(RVec3Arg position, float radius, EMotionType motionType, EMotionQuality motionQuality, ObjectLayer layer, EActivation activation = EActivation.Activate) => CreateBody(new SphereShapeSettings(radius), position, Quat.sIdentity(), motionType, motionQuality, layer, activation);

	// Create a constraint and add it to the world
	public readonly T CreateConstraint<T>(Body body1, Body body2, TwoBodyConstraintSettings settings) where T : TwoBodyConstraint
	{
		T constraint = (T)settings.Create(body1, body2);
		_system.AddConstraint(constraint);
		return constraint;
	}

	// Call the update with zero delta time
	public readonly EPhysicsUpdateError SimulateNoDeltaTime()
	{
		EPhysicsUpdateError errors = _system.Update(0.0f, _collisionSteps, _tempAllocator, _jobSystem);
		JPH.Assert(((TempAllocatorImpl)_tempAllocator).IsEmpty());
		return errors;
	}

	// Simulate only for one delta time step
	public readonly EPhysicsUpdateError SimulateSingleStep()
	{
		EPhysicsUpdateError errors = _system.Update(_deltaTime, _collisionSteps, _tempAllocator, _jobSystem);
		JPH.Assert(((TempAllocatorImpl)_tempAllocator).IsEmpty());
#if JPH_DEBUG_RENDERER
		if (_debugRenderer != null)
		{
			_system.DrawBodies(new BodyManager.DrawSettings(), _debugRenderer);
			_system.DrawConstraints(_debugRenderer);
			_debugRenderer.EndFrame();
		}
#endif // JPH_DEBUG_RENDERER
		return errors;
	}

	// Simulate the world for inTotalTime time
	// C++ default argument is a lambda ([]() { }); C# default values must be constants, so the default is this overload
	public EPhysicsUpdateError Simulate(float totalTime) => Simulate(totalTime, () => { });

	// Simulate the world for inTotalTime time
	public EPhysicsUpdateError Simulate(float totalTime, Action preStepCallback)
	{
		EPhysicsUpdateError errors = EPhysicsUpdateError.None;

		int numSteps = (int)Math.Round(totalTime / _deltaTime, MidpointRounding.AwayFromZero);
		for (int s = 0; s < numSteps; ++s)
		{
			preStepCallback();
			errors |= SimulateSingleStep();
		}

		return errors;
	}

	// Predict position assuming ballistic motion using initial position, velocity acceleration and time
	public readonly RVec3 PredictPosition(RVec3Arg position, Vec3Arg velocity, Vec3Arg acceleration, float totalTime)
	{
		// Integrate position using a Symplectic Euler step (just like the PhysicsSystem)
		RVec3 pos = position;
		Vec3 vel = velocity;

		float deltaTime = GetStepDeltaTime();
		int numSteps = (int)Math.Round(totalTime / deltaTime, MidpointRounding.AwayFromZero);
		for (int s = 0; s < numSteps; ++s)
		{
			vel += acceleration * deltaTime;
			pos += vel * deltaTime;
		}
		return pos;
	}

	// Predict rotation assuming ballistic motion using initial orientation, angular velocity angular acceleration and time
	public readonly Quat PredictOrientation(QuatArg rotation, Vec3Arg angularVelocity, Vec3Arg angularAcceleration, float totalTime)
	{
		// Integrate position using a Symplectic Euler step (just like the PhysicsSystem)
		Quat rot = rotation;
		Vec3 vel = angularVelocity;

		float deltaTime = GetStepDeltaTime();
		int numSteps = (int)Math.Round(totalTime / deltaTime, MidpointRounding.AwayFromZero);
		for (int s = 0; s < numSteps; ++s)
		{
			vel += angularAcceleration * deltaTime;
			float velLen = vel.Length();
			if (velLen != 0.0f)
				rot = Quat.sRotation(vel / velLen, velLen * deltaTime) * rot;
		}
		return rot;
	}

	// Access to the physics system
	public readonly PhysicsSystem GetSystem() => _system;

	// Access to the body interface
	public readonly BodyInterface GetBodyInterface() => _system.GetBodyInterface();

	// Get delta time for simulation step
	public readonly float GetDeltaTime() => _deltaTime;

	// Get delta time for a simulation collision step
	public readonly float GetStepDeltaTime() => _deltaTime / _collisionSteps;

	// Get the temporary allocator
	public readonly TempAllocator GetTempAllocator() => _tempAllocator;

	// Get the job system
	public readonly JobSystem GetJobSystem() => _jobSystem;

#if JPH_DEBUG_RENDERER

	// Write the debug output to a file to be able to replay it with JoltViewer
	public void RecordDebugOutput(string fileName)
	{
		try
		{
			_stream = File.Open(fileName, FileMode.Create, FileAccess.Write);
		}
		catch (IOException)
		{
			_stream = null;
		}
		catch (UnauthorizedAccessException)
		{
			_stream = null;
		}
		if (_stream != null)
		{
			_streamWrapper = new StreamOutWrapper(_stream);
			_debugRenderer = new DebugRendererRecorder(_streamWrapper);
		}
		else
		{
			// delete mStream;
			_stream = null;
		}
	}

#endif // JPH_DEBUG_RENDERER

	private readonly TempAllocator _tempAllocator;
	private readonly JobSystem _jobSystem;
	private readonly BPLayerInterfaceImpl _broadPhaseLayerInterface;
	private readonly ObjectVsBroadPhaseLayerFilterImpl _objectVsBroadPhaseLayerFilter;
	private readonly ObjectLayerPairFilterImpl _objectVsObjectLayerFilter;
	private readonly PhysicsSystem _system;
#if JPH_DEBUG_RENDERER
	private DebugRendererRecorder? _debugRenderer = null;
	private Stream? _stream = null;
	private StreamOutWrapper? _streamWrapper = null;
#endif // JPH_DEBUG_RENDERER
	private readonly float _deltaTime;
	private readonly int _collisionSteps;
}

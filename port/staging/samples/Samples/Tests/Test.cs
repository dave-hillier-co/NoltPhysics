// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class Test
{
	// Destructor

	// Set the physics system
	public virtual void SetPhysicsSystem(PhysicsSystem inPhysicsSystem) { mPhysicsSystem = inPhysicsSystem; mBodyInterface = inPhysicsSystem.GetBodyInterface(); }

	// Set the job system
	public void SetJobSystem(JobSystem inJobSystem) { mJobSystem = inJobSystem; }

	// Set compute system and queue
	public void SetComputeSystem(ComputeSystem inComputeSystem, ComputeQueue inComputeQueue) { mComputeSystem = inComputeSystem; mComputeQueue = inComputeQueue; }

	// Set the debug renderer
	public void SetDebugRenderer(DebugRenderer inDebugRenderer) { mDebugRenderer = inDebugRenderer; }

	// Set the temp allocator
	public void SetTempAllocator(TempAllocator inTempAllocator) { mTempAllocator = inTempAllocator; }

	// Description of the test
	public virtual string? GetDescription() { return null; }

	// Initialize the test
	public virtual void Initialize() { }

	// Number used to scale the terrain and camera movement to the scene
	public virtual float GetWorldScale() { return 1.0f; }

	// If this test implements a contact listener, it should be returned here
	public virtual ContactListener? GetContactListener() { return null; }

	public struct ProcessInputParams
	{
		public float mDeltaTime;
		public Keyboard mKeyboard;
		public CameraState mCameraState = new CameraState();

		public ProcessInputParams() { }
	}

	// Process input, this is called before SaveInputState is called. This allows you to determine the player input and adjust internal state accordingly.
	// This state should not be applied until PrePhysicsUpdate because on replay you will receive a call to RestoreInputState to restore the stored player input state before receiving another PrePhysicsUpdate.
	public virtual void ProcessInput(in ProcessInputParams inParams) { }

	public struct PreUpdateParams
	{
		public float mDeltaTime;
		public CameraState mCameraState = new CameraState();
#if JPH_DEBUG_RENDERER
		// PORT-TODO(type): mPoseDrawSettings is a pointer to a struct that may be null; no value form is chosen here
		public SkeletonPose.DrawSettings mPoseDrawSettings;
#endif // JPH_DEBUG_RENDERER

		public PreUpdateParams() { }
	}

	// Update the test, called before the physics update
	public virtual void PrePhysicsUpdate(in PreUpdateParams inParams) { }

	// Update the test, called after the physics update
	public virtual void PostPhysicsUpdate(float inDeltaTime) { }

	// Override to specify the initial camera state (local to GetCameraPivot)
	public virtual void GetInitialCamera(ref CameraState ioState) { }

	// Override to specify a camera pivot point and orientation (world space)
	public virtual RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch) { return RMat44.sIdentity(); }

	// Offset around which to center drawing. This floating point accuracy issues when the camera is far from the origin.
	public virtual RVec3 GetDrawOffset() { return RVec3.sZero(); }

	// Optional settings menu
	public virtual bool HasSettingsMenu() { return false; }
	// PORT-TODO(type): inUI is a pointer to the struct DebugUI and the body does not show whether it may be null; no value form is chosen here
	public virtual void CreateSettingsMenu(DebugUI inUI, UIElement inSubMenu) { }

	// Force the application to restart the test
	public void RestartTest() { mNeedsRestart = true; }
	public bool NeedsRestart() { return mNeedsRestart; }

	// If this test is supposed to be deterministic
	public virtual bool IsDeterministic() { return true; }

	// Saving / restoring state for replay
	public virtual void SaveState(StateRecorder inStream) { }
	public virtual void RestoreState(StateRecorder inStream) { }

	// Saving / restoring controller input state for replay
	public virtual void SaveInputState(StateRecorder inStream) { }
	public virtual void RestoreInputState(StateRecorder inStream) { }

	// Return a string that is displayed in the top left corner of the screen
	public virtual string GetStatusString() { return ""; }

	// Draw the body labels
	public void DrawBodyLabels()
	{
		foreach ((BodyID, string) l in mBodyLabels)
		{
			using var body_lock = new BodyLockRead(mPhysicsSystem.GetBodyLockInterface(), l.Item1);
			if (body_lock.Succeeded())
			{
				Body body = body_lock.GetBody();
				mDebugRenderer.DrawText3D(body.GetPosition(), l.Item2, Color.sWhite, GetWorldScale() * 0.5f);
			}
		}
	}

	// Utility function to create a static floor body
	protected Body CreateFloor(float inSize = 200.0f)
	{
		float scale = GetWorldScale();
		Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new BoxShape(scale * new Vec3(0.5f * inSize, 1.0f, 0.5f * inSize), 0.0f), new RVec3(scale * new Vec3(0.0f, -1.0f, 0.0f)), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
		mBodyInterface.AddBody(floor.GetID(), EActivation.DontActivate);
		return floor;
	}

	// Utility function to create a floor consisting of very large triangles
	protected Body CreateLargeTriangleFloor()
	{
		TriangleList triangles = [
			new Triangle(new Float3(427.941376f, 0.000027f, -456.470642f), new Float3(427.941376f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000031f, -511.999969f)),
			new Triangle(new Float3(0.0f, 0.000031f, -511.999969f), new Float3(28.529310f, 0.000027f, -456.470642f), new Float3(427.941376f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(427.941376f, 0.000027f, -456.470642f), new Float3(512.0f, 0.000031f, -511.999969f), new Float3(0.0f, 0.000031f, -511.999969f)),
			new Triangle(new Float3(285.294067f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(313.823395f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(313.823395f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(342.352936f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(342.352936f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(370.882507f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(427.941376f, 0.000024f, -399.411774f), new Float3(370.882507f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(370.882507f, 0.000027f, -456.470642f), new Float3(427.941376f, 0.000024f, -399.411774f), new Float3(399.411804f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(399.411804f, 0.000027f, -456.470642f), new Float3(427.941376f, 0.000024f, -399.411774f), new Float3(427.941376f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(256.764771f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(285.294067f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(85.588173f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(114.117729f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(114.117729f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(142.647034f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(142.647034f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(171.176590f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(171.176590f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(199.705902f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(199.705902f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(228.235214f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(228.235214f, 0.000027f, -456.470642f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(256.764771f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(85.588173f, 0.000024f, -399.411774f), new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(85.588173f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(427.941376f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000031f, -511.999969f)),
			new Triangle(new Float3(399.411804f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(427.941376f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(285.294067f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(313.823395f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(313.823395f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(342.352936f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(342.352936f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(370.882507f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(370.882507f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(399.411804f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(256.764771f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(285.294067f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(228.235214f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(256.764771f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(199.705902f, 0.000024f, -399.411774f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(228.235214f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(228.235214f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000019f, -313.823364f), new Float3(199.705902f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(142.647034f, 0.000024f, -399.411774f), new Float3(228.235214f, 0.000019f, -313.823364f), new Float3(171.176590f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(171.176590f, 0.000024f, -399.411774f), new Float3(228.235214f, 0.000019f, -313.823364f), new Float3(199.705902f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(85.588173f, 0.000022f, -370.882477f), new Float3(228.235214f, 0.000019f, -313.823364f), new Float3(142.647034f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(85.588173f, 0.000022f, -370.882477f), new Float3(199.705902f, 0.000019f, -313.823364f), new Float3(228.235214f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(114.117729f, 0.000024f, -399.411774f), new Float3(85.588173f, 0.000022f, -370.882477f), new Float3(142.647034f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(85.588173f, 0.000024f, -399.411774f), new Float3(85.588173f, 0.000022f, -370.882477f), new Float3(114.117729f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(28.529310f, 0.000019f, -313.823364f), new Float3(199.705902f, 0.000019f, -313.823364f), new Float3(85.588173f, 0.000022f, -370.882477f)),
			new Triangle(new Float3(57.058865f, 0.000019f, -313.823364f), new Float3(0.0f, 0.000017f, -285.294037f), new Float3(85.588173f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(28.529310f, 0.000019f, -313.823364f), new Float3(0.0f, 0.000017f, -285.294037f), new Float3(57.058865f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(28.529310f, 0.000027f, -456.470642f), new Float3(0.0f, 0.000017f, -285.294037f), new Float3(57.058865f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(0.0f, 0.000017f, -285.294037f), new Float3(28.529310f, 0.000027f, -456.470642f), new Float3(0.0f, 0.000031f, -511.999969f)),
			new Triangle(new Float3(0.0f, 0.000017f, -285.294037f), new Float3(85.588173f, 0.000022f, -370.882477f), new Float3(85.588173f, 0.000024f, -399.411774f)),
			new Triangle(new Float3(0.0f, 0.000017f, -285.294037f), new Float3(85.588173f, 0.000024f, -399.411774f), new Float3(57.058865f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(57.058865f, 0.000027f, -456.470642f), new Float3(85.588173f, 0.000024f, -399.411774f), new Float3(85.588173f, 0.000027f, -456.470642f)),
			new Triangle(new Float3(399.411804f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(456.470673f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(456.470673f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(512.0f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(228.235214f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(256.764771f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(256.764771f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(285.294067f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(285.294067f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(313.823395f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(313.823395f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(342.352936f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(342.352936f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(370.882507f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(370.882507f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(399.411804f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(0.0f, 0.000017f, -285.294037f), new Float3(0.0f, 0.000009f, -142.647018f), new Float3(512.0f, 0.000003f, -57.058861f)),
			new Triangle(new Float3(199.705902f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(228.235214f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(171.176590f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(199.705902f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(0.0f, 0.000017f, -285.294037f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(85.588173f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(85.588173f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(142.647034f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(142.647034f, 0.000019f, -313.823364f), new Float3(512.0f, 0.000003f, -57.058861f), new Float3(171.176590f, 0.000019f, -313.823364f)),
			new Triangle(new Float3(485.0f, 0.000002f, -28.529308f), new Float3(512.0f, 0.0f, 0.0f), new Float3(512.0f, 0.000002f, -28.529308f)),
			new Triangle(new Float3(512.0f, 0.0f, 0.0f), new Float3(427.941376f, 0.000002f, -28.529308f), new Float3(285.294067f, 0.000002f, -28.529308f)),
			new Triangle(new Float3(456.470673f, 0.000002f, -28.529308f), new Float3(512.0f, 0.0f, 0.0f), new Float3(485.0f, 0.000002f, -28.529308f)),
			new Triangle(new Float3(427.941376f, 0.000002f, -28.529308f), new Float3(512.0f, 0.0f, 0.0f), new Float3(456.470673f, 0.000002f, -28.529308f)),
			new Triangle(new Float3(171.176590f, 0.0f, 0.0f), new Float3(512.0f, 0.0f, 0.0f), new Float3(285.294067f, 0.000002f, -28.529308f)),
			new Triangle(new Float3(285.294067f, 0.000002f, -28.529308f), new Float3(512.0f, 0.000002f, -28.529308f), new Float3(512.0f, 0.000003f, -57.058861f)),
			new Triangle(new Float3(0.0f, 0.000009f, -142.647018f), new Float3(285.294067f, 0.000002f, -28.529308f), new Float3(512.0f, 0.000003f, -57.058861f)),
			new Triangle(new Float3(0.0f, 0.000007f, -114.117722f), new Float3(171.176590f, 0.0f, 0.0f), new Float3(0.0f, 0.000009f, -142.647018f)),
			new Triangle(new Float3(0.0f, 0.0f, 0.0f), new Float3(171.176590f, 0.0f, 0.0f), new Float3(0.0f, 0.000007f, -114.117722f)),
			new Triangle(new Float3(0.0f, 0.000009f, -142.647018f), new Float3(171.176590f, 0.0f, 0.0f), new Float3(285.294067f, 0.000002f, -28.529308f))
		];
		MeshShapeSettings mesh_settings = new MeshShapeSettings(triangles);
		mesh_settings.SetEmbedded();
		BodyCreationSettings floor_settings = new BodyCreationSettings(mesh_settings, new RVec3(-256.0f, 0.0f, 256.0f), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING);
		Body floor = mBodyInterface.CreateBody(floor_settings);
		mBodyInterface.AddBody(floor.GetID(), EActivation.DontActivate);
		return floor;
	}

	// Create an uneven terrain floor body
	protected Body CreateMeshTerrain()
	{
		float scale = GetWorldScale();

#if DEBUG
		const int n = 50;
		float cell_size = scale * 2.0f;
#else
		const int n = 100;
		float cell_size = scale * 1.0f;
#endif
		float max_height = scale * 3.0f;

		// Create heights
		Span<float> heights = stackalloc float[(n + 1) * (n + 1)];
		for (int x = 0; x <= n; ++x)
			for (int z = 0; z <= n; ++z)
				heights[x * (n + 1) + z] = max_height * PerlinNoise3((float)x * 8.0f / n, 0, (float)z * 8.0f / n, 256, 256, 256);

		// Create regular grid of triangles
		TriangleList triangles = new TriangleList();
		for (int x = 0; x < n; ++x)
			for (int z = 0; z < n; ++z)
			{
				float center = n * cell_size / 2;

				float x1 = cell_size * x - center;
				float z1 = cell_size * z - center;
				float x2 = x1 + cell_size;
				float z2 = z1 + cell_size;

				Float3 v1 = new Float3(x1, heights[x * (n + 1) + z], z1);
				Float3 v2 = new Float3(x2, heights[(x + 1) * (n + 1) + z], z1);
				Float3 v3 = new Float3(x1, heights[x * (n + 1) + z + 1], z2);
				Float3 v4 = new Float3(x2, heights[(x + 1) * (n + 1) + z + 1], z2);

				triangles.push_back(new Triangle(v1, v3, v4));
				triangles.push_back(new Triangle(v1, v4, v2));
			}

		// Floor
		Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(new MeshShapeSettings(triangles), RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
		mBodyInterface.AddBody(floor.GetID(), EActivation.DontActivate);
		return floor;
	}

	protected Body CreateHeightFieldTerrain()
	{
		float scale = GetWorldScale();

		const int n = 128;
		float cell_size = scale * 1.0f;
		float max_height = scale * 5.0f;

		// Create height samples
		Span<float> heights = stackalloc float[n * n];
		for (int y = 0; y < n; ++y)
			for (int x = 0; x < n; ++x)
				heights[y * n + x] = max_height * PerlinNoise3((float)x * 8.0f / n, 0, (float)y * 8.0f / n, 256, 256, 256);

		// Create height field
		ShapeSettings height_field = new HeightFieldShapeSettings(heights, new Vec3(-0.5f * cell_size * n, 0.0f, -0.5f * cell_size * n), new Vec3(cell_size, 1.0f, cell_size), n);

		// Floor
		Body floor = mBodyInterface.CreateBody(new BodyCreationSettings(height_field, RVec3.sZero(), Quat.sIdentity(), EMotionType.Static, Layers.NON_MOVING));
		mBodyInterface.AddBody(floor.GetID(), EActivation.DontActivate);
		return floor;
	}

	// Add a label to a body
	protected void SetBodyLabel(in BodyID inBodyID, string inLabel) { mBodyLabels[inBodyID] = inLabel; }

	protected JobSystem? mJobSystem = null;
	protected ComputeSystem? mComputeSystem = null;
	protected ComputeQueue? mComputeQueue = null;
	protected PhysicsSystem? mPhysicsSystem = null;
	protected BodyInterface? mBodyInterface = null;
	protected DebugRenderer? mDebugRenderer = null;
	protected TempAllocator? mTempAllocator = null;

	private bool mNeedsRestart = false;

	// using BodyLabels = UnorderedMap<BodyID, String>;
	private UnorderedMap<BodyID, string> mBodyLabels = new UnorderedMap<BodyID, string>();
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Forward declares
// class Texture;

/// <summary>
/// Responsible for rendering primitives to the screen
/// </summary>
public abstract class Renderer : IDisposable
{
	// PORT-TODO(destructor): the C++ destructor clears the window resize listener; callers must Dispose the renderer where the source destroys it
	/// <summary>
	/// Destructor
	/// </summary>
	public void Dispose()
	{
		if (mWindow != null)
			mWindow.SetWindowResizeListener(null);
	}

	/// <summary>
	/// Initialize renderer
	/// </summary>
	public virtual void Initialize(ApplicationWindow inWindow)
	{
		// Store window
		mWindow = inWindow;
		mWindow.SetWindowResizeListener(() => { OnWindowResize(); });
	}

	/// <summary>
	/// Access to the compute interface
	/// </summary>
	public abstract ComputeSystem GetComputeSystem();

	/// <summary>
	/// Start / end drawing a frame
	/// </summary>
	public virtual bool BeginFrame(in CameraState inCamera, float inWorldScale)
	{
		// Mark that we're in the frame
		JPH.Assert(!mInFrame);
		mInFrame = true;

		// Store state
		mCameraState = inCamera;

		// Light properties
		Vec3 light_pos = inWorldScale * new Vec3(250, 250, 250);
		Vec3 light_tgt = Vec3.sZero();
		Vec3 light_up = new Vec3(0, 1, 0);
		Vec3 light_fwd = (light_tgt - light_pos).Normalized();
		float light_fov = DegreesToRadians(20.0f);
		float light_near = 1.0f;

		// Camera properties
		Vec3 cam_pos = (Vec3)(inCamera.mPos - mBaseOffset);
		float camera_fovy = inCamera.mFOVY;
		float camera_aspect = (float)mWindow.GetWindowWidth() / mWindow.GetWindowHeight();
		float camera_fovx = 2.0f * ATan(camera_aspect * Tan(0.5f * camera_fovy));
		float camera_near = 0.01f * inWorldScale;

		// Calculate camera frustum
		mCameraFrustum = new Frustum(cam_pos, inCamera.mForward, inCamera.mUp, camera_fovx, camera_fovy, camera_near);

		// Calculate light frustum
		mLightFrustum = new Frustum(light_pos, light_fwd, light_up, light_fov, light_fov, light_near);

		// Camera projection and view
		mVSBuffer.mProjection = sPerspectiveInfiniteReverseZ(camera_fovy, camera_aspect, camera_near, mPerspectiveYSign);
		Vec3 tgt = cam_pos + inCamera.mForward;
		mVSBuffer.mView = Mat44.sLookAt(cam_pos, tgt, inCamera.mUp);

		// Light projection and view
		mVSBuffer.mLightProjection = sPerspectiveInfiniteReverseZ(light_fov, 1.0f, light_near, mPerspectiveYSign);
		mVSBuffer.mLightView = Mat44.sLookAt(light_pos, light_tgt, light_up);

		// Camera ortho projection and view (in UI coordinates)
		float ortho_sx = 2.0f * mUIScale / mWindow.GetWindowWidth();
		float ortho_sy = 2.0f * mUIScale / mWindow.GetWindowHeight();
		mVSBufferOrtho.mProjection = new Mat44(new Vec4(ortho_sx, 0.0f, 0.0f, 0.0f), new Vec4(0.0f, -mPerspectiveYSign * ortho_sy, 0.0f, 0.0f), new Vec4(0.0f, 0.0f, -1.0f, 0.0f), new Vec4(-1.0f, mPerspectiveYSign * 1.0f, 0.0f, 1.0f));
		mVSBufferOrtho.mView = Mat44.sIdentity();

		// Light projection and view are unused in ortho mode
		mVSBufferOrtho.mLightView = Mat44.sIdentity();
		mVSBufferOrtho.mLightProjection = Mat44.sIdentity();

		// Set constants for pixel shader
		mPSBuffer.mCameraPos = new Vec4(cam_pos, 0);
		mPSBuffer.mLightPos = new Vec4(light_pos, 0);

		return true;
	}

	public abstract void EndShadowPass();

	public virtual void EndFrame()
	{
		// Mark that we're no longer in the frame
		JPH.Assert(mInFrame);
		mInFrame = false;
	}

	/// <summary>
	/// Switch between orthographic and 3D projection mode
	/// </summary>
	public abstract void SetProjectionMode();

	public abstract void SetOrthoMode();

	/// <summary>
	/// Create texture from an image surface
	/// </summary>
	public abstract Texture CreateTexture(Surface inSurface);

	/// <summary>
	/// Compile a vertex shader
	/// </summary>
	public abstract VertexShader CreateVertexShader(string inName);

	/// <summary>
	/// Compile a pixel shader
	/// </summary>
	public abstract PixelShader CreatePixelShader(string inName);

	/// <summary>
	/// Create pipeline state object that defines the complete state of how primitives should be rendered
	/// </summary>
	public abstract PipelineState CreatePipelineState(VertexShader inVertexShader, ReadOnlySpan<PipelineState.EInputDescription> inInputDescription, PixelShader inPixelShader, PipelineState.EDrawPass inDrawPass, PipelineState.EFillMode inFillMode, PipelineState.ETopology inTopology, PipelineState.EDepthTest inDepthTest, PipelineState.EBlendMode inBlendMode, PipelineState.ECullMode inCullMode);

	/// <summary>
	/// Create a render primitive
	/// </summary>
	public abstract RenderPrimitive CreateRenderPrimitive(PipelineState.ETopology inType);

	/// <summary>
	/// Create render instances object to allow drawing batches of objects
	/// </summary>
	public abstract RenderInstances CreateRenderInstances();

	/// <summary>
	/// Get the shadow map texture
	/// </summary>
	public abstract Texture GetShadowMap();

	/// <summary>
	/// Get the camera state / frustum (only valid between BeginFrame() / EndFrame())
	/// </summary>
	public ref readonly CameraState GetCameraState()
	{
		JPH.Assert(mInFrame);
		return ref mCameraState;
	}

	public ref readonly Frustum GetCameraFrustum()
	{
		JPH.Assert(mInFrame);
		return ref mCameraFrustum;
	}

	/// <summary>
	/// Offset relative to which the world is rendered, helps avoiding rendering artifacts at big distances
	/// </summary>
	public RVec3 GetBaseOffset()
	{
		return mBaseOffset;
	}

	public void SetBaseOffset(RVec3 inOffset)
	{
		mBaseOffset = inOffset;
	}

	/// <summary>
	/// Get the light frustum (only valid between BeginFrame() / EndFrame())
	/// </summary>
	public ref readonly Frustum GetLightFrustum()
	{
		JPH.Assert(mInFrame);
		return ref mLightFrustum;
	}

	/// <summary>
	/// How many frames our pipeline is
	/// </summary>
	public const uint cFrameCount = 2;

	/// <summary>
	/// Size of the shadow map will be cShadowMapSize x cShadowMapSize pixels
	/// </summary>
	public const uint cShadowMapSize = 4096;

	/// <summary>
	/// Which frame is currently rendering (to keep track of which buffers are free to overwrite)
	/// </summary>
	public uint GetCurrentFrameIndex()
	{
		JPH.Assert(mInFrame);
		return mFrameIndex;
	}

	/// <summary>
	/// Get the window we're rendering to
	/// </summary>
	public ApplicationWindow? GetWindow()
	{
		return mWindow;
	}

	/// <summary>
	/// Scale factor for the UI. All 2D (ortho mode) rendering is done in UI coordinates, which are window pixels divided by this scale.
	/// </summary>
	public void SetUIScale(float inScale)
	{
		JPH.Assert(inScale > 0.0f);
		mUIScale = inScale;
	}

	public float GetUIScale()
	{
		return mUIScale;
	}

	/// <summary>
	/// Size of the window in UI coordinates
	/// </summary>
	public int GetUIWidth()
	{
		return (int)((float)mWindow.GetWindowWidth() / mUIScale);
	}

	public int GetUIHeight()
	{
		return (int)((float)mWindow.GetWindowHeight() / mUIScale);
	}

	/// <summary>
	/// Callback when the window resizes and the back buffer needs to be adjusted
	/// </summary>
	public abstract void OnWindowResize();

	/// <summary>
	/// Create a platform specific Renderer instance
	/// </summary>
	// static Renderer * sCreate();

	protected struct VertexShaderConstantBuffer
	{
		public Mat44 mView;
		public Mat44 mProjection;
		public Mat44 mLightView;
		public Mat44 mLightProjection;
	}

	protected struct PixelShaderConstantBuffer
	{
		public Vec4 mCameraPos;
		public Vec4 mLightPos;
	}

	/// <summary>
	/// The window we're rendering to
	/// </summary>
	protected ApplicationWindow? mWindow = null;

	/// <summary>
	/// Sign for the Y coordinate in the projection matrix (1 for DX, -1 for Vulkan)
	/// </summary>
	protected float mPerspectiveYSign = 1.0f;

	/// <summary>
	/// Scale factor for the UI
	/// </summary>
	protected float mUIScale = 1.0f;

	/// <summary>
	/// If we're within a BeginFrame() / EndFrame() pair
	/// </summary>
	protected bool mInFrame = false;

	protected CameraState mCameraState;

	/// <summary>
	/// Offset to subtract from the camera position to deal with large worlds
	/// </summary>
	protected RVec3 mBaseOffset = RVec3.sZero();

	protected Frustum mCameraFrustum;

	protected Frustum mLightFrustum;

	/// <summary>
	/// Current frame index (0 or 1)
	/// </summary>
	protected uint mFrameIndex = 0;

	protected VertexShaderConstantBuffer mVSBuffer;

	protected VertexShaderConstantBuffer mVSBufferOrtho;

	protected PixelShaderConstantBuffer mPSBuffer;

	private static Mat44 sPerspectiveInfiniteReverseZ(float inFovY, float inAspect, float inNear, float inYSign)
	{
		float height = 1.0f / Tan(0.5f * inFovY);
		float width = height / inAspect;

		return new Mat44(new Vec4(width, 0.0f, 0.0f, 0.0f), new Vec4(0.0f, inYSign * height, 0.0f, 0.0f), new Vec4(0.0f, 0.0f, 0.0f, -1.0f), new Vec4(0.0f, 0.0f, inNear, 0.0f));
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// extern Renderer *CreateRendererVK();

public class Application : IDisposable
{
	/// <summary>
	/// Camera state
	/// </summary>
	private CameraState mLocalCamera = new CameraState();
	private CameraState mWorldCamera = new CameraState();

	/// <summary>
	/// Debug renderer module
	/// </summary>
	protected DebugRenderer mDebugRenderer;

	/// <summary>
	/// Main window
	/// </summary>
	protected ApplicationWindow mWindow;

	/// <summary>
	/// Render module
	/// </summary>
	protected Renderer mRenderer;

	/// <summary>
	/// Default font
	/// </summary>
	protected Font mFont;

	/// <summary>
	/// Input
	/// </summary>
	protected Keyboard mKeyboard;
	protected Mouse mMouse;

	/// <summary>
	/// Menu
	/// </summary>
	protected UIManager mUI;

	protected DebugUI mDebugUI;

	/// <summary>
	/// A string that is shown on screen to indicate the status of the application
	/// </summary>
	protected string mStatusString = "";

	/// <summary>
	/// Constructor
	/// </summary>
	public Application(string inApplicationName, string inCommandLine)
	{
		mDebugRenderer = null;
		mRenderer = null;
		mKeyboard = null;
		mMouse = null;
		mUI = null;
		mDebugUI = default;

		// Register trace implementation
		Trace = TraceImpl;

#if JPH_ENABLE_ASSERTS
		// Register assert failed handler
		AssertFailed = (string inExpression, string inMessage, string inFile, uint inLine) =>
		{
			Trace(string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{inFile} ({inLine}): Assert Failed: {(inMessage != null ? inMessage : inExpression)}"));
			return true;
		};
#endif // JPH_ENABLE_ASSERTS

		// Create factory
		Factory.Instance = new Factory();

		// Register physics types with the factory
		RegisterTypes();

		// Explode command line into separate arguments
		List<string> args = new List<string>();
		StringToVector(ToLower(inCommandLine), ref args, " ");

		{
			// Disable allocation checking
			var dcmh = new DisableCustomMemoryHook();

			// Create window
			mWindow = new ApplicationWindowSilk();
			mWindow.Initialize(inApplicationName);

			// Create renderer
			if (args.IndexOf("-vulkan") != -1)
				mRenderer = CreateRendererVK();
			else
				mRenderer = Renderer.sCreate();
			mRenderer.Initialize(mWindow);

			// Set the UI scale
			float ui_scale = cDefaultUIScale;
			foreach (string arg in args)
				if (arg.StartsWith("-uiscale=", StringComparison.Ordinal))
					ui_scale = Math.Max(0.1f, (float)sAtof(arg.Substring(9)));
			mRenderer.SetUIScale(ui_scale);

			// Create font (rasterize it at the resolution at which it will be displayed)
			Font font = new Font(mRenderer);
			font.Create("Roboto-Regular", 24, ui_scale);
			mFont = font;

			// Init debug renderer
			mDebugRenderer = new DebugRendererImp(mRenderer, mFont);

			// Init keyboard
			mKeyboard = new KeyboardSilk();
			mKeyboard.Initialize(mWindow);

			// Init mouse
			mMouse = new MouseSilk();
			mMouse.Initialize(mWindow);

			// Init UI
			mUI = new UIManager(mRenderer);
			mUI.SetVisible(false);

			// Init debug UI
			mDebugUI = new DebugUI(mUI, mFont);
		}

		// Get initial time
		mLastUpdateTime = System.Diagnostics.Stopwatch.GetTimestamp();
	}

	// Destructor
	public virtual void Dispose()
	{
		{
			// Disable allocation checking
			var dcmh = new DisableCustomMemoryHook();

			// delete mDebugUI (struct, nothing to release)
			mUI?.Dispose();
			// mMouse, mKeyboard, mDebugRenderer have no unmanaged resources and are released by the garbage collector
			mFont = null;
			mRenderer?.Dispose();
			// mWindow has no unmanaged resources and is released by the garbage collector
		}

		// Unregisters all types with the factory and cleans up the default material
		UnregisterTypes();

		Factory.Instance = null;
	}

	/// <summary>
	/// atof: reads a leading number (whitespace, sign, digits, fraction, exponent) and gives 0 when there is none
	/// </summary>
	private static double sAtof(string inText)
	{
		int i = 0, n = inText.Length;
		while (i < n && char.IsWhiteSpace(inText[i]))
			++i;
		int start = i;
		if (i < n && (inText[i] == '+' || inText[i] == '-'))
			++i;
		int digits = 0;
		while (i < n && inText[i] >= '0' && inText[i] <= '9')
		{
			++i;
			++digits;
		}
		if (i < n && inText[i] == '.')
		{
			++i;
			while (i < n && inText[i] >= '0' && inText[i] <= '9')
			{
				++i;
				++digits;
			}
		}
		if (digits == 0)
			return 0.0;
		if (i < n && (inText[i] == 'e' || inText[i] == 'E'))
		{
			int j = i + 1;
			if (j < n && (inText[j] == '+' || inText[j] == '-'))
				++j;
			if (j < n && inText[j] >= '0' && inText[j] <= '9')
			{
				while (j < n && inText[j] >= '0' && inText[j] <= '9')
					++j;
				i = j;
			}
		}
		return double.TryParse(inText.AsSpan(start, i - start), System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double result) ? result : 0.0;
	}

	/// <summary>
	/// Create a single string command line
	/// </summary>
	public static string sCreateCommandLine(Span<string> inArgV)
	{
		string command_line = "";
		for (int i = 0; i < inArgV.Length; ++i)
		{
			if (i > 0)
				command_line += " ";
			command_line += inArgV[i];
		}
		return command_line;
	}

	/// <summary>
	/// Enter the main loop
	/// </summary>
	public void Run()
	{
		// Set initial camera position
		ResetCamera();

		// Enter the main loop
		mWindow.MainLoop(() => RenderFrame());
	}

	/// <summary>
	/// Update the application
	/// </summary>
	protected virtual bool UpdateFrame(float inDeltaTime)
	{
		return false;
	}

	/// <summary>
	/// Pause / unpause the simulation
	/// </summary>
	protected void Pause(bool inPaused)
	{
		mIsPaused = inPaused;
	}

	protected bool IsPaused()
	{
		return mIsPaused;
	}

	/// <summary>
	/// Programmatically single step the simulation
	/// </summary>
	protected void SingleStep()
	{
		mIsPaused = true;
		mSingleStep = true;
	}

	/// <summary>
	/// Set the frequency at which we want to render frames
	/// </summary>
	protected void SetRenderFrequency(float inFrequency)
	{
		mRequestedDeltaTime = 1.0f / inFrequency;
	}

	/// <summary>
	/// Will restore camera position to that returned by GetInitialCamera
	/// </summary>
	protected void ResetCamera()
	{
		// Get local space camera state
		mLocalCamera = new CameraState();
		GetInitialCamera(ref mLocalCamera);

		// Convert to world space
		float heading, pitch;
		GetCameraLocalHeadingAndPitch(out heading, out pitch);
		ConvertCameraLocalToWorld(heading, pitch);
	}

	/// <summary>
	/// Override to specify the initial camera state (local to GetCameraPivot)
	/// </summary>
	protected virtual void GetInitialCamera(ref CameraState ioState)
	{
	}

	/// <summary>
	/// Override to specify a camera pivot point and orientation (world space)
	/// </summary>
	protected virtual RMat44 GetCameraPivot(float inCameraHeading, float inCameraPitch)
	{
		return RMat44.Identity();
	}

	/// <summary>
	/// Get scale factor for this world, used to boost camera speed and to scale detail of the shadows
	/// </summary>
	protected virtual float GetWorldScale()
	{
		return 1.0f;
	}

	/// <summary>
	/// Get current state of the camera (world space)
	/// </summary>
	protected ref readonly CameraState GetCamera()
	{
		return ref mWorldCamera;
	}

	/// <summary>
	/// Clear debug lines / triangles / texts that have been accumulated
	/// </summary>
	protected void ClearDebugRenderer()
	{
		((DebugRendererImp)mDebugRenderer).Clear();

		mDebugRendererCleared = true;
	}

	/// <summary>
	/// Render a frame
	/// </summary>
	private bool RenderFrame()
	{
		// Get new input
		mKeyboard.Poll();
		mMouse.Poll();

		// Handle keyboard input
		for (EKey key = mKeyboard.GetFirstKey(); key != EKey.Invalid; key = mKeyboard.GetNextKey())
			switch (key)
			{
			case EKey.P:
				mIsPaused = !mIsPaused;
				break;

			case EKey.O:
				mSingleStep = true;
				break;

			case EKey.T:
				// Dump timing info to file
				break;

			case EKey.Escape:
				mDebugUI.ToggleVisibility();
				break;
			}

		// Calculate delta time
		long time = System.Diagnostics.Stopwatch.GetTimestamp();
		TimeSpan delta = System.Diagnostics.Stopwatch.GetElapsedTime(mLastUpdateTime, time);
		mLastUpdateTime = time;
		float clock_delta_time = 1.0e-6f * (delta.Ticks / 10);
		float world_delta_time = 0.0f;
		if (mRequestedDeltaTime <= 0.0f)
		{
			// If no fixed frequency update is requested, update with variable time step
			world_delta_time = !mIsPaused || mSingleStep ? clock_delta_time : 0.0f;
			mResidualDeltaTime = 0.0f;
		}
		else
		{
			// Else use fixed time steps
			if (mSingleStep)
			{
				// Single step
				world_delta_time = mRequestedDeltaTime;
			}
			else if (!mIsPaused)
			{
				// Calculate how much time has passed since the last render
				world_delta_time = clock_delta_time + mResidualDeltaTime;
				if (world_delta_time < mRequestedDeltaTime)
				{
					// Too soon, set the residual time and don't update
					mResidualDeltaTime = world_delta_time;
					world_delta_time = 0.0f;
				}
				else
				{
					// Update and clamp the residual time to a full update to avoid spiral of death
					mResidualDeltaTime = Math.Min(mRequestedDeltaTime, world_delta_time - mRequestedDeltaTime);
					world_delta_time = mRequestedDeltaTime;
				}
			}
		}
		mSingleStep = false;

		// Clear debug lines if we're going to step
		if (world_delta_time > 0.0f)
			ClearDebugRenderer();

		{
			if (!UpdateFrame(world_delta_time))
				return false;
		}

		// Draw coordinate axis
		if (mDebugRendererCleared)
			mDebugRenderer.DrawCoordinateSystem(RMat44.Identity());

		// For next frame: mark that we haven't cleared debug stuff
		mDebugRendererCleared = false;

		// Update the camera position
		if (!mUI.IsVisible())
			UpdateCamera(clock_delta_time);

		// Start rendering
		if (!mRenderer.BeginFrame(mWorldCamera, GetWorldScale()))
			return true;

		// Draw from light
		((DebugRendererImp)mDebugRenderer).DrawShadowPass();

		// Start drawing normally
		mRenderer.EndShadowPass();

		// Draw debug information
		((DebugRendererImp)mDebugRenderer).Draw();

		// Draw the frame rate counter
		DrawFPS(clock_delta_time);

		if (mUI.IsVisible())
		{
			// Send mouse input to UI (convert from window pixels to UI coordinates)
			float ui_scale = mRenderer.GetUIScale();
			int mouse_x = (int)((float)mMouse.GetX() / ui_scale);
			int mouse_y = (int)((float)mMouse.GetY() / ui_scale);
			bool left_pressed = mMouse.IsLeftPressed();
			if (left_pressed && !mLeftMousePressed)
				mUI.MouseDown(mouse_x, mouse_y);
			else if (!left_pressed && mLeftMousePressed)
				mUI.MouseUp(mouse_x, mouse_y);
			mLeftMousePressed = left_pressed;
			mUI.MouseMove(mouse_x, mouse_y);

			{
				// Disable allocation checking
				var dcmh = new DisableCustomMemoryHook();

				// Update and draw the menu
				mUI.Update(clock_delta_time);
				mUI.Draw();
			}
		}
		else
		{
			// Menu not visible, cancel any mouse operations
			mUI.MouseCancel();
		}

		// Show the frame
		mRenderer.EndFrame();

		// Notify of next frame

		return true;
	}

	/// <summary>
	/// Extract heading and pitch from the local space (relative to the camera pivot) camera forward
	/// </summary>
	private void GetCameraLocalHeadingAndPitch(out float outHeading, out float outPitch)
	{
		outHeading = ATan2(mLocalCamera.mForward.GetZ(), mLocalCamera.mForward.GetX());
		outPitch = ATan2(mLocalCamera.mForward.GetY(), new Vec3(mLocalCamera.mForward.GetX(), 0, mLocalCamera.mForward.GetZ()).Length());
	}

	/// <summary>
	/// Convert local space camera to world space camera
	/// </summary>
	private void ConvertCameraLocalToWorld(float inCameraHeading, float inCameraPitch)
	{
		// Convert local to world space using the camera pivot
		RMat44 pivot = GetCameraPivot(inCameraHeading, inCameraPitch);
		mWorldCamera = mLocalCamera;
		mWorldCamera.mPos = pivot * mLocalCamera.mPos;
		mWorldCamera.mForward = pivot.Multiply3x3(mLocalCamera.mForward);
		mWorldCamera.mUp = pivot.Multiply3x3(mLocalCamera.mUp);
	}

	/// <summary>
	/// Update the local and world space camera transform
	/// </summary>
	private void UpdateCamera(float inDeltaTime)
	{
		// Determine speed
		float speed = 20.0f * GetWorldScale() * inDeltaTime;
		bool shift = mKeyboard.IsKeyPressed(EKey.LShift) || mKeyboard.IsKeyPressed(EKey.RShift);
		bool control = mKeyboard.IsKeyPressed(EKey.LControl) || mKeyboard.IsKeyPressed(EKey.RControl);
		bool alt = mKeyboard.IsKeyPressed(EKey.LAlt) || mKeyboard.IsKeyPressed(EKey.RAlt);
		if (shift)
			speed *= 10.0f;
		else if (control)
			speed /= 25.0f;
		else if (alt)
			speed = 0.0f;

		// Position
		Vec3 right = mLocalCamera.mForward.Cross(mLocalCamera.mUp);
		if (mKeyboard.IsKeyPressed(EKey.A))
			mLocalCamera.mPos -= speed * right;
		if (mKeyboard.IsKeyPressed(EKey.D))
			mLocalCamera.mPos += speed * right;
		if (mKeyboard.IsKeyPressed(EKey.W))
			mLocalCamera.mPos += speed * mLocalCamera.mForward;
		if (mKeyboard.IsKeyPressed(EKey.S))
			mLocalCamera.mPos -= speed * mLocalCamera.mForward;

		// Two finger drag on a touch screen: The scene follows the fingers (dragging down pulls the scene towards you so moves forward, dragging right moves left)
		float pan_scale = cTouchPanDistance * GetWorldScale();
		mLocalCamera.mPos += pan_scale * (mMouse.GetPanDY() * mLocalCamera.mForward - mMouse.GetPanDX() * right);

		// Forward
		float heading, pitch;
		GetCameraLocalHeadingAndPitch(out heading, out pitch);
		heading += DegreesToRadians(mMouse.GetDX() * 0.5f);
		pitch = Clamp(pitch - DegreesToRadians(mMouse.GetDY() * 0.5f), -0.49f * JPH_PI, 0.49f * JPH_PI);
		mLocalCamera.mForward = new Vec3(Cos(pitch) * Cos(heading), Sin(pitch), Cos(pitch) * Sin(heading));

		// Convert to world space
		ConvertCameraLocalToWorld(heading, pitch);
	}

	/// <summary>
	/// Draw the frame rate counter
	/// </summary>
	private void DrawFPS(float inDeltaTime)
	{
		// Don't divide by zero
		if (inDeltaTime <= 0.0f)
			return;

		// Switch tho ortho mode
		mRenderer.SetOrthoMode();

		// Update stats
		mTotalDeltaTime += inDeltaTime;
		mNumFrames++;
		if (mNumFrames > 10)
		{
			mFPS = mNumFrames / mTotalDeltaTime;
			mNumFrames = 0;
			mTotalDeltaTime = 0.0f;
		}

		// Create string
		string fps = string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{(double)mFPS:F1}");

		// Get size of text on screen
		Float2 text_size = mFont.MeasureText(fps);
		int text_w = (int)(text_size.x * mFont.GetCharHeight());
		int text_h = (int)(text_size.y * mFont.GetCharHeight());

		// Draw FPS counter
		int x = (mRenderer.GetUIWidth() - text_w) / 2 - 20;
		int y = 10;
		mUI.DrawQuad(x - 5, y - 3, text_w + 10, text_h + 6, new UITexturedQuad(), new Color(0, 0, 0, 128));
		mUI.DrawText(x, y, fps, mFont);

		// Draw status string
		if (mStatusString.Length != 0)
			mUI.DrawText(5, 5, mStatusString, mFont);

		// Draw paused string if the app is paused
		if (mIsPaused)
		{
			string paused_str = "P: Unpause, ESC: Menu";
			Float2 pause_size = mFont.MeasureText(paused_str);
			mUI.DrawText(mRenderer.GetUIWidth() - 5 - (int)(pause_size.x * mFont.GetCharHeight()), 5, paused_str, mFont);
		}

		// Restore state
		mRenderer.SetProjectionMode();
	}

	private long mLastUpdateTime;
	private bool mIsPaused = false;
	private bool mSingleStep = false;
	private bool mDebugRendererCleared = true;
	private bool mLeftMousePressed = false;
	private float mFPS = 0.0f;
	private float mRequestedDeltaTime = 0.0f;
	private float mResidualDeltaTime = 0.0f;
	private float mTotalDeltaTime = 0.0f;
	private int mNumFrames = 0;

	// Default scale factor for the UI, can be overridden with the -uiscale=<scale> command line option
	private const float cDefaultUIScale = 1.0f;

	// Distance that the camera moves per point / density independent pixel that two fingers are dragged over a touch screen (before applying the world scale)
	private const float cTouchPanDistance = 0.05f;
}

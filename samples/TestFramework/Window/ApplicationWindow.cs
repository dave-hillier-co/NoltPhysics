// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Responsible for opening the main window
public abstract class ApplicationWindow
{
	// Destructor

	/// <summary>
	/// Initialize the window
	/// </summary>
	public abstract void Initialize(string inTitle);

	/// <summary>
	/// Get window size
	/// </summary>
	public int GetWindowWidth() { return mWindowWidth; }
	public int GetWindowHeight() { return mWindowHeight; }

	/// <summary>
	/// Set callback when the window resizes
	/// </summary>
	public delegate void WindowResizeListener();
	public void SetWindowResizeListener(WindowResizeListener inListener) { mWindowResizeListener = inListener; }

	/// <summary>
	/// Enter the main loop and keep rendering frames until the window is closed
	/// </summary>
	public delegate bool RenderCallback();
	public abstract void MainLoop(RenderCallback inRenderCallback);

	/// <summary>
	/// Function that will trigger the callback
	/// </summary>
	public void OnWindowResized(int inWidth, int inHeight)
	{
		mWindowWidth = inWidth;
		mWindowHeight = inHeight;
		if (mWindowResizeListener != null)
		{
			mWindowResizeListener();
		}
	}

	protected int mWindowWidth = 1920;
	protected int mWindowHeight = 1080;
	protected WindowResizeListener mWindowResizeListener;
}

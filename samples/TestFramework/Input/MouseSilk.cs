// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Port: written by hand (dispositions: TestFramework/Input/MacOS/MouseMacOS). The same accumulate-then-poll scheme as MouseMacOS,
// fed by Silk.NET.Input. Positions are in framebuffer pixels, like the source's backing coordinates; deltas are in window
// coordinates, like the GameController deltas. While the cursor is hidden it is captured (raw mode), so deltas keep coming at the
// edge of the screen, as the source's relative mouse input does.

using System.Numerics;
using Silk.NET.Input;

namespace Nolt;

/// <summary>Mouse interface class, keeps track of the mouse button state and of the absolute and relative movements of the mouse.</summary>
public class MouseSilk : Mouse
{
	private const int cNumButtons = 3;					///< Left, right, middle

	/// <summary>Initialization / shutdown</summary>
	public override bool Initialize(ApplicationWindow inWindow)
	{
		mWindow = (ApplicationWindowSilk)inWindow;
		foreach (IMouse mouse in mWindow.GetInput().Mice)
		{
			mouse.MouseMove += OnMouseMove;
			mouse.MouseDown += OnMouseDown;
			mouse.MouseUp += OnMouseUp;
			mouse.Scroll += OnScroll;
			mLastPosition = mouse.Position;
		}
		return true;
	}

	public override void Shutdown()
	{
		if (mWindow != null)
		{
			foreach (IMouse mouse in mWindow.GetInput().Mice)
			{
				mouse.MouseMove -= OnMouseMove;
				mouse.MouseDown -= OnMouseDown;
				mouse.MouseUp -= OnMouseUp;
				mouse.Scroll -= OnScroll;
			}
			mWindow = null;
		}
	}

	/// <summary>Update the mouse state</summary>
	public override void Poll()
	{
		mDeltaX = mDeltaXAcc;
		mDeltaY = mDeltaYAcc;
		mDeltaXAcc = 0;
		mDeltaYAcc = 0;

		mPanX = mPanXAcc;
		mPanY = mPanYAcc;
		mPanXAcc = 0.0f;
		mPanYAcc = 0.0f;

		// A button counts as pressed if it is currently pressed or if it was pressed since the last poll
		for (int i = 0; i < cNumButtons; ++i)
		{
			mButtonPressed[i] = mButtonDown[i] || mButtonPressedLatched[i];
			mButtonPressedLatched[i] = false;
		}
	}

	public override int GetX() => mX;
	public override int GetY() => mY;
	public override int GetDX() => mDeltaX;
	public override int GetDY() => mDeltaY;

	public override bool IsLeftPressed() => mButtonPressed[0];
	public override bool IsRightPressed() => mButtonPressed[1];
	public override bool IsMiddlePressed() => mButtonPressed[2];

	public override float GetPanDX() => mPanX;
	public override float GetPanDY() => mPanY;

	public override void HideCursor()
	{
		foreach (IMouse mouse in mWindow.GetInput().Mice)
			mouse.Cursor.CursorMode = CursorMode.Raw;
	}

	public override void ShowCursor()
	{
		foreach (IMouse mouse in mWindow.GetInput().Mice)
			mouse.Cursor.CursorMode = CursorMode.Normal;
	}

	private void OnMouseMove(IMouse inMouse, Vector2 inPosition)
	{
		float scale = mWindow.GetContentScale();
		mX = (int)(inPosition.X * scale);
		mY = (int)(inPosition.Y * scale);

		Vector2 delta = inPosition - mLastPosition;
		mLastPosition = inPosition;
		mDeltaXAcc += (int)delta.X;
		mDeltaYAcc += (int)delta.Y;
	}

	private void OnMouseDown(IMouse inMouse, MouseButton inButton) => OnButton(inButton, true);

	private void OnMouseUp(IMouse inMouse, MouseButton inButton) => OnButton(inButton, false);

	private void OnScroll(IMouse inMouse, ScrollWheel inWheel)
	{
		// The source reports two finger drags on a trackpad as a pan
		mPanXAcc += inWheel.X;
		mPanYAcc += inWheel.Y;
	}

	private void OnButton(MouseButton inButton, bool inPressed)
	{
		int index = inButton switch { MouseButton.Left => 0, MouseButton.Right => 1, MouseButton.Middle => 2, _ => -1 };
		if (index < 0)
			return;
		mButtonDown[index] = inPressed;
		mButtonPressedLatched[index] |= inPressed;
	}

	private ApplicationWindowSilk mWindow;

	private Vector2 mLastPosition;
	private int mX = 0;
	private int mY = 0;
	private int mDeltaX = 0;
	private int mDeltaY = 0;
	private int mDeltaXAcc = 0;
	private int mDeltaYAcc = 0;

	private float mPanX = 0.0f;
	private float mPanY = 0.0f;
	private float mPanXAcc = 0.0f;
	private float mPanYAcc = 0.0f;

	private readonly bool[] mButtonPressed = new bool[cNumButtons];
	private readonly bool[] mButtonDown = new bool[cNumButtons];
	private readonly bool[] mButtonPressedLatched = new bool[cNumButtons];
}

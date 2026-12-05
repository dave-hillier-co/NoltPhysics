// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class ApplicationWindow;

/// <summary>
/// Mouse interface class, keeps track of the mouse button state and of the absolute and relative movements of the mouse.
/// </summary>
public abstract class Mouse
{
	// Constructor: Mouse() = default, omitted for a class

	/// <summary>
	/// Initialization / shutdown
	/// </summary>
	public abstract bool Initialize(ApplicationWindow inWindow);
	public abstract void Shutdown();

	/// <summary>
	/// Update the mouse state
	/// </summary>
	public abstract void Poll();

	public abstract int GetX();
	public abstract int GetY();
	public abstract int GetDX();
	public abstract int GetDY();

	public abstract bool IsLeftPressed();
	public abstract bool IsRightPressed();
	public abstract bool IsMiddlePressed();

	/// <summary>
	/// Distance that a two finger drag on a touch screen moved since the last poll (in points / density independent pixels), used to move the camera
	/// </summary>
	public virtual float GetPanDX() { return 0.0f; }
	public virtual float GetPanDY() { return 0.0f; }

	public abstract void HideCursor();
	public abstract void ShowCursor();
}

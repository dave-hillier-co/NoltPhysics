// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public enum EUIEvent
{
	EVENT_BUTTON_DOWN,
	EVENT_MENU_DEACTIVATED,
}

public static partial class TestFrameworkGlobals
{
	public const EUIEvent EVENT_BUTTON_DOWN = EUIEvent.EVENT_BUTTON_DOWN;
	public const EUIEvent EVENT_MENU_DEACTIVATED = EUIEvent.EVENT_MENU_DEACTIVATED;
}

// class UIElement;

/// <summary>
/// Callback class for handling events from UI elements
/// </summary>
public abstract class UIEventListener
{
	// Destructor

	/// <summary>
	/// Handle an UI event, function should return true if event was handled
	/// </summary>
	public abstract bool HandleUIEvent(EUIEvent inEvent, UIElement inSender);
}

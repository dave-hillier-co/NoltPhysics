// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class UIElement;

/// <summary>
/// Base class for UI element animations
/// </summary>
public class UIAnimation
{
	// Destructor
	// virtual ~UIAnimation() = default;

	/// <summary>
	/// @name Interface
	/// </summary>
	public virtual void Init(UIElement inElement) { }

	/// <summary>
	/// Returns false when done
	/// </summary>
	public virtual bool Update(UIElement inElement, float inDeltaTime) { return true; }

	public virtual void Exit(UIElement inElement) { }
}

// using UIAnimationVector = Array<UIAnimation *>;

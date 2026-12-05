// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Layout class that will automatically layout child elements vertically, stacking them
/// </summary>
public class UIVerticalStack : UIElement
{
	/// <summary>
	/// Calculate auto layout
	/// </summary>
	public override void AutoLayout()
	{
		base.AutoLayout();

		mHeight.Set(0, PIXELS);
		foreach (UIElement e in mChildren)
			if (e.IsVisible() || mPlaceInvisibleChildren)
			{
				e.SetRelativeY(GetHeight());
				mHeight.Set(GetHeight() + e.GetHeight() + e.GetPaddingBottom() + mDeltaY, PIXELS);
			}
	}

	private int					mDeltaY = 0;
	private bool				mPlaceInvisibleChildren = false;
}

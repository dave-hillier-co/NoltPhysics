// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Button with a background image and text on it
/// </summary>
public class UIButton : UITextButton
{
	/// <summary>
	/// Cloning / copying
	/// </summary>
	public override void CopyTo(UIElement ioElement)
	{
		base.CopyTo(ioElement);

		UIButton element = (UIButton)ioElement;
		element.mUpQuad = mUpQuad;
		element.mUpColor = mUpColor;
		element.mDownQuad = mDownQuad;
		element.mDownColor = mDownColor;
		element.mSelectedQuad = mSelectedQuad;
		element.mSelectedColor = mSelectedColor;
		element.mDisabledQuad = mDisabledQuad;
		element.mDisabledColor = mDisabledColor;
	}

	/// <summary>
	/// Draw element
	/// </summary>
	public override void Draw()
	{
		if (mUpQuad.mTexture != null)
		{
			int x = GetX(), y = GetY();
			ref readonly UITexturedQuad q = ref IsDisabled() ? ref mDisabledQuad : ref (mPressed ? ref mDownQuad : ref (mIsHighlighted ? ref mHighlightQuad : ref mUpQuad));
			Color c = IsDisabled() ? mDisabledColor : (mPressed ? mDownColor : (mIsHighlighted ? mHighlightColor : mUpColor));
			int ew = GetWidth();
			int eh = GetHeight();

			if (!q.HasInnerPart())
			{
				// Center image in button if it is smaller than the button
				int w = (q.mWidth < ew ? q.mWidth : ew);
				int h = (q.mHeight < eh ? q.mHeight : eh);
				int x2 = x + (ew - w) / 2;
				int y2 = y + (eh - h) / 2;
				GetManager().DrawQuad(x2, y2, w, h, q, c);
			}
			else
			{
				// This is a scale-9 quad, it will scale itself
				GetManager().DrawQuad(x, y, ew, eh, q, c);
			}

			// Draw selected quad
			if (mIsSelected)
				GetManager().DrawQuad(x, y, ew, eh, mSelectedQuad, mSelectedColor);
		}

		DrawCustom();

		// Skip direct base classes, we modify text color
		DrawUIElement();
	}

	/// <summary>
	/// Set quad
	/// </summary>
	public void SetButtonQuad(in UITexturedQuad inQuad)
	{
		mUpQuad = inQuad;
		mDownQuad = inQuad;
		mHighlightQuad = inQuad;
		mDisabledQuad = inQuad;

		if (GetWidth() <= 0)
			SetWidth(inQuad.mWidth);
		if (GetHeight() <= 0)
			SetHeight(inQuad.mHeight);
	}

	private UITexturedQuad mUpQuad = new UITexturedQuad();
	private Color mUpColor = new Color(220, 220, 220);
	private UITexturedQuad mDownQuad = new UITexturedQuad();
	private Color mDownColor = Color.sGrey;
	private UITexturedQuad mHighlightQuad = new UITexturedQuad();
	private Color mHighlightColor = Color.sWhite;
	private UITexturedQuad mSelectedQuad = new UITexturedQuad();
	private Color mSelectedColor = Color.sWhite;
	private UITexturedQuad mDisabledQuad = new UITexturedQuad();
	private Color mDisabledColor = Color.sGrey;
}

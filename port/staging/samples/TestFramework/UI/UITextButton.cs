// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Clickable text button
/// </summary>
public class UITextButton : UIStaticText
{
	public delegate void ClickAction();

	/// <summary>
	/// Properties
	/// </summary>
	public void SetDownColor(ColorArg inColor)
	{
		mDownTextColor = inColor;
	}

	public void SetHighlightColor(ColorArg inColor)
	{
		mHighlightTextColor = inColor;
	}

	public void SetSelectedColor(ColorArg inColor)
	{
		mSelectedTextColor = inColor;
	}

	public void SetRepeat(float inRepeatStartTime, float inRepeatTime)
	{
		mRepeatStartTime = inRepeatStartTime;
		mRepeatTime = inRepeatTime;
	}

	public void SetClickAction(ClickAction inAction)
	{
		mClickAction = inAction;
	}

	/// <summary>
	/// Cloning / copying
	/// </summary>
	public override void CopyTo(UIElement ioElement)
	{
		base.CopyTo(ioElement);

		UITextButton element = (UITextButton)ioElement;
		element.mDownTextColor = mDownTextColor;
		element.mHighlightTextColor = mHighlightTextColor;
		element.mSelectedTextColor = mSelectedTextColor;
		element.mRepeatStartTime = mRepeatStartTime;
		element.mRepeatTime = mRepeatTime;
		element.mClickAction = mClickAction;
	}

	/// <summary>
	/// Actions
	/// </summary>
	public override bool MouseDown(int inX, int inY)
	{
		if (base.MouseDown(inX, inY))
			return true;

		if (Contains(inX, inY))
		{
			mPressed = true;
			mIsRepeating = false;
			mRepeatTimeLeft = mRepeatStartTime;
			return true;
		}

		return false;
	}

	public override bool MouseUp(int inX, int inY)
	{
		if (base.MouseUp(inX, inY))
			return true;

		if (mPressed)
		{
			mPressed = false;

			if (!mIsRepeating && Contains(inX, inY))
			{
				HandleUIEvent(EVENT_BUTTON_DOWN, this);

				if (mClickAction != null)
					mClickAction();
			}
			return true;
		}

		return false;
	}

	public override bool MouseMove(int inX, int inY)
	{
		if (base.MouseMove(inX, inY))
			return true;

		return mPressed;
	}

	public override void MouseCancel()
	{
		base.MouseCancel();

		mPressed = false;
	}

	/// <summary>
	/// Update element
	/// </summary>
	public override void Update(float inDeltaTime)
	{
		base.Update(inDeltaTime);

		if (mPressed && mRepeatStartTime > 0)
		{
			// Check repeat
			mRepeatTimeLeft -= inDeltaTime;
			if (mRepeatTimeLeft <= 0.0f)
			{
				// We're repeating
				mIsRepeating = true;
				mRepeatTimeLeft = mRepeatTime;

				HandleUIEvent(EVENT_BUTTON_DOWN, this);

				if (mClickAction != null)
					mClickAction();
			}
		}
	}

	/// <summary>
	/// Draw element
	/// </summary>
	public override void Draw()
	{
		DrawCustom();

		// Skip direct base class, we modify the text color
		UIElementDraw();
	}

	/// <summary>
	/// Draw element custom
	/// </summary>
	protected void DrawCustom()
	{
		base.DrawCustom(IsDisabled() ? mDisabledTextColor : (mPressed ? mDownTextColor : (mIsHighlighted ? mHighlightTextColor : (mIsSelected ? mSelectedTextColor : mTextColor))));
	}

	/// <summary>
	/// Properties
	/// </summary>
	protected Color mDownTextColor = Color.sGrey;
	protected Color mHighlightTextColor = Color.sWhite;
	protected Color mSelectedTextColor = Color.sWhite;
	protected float mRepeatStartTime = -1.0f;
	protected float mRepeatTime = 0.5f;
	protected ClickAction mClickAction;

	/// <summary>
	/// State
	/// </summary>
	protected bool mPressed = false;
	protected bool mIsRepeating = false;
	protected float mRepeatTimeLeft = 0;
}

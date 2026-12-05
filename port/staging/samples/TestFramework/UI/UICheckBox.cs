// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Check box control that allows the user to select between true or false
/// </summary>
internal class UICheckBox : UIStaticText
{
	public enum EState
	{
		STATE_UNCHECKED,
		STATE_CHECKED
	}

	public const EState STATE_UNCHECKED = EState.STATE_UNCHECKED;
	public const EState STATE_CHECKED = EState.STATE_CHECKED;

	public delegate void ClickAction(EState inState);

	/// <summary>
	/// Properties
	/// </summary>
	public void SetState(EState inState)
	{
		mState = inState;
	}

	public EState GetState()
	{
		return mState;
	}

	public void SetClickAction(ClickAction inAction)
	{
		mClickAction = inAction;
	}

	public void SetUncheckedStateQuad(in UITexturedQuad inQuad)
	{
		mUncheckedState = inQuad;
	}

	public void SetCheckedStateQuad(in UITexturedQuad inQuad)
	{
		mCheckedState = inQuad;
	}

	/// <summary>
	/// When added to a parent
	/// </summary>
	public override void OnAdded()
	{
		mTextPadLeft = (mUncheckedState.mWidth < mCheckedState.mWidth ? mCheckedState.mWidth : mUncheckedState.mWidth) + mPaddingBetweenCheckboxAndText;
	}

	/// <summary>
	/// Cloning / copying
	/// </summary>
	public override void CopyTo(UIElement ioElement)
	{
		base.CopyTo(ioElement);

		UICheckBox element = (UICheckBox)ioElement;
		element.mDownTextColor = mDownTextColor;
		element.mHighlightTextColor = mHighlightTextColor;
		element.mPaddingBetweenCheckboxAndText = mPaddingBetweenCheckboxAndText;
		element.mState = mState;
		element.mUncheckedState = mUncheckedState;
		element.mCheckedState = mCheckedState;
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

			if (Contains(inX, inY))
			{
				mState = mState == STATE_CHECKED ? STATE_UNCHECKED : STATE_CHECKED;

				if (mClickAction != null)
					mClickAction(mState);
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
	/// Draw element
	/// </summary>
	public override void Draw()
	{
		Color color = IsDisabled() ? mDisabledTextColor : (mPressed ? mDownTextColor : (mIsHighlighted ? mHighlightTextColor : mTextColor));

		base.DrawCustom(color);

		if (mState == STATE_UNCHECKED)
			GetManager().DrawQuad(GetX(), GetY() + (GetHeight() - mUncheckedState.mHeight) / 2, mUncheckedState.mWidth, mUncheckedState.mHeight, mUncheckedState, color);
		else if (mState == STATE_CHECKED)
			GetManager().DrawQuad(GetX(), GetY() + (GetHeight() - mCheckedState.mHeight) / 2, mCheckedState.mWidth, mCheckedState.mHeight, mCheckedState, color);

		// Skip direct base class, we modify the text color
		DrawUIElement();
	}

	/// <summary>
	/// Properties
	/// </summary>
	protected Color mDownTextColor = Color.sGrey;
	protected Color mHighlightTextColor = Color.sWhite;
	protected int mPaddingBetweenCheckboxAndText = 8;
	protected ClickAction mClickAction;
	protected UITexturedQuad mUncheckedState = new UITexturedQuad();
	protected UITexturedQuad mCheckedState = new UITexturedQuad();

	/// <summary>
	/// State
	/// </summary>
	protected EState mState = STATE_UNCHECKED;
	protected bool mPressed = false;
}

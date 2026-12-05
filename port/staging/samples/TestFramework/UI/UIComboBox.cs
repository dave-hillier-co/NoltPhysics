// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Combo box with previous and next button
/// </summary>
internal class UIComboBox : UIElement
{
	public delegate void ItemChangedAction(int inItem);

	/// <summary>
	/// Properties
	/// </summary>
	public void SetItems(List<string> inItems) { mItems = new List<string>(inItems); }
	public void SetCurrentItem(int inItem) { mCurrentItem = inItem; }
	public void SetPreviousButton(UIButton inPreviousButton) { mPreviousButton = inPreviousButton; }
	public void SetNextButton(UIButton inNextButton) { mNextButton = inNextButton; }
	public void SetStaticText(UIStaticText inStaticText) { mStaticText = inStaticText; UpdateStaticText(); }
	public void SetItemChangedAction(ItemChangedAction inAction) { mItemChangedAction = inAction; }

	/// <summary>
	/// Cloning / copying
	/// </summary>
	public override void CopyTo(UIElement ioElement)
	{
		base.CopyTo(ioElement);

		UIComboBox element = (UIComboBox)ioElement;
		element.mCurrentItem = mCurrentItem;
		element.mItems = new List<string>(mItems);
		element.mPreviousButton = mPreviousButton;
		element.mNextButton = mNextButton;
		element.mStaticText = mStaticText;
		element.mItemChangedAction = mItemChangedAction;
	}

	/// <summary>
	/// Event handling (returns true if the event has been handled)
	/// </summary>
	public override bool HandleUIEvent(EUIEvent inEvent, UIElement inSender)
	{
		if (inEvent == EVENT_BUTTON_DOWN)
		{
			if (inSender == mPreviousButton)
			{
				SetItemInternal(mCurrentItem - 1);
				return true;
			}
			else if (inSender == mNextButton)
			{
				SetItemInternal(mCurrentItem + 1);
				return true;
			}
		}

		return base.HandleUIEvent(inEvent, inSender);
	}

	/// <summary>
	/// Calculate auto layout
	/// </summary>
	public override void AutoLayout()
	{
		base.AutoLayout();

		// Position previous button
		mPreviousButton.SetRelativeX(0);
		mPreviousButton.SetRelativeY((GetHeight() - mPreviousButton.GetHeight()) / 2);

		// Position static text
		mStaticText.SetRelativeX((GetWidth() - mStaticText.GetWidth()) / 2);
		mStaticText.SetRelativeY((GetHeight() - mStaticText.GetHeight()) / 2);

		// Position next button
		mNextButton.SetRelativeX(GetWidth() - mNextButton.GetWidth());
		mNextButton.SetRelativeY((GetHeight() - mNextButton.GetHeight()) / 2);
	}

	/// <summary>
	/// Internal function to update the current item
	/// </summary>
	protected void SetItemInternal(int inItem)
	{
		int old_item = mCurrentItem;

		if (inItem < 0)
			mCurrentItem = 0;
		else if (inItem > (int)mItems.Count - 1)
			mCurrentItem = (int)mItems.Count - 1;
		else
			mCurrentItem = inItem;

		if (mCurrentItem != old_item)
		{
			if (mItemChangedAction != null)
				mItemChangedAction(mCurrentItem);

			UpdateStaticText();
		}
	}

	/// <summary>
	/// Update static text box
	/// </summary>
	protected void UpdateStaticText()
	{
		if (mStaticText != null)
			mStaticText.SetText(mItems[mCurrentItem]);
	}

	/// <summary>
	/// Properties
	/// </summary>
	protected List<string> mItems = new List<string>();
	protected int mCurrentItem = 0;
	protected UIButton? mPreviousButton = null;
	protected UIButton? mNextButton = null;
	protected UIStaticText? mStaticText = null;
	protected ItemChangedAction? mItemChangedAction;
}

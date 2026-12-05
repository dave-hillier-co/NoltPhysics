// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

/// <summary>
/// Slider control with up/down button and thumb to select a value
/// </summary>
public class UISlider : UIElement
{
	public delegate void ValueChangedAction(float inValue);

	/// <summary>
	/// Properties
	/// </summary>
	public void				SetValue(float inValue)								{ mCurrentValue = inValue; }
	public void				SetRange(float inMin, float inMax, float inStep)	{ mMinValue = inMin; mMaxValue = inMax; mStepValue = inStep; }
	public void				SetDecreaseButton(UIButton inDecreaseButton)		{ mDecreaseButton = inDecreaseButton; }
	public void				SetIncreaseButton(UIButton inIncreaseButton)		{ mIncreaseButton = inIncreaseButton; }
	public void				SetStaticText(UIStaticText inStaticText)			{ mStaticText = inStaticText; UpdateStaticText(); }
	public void				SetSlider(in UITexturedQuad inSlider)				{ mSlider = inSlider; }
	public void				SetThumb(in UITexturedQuad inThumb)					{ mThumb = inThumb; }
	public void				SetValueChangedAction(ValueChangedAction inAction)	{ mValueChangedAction = inAction; }

	/// <summary>
	/// Cloning / copying
	/// </summary>
	public override void	CopyTo(UIElement ioElement)
	{
		base.CopyTo(ioElement);

		UISlider element = (UISlider)ioElement;
		element.mCurrentValue = mCurrentValue;
		element.mMinValue = mMinValue;
		element.mMaxValue = mMaxValue;
		element.mStepValue = mStepValue;
		element.mDecreaseButton = mDecreaseButton;
		element.mIncreaseButton = mIncreaseButton;
		element.mSpaceBetweenButtonAndSlider = mSpaceBetweenButtonAndSlider;
		element.mSlider = mSlider;
		element.mThumb = mThumb;
		element.mValueChangedAction = mValueChangedAction;
	}

	/// <summary>
	/// Actions
	/// </summary>
	public override bool	MouseDown(int inX, int inY)
	{
		if (Contains(inX, inY))
		{
			int slider_start, slider_end;
			GetSliderRange(out slider_start, out slider_end);

			int tx = GetThumbStart(slider_start, slider_end);
			if (inX >= tx && inX < tx + mThumb.mWidth)
			{
				mThumbDragPoint = inX - tx;
				return true;
			}
		}

		return base.MouseDown(inX, inY);
	}

	public override bool	MouseUp(int inX, int inY)
	{
		if (mThumbDragPoint != -1)
		{
			mThumbDragPoint = -1;
			return true;
		}

		return base.MouseUp(inX, inY);
	}

	public override bool	MouseMove(int inX, int inY)
	{
		if (mThumbDragPoint != -1)
		{
			// Calculate new value
			int slider_start, slider_end;
			GetSliderRange(out slider_start, out slider_end);
			SetValueInternal(mMinValue + (float)(inX - mThumbDragPoint - slider_start) * (mMaxValue - mMinValue) / (float)(slider_end - slider_start - mThumb.mWidth));
			return true;
		}

		return base.MouseMove(inX, inY);
	}

	public override void	MouseCancel()
	{
		base.MouseCancel();

		mThumbDragPoint = -1;
	}

	/// <summary>
	/// Draw element
	/// </summary>
	public override void	Draw()
	{
		base.Draw();

		int slider_start, slider_end;
		GetSliderRange(out slider_start, out slider_end);

		// Draw slider
		int sy = (GetHeight() - mSlider.mHeight) / 2;
		GetManager().DrawQuad(slider_start, GetY() + sy, slider_end - slider_start, mSlider.mHeight, mSlider, Color.sWhite);

		// Draw thumb
		int tx = GetThumbStart(slider_start, slider_end);
		int ty = (GetHeight() - mThumb.mHeight) / 2;
		GetManager().DrawQuad(tx, GetY() + ty, mThumb.mWidth, mThumb.mHeight, mThumb, Color.sWhite);
	}

	/// <summary>
	/// Event handling (returns true if the event has been handled)
	/// </summary>
	public override bool	HandleUIEvent(EUIEvent inEvent, UIElement inSender)
	{
		if (inEvent == EVENT_BUTTON_DOWN)
		{
			if (inSender == mDecreaseButton)
			{
				SetValueInternal(mCurrentValue - mStepValue);
				return true;
			}
			else if (inSender == mIncreaseButton)
			{
				SetValueInternal(mCurrentValue + mStepValue);
				return true;
			}
		}

		return base.HandleUIEvent(inEvent, inSender);
	}

	/// <summary>
	/// Calculate auto layout
	/// </summary>
	public override void	AutoLayout()
	{
		base.AutoLayout();

		// Position decrease button
		mDecreaseButton.SetRelativeX(0);
		mDecreaseButton.SetRelativeY((GetHeight() - mDecreaseButton.GetHeight()) / 2);

		// Position increase button
		mIncreaseButton.SetRelativeX(GetWidth() - mIncreaseButton.GetWidth());
		mIncreaseButton.SetRelativeY((GetHeight() - mIncreaseButton.GetHeight()) / 2);
	}

	/// <summary>
	/// Pixel range of slider relative to parent
	/// </summary>
	protected void			GetSliderRange(out int outSliderStart, out int outSliderEnd)
	{
		outSliderStart = GetX() + mDecreaseButton.GetWidth() + mSpaceBetweenButtonAndSlider;
		outSliderEnd = GetX() + GetWidth() - mIncreaseButton.GetWidth() - mSpaceBetweenButtonAndSlider;
	}

	/// <summary>
	/// X coordinate of thumb start
	/// </summary>
	protected int			GetThumbStart(int inSliderStart, int inSliderEnd)
	{
		return inSliderStart + (int)((float)(inSliderEnd - inSliderStart - mThumb.mWidth) * (mCurrentValue - mMinValue) / (mMaxValue - mMinValue));
	}

	/// <summary>
	/// Internal function to update the value
	/// </summary>
	protected void			SetValueInternal(float inValue)
	{
		float old_value = mCurrentValue;

		float step = MathF.Round((inValue - mMinValue) / mStepValue, MidpointRounding.AwayFromZero);
		mCurrentValue = Clamp(mMinValue + step * mStepValue, mMinValue, mMaxValue);

		if (mCurrentValue != old_value)
		{
			if (mValueChangedAction != null)
				mValueChangedAction(mCurrentValue);

			UpdateStaticText();
		}
	}

	/// <summary>
	/// Update static text box
	/// </summary>
	protected void			UpdateStaticText()
	{
		if (mStaticText != null)
		{
			float step_frac = mStepValue - MathF.Truncate(mStepValue);
			float min_frac = mMinValue - MathF.Truncate(mMinValue);
			float max_frac = mMaxValue - MathF.Truncate(mMaxValue);

			float smallest = step_frac;
			if (min_frac < smallest && MathF.Abs(min_frac) > 1.0e-6f)
				smallest = min_frac;
			if (max_frac < smallest && MathF.Abs(max_frac) > 1.0e-6f)
				smallest = max_frac;

			if (smallest == 0.0f)
			{
				// Integer values
				mStaticText.SetText(ConvertToString((int)MathF.Round(mCurrentValue, MidpointRounding.AwayFromZero)));
			}
			else
			{
				int num_digits = -(int)MathF.Floor(MathF.Log10(smallest));
				StringWriter ss = new StringWriter(CultureInfo.InvariantCulture);
				ss.Write(mCurrentValue.ToString("F" + num_digits, CultureInfo.InvariantCulture));
				mStaticText.SetText(ss.ToString());
			}
		}
	}

	/// <summary>
	/// Properties
	/// </summary>
	protected float			mCurrentValue = 0.0f;
	protected float			mMinValue = 0.0f;
	protected float			mMaxValue = 1.0f;
	protected float			mStepValue = 0.1f;
	protected UIButton		mDecreaseButton = null;
	protected UIButton		mIncreaseButton = null;
	protected UIStaticText?	mStaticText = null;
	protected int			mSpaceBetweenButtonAndSlider = 5;
	protected UITexturedQuad	mSlider = new UITexturedQuad();
	protected UITexturedQuad	mThumb = new UITexturedQuad();
	protected ValueChangedAction mValueChangedAction;

	/// <summary>
	/// State
	/// </summary>
	protected int			mThumbDragPoint = -1;
}

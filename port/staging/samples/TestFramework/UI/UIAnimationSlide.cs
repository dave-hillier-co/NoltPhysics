// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Animation that slides an element on or off screen
/// </summary>
public abstract class UIAnimationSlide : UIAnimation
{
	/// <summary>
	/// Mode of sliding
	/// </summary>
	public enum EMode
	{
		SLIDE_ON_SCREEN,
		SLIDE_OFF_SCREEN,
	}

	public const EMode SLIDE_ON_SCREEN = EMode.SLIDE_ON_SCREEN;
	public const EMode SLIDE_OFF_SCREEN = EMode.SLIDE_OFF_SCREEN;

	/// <summary>
	/// Constructor
	/// </summary>
	public UIAnimationSlide(EMode inMode, int inSlideDistanceH, int inSlideDistanceV, float inTimeBeforeSlide, float inSlideTime)
	{
		mSlideMode = inMode;
		mSlideDistanceH = inSlideDistanceH;
		mSlideDistanceV = inSlideDistanceV;
		mTimeBeforeSlide = inTimeBeforeSlide;
		mSlideTime = inSlideTime;
	}

	/// <summary>
	/// @name Interface
	/// </summary>
	public override void Init(UIElement inElement)
	{
		mTargetRelativeX = inElement.GetRelativeX();
		mTargetRelativeY = inElement.GetRelativeY();

		Renderer renderer = inElement.GetManager().GetRenderer();
		int dl = inElement.GetX();
		int dr = renderer.GetUIWidth() - (inElement.GetX() + inElement.GetWidth());
		int dt = inElement.GetY();
		int db = renderer.GetUIHeight() - (inElement.GetY() + inElement.GetHeight());

		if ((dr < dl ? dr : dl) < (db < dt ? db : dt))
		{
			mInitialRelativeX = mTargetRelativeX + (dl < dr ? -mSlideDistanceH : mSlideDistanceH);
			mInitialRelativeY = mTargetRelativeY;
		}
		else
		{
			mInitialRelativeX = mTargetRelativeX;
			mInitialRelativeY = mTargetRelativeY + (dt < db ? -mSlideDistanceV : mSlideDistanceV);
		}

		if (mSlideMode == SLIDE_ON_SCREEN)
			inElement.SetAnimatedVisible(true);

		mTime = 0.0f;
	}

	public override bool Update(UIElement inElement, float inDeltaTime)
	{
		mTime += inDeltaTime;

		float factor = (mTime - mTimeBeforeSlide) / mSlideTime;
		if (factor >= 1.0f)
			return false;
		if (factor < 0.0f)
			factor = 0.0f;

		if (mSlideMode == SLIDE_OFF_SCREEN)
			factor = 1.0f - factor;

		float x = mInitialRelativeX * (1.0f - factor) + mTargetRelativeX * factor;
		float y = mInitialRelativeY * (1.0f - factor) + mTargetRelativeY * factor;

		inElement.SetRelativeX((int)x);
		inElement.SetRelativeY((int)y);
		return true;
	}

	public override void Exit(UIElement inElement)
	{
		inElement.SetRelativeX(mTargetRelativeX);
		inElement.SetRelativeY(mTargetRelativeY);

		inElement.SetAnimatedVisible(mSlideMode == SLIDE_ON_SCREEN);
	}

	private EMode mSlideMode;
	private int mSlideDistanceH;
	private int mSlideDistanceV;
	private float mTimeBeforeSlide;
	private float mSlideTime;
	private int mInitialRelativeX;
	private int mInitialRelativeY;
	private int mTargetRelativeX;
	private int mTargetRelativeY;
	private float mTime;
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// using UIElementVector = Array<UIElement *>;
// using UIAnimationVector = Array<UIAnimation *>;

/// <summary>Base class UI element. Forms a tree of UI elements.</summary>
public class UIElement : UIEventListener, IDisposable
{
	/// <summary>Constructor</summary>
	public UIElement()
	{
		mID = -1;
		mParent = null;
		mIsVisible = true;
		mAnimatedIsVisible = true;
		mIsHighlighted = false;
		mIsSelected = false;
		mIsDisabled = false;
		mHasActivateAnimation = true;
		mHasDeactivateAnimation = true;
		mManager = null;
	}

	// PORT-TODO(destructor): destructor calls Clear(); callers must Dispose
	public void Dispose()
	{
		Clear();
	}

	/// <summary>Add / remove child elements</summary>
	public void Add(UIElement inElement)
	{
		inElement.mParent = this;
		inElement.mManager = mManager;
		mChildren.Add(inElement);
		inElement.OnAdded();
	}

	public void Clear()
	{
		foreach (UIAnimation a in mAnimations)
		{
			// delete a;
		}

		foreach (UIElement e in mChildren)
		{
			// delete e;
		}
	}

	public virtual void OnAdded()
	{
	}

	/// <summary>Start / stop animations</summary>
	public void StartAnimation(UIAnimation inAnimation)
	{
		mAnimations.Add(inAnimation);

		inAnimation.Init(this);
		inAnimation.Update(this, 0.0f);
	}

	public void StopAnimation(System.Type inAnimationType)
	{
		for (int i = (int)mAnimations.Count - 1; i >= 0; --i)
			if (mAnimations[i].GetType().IsAssignableTo(inAnimationType))
			{
				mAnimations[i].Exit(this);
				// delete mAnimations[i];
				mAnimations.RemoveAt(i);
			}
	}

	/// <summary>Cloning / copying</summary>
	public UIElement Clone()
	{
		// PORT-TODO(cast): reinterpret_cast of a created object to UIElement *
		UIElement element = (UIElement)PortRTTI.CreateObject(GetType());
		CopyTo(element);
		return element;
	}

	public virtual void CopyTo(UIElement ioElement)
	{
		// Clone properties
		ioElement.mID = mID;
		ioElement.mRelativeX = mRelativeX;
		ioElement.mRelativeY = mRelativeY;
		ioElement.mWidth = mWidth;
		ioElement.mHeight = mHeight;
		ioElement.mIsVisible = mIsVisible;
		ioElement.mAnimatedIsVisible = mAnimatedIsVisible;
		ioElement.mHasActivateAnimation = mHasActivateAnimation;
		ioElement.mHasDeactivateAnimation = mHasDeactivateAnimation;
		ioElement.mManager = mManager;

		// Clone children
		foreach (UIElement e in mChildren)
			ioElement.Add(e.Clone());
	}

	/// <summary>Units</summary>
	public enum EUnits
	{
		PIXELS,
		PERCENTAGE,
	}

	public const EUnits PIXELS = EUnits.PIXELS;
	public const EUnits PERCENTAGE = EUnits.PERCENTAGE;

	/// <summary>Alignment</summary>
	public enum EAlignment
	{
		LEFT,
		ONE_THIRD,
		CENTER,
		RIGHT
	}

	public const EAlignment LEFT = EAlignment.LEFT;
	public const EAlignment ONE_THIRD = EAlignment.ONE_THIRD;
	public const EAlignment CENTER = EAlignment.CENTER;
	public const EAlignment RIGHT = EAlignment.RIGHT;

	/// <summary>Properties</summary>
	public int GetID() { return mID; }
	public void SetID(int inID) { mID = inID; }
	public int GetX() { return GetRelativeX() + (mParent != null ? mParent.GetX() : 0); }
	public int GetY() { return GetRelativeY() + (mParent != null ? mParent.GetY() : 0); }
	public int GetRelativeX() { return mRelativeX.GetPosition(this, static (UIElement inObject) => inObject.GetWidth()); }
	public void SetRelativeX(int inX, EUnits inUnits = PIXELS, EAlignment inAlignment = LEFT) { mRelativeX.Set(inX, inUnits, inAlignment); }
	public int GetRelativeY() { return mRelativeY.GetPosition(this, static (UIElement inObject) => inObject.GetHeight()); }
	public void SetRelativeY(int inY, EUnits inUnits = PIXELS, EAlignment inAlignment = LEFT) { mRelativeY.Set(inY, inUnits, inAlignment); }
	public int GetWidth() { return mWidth.GetSize(this, static (UIElement inObject) => inObject.GetWidth()); }
	public void SetWidth(int inWidth, EUnits inUnits = PIXELS) { mWidth.Set(inWidth, inUnits); }
	public int GetHeight() { return mHeight.GetSize(this, static (UIElement inObject) => inObject.GetHeight()); }
	public void SetHeight(int inHeight, EUnits inUnits = PIXELS) { mHeight.Set(inHeight, inUnits); }
	public int GetPaddingRight() { return mPaddingRight.GetSize(this, static (UIElement inObject) => inObject.GetWidth()); }
	public void SetPaddingRight(int inY, EUnits inUnits = PIXELS) { mPaddingRight.Set(inY, inUnits); }
	public int GetPaddingBottom() { return mPaddingBottom.GetSize(this, static (UIElement inObject) => inObject.GetHeight()); }
	public void SetPaddingBottom(int inY, EUnits inUnits = PIXELS) { mPaddingBottom.Set(inY, inUnits); }
	public void SetVisible(bool inShow) { mIsVisible = inShow; }
	public bool IsVisible() { return mIsVisible && mAnimatedIsVisible; }
	public void SetDisabled(bool inDisabled)
	{
		mIsDisabled = inDisabled;

		foreach (UIElement e in mChildren)
			e.SetDisabled(inDisabled);
	}
	public bool IsDisabled() { return mIsDisabled; }
	public void SetHighlighted(bool inHighlighted)
	{
		mIsHighlighted = inHighlighted;

		foreach (UIElement e in mChildren)
			e.SetHighlighted(inHighlighted);
	}
	public bool IsHighlighted() { return mIsHighlighted; }
	public void SetSelected(bool inSelected)
	{
		mIsSelected = inSelected;

		foreach (UIElement e in mChildren)
			e.SetSelected(inSelected);
	}
	public bool IsSelected() { return mIsSelected; }

	/// <summary>Animation</summary>
	/// <remarks>Visibility flag that can be set by UIAnimations</remarks>
	public void SetAnimatedVisible(bool inShow) { mAnimatedIsVisible = inShow; }
	public bool HasActivateAnimation() { return mHasActivateAnimation; }
	public bool HasDeactivateAnimation() { return mHasDeactivateAnimation; }

	/// <summary>Manager</summary>
	public UIManager? GetManager() { return mManager; }

	/// <summary>Parent child linking</summary>
	public UIElement? GetParent() { return mParent; }
	public int GetNumChildren() { return (int)mChildren.Count; }
	public UIElement GetChild(int inIdx) { return mChildren[inIdx]; }
	public UIElementVector GetChildren() { return mChildren; }

	/// <summary>Hit testing</summary>
	public bool Contains(int inX, int inY)
	{
		int x = GetX(), y = GetY();
		return inX >= x && inX < x + GetWidth() && inY >= y && inY < y + GetHeight();
	}

	public bool ContainsWidened(int inX, int inY, int inBorder)
	{
		int x = GetX(), y = GetY();
		return inX >= x - inBorder && inX < x + GetWidth() + inBorder && inY >= y - inBorder && inY < y + GetHeight() + inBorder;
	}

	/// <summary>Calculate auto layout</summary>
	public virtual void AutoLayout()
	{
		foreach (UIElement e in mChildren)
		{
			// Recurse
			e.AutoLayout();

			// Encapsulate height and width of children
			if (e.IsVisible())
			{
				mWidth.Set((GetWidth() < e.GetX() + e.GetWidth() - GetX() + e.GetPaddingRight() ? e.GetX() + e.GetWidth() - GetX() + e.GetPaddingRight() : GetWidth()), PIXELS);
				mHeight.Set((GetHeight() < e.GetY() + e.GetHeight() - GetY() + e.GetPaddingBottom() ? e.GetY() + e.GetHeight() - GetY() + e.GetPaddingBottom() : GetHeight()), PIXELS);
			}
		}
	}

	/// <summary>Find element by ID</summary>
	public virtual UIElement? FindByID(int inID)
	{
		if (inID == mID)
			return this;

		foreach (UIElement e in mChildren)
		{
			UIElement? element = e.FindByID(inID);
			if (element != null)
				return element;
		}

		return null;
	}

	/// <summary>Update element</summary>
	public virtual void Update(float inDeltaTime)
	{
		for (int i = 0; i < (int)mAnimations.Count; ++i)
		{
			UIAnimation animation = mAnimations[i];
			if (!animation.Update(this, inDeltaTime))
			{
				animation.Exit(this);
				// delete animation;
				mAnimations.RemoveRange(i, 1);
				--i;
			}
		}

		foreach (UIElement e in mChildren)
			if (e.IsVisible())
				e.Update(inDeltaTime);
	}

	/// <summary>Draw element</summary>
	public virtual void Draw()
	{
		DrawUIElement();
	}

	protected void DrawUIElement()
	{
		foreach (UIElement e in mChildren)
			if (e.IsVisible())
				e.Draw();
	}

	/// <summary>Actions</summary>
	public virtual bool MouseDown(int inX, int inY)
	{
		foreach (UIElement e in mChildren)
			if (e.IsVisible() && !e.mIsDisabled)
				if (e.MouseDown(inX, inY))
					return true;
		return false;
	}

	public virtual bool MouseUp(int inX, int inY)
	{
		foreach (UIElement e in mChildren)
			if (e.IsVisible() && !e.mIsDisabled)
				if (e.MouseUp(inX, inY))
					return true;
		return false;
	}

	public virtual bool MouseMove(int inX, int inY)
	{
		if (Contains(inX, inY))
			mIsHighlighted = true;
		else
			mIsHighlighted = false;

		foreach (UIElement e in mChildren)
			if (e.IsVisible() && !e.mIsDisabled)
				if (e.MouseMove(inX, inY))
					return true;

		return false;
	}

	public virtual void MouseCancel()
	{
		foreach (UIElement e in mChildren)
			if (e.IsVisible() && !e.mIsDisabled)
				e.MouseCancel();
	}

	/// <summary>Event handling (returns true if the event has been handled)</summary>
	public override bool HandleUIEvent(EUIEvent inEvent, UIElement inSender)
	{
		if (mParent != null)
			return mParent.HandleUIEvent(inEvent, inSender);

		return false;
	}

	/// <summary>ID</summary>
	protected int mID;

	/// <summary>Hierarchy</summary>
	protected UIElement? mParent;
	protected UIElementVector mChildren = new UIElementVector();

	/// <summary>Abstract GetSize function</summary>
	protected delegate int fGetSize(UIElement inElement);

	/// <summary>Size</summary>
	protected struct Size
	{
		/// <summary>Constructor</summary>
		public Size() { mSize = 0; mUnit = PIXELS; }

		/// <summary>Get size</summary>
		public readonly int GetSize(UIElement inElement, fGetSize inGetSize)
		{
			switch (mUnit)
			{
			case PIXELS:
				return mSize;

			case PERCENTAGE:
				{
					UIElement? parent = inElement.GetParent();
					if (parent != null)
						return (mSize * inGetSize(parent)) / 100;
					else
						return 0;
				}

			default:
				JPH.Assert(false);
				return 0;
			}
		}

		/// <summary>Assignment</summary>
		public void Set(int inValue, EUnits inUnits)
		{
			mUnit = inUnits;
			mSize = inValue;
		}

		private int mSize;
		private EUnits mUnit;
	}

	/// <summary>Position</summary>
	protected struct Position
	{
		/// <summary>Constructor</summary>
		public Position() { mAlignment = LEFT; }

		/// <summary>Get position</summary>
		public readonly int GetPosition(UIElement inElement, fGetSize inGetSize)
		{
			int pos = mSize.GetSize(inElement, inGetSize);

			switch (mAlignment)
			{
			case LEFT:
				return pos;

			case ONE_THIRD:
				{
					UIElement? parent = inElement.GetParent();
					if (parent != null)
						return (inGetSize(parent) - inGetSize(inElement)) / 3 + pos;
					else
						return 0;
				}

			case CENTER:
				{
					UIElement? parent = inElement.GetParent();
					if (parent != null)
						return (inGetSize(parent) - inGetSize(inElement)) / 2 + pos;
					else
						return 0;
				}

			case RIGHT:
				{
					UIElement? parent = inElement.GetParent();
					if (parent != null)
						return inGetSize(parent) - inGetSize(inElement) + pos;
					else
						return 0;
				}

			default:
				JPH.Assert(false);
				return 0;
			}
		}

		/// <summary>Assignment</summary>
		public void Set(int inValue, EUnits inUnits, EAlignment inAlignment)
		{
			mAlignment = inAlignment;
			mSize.Set(inValue, inUnits);
		}

		private EAlignment mAlignment;
		private Size mSize = new Size();
	}

	/// <summary>Position</summary>
	protected Position mRelativeX = new Position();
	protected Position mRelativeY = new Position();
	protected Size mWidth = new Size();
	protected Size mHeight = new Size();
	protected Size mPaddingRight = new Size();
	protected Size mPaddingBottom = new Size();
	protected bool mIsVisible;
	protected bool mAnimatedIsVisible;
	protected bool mIsHighlighted;
	protected bool mIsSelected;
	protected bool mIsDisabled;

	/// <summary>Animations</summary>
	protected bool mHasActivateAnimation;
	protected bool mHasDeactivateAnimation;
	protected UIAnimationVector mAnimations = new UIAnimationVector();

	/// <summary>Manager</summary>
	protected UIManager? mManager;
}

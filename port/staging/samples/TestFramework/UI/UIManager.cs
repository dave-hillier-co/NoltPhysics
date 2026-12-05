// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class Font;

public static partial class TestFrameworkGlobals
{
	public const float cActivateScreenTime = 0.2f;
}

public struct QuadVertex
{
	public Float3 mPosition;
	public Float2 mTexCoord;
	public Color mColor;
}

/// <summary>
/// Manager class that manages UIElements
/// </summary>
public class UIManager : UIElement, IDisposable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public UIManager(Renderer inRenderer)
	{
		mRenderer = inRenderer;
		mListener = null;
		mState = STATE_INVALID;

		mManager = this;

		// Set dimensions of the screen
		SetWidth(mRenderer.GetUIWidth());
		SetHeight(mRenderer.GetUIHeight());

		// Create input layout
		PipelineState.EInputDescription[] vertex_desc =
		[
			PipelineState.EInputDescription.Position,
			PipelineState.EInputDescription.TexCoord,
			PipelineState.EInputDescription.Color
		];

		// Load vertex shader
		VertexShader vtx = mRenderer.CreateVertexShader("UIVertexShader");

		// Load pixel shader
		PixelShader pix_textured = mRenderer.CreatePixelShader("UIPixelShader");
		PixelShader pix_untextured = mRenderer.CreatePixelShader("UIPixelShaderUntextured");

		mTextured = mRenderer.CreatePipelineState(vtx, vertex_desc, pix_textured, PipelineState.EDrawPass.Normal, PipelineState.EFillMode.Solid, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.Off, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);
		mUntextured = mRenderer.CreatePipelineState(vtx, vertex_desc, pix_untextured, PipelineState.EDrawPass.Normal, PipelineState.EFillMode.Solid, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.Off, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);
	}

	// PORT-TODO(destructor): the C++ destructor pops every inactive layer; it is kept as Dispose, and the owner must call it
	public void Dispose()
	{
		while (!(mInactiveElements.Count == 0))
			PopLayer();
	}

	/// <summary>
	/// Update elements
	/// </summary>
	public override void Update(float inDeltaTime)
	{
		// Update inactive elements (array can resize at any time, so no iterators and extra checking here)
		for (int i = (int)mInactiveElements.Count - 1; i >= 0; --i)
			for (int j = 0; i < (int)mInactiveElements.Count && j < (int)mInactiveElements[i].Count; ++j)
				mInactiveElements[i][j].Update(inDeltaTime);

		// Update elements
		base.Update(inDeltaTime);

		// Update state
		mStateTime += inDeltaTime;
		switch (mState)
		{
		case STATE_ACTIVATING:
			if (mStateTime > TestFrameworkGlobals.cActivateScreenTime)
				SwitchToState(STATE_ACTIVE);
			break;

		case STATE_DEACTIVATING:
			if (mStateTime > TestFrameworkGlobals.cActivateScreenTime)
				SwitchToState(STATE_DEACTIVE);
			break;

		case STATE_ACTIVE:
		case STATE_DEACTIVE:
		case STATE_INVALID:
		default:
			break;
		}
	}

	/// <summary>
	/// Draw elements
	/// </summary>
	public override void Draw()
	{
		// Switch tho ortho mode
		mRenderer.SetOrthoMode();

		// Draw inactive elements first
		if (mDrawInactiveElements)
			for (int i = (int)mInactiveElements.Count - 1; i >= 0; --i)
				foreach (UIElement j in mInactiveElements[i])
					if (j.IsVisible())
						j.Draw();

		// Then draw active elements
		base.Draw();

		// Restore state
		mRenderer.SetProjectionMode();
	}

	/// <summary>
	/// Only one layer can be active, if you push a layer it will exit in the background and no longer be updated
	/// </summary>
	public void PushLayer()
	{
		mInactiveElements.Add(new UIElementVector(mChildren));
		mChildren.Clear();
	}

	public void PopLayer()
	{
		Clear();

		mChildren = new UIElementVector(mInactiveElements[^1]);
		mInactiveElements.RemoveAt(mInactiveElements.Count - 1);
	}

	public int GetNumLayers()
	{
		return (int)mInactiveElements.Count + 1;
	}

	public void SetDrawInactiveLayers(bool inDraw)
	{
		mDrawInactiveElements = inDraw;
	}

	/// <summary>
	/// Find element by ID
	/// </summary>
	public override UIElement FindByID(int inID)
	{
		UIElement element = base.FindByID(inID);
		if (element != null)
			return element;

		for (int i = (int)mInactiveElements.Count - 1; i >= 0; --i)
			for (int j = 0; j < (int)mInactiveElements[i].Count; ++j)
			{
				element = mInactiveElements[i][j].FindByID(inID);
				if (element != null)
					return element;
			}

		return null;
	}

	/// <summary>
	/// Listeners
	/// </summary>
	public void SetListener(UIEventListener inListener)
	{
		mListener = inListener;
	}

	public UIEventListener GetListener()
	{
		return mListener;
	}

	/// <summary>
	/// Actions
	/// </summary>
	public void SetDeactivatedAction(Action inAction)
	{
		mDeactivatedAction = inAction;
	}

	/// <summary>
	/// Event handling (returns true if the event has been handled)
	/// </summary>
	public override bool HandleUIEvent(EUIEvent inEvent, UIElement inSender)
	{
		if (base.HandleUIEvent(inEvent, inSender))
			return true;

		return mListener != null && mListener.HandleUIEvent(inEvent, inSender);
	}

	/// <summary>
	/// Mouse handling, dragging vertically scrolls menus that don't fit on screen
	/// </summary>
	public override bool MouseDown(int inX, int inY)
	{
		mMouseDown = true;
		mScrolling = false;
		mMouseDownY = mLastMouseY = inY;

		return base.MouseDown(inX, inY);
	}

	public override bool MouseUp(int inX, int inY)
	{
		mMouseDown = false;
		if (mScrolling)
		{
			mScrolling = false;
			return true;
		}

		return base.MouseUp(inX, inY);
	}

	public override bool MouseMove(int inX, int inY)
	{
		// Start scrolling when the mouse is dragged far enough vertically
		const int cScrollThreshold = 20;
		if (mMouseDown && !mScrolling && mState == STATE_ACTIVE && Math.Abs(inY - mMouseDownY) > cScrollThreshold && CanScroll())
		{
			// Cancel any interaction with the elements (e.g. a button press)
			base.MouseCancel();
			mScrolling = true;
		}

		if (mScrolling)
		{
			Scroll(inY - mLastMouseY);
			mLastMouseY = inY;
			return true;
		}

		return base.MouseMove(inX, inY);
	}

	public override void MouseCancel()
	{
		mMouseDown = false;
		mScrolling = false;

		base.MouseCancel();
	}

	/// <summary>
	/// Current state
	/// </summary>
	public enum EState
	{
		STATE_INVALID,
		STATE_ACTIVATING,
		STATE_ACTIVE,
		STATE_DEACTIVATING,
		STATE_DEACTIVE
	}

	public const EState STATE_INVALID = EState.STATE_INVALID;
	public const EState STATE_ACTIVATING = EState.STATE_ACTIVATING;
	public const EState STATE_ACTIVE = EState.STATE_ACTIVE;
	public const EState STATE_DEACTIVATING = EState.STATE_DEACTIVATING;
	public const EState STATE_DEACTIVE = EState.STATE_DEACTIVE;

	public void SwitchToState(EState inState)
	{
		// Clean up old state
		switch (mState)
		{
		case STATE_ACTIVATING:
		case STATE_DEACTIVATING:
			foreach (UIElement e in mChildren)
				e.StopAnimation(typeof(UIAnimationSlide));
			break;

		case STATE_ACTIVE:
		case STATE_DEACTIVE:
		case STATE_INVALID:
		default:
			break;
		}

		// Store new state
		mState = inState;
		mStateTime = 0.0f;

		// Calculate max horizontal and vertical distance of elements to edge of screen
		int max_h, max_v;
		GetMaxElementDistanceToScreenEdge(out max_h, out max_v);

		switch (inState)
		{
		case STATE_ACTIVATING:
			foreach (UIElement e in mChildren)
				if (e.HasActivateAnimation())
					e.StartAnimation(new UIAnimationSlide(UIAnimationSlide.SLIDE_ON_SCREEN, max_h, max_v, 0.0f, TestFrameworkGlobals.cActivateScreenTime));
			break;

		case STATE_DEACTIVATING:
			foreach (UIElement e in mChildren)
				if (e.HasDeactivateAnimation())
					e.StartAnimation(new UIAnimationSlide(UIAnimationSlide.SLIDE_OFF_SCREEN, max_h, max_v, 0.0f, TestFrameworkGlobals.cActivateScreenTime));
			break;

		case STATE_DEACTIVE:
			HandleUIEvent(EVENT_MENU_DEACTIVATED, this);

			if (mDeactivatedAction != null)
				mDeactivatedAction();
			break;

		case STATE_ACTIVE:
		case STATE_INVALID:
		default:
			break;
		}
	}

	public EState GetState()
	{
		return mState;
	}

	/// <summary>
	/// Calculate max horizontal and vertical distance of elements to edge of screen
	/// </summary>
	public void GetMaxElementDistanceToScreenEdge(out int outMaxH, out int outMaxV)
	{
		outMaxH = 0;
		outMaxV = 0;

		foreach (UIElement e in mChildren)
			if (e.HasDeactivateAnimation())
			{
				int dl = e.GetX() + e.GetWidth();
				int dr = mRenderer.GetUIWidth() - e.GetX();
				outMaxH = (outMaxH < (dr < dl ? dr : dl)) ? (dr < dl ? dr : dl) : outMaxH;
				int dt = e.GetY() + e.GetHeight();
				int db = mRenderer.GetUIHeight() - e.GetY();
				outMaxV = (outMaxV < (db < dt ? db : dt)) ? (db < dt ? db : dt) : outMaxV;
			}
	}

	/// <summary>
	/// Access to the renderer
	/// </summary>
	public Renderer GetRenderer()
	{
		return mRenderer;
	}

	/// <summary>
	/// Drawing
	/// </summary>
	public void DrawQuad(int inX, int inY, int inWidth, int inHeight, in UITexturedQuad inQuad, ColorArg inColor)
	{
		// Outer area - screen coordinates
		float x1 = (float)inX;
		float y1 = (float)inY;
		float x2 = (float)(inX + inWidth);
		float y2 = (float)(inY + inHeight);

		if (inQuad.mTexture != null)
		{
			// UV calculations below can generate exceptions
			using var disable_invalid = new FPExceptionDisableInvalid();
			_ = disable_invalid;

			bool has_inner = inQuad.HasInnerPart();

			RenderPrimitive primitive = mRenderer.CreateRenderPrimitive(PipelineState.ETopology.Triangle);
			primitive.CreateVertexBuffer(has_inner ? 9 * 6 : 6, Unsafe.SizeOf<QuadVertex>());

			float w = (float)inQuad.mTexture.GetWidth(), h = (float)inQuad.mTexture.GetHeight();

			// Outer area - texture coordinates
			float tx1 = (float)inQuad.mX;
			float ty1 = (float)inQuad.mY;
			float tx2 = (float)(inQuad.mX + inQuad.mWidth);
			float ty2 = (float)(inQuad.mY + inQuad.mHeight);
			tx1 /= w; ty1 /= h;
			tx2 /= w; ty2 /= h;

			// PORT-TODO(cast): (QuadVertex *) of LockVertexBuffer: the C# return type of RenderPrimitive.LockVertexBuffer is not in the brief
			Span<QuadVertex> v = primitive.LockVertexBuffer<QuadVertex>();

			if (has_inner)
			{
				// Inner area - screen coordinates
				float ix1 = (float)(inX + inQuad.mInnerX - inQuad.mX);
				float iy1 = (float)(inY + inQuad.mInnerY - inQuad.mY);
				float ix2 = (float)(inX + inWidth - (inQuad.mWidth - inQuad.mInnerWidth - (inQuad.mInnerX - inQuad.mX)));
				float iy2 = (float)(inY + inHeight - (inQuad.mHeight - inQuad.mInnerHeight - (inQuad.mInnerY - inQuad.mY)));

				// Inner area - texture coordinates
				float itx1 = (float)inQuad.mInnerX;
				float ity1 = (float)inQuad.mInnerY;
				float itx2 = (float)(inQuad.mInnerX + inQuad.mInnerWidth);
				float ity2 = (float)(inQuad.mInnerY + inQuad.mInnerHeight);
				itx1 /= w; ity1 /= h;
				itx2 /= w; ity2 /= h;

				sDrawQuad(ref v, x1, y1, ix1, iy1, tx1, ty1, itx1, ity1, inColor);
				sDrawQuad(ref v, ix1, y1, ix2, iy1, itx1, ty1, itx2, ity1, inColor);
				sDrawQuad(ref v, ix2, y1, x2, iy1, itx2, ty1, tx2, ity1, inColor);

				sDrawQuad(ref v, x1, iy1, ix1, iy2, tx1, ity1, itx1, ity2, inColor);
				sDrawQuad(ref v, ix1, iy1, ix2, iy2, itx1, ity1, itx2, ity2, inColor);
				sDrawQuad(ref v, ix2, iy1, x2, iy2, itx2, ity1, tx2, ity2, inColor);

				sDrawQuad(ref v, x1, iy2, ix1, y2, tx1, ity2, itx1, ty2, inColor);
				sDrawQuad(ref v, ix1, iy2, ix2, y2, itx1, ity2, itx2, ty2, inColor);
				sDrawQuad(ref v, ix2, iy2, x2, y2, itx2, ity2, tx2, ty2, inColor);
			}
			else
			{
				sDrawQuad(ref v, x1, y1, x2, y2, tx1, ty1, tx2, ty2, inColor);
			}

			primitive.UnlockVertexBuffer();
			inQuad.mTexture.Bind();
			mTextured.Activate();
			primitive.Draw();
		}
		else
		{
			RenderPrimitive primitive = mRenderer.CreateRenderPrimitive(PipelineState.ETopology.Triangle);
			primitive.CreateVertexBuffer(6, Unsafe.SizeOf<QuadVertex>());
			// PORT-TODO(cast): (QuadVertex *) of LockVertexBuffer: the C# return type of RenderPrimitive.LockVertexBuffer is not in the brief
			Span<QuadVertex> v = primitive.LockVertexBuffer<QuadVertex>();
			sDrawQuad(ref v, x1, y1, x2, y2, 0, 0, 0, 0, inColor);
			primitive.UnlockVertexBuffer();
			mUntextured.Activate();
			primitive.Draw();
		}
	}

	/// <summary>
	/// Draw a string in screen coordinates (assumes that the projection matrix has been set up correctly)
	/// </summary>
	public void DrawText(int inX, int inY, string inText, Font inFont, ColorArg inColor)
	{
		Vec4 pos = new Vec4((float)inX, (float)inY, 0.0f, 1.0f);
		Vec4 right = new Vec4((float)inFont.GetCharHeight(), 0.0f, 0.0f, 0.0f);
		Vec4 up = new Vec4(0.0f, (float)-inFont.GetCharHeight(), 0.0f, 0.0f);
		Vec4 forward = new Vec4(0.0f, 0.0f, 1.0f, 0.0f);
		Mat44 transform = new Mat44(right, up, forward, pos);
		inFont.DrawText3D(transform, inText, inColor);
	}

	public void DrawText(int inX, int inY, string inText, Font inFont)
	{
		DrawText(inX, inY, inText, inFont, Color.sWhite);
	}

	private Renderer mRenderer;
	private UIEventListener mListener;
	private List<UIElementVector> mInactiveElements = new List<UIElementVector>();
	private bool mDrawInactiveElements = true;
	private PipelineState mTextured;
	private PipelineState mUntextured;
	private Action mDeactivatedAction;

	/// <summary>
	/// Check if any of the active elements is too tall to fit on screen
	/// </summary>
	private bool CanScroll()
	{
		int window_height = mRenderer.GetUIHeight();
		foreach (UIElement e in mChildren)
			if (e.GetHeight() > window_height)
				return true;
		return false;
	}

	/// <summary>
	/// Scroll the elements that don't fit on screen
	/// </summary>
	private void Scroll(int inDeltaY)
	{
		// Keep the same margin at the top and the bottom of the screen
		const int cMargin = 10;
		int window_height = mRenderer.GetUIHeight();
		foreach (UIElement e in mChildren)
			if (e.GetHeight() > window_height)
				e.SetRelativeY(Clamp(e.GetRelativeY() + inDeltaY, window_height - e.GetHeight() - cMargin, cMargin));
	}

	private EState mState;
	private float mStateTime;

	// Scrolling state
	private bool mMouseDown = false;
	private bool mScrolling = false;
	private int mMouseDownY = 0;
	private int mLastMouseY = 0;

	private static void sDrawQuad(ref Span<QuadVertex> v, float x1, float y1, float x2, float y2, float tx1, float ty1, float tx2, float ty2, ColorArg inColor)
	{
		v[0].mPosition = new Float3(x1, y1, 0);
		v[0].mTexCoord = new Float2(tx1, ty1);
		v[0].mColor = inColor;
		v = v.Slice(1);

		v[0].mPosition = new Float3(x1, y2, 0);
		v[0].mTexCoord = new Float2(tx1, ty2);
		v[0].mColor = inColor;
		v = v.Slice(1);

		v[0].mPosition = new Float3(x2, y2, 0);
		v[0].mTexCoord = new Float2(tx2, ty2);
		v[0].mColor = inColor;
		v = v.Slice(1);

		v[0].mPosition = new Float3(x1, y1, 0);
		v[0].mTexCoord = new Float2(tx1, ty1);
		v[0].mColor = inColor;
		v = v.Slice(1);

		v[0].mPosition = new Float3(x2, y2, 0);
		v[0].mTexCoord = new Float2(tx2, ty2);
		v[0].mColor = inColor;
		v = v.Slice(1);

		v[0].mPosition = new Float3(x2, y1, 0);
		v[0].mTexCoord = new Float2(tx2, ty1);
		v[0].mColor = inColor;
		v = v.Slice(1);
	}
}

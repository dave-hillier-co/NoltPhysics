// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Helper class that points to a subsection of a texture for rendering it as a quad. Can specify borders which won't scale (only inner part of the quad will scale).
/// </summary>
public struct UITexturedQuad
{
	/// <summary>
	/// Constructor
	/// </summary>
	public UITexturedQuad()
	{
	}

	public UITexturedQuad(Texture inTexture)
	{
		mTexture = inTexture;
		mWidth = inTexture.GetWidth();
		mHeight = inTexture.GetHeight();
	}

	public static implicit operator UITexturedQuad(Texture v) => new UITexturedQuad(v);

	public UITexturedQuad(Texture inTexture, int inX, int inY, int inWidth, int inHeight)
	{
		mTexture = inTexture;
		mX = inX;
		mY = inY;
		mWidth = inWidth;
		mHeight = inHeight;
	}

	public UITexturedQuad(Texture inTexture, int inX, int inY, int inWidth, int inHeight, int inInnerX, int inInnerY, int inInnerWidth, int inInnerHeight)
	{
		mTexture = inTexture;
		mX = inX;
		mY = inY;
		mWidth = inWidth;
		mHeight = inHeight;
		mInnerX = inInnerX;
		mInnerY = inInnerY;
		mInnerWidth = inInnerWidth;
		mInnerHeight = inInnerHeight;
	}

	/// <summary>
	/// Check if this quad consists of 9 parts
	/// </summary>
	public readonly bool HasInnerPart()
	{
		return mInnerX >= 0 && mInnerY >= 0 && mInnerWidth >= 0 && mInnerHeight >= 0;
	}

	/// <summary>
	/// The texture to use
	/// </summary>
	public Texture mTexture;

	/// <summary>
	/// These are the normal texel coordinates for the quad
	/// </summary>
	public int mX = 0;
	public int mY = 0;
	public int mWidth = 0;
	public int mHeight = 0;

	/// <summary>
	/// This quad can also scale its inner part leaving borders in tact, in this case the inner scaling part is defined here
	/// </summary>
	public int mInnerX = -1;
	public int mInnerY = -1;
	public int mInnerWidth = -1;
	public int mInnerHeight = -1;
}

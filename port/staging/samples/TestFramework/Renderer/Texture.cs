// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Forward declares
// class Surface;

public abstract class Texture
{
	/// <summary>
	/// Constructor
	/// </summary>
	public Texture(int inWidth, int inHeight)
	{
		mWidth = inWidth;
		mHeight = inHeight;
	}

	/// <summary>
	/// Get dimensions of texture
	/// </summary>
	public int GetWidth()
	{
		return mWidth;
	}

	public int GetHeight()
	{
		return mHeight;
	}

	/// <summary>
	/// Bind texture to the pixel shader
	/// </summary>
	public abstract void Bind();

	protected int mWidth;
	protected int mHeight;
}

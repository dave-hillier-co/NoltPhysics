// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A static image UI element
/// </summary>
public class UIImage : UIElement
{
	/// <summary>
	/// Set properties
	/// </summary>
	public void SetImage(in UITexturedQuad inImage) { mImage = inImage; }

	/// <summary>
	/// Cloning / copying
	/// </summary>
	public override void CopyTo(UIElement ioElement)
	{
		base.CopyTo(ioElement);

		UIImage element = (UIImage)ioElement;
		element.mImage = mImage;
	}

	/// <summary>
	/// Draw element
	/// </summary>
	public override void Draw()
	{
		GetManager().DrawQuad(GetX(), GetY(), GetWidth(), GetHeight(), mImage, Color.sWhite);

		base.Draw();
	}

	private UITexturedQuad mImage = new UITexturedQuad();
}

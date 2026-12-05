// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Layout class that will horizontally place elements next to each other according to their widths
/// </summary>
public class UIHorizontalStack : UIElement
{
	/// <summary>
	/// Helper function to resize a list of child elements consisting of UIHorizontalStack's to make them the same width.
	/// Can be used to give them the appearance of a table.
	/// Find the width of all UIHorizontalStack child elements in inParent and use the maximum width for all of them
	/// Non UIHorizontalStack elements will be treated as a UIHorizontalStack with only 1 element inside
	/// </summary>
	public static void sUniformChildWidth(UIElement inParent)
	{
		List<int> sizes = new List<int>();
		sizes.Resize(1, 0);
		foreach (UIElement e in inParent.GetChildren())
		{
			e.AutoLayout();

			UIHorizontalStack horiz = e as UIHorizontalStack;
			if (horiz != null)
			{
				if (horiz.GetNumChildren() > (int)sizes.Count)
					sizes.Resize(horiz.GetNumChildren(), 0);
				for (int i = 0; i < horiz.GetNumChildren(); ++i)
					sizes[i] = (sizes[i] < horiz.GetChild(i).GetWidth() ? horiz.GetChild(i).GetWidth() : sizes[i]);
			}
			else
			{
				sizes[0] = (sizes[0] < e.GetWidth() ? e.GetWidth() : sizes[0]);
			}
		}

		foreach (UIElement e in inParent.GetChildren())
		{
			UIHorizontalStack horiz = e as UIHorizontalStack;
			if (horiz != null)
			{
				for (int i = 0; i < horiz.GetNumChildren(); ++i)
					horiz.GetChild(i).SetWidth(sizes[i]);
			}
			else
			{
				e.SetWidth(sizes[0]);
			}
		}
	}

	/// <summary>
	/// Calculate auto layout
	/// </summary>
	public override void AutoLayout()
	{
		base.AutoLayout();

		mWidth.Set(0, PIXELS);
		foreach (UIElement e in mChildren)
			if (e.IsVisible() || mPlaceInvisibleChildren)
			{
				e.SetRelativeX(GetWidth());
				mWidth.Set(GetWidth() + e.GetWidth() + e.GetPaddingRight() + mDeltaX, PIXELS);
			}
	}

	private int mDeltaX = 0;
	private bool mPlaceInvisibleChildren = false;
}

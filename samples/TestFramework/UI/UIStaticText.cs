// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Static text string
/// </summary>
public class UIStaticText : UIElement
{
	/// <summary>
	/// Cloning / copying
	/// </summary>
	public override void CopyTo(UIElement ioElement)
	{
		base.CopyTo(ioElement);

		UIStaticText element = (UIStaticText)ioElement;
		element.mFont = mFont;
		element.mText = mText;
		element.mTextColor = mTextColor;
		element.mDisabledTextColor = mDisabledTextColor;
		element.mTextPadLeft = mTextPadLeft;
		element.mTextPadRight = mTextPadRight;
		element.mTextPadTop = mTextPadTop;
		element.mTextPadBottom = mTextPadBottom;
		element.mTextAlignment = mTextAlignment;
		element.mWrap = mWrap;
	}

	/// <summary>
	/// Set properties
	/// </summary>
	public void SetTextColor(ColorArg inColor)
	{
		mTextColor = inColor;
	}

	public void SetDisabledTextColor(ColorArg inColor)
	{
		mDisabledTextColor = inColor;
	}

	public void SetFont(Font inFont)
	{
		mFont = inFont;
	}

	public void SetText(string inText)
	{
		mText = inText;
	}

	public void SetTextPadding(int inTop, int inLeft, int inBottom, int inRight)
	{
		mTextPadTop = inTop;
		mTextPadLeft = inLeft;
		mTextPadBottom = inBottom;
		mTextPadRight = inRight;
	}

	public void SetTextAlignment(EAlignment inAlignment)
	{
		JPH.Assert(inAlignment == LEFT || inAlignment == RIGHT || inAlignment == CENTER);
		mTextAlignment = inAlignment;
	}

	public void SetWrap(bool inWrap)
	{
		mWrap = inWrap;
	}

	/// <summary>
	/// Draw element
	/// </summary>
	public override void Draw()
	{
		DrawCustom(IsDisabled()? mDisabledTextColor : mTextColor);

		base.Draw();
	}

	/// <summary>
	/// Calculate auto layout
	/// </summary>
	public override void AutoLayout()
	{
		base.AutoLayout();

		// Update size
		if (mFont != null)
		{
			Float2 size = mFont.MeasureText(GetWrappedText());
			int w = (int)(size.x * mFont.GetCharHeight()) + mTextPadLeft + mTextPadRight;
			int h = (int)(size.y * mFont.GetCharHeight()) + mTextPadTop + mTextPadBottom;
			if (GetWidth() <= 0)
				mWidth.Set(w, PIXELS);
			if (GetHeight() <= 0)
				mHeight.Set(h, PIXELS);
		}
	}

	/// <summary>
	/// Draw element custom
	/// </summary>
	protected void DrawCustom(ColorArg inColor)
	{
		if (mFont != null && mText.Length != 0)
		{
			string text = GetWrappedText();

			int y = GetY() + mTextPadTop;

			if (mTextAlignment == LEFT)
			{
				GetManager().DrawText(GetX() + mTextPadLeft, y, text, mFont, inColor);
			}
			else if (mTextAlignment == CENTER)
			{
				// Split lines
				List<string> lines = new List<string>();
				StringToVector(text, ref lines, "\n");

				// Amount of space we have horizontally
				int width = GetWidth() - mTextPadLeft - mTextPadRight;

				// Center each line individually
				foreach (string l in lines)
				{
					Float2 size = mFont.MeasureText(l);
					int w = (int)(size.x * mFont.GetCharHeight());
					GetManager().DrawText(GetX() + (width - w) / 2 + mTextPadLeft, y, l, mFont, inColor);
					y += mFont.GetCharHeight();
				}
			}
			else
			{
				JPH.Assert(mTextAlignment == RIGHT);

				// Split lines
				List<string> lines = new List<string>();
				StringToVector(text, ref lines, "\n");

				// Center each line individually
				foreach (string l in lines)
				{
					Float2 size = mFont.MeasureText(l);
					int w = (int)(size.x * mFont.GetCharHeight());
					GetManager().DrawText(GetX() + GetWidth() - mTextPadRight - w, y, l, mFont, inColor);
					y += mFont.GetCharHeight();
				}
			}
		}
	}

	protected string GetWrappedText()
	{
		string text = "";

		if (mWrap)
		{
			int width = GetWidth() - mTextPadLeft - mTextPadRight;

			size_t start_pos = 0, prev_end_pos = unchecked((size_t)(-1));
			for (;;)
			{
				// Find next space or end of text
				size_t end_pos = unchecked((size_t)mText.IndexOf(" ", (int)(prev_end_pos + 1), StringComparison.Ordinal));
				if (end_pos == unchecked((size_t)(-1)))
					end_pos = (size_t)mText.Length;

				// Get line to test for width
				string sub = mText.Substring((int)start_pos, (int)(end_pos - start_pos));

				// Measure width
				Float2 size = mFont.MeasureText(sub);
				int w = (int)(size.x * mFont.GetCharHeight());

				// Check if still fits
				if (width < w)
				{
					// If nothing was found yet, add the last word anyhow so that we don't get into an infinite loop
					if (start_pos >= prev_end_pos
						|| prev_end_pos == unchecked((size_t)(-1)))
						prev_end_pos = end_pos;

					// Add current line
					text += mText.Substring((int)start_pos, (int)(prev_end_pos - start_pos));
					text += "\n";

					// Start here for new line
					start_pos = prev_end_pos + 1;
				}
				else
				{
					// Store last fitting line
					prev_end_pos = end_pos;
				}

				// Check end
				if (end_pos >= (size_t)mText.Length)
					break;
			}

			// Add last line
			if (start_pos < (size_t)mText.Length)
				text += mText.Substring((int)start_pos, (int)((size_t)mText.Length - start_pos));
		}
		else
		{
			// Don't autowrap
			text = mText;
		}

		return text;
	}

	protected Font? mFont;
	protected string mText = "";
	protected Color mTextColor = new Color(220, 220, 200);
	protected Color mDisabledTextColor = Color.Grey;
	protected int mTextPadLeft = 0;
	protected int mTextPadRight = 0;
	protected int mTextPadTop = 0;
	protected int mTextPadBottom = 0;
	protected EAlignment mTextAlignment = LEFT;
	protected bool mWrap = false;
}

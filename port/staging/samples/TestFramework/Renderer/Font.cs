// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

/// <summary>
/// Font class, used to display text in 3D mode. Does variable width fonts with kerning. Font names are identical to the Windows font names.
/// </summary>
public class Font
{
	/// <summary>
	/// Constants. First character that is drawable in the character set
	/// </summary>
	public const int cBeginChar = ' ';

	/// <summary>Last character + 1 that is drawable in the character set</summary>
	public const int cEndChar = 256;

	/// <summary>Number of drawable characters in the character set</summary>
	public const int cNumChars = cEndChar - cBeginChar;

	/// <summary>
	/// Constructor
	/// </summary>
	public Font(Renderer inRenderer)
	{
		mRenderer = inRenderer;
	}

	/// <summary>
	/// Create a font
	/// Create the font, inCharHeight is the height of a character in (UI) pixels, inTexelScale can be used to rasterize the characters at a higher resolution (e.g. when the UI is scaled up)
	/// </summary>
	public bool Create(string inFontName, int inCharHeight, float inTexelScale = 1.0f)
	{
		// Initialize
		mFontName = inFontName;
		mCharHeight = inCharHeight;
		mTexelHeight = (1 < (int)(inCharHeight * inTexelScale + 0.5f) ? (int)(inCharHeight * inTexelScale + 0.5f) : 1);
		mHorizontalTexels = 64;
		mVerticalTexels = 64;

		int cSpacingH = 2; // Number of pixels to put horizontally between characters
		int cSpacingV = 2; // Number of pixels to put vertically between characters

		// Read font data
		List<uint8> font_data = ReadData("Fonts/" + inFontName + ".ttf");

		// Construct a font info
		StbTrueType.stbtt_fontinfo font = new StbTrueType.stbtt_fontinfo();
		if (!StbTrueType.stbtt_InitFont(font, CollectionsMarshal.AsSpan(font_data), StbTrueType.stbtt_GetFontOffsetForIndex(CollectionsMarshal.AsSpan(font_data), 0)))
			return false;

		// Get the base line for the font
		float scale = StbTrueType.stbtt_ScaleForPixelHeight(font, (float)mTexelHeight);
		int ascent = default;
		StbTrueType.stbtt_GetFontVMetrics(font, ascent, null, null);
		int baseline = (int)(ascent * scale);

		// Create surface for characters
		SoftwareSurface surface = new SoftwareSurface(mHorizontalTexels, mVerticalTexels, ESurfaceFormat.L8);
		surface.Clear();
		surface.Lock(ESurfaceLockMode.Write);

		// Draw all printable characters
	try_again:;
		int x = 0, y = 0;
		// static_assert(cBeginChar == ' ', "We skip space in the for loop below");
		for (int c = cBeginChar + 1; c < cEndChar; ++c)
		{
			// Get index in the arrays
			int idx = c - cBeginChar;

			int w = default, h = default, xoff = default, yoff = default;
			uint8[] bitmap = StbTrueType.stbtt_GetCodepointBitmap(font, 0, scale, c, w, h, xoff, yoff);
			try
			{
				yoff = baseline + yoff;

				// Make room for the left side bearing so that characters don't overlap in the texture (a negative bearing is ignored)
				xoff = (xoff < 0 ? 0 : xoff);

				// Check if there is room on this line
				if ((int)(x + xoff + w + cSpacingH) > mHorizontalTexels)
				{
					// Next line
					x = 0;
					y += mTexelHeight + cSpacingV;

					// Check if character fits
					if (y + mTexelHeight + cSpacingV > mVerticalTexels)
					{
						// Character doesn't fit, enlarge surface
						if (mHorizontalTexels < 2 * mVerticalTexels)
							mHorizontalTexels <<= 1;
						else
							mVerticalTexels <<= 1;

						// Create new surface
						surface.UnLock();
						surface = new SoftwareSurface(mHorizontalTexels, mVerticalTexels, ESurfaceFormat.L8);
						surface.Clear();
						surface.Lock(ESurfaceLockMode.Write);

						// Try again with the larger texture
						// PORT-TODO(flow): goto try_again restarts the character loop with the enlarged surface
						goto try_again;
					}
				}

				// Get location of character in font surface
				JPH.Assert(x >= 0 && x <= 0xffff);
				JPH.Assert(y >= 0 && y <= 0xffff);
				JPH.Assert(xoff + w < 0xff);
				mStartU[idx] = (uint16)x;
				mStartV[idx] = (uint16)y;
				mWidth[idx] = (uint8)(xoff + w + 1);

				// Copy the character data
				for (int y2 = 0; y2 < h; ++y2)
				{
					ReadOnlySpan<uint8> src = bitmap.AsSpan(y2 * w);
					Span<uint8> dst = surface.GetScanLine(y + yoff + y2).Slice(x + xoff);
					src.Slice(0, w).CopyTo(dst);
				}

				// Go to the next character
				x += xoff + w + cSpacingH;
			}
			finally
			{
				// PORT-TODO(macro): STBTT_free is the stb allocator macro; the bitmap's release depends on StbTrueTypeSharp's ownership
				StbTrueType.STBTT_free(bitmap, null);
			}
		}

		// Calculate spacing between characters
		for (int idx1 = 0; idx1 < cNumChars; ++idx1)
			for (int idx2 = 0; idx2 < cNumChars; ++idx2)
			{
				int c1 = cBeginChar + idx1;
				int c2 = cBeginChar + idx2;

				int advance = default;
				StbTrueType.stbtt_GetCodepointHMetrics(font, c1, advance, null);
				int spacing = Clamp((int)(scale * (advance + StbTrueType.stbtt_GetCodepointKernAdvance(font, c1, c2))), 0, 0xff);
				// PORT-TODO(other): two-dimensional C array member of a class kind; no rule covers it, flattened as [a * cNumChars + b]
				mSpacing[idx1 * cNumChars + idx2] = (uint8)spacing;
			}

		// Unlock surface
		surface.UnLock();

		// Create input layout
		Span<PipelineState.EInputDescription> vertex_desc =
		[
			PipelineState.EInputDescription.Position,
			PipelineState.EInputDescription.TexCoord,
			PipelineState.EInputDescription.Color
		];

		// Load vertex shader
		VertexShader vtx = mRenderer.CreateVertexShader("FontVertexShader");

		// Load pixel shader
		PixelShader pix = mRenderer.CreatePixelShader("FontPixelShader");

		mPipelineState = mRenderer.CreatePipelineState(vtx, vertex_desc, (uint)vertex_desc.Length, pix, PipelineState.EDrawPass.Normal, PipelineState.EFillMode.Solid, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.Off, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);

		// Create texture
		mTexture = mRenderer.CreateTexture(surface);

		// Trace success
		Trace(string.Create(CultureInfo.InvariantCulture, $"Created font \"{mFontName}\" with height {mCharHeight} ({mTexelHeight} texels) in a {mHorizontalTexels}x{mVerticalTexels} surface"));

		return true;
	}

	/// <summary>
	/// Properties
	/// </summary>
	public string GetFontName()
	{
		return mFontName;
	}

	/// <summary>
	/// Properties
	/// </summary>
	public int GetCharHeight()
	{
		return mCharHeight;
	}

	/// <summary>
	/// Get extents of a string, assuming the height of the text is 1 and with the normal aspect ratio of the font
	/// </summary>
	public Float2 MeasureText(string inText)
	{
		Float2 extents = new Float2(0, 1.0f);

		// Current raster position
		float x = 0;

		// Loop through string
		for (uint i = 0; i < inText.Length; ++i)
		{
			// Get character
			int ch = inText[(int)i];

			// Create character if it is printable
			// static_assert(cBeginChar == ' ', "We skip space in the for loop below");
			if (ch > cBeginChar && ch < cEndChar)
			{
				// Update extents
				int c1 = ch - cBeginChar;
				extents.x = (extents.x < x + (float)mWidth[c1] / mTexelHeight ? x + (float)mWidth[c1] / mTexelHeight : extents.x);
			}

			// Go to next (x, y) location
			if (ch == '\n')
			{
				// Next line
				x = 0;
				extents.y += 1.0f;
			}
			else if (i + 1 < inText.Length)
			{
				// Do spacing between the two characters
				int c1 = ch - cBeginChar;
				int c2 = inText[(int)(i + 1)] - cBeginChar;

				if (c1 >= 0 && c1 < cNumChars && c2 >= 0 && c2 < cNumChars)
					x += (float)mSpacing[c1 * cNumChars + c2] / mTexelHeight;
			}
		}

		return extents;
	}

	/// <summary>
	/// If the string is drawn with the identity matrix, it's top left will start at (0, 0, 0)
	/// The text width is in the X direction and the text height is in the Y direction and it will have a height of 1
	/// </summary>
	public void DrawText3D(Mat44Arg inTransform, string inText)
	{
		DrawText3D(inTransform, inText, Color.sWhite);
	}

	/// <summary>
	/// Draw a string at a specific location
	/// If the string is drawn with the identity matrix, it's top left will start at (0, 0, 0)
	/// The text width is in the X direction and the text height is in the Y direction and it will have a height of 1
	/// </summary>
	public void DrawText3D(Mat44Arg inTransform, string inText, ColorArg inColor)
	{
		// Early out
		if (inText.Length == 0)
			return;

		RenderPrimitive primitive = mRenderer.CreateRenderPrimitive(PipelineState.ETopology.Triangle);
		if (CreateString(inTransform, inText, inColor, primitive))
		{
			mTexture.Bind();

			mPipelineState.Activate();

			primitive.Draw();
		}
	}

	/// <summary>
	/// Create a primitive for a string
	/// </summary>
	private bool CreateString(Mat44Arg inTransform, string inText, ColorArg inColor, RenderPrimitive ioPrimitive)
	{
		// Reset primitive
		ioPrimitive.Clear();

		// Count the number of printable chars
		int printable = 0;
		for (uint i = 0; i < inText.Length; ++i)
		{
			int ch = inText[(int)i];
			// static_assert(cBeginChar == ' ', "We skip space in the for loop below");
			if (ch > cBeginChar && ch < cEndChar) // Space is not printable
				printable++;
		}
		if (printable == 0)
			return false;

		// Get correction factor for texture size
		float texel_to_u = 1.0f / mHorizontalTexels;
		float texel_to_v = 1.0f / mVerticalTexels;

		int vtx_size = printable * 4;
		int idx_size = printable * 6;
		ioPrimitive.CreateVertexBuffer(vtx_size, Unsafe.SizeOf<FontVertex>());
		ioPrimitive.CreateIndexBuffer(idx_size);

		// Current vertex
		uint32 vtx = 0;

		// Lock buffers
		// PORT-TODO(cast): (FontVertex *) cast of the pointer returned by LockVertexBuffer; the lock's return form is not fixed by the rules
		Span<FontVertex> font_vtx = MemoryMarshal.Cast<byte, FontVertex>(ioPrimitive.LockVertexBuffer());
		Span<uint32> idx_start = ioPrimitive.LockIndexBuffer();
		int idx = 0;

		// Current raster position
		float x = 0, y = -1.0f;

		// Loop through string
		for (uint i = 0; i < inText.Length; ++i)
		{
			// Get character
			int ch = inText[(int)i];

			// Create character if it is printable
			// static_assert(cBeginChar == ' ', "We skip space in the for loop below");
			if (ch > cBeginChar && ch < cEndChar)
			{
				// Get index for character
				int c1 = ch - cBeginChar;

				// Create indices
				idx_start[idx] = vtx;
				++idx;
				idx_start[idx] = (uint32)(vtx + 3);
				++idx;
				idx_start[idx] = (uint32)(vtx + 1);
				++idx;
				idx_start[idx] = vtx;
				++idx;
				idx_start[idx] = (uint32)(vtx + 2);
				++idx;
				idx_start[idx] = (uint32)(vtx + 3);
				++idx;
				vtx += 4;

				// Get properties of this character
				Float2 uv_start = new Float2(texel_to_u * mStartU[c1], texel_to_v * mStartV[c1]);
				Float2 uv_end = new Float2(texel_to_u * (mStartU[c1] + mWidth[c1]), texel_to_v * (mStartV[c1] + mTexelHeight));
				Float2 xy_end = new Float2(x + (float)mWidth[c1] / mTexelHeight, y + 1.0f);

				// Create vertices
				(inTransform * new Vec3(x, y, 0)).StoreFloat3(font_vtx[0].mPosition);
				font_vtx[0].mColor = inColor;
				font_vtx[0].mTexCoord = new Float2(uv_start.x, uv_end.y);
				font_vtx = font_vtx.Slice(1);

				(inTransform * new Vec3(x, xy_end.y, 0)).StoreFloat3(font_vtx[0].mPosition);
				font_vtx[0].mColor = inColor;
				font_vtx[0].mTexCoord = uv_start;
				font_vtx = font_vtx.Slice(1);

				(inTransform * new Vec3(xy_end.x, y, 0)).StoreFloat3(font_vtx[0].mPosition);
				font_vtx[0].mColor = inColor;
				font_vtx[0].mTexCoord = uv_end;
				font_vtx = font_vtx.Slice(1);

				(inTransform * new Vec3(xy_end.x, xy_end.y, 0)).StoreFloat3(font_vtx[0].mPosition);
				font_vtx[0].mColor = inColor;
				font_vtx[0].mTexCoord = new Float2(uv_end.x, uv_start.y);
				font_vtx = font_vtx.Slice(1);
			}

			// Go to next (x, y) location
			if (ch == '\n')
			{
				// Next line
				x = 0.0f;
				y -= 1.0f;
			}
			else if (i + 1 < inText.Length)
			{
				// Do spacing between the two characters
				int c1 = ch - cBeginChar;
				int c2 = inText[(int)(i + 1)] - cBeginChar;

				if (c1 >= 0 && c1 < cNumChars && c2 >= 0 && c2 < cNumChars)
					x += (float)mSpacing[c1 * cNumChars + c2] / mTexelHeight;
			}
		}

		// Check that we completely filled the output buffer
		JPH.Assert(vtx == (uint32)vtx_size);
		JPH.Assert(idx == idx_size);

		// Unlock buffers
		ioPrimitive.UnlockVertexBuffer();
		ioPrimitive.UnlockIndexBuffer();

		return true;
	}

	/// <summary>
	/// Structures used for drawing
	/// </summary>
	private struct FontVertex
	{
		public Float3 mPosition;
		public Float2 mTexCoord;
		public Color mColor;
	}

	/// <summary>
	/// Properties of the font. Name of the font
	/// </summary>
	private string mFontName;

	/// <summary>Height of a character</summary>
	private int mCharHeight;

	/// <summary>Height of a character in the texture</summary>
	private int mTexelHeight;

	/// <summary>Number of texels horizontally, determines the scale of mStartU, mWidth and mSpacing</summary>
	private int mHorizontalTexels;

	/// <summary>Number of texels vertically, determines the scale of mStartV</summary>
	private int mVerticalTexels;

	/// <summary>Start U in texels</summary>
	private uint16[] mStartU = new uint16[cNumChars];

	/// <summary>Start V in texels</summary>
	private uint16[] mStartV = new uint16[cNumChars];

	/// <summary>Width of character in texels</summary>
	private uint8[] mWidth = new uint8[cNumChars];

	/// <summary>Spacing between characters in texels</summary>
	// PORT-TODO(other): two-dimensional C array member of a class kind; no rule covers it, flattened as [a * cNumChars + b]
	private uint8[] mSpacing = new uint8[cNumChars * cNumChars];

	/// <summary>
	/// Structures used for drawing. Our renderer
	/// </summary>
	private Renderer mRenderer;

	/// <summary>The texture containing all characters</summary>
	private Texture mTexture;

	/// <summary>The state used to render characters</summary>
	private PipelineState mPipelineState;
}

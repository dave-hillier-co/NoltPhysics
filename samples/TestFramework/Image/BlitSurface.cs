// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

//////////////////////////////////////////////////////////////////////////////////////////
// BlitSettings
//////////////////////////////////////////////////////////////////////////////////////////

/// <summary>
/// Settings for blitting one surface to another with possibly different formats and dimensions. The blit
/// routine can use filtering or blurring on the fly. Also it can perform some other
/// basic operations like converting an image to grayscale or alpha only surfaces.
/// </summary>
public struct BlitSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public BlitSettings()
	{
		mConvertRGBToAlpha = false;
		mConvertAlphaToRGB = false;
		mConvertToGrayScale = false;
		mInvertAlpha = false;
		mColorKeyAlpha = false;
		mColorKeyStart = new Color(240, 0, 240);
		mColorKeyEnd = new Color(255, 15, 255);
	}

	/// <summary>
	/// Comparison operators
	/// </summary>
	public static bool operator ==(in BlitSettings inLHS, in BlitSettings inRHS)
	{
		return inLHS.mConvertRGBToAlpha == inRHS.mConvertRGBToAlpha
			&& inLHS.mConvertAlphaToRGB == inRHS.mConvertAlphaToRGB
			&& inLHS.mConvertToGrayScale == inRHS.mConvertToGrayScale
			&& inLHS.mInvertAlpha == inRHS.mInvertAlpha
			&& inLHS.mColorKeyAlpha == inRHS.mColorKeyAlpha
			&& inLHS.mColorKeyStart == inRHS.mColorKeyStart
			&& inLHS.mColorKeyEnd == inRHS.mColorKeyEnd
			&& inLHS.mZoomSettings == inRHS.mZoomSettings;
	}

	public static bool operator !=(in BlitSettings inLHS, in BlitSettings inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override bool Equals(object inObject)
	{
		return inObject is BlitSettings other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Default settings
	/// </summary>
	public static readonly BlitSettings sDefault = new BlitSettings();

	/// <summary>
	/// Special operations that can be applied during the blit.
	/// Convert RGB values to alpha values (RGB values remain untouched)
	/// </summary>
	public bool mConvertRGBToAlpha;

	/// <summary>Convert alpha values to grayscale RGB values (Alpha values remain untouched)</summary>
	public bool mConvertAlphaToRGB;

	/// <summary>Convert RGB values to grayscale values (Alpha values remain untouched)</summary>
	public bool mConvertToGrayScale;

	/// <summary>Invert alpha values</summary>
	public bool mInvertAlpha;

	/// <summary>If true, colors in the range mColorKeyStart..mColorKeyEnd will get an alpha of 0, other colors will get an alpha of 255</summary>
	public bool mColorKeyAlpha;

	public Color mColorKeyStart;

	public Color mColorKeyEnd;

	/// <summary>Settings for resizing the image</summary>
	public ZoomSettings mZoomSettings = new ZoomSettings();
}

public static partial class TestFrameworkGlobals
{
	//////////////////////////////////////////////////////////////////////////////////////////
	// Converting from one format to another
	//////////////////////////////////////////////////////////////////////////////////////////

	private static void sComputeTranslationTable(in FormatDescription inSrcDesc, in FormatDescription inDstDesc, Span<uint32> outMask, Span<uint32> outShift, Span<uint32> outMap)
	{
		// Compute translation tables for each color component
		uint32 written_mask = 0;
		for (int c = 0; c < 4; ++c)
		{
			outMask[c] = inSrcDesc.GetComponentMask(c);
			outShift[c] = CountTrailingZeros(outMask[c]);
			uint32 src_shifted_mask = outMask[c] >> (int)outShift[c];

			uint32 dst_mask = inDstDesc.GetComponentMask(c);
			uint32 dst_shift = CountTrailingZeros(dst_mask);
			uint32 dst_shifted_mask = dst_mask >> (int)dst_shift;

			if ((written_mask & dst_mask) != 0)
			{
				dst_mask = 0;
				dst_shift = 0;
				dst_shifted_mask = 0;
			}
			else
				written_mask |= dst_mask;

			float scale = src_shifted_mask > 0 ? (float)dst_shifted_mask / src_shifted_mask : 0.0f;

			uint32 entry = 0;

			if (src_shifted_mask != 0)
				for (; entry <= src_shifted_mask; ++entry)
					outMap[256 * c + (int)entry] = (uint32)MathF.Round(scale * entry, MidpointRounding.AwayFromZero) << (int)dst_shift;

			for (; entry < 256; ++entry)
				outMap[256 * c + (int)entry] = dst_mask;
		}
	}

	private static bool sConvertImageDifferentTypes(Surface inSrc, Surface ioDst)
	{
		// Get image properties
		int sbpp = inSrc.GetBytesPerPixel();
		int dbpp = ioDst.GetBytesPerPixel();
		int width = inSrc.GetWidth();
		int height = inSrc.GetHeight();
		JPH.Assert(width == ioDst.GetWidth());
		JPH.Assert(height == ioDst.GetHeight());

		// Compute conversion map
		Span<uint32> src_mask = stackalloc uint32[4];
		Span<uint32> src_shift = stackalloc uint32[4];
		Span<uint32> map = stackalloc uint32[4 * 256];
		sComputeTranslationTable(inSrc.GetFormatDescription(), ioDst.GetFormatDescription(), src_mask, src_shift, map);

		// The macro COL(s) converts color s to another color given the mapping tables
		static uint32 COL(uint32 s, ReadOnlySpan<uint32> src_mask, ReadOnlySpan<uint32> src_shift, ReadOnlySpan<uint32> map)
		{
			return (map[256 * 0 + (int)((s & src_mask[0]) >> (int)src_shift[0])]
				+ map[256 * 1 + (int)((s & src_mask[1]) >> (int)src_shift[1])]
				+ map[256 * 2 + (int)((s & src_mask[2]) >> (int)src_shift[2])]
				+ map[256 * 3 + (int)((s & src_mask[3]) >> (int)src_shift[3])]);
		}

		inSrc.Lock(ESurfaceLockMode.Read);
		ioDst.Lock(ESurfaceLockMode.Write);

		// Convert the image
		for (int y = 0; y < height; ++y)
		{
			ReadOnlySpan<uint8> s = inSrc.GetScanLine(y);
			int s_end = width * sbpp;
			Span<uint8> d = ioDst.GetScanLine(y);
			int sOffset = 0;
			int dOffset = 0;

			while (sOffset < s_end)
			{
				uint32 src = 0;
				s.Slice(sOffset, sbpp).CopyTo(MemoryMarshal.AsBytes(new Span<uint32>(ref src)));
				uint32 dst = COL(src, src_mask, src_shift, map);
				MemoryMarshal.AsBytes(new ReadOnlySpan<uint32>(in dst)).Slice(0, dbpp).CopyTo(d.Slice(dOffset));
				sOffset += sbpp;
				dOffset += dbpp;
			}
		}

		inSrc.UnLock();
		ioDst.UnLock();

		return true;
	}

	private static bool sConvertImageSameTypes(Surface inSrc, Surface ioDst)
	{
		// Get image properties
		int dbpp = ioDst.GetBytesPerPixel();
		int width = inSrc.GetWidth();
		int height = inSrc.GetHeight();
		JPH.Assert(inSrc.GetFormat() == ioDst.GetFormat());
		JPH.Assert(dbpp == inSrc.GetBytesPerPixel());
		JPH.Assert(width == ioDst.GetWidth());
		JPH.Assert(height == ioDst.GetHeight());

		inSrc.Lock(ESurfaceLockMode.Read);
		ioDst.Lock(ESurfaceLockMode.Write);

		// Copy the image line by line to compensate for stride
		for (int y = 0; y < height; ++y)
			inSrc.GetScanLine(y).Slice(0, width * dbpp).CopyTo(ioDst.GetScanLine(y));

		inSrc.UnLock();
		ioDst.UnLock();

		return true;
	}

	private static bool sConvertImage(Surface inSrc, Surface ioDst)
	{
		if (inSrc.GetFormat() == ioDst.GetFormat())
			return sConvertImageSameTypes(inSrc, ioDst);
		else
			return sConvertImageDifferentTypes(inSrc, ioDst);
	}

	//////////////////////////////////////////////////////////////////////////////////////////
	// Special color conversions
	//////////////////////////////////////////////////////////////////////////////////////////

	private static void sConvertRGBToAlpha(Surface ioSurface)
	{
		// Check surface format
		JPH.Assert(ioSurface.GetFormat() == ESurfaceFormat.A8R8G8B8);

		// Get dimensions of image
		int width = ioSurface.GetWidth();
		int height = ioSurface.GetHeight();

		// Convert RGB values to alpha values
		for (int y = 0; y < height; ++y)
		{
			Span<Color> line = MemoryMarshal.Cast<uint8, Color>(ioSurface.GetScanLine(y));
			int c = 0;
			int c_end = width;

			while (c < c_end)
			{
				line[c].a = line[c].Intensity;
				++c;
			}
		}
	}

	private static void sConvertAlphaToRGB(Surface ioSurface)
	{
		// Check surface format
		JPH.Assert(ioSurface.GetFormat() == ESurfaceFormat.A8R8G8B8);

		// Get dimensions of image
		int width = ioSurface.GetWidth();
		int height = ioSurface.GetHeight();

		// Convert alpha values to RGB values
		for (int y = 0; y < height; ++y)
		{
			Span<Color> line = MemoryMarshal.Cast<uint8, Color>(ioSurface.GetScanLine(y));
			int c = 0;
			int c_end = width;

			while (c < c_end)
			{
				line[c].r = line[c].g = line[c].b = line[c].a;
				++c;
			}
		}
	}

	private static void sConvertToGrayScale(Surface ioSurface)
	{
		// Check surface format
		JPH.Assert(ioSurface.GetFormat() == ESurfaceFormat.A8R8G8B8);

		// Get dimensions of image
		int width = ioSurface.GetWidth();
		int height = ioSurface.GetHeight();

		// Convert RGB values to grayscale values
		for (int y = 0; y < height; ++y)
		{
			Span<Color> line = MemoryMarshal.Cast<uint8, Color>(ioSurface.GetScanLine(y));
			int c = 0;
			int c_end = width;

			while (c < c_end)
			{
				uint8 intensity = line[c].Intensity;
				line[c].r = intensity;
				line[c].g = intensity;
				line[c].b = intensity;
				++c;
			}
		}
	}

	private static void sInvertAlpha(Surface ioSurface)
	{
		// Check surface format
		JPH.Assert(ioSurface.GetFormat() == ESurfaceFormat.A8R8G8B8);

		// Get dimensions of image
		int width = ioSurface.GetWidth();
		int height = ioSurface.GetHeight();

		// Invert all alpha values
		for (int y = 0; y < height; ++y)
		{
			Span<Color> line = MemoryMarshal.Cast<uint8, Color>(ioSurface.GetScanLine(y));
			int c = 0;
			int c_end = width;

			while (c < c_end)
			{
				line[c].a = (uint8)(255 - line[c].a);
				++c;
			}
		}
	}

	private static void sColorKeyAlpha(Surface ioSurface, ColorArg inStart, ColorArg inEnd)
	{
		// Check surface format
		JPH.Assert(ioSurface.GetFormat() == ESurfaceFormat.A8R8G8B8);

		// Get dimensions of image
		int width = ioSurface.GetWidth();
		int height = ioSurface.GetHeight();

		// Set alpha values
		for (int y = 0; y < height; ++y)
		{
			Span<Color> line = MemoryMarshal.Cast<uint8, Color>(ioSurface.GetScanLine(y));
			int c = 0;
			int c_end = width;

			while (c < c_end)
			{
				if (line[c].r >= inStart.r && line[c].r <= inEnd.r && line[c].g >= inStart.g && line[c].g <= inEnd.g && line[c].b >= inStart.b && line[c].b <= inEnd.b)
					line[c].a = 0;
				else
					line[c].a = 255;
				++c;
			}
		}
	}

	//////////////////////////////////////////////////////////////////////////////////////////
	// BlitSurface
	//////////////////////////////////////////////////////////////////////////////////////////

	/// <summary>
	/// Copies an image from inSrc to inDst, converting it on the fly as defined by inBlitSettings
	/// </summary>
	public static bool BlitSurface(Surface inSrc, Surface ioDst)
	{
		return BlitSurface(inSrc, ioDst, BlitSettings.sDefault);
	}

	public static bool BlitSurface(Surface inSrc, Surface ioDst, in BlitSettings inBlitSettings)
	{
		// Do extra conversion options
		Surface src = inSrc;
		if (inBlitSettings.mConvertRGBToAlpha || inBlitSettings.mConvertAlphaToRGB || inBlitSettings.mConvertToGrayScale || inBlitSettings.mInvertAlpha || inBlitSettings.mColorKeyAlpha)
		{
			// Do them on A8R8G8B8 format so the conversion routines are simple
			Surface tmp = new SoftwareSurface(inSrc.GetWidth(), inSrc.GetHeight(), ESurfaceFormat.A8R8G8B8);
			sConvertImage(inSrc, tmp);
			src = tmp;

			// Perform all optional conversions
			tmp.Lock(ESurfaceLockMode.ReadWrite);

			if (inBlitSettings.mConvertRGBToAlpha)
				sConvertRGBToAlpha(tmp);

			if (inBlitSettings.mConvertAlphaToRGB)
				sConvertAlphaToRGB(tmp);

			if (inBlitSettings.mConvertToGrayScale)
				sConvertToGrayScale(tmp);

			if (inBlitSettings.mInvertAlpha)
				sInvertAlpha(tmp);

			if (inBlitSettings.mColorKeyAlpha)
				sColorKeyAlpha(tmp, inBlitSettings.mColorKeyStart, inBlitSettings.mColorKeyEnd);

			tmp.UnLock();
		}

		if (src.GetWidth() != ioDst.GetWidth() || src.GetHeight() != ioDst.GetHeight())
		{
			// Zoom the image if the destination size is not equal to the source size
			if (!ZoomImage(src, ioDst, inBlitSettings.mZoomSettings))
				return false;
		}
		else
		{
			// Convert the image if the sizes are equal
			if (!sConvertImage(src, ioDst))
				return false;
		}

		return true;
	}
}

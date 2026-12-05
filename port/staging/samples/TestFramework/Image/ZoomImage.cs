// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Filter function used to rescale the image
/// </summary>
public enum EFilter
{
	FilterBox,
	FilterTriangle,
	FilterBell,
	FilterBSpline,
	FilterLanczos3,
	FilterMitchell,
}

//////////////////////////////////////////////////////////////////////////////////////////
// ZoomSettings
//////////////////////////////////////////////////////////////////////////////////////////

/// <summary>
/// Zoom settings for ZoomImage
/// </summary>
public struct ZoomSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ZoomSettings()
	{
		mFilter = FilterMitchell;
		mWrapFilter = true;
		mBlur = 1.0f;
	}

	/// <summary>
	/// Comparison operators
	/// </summary>
	public static bool operator ==(in ZoomSettings inLHS, in ZoomSettings inRHS)
	{
		return inLHS.mFilter == inRHS.mFilter
			&& inLHS.mWrapFilter == inRHS.mWrapFilter
			&& inLHS.mBlur == inRHS.mBlur;
	}

	public static bool operator !=(in ZoomSettings inLHS, in ZoomSettings inRHS)
	{
		return !(inLHS == inRHS);
	}

	public override bool Equals(object obj)
	{
		return obj is ZoomSettings other && this == other;
	}

	public override int GetHashCode()
	{
		throw new NotSupportedException();
	}

	/// <summary>
	/// Default settings
	/// </summary>
	public static readonly ZoomSettings sDefault = new ZoomSettings();

	/// <summary>
	/// Filter function for image scaling
	/// </summary>
	public EFilter mFilter;

	/// <summary>
	/// If true, the filter will be applied wrapping around the image, this provides better results for repeating textures
	/// </summary>
	public bool mWrapFilter;

	/// <summary>
	/// If &gt; 1 then the image will be blurred, if &lt; 1 the image will be sharpened
	/// </summary>
	public float mBlur;
}

//////////////////////////////////////////////////////////////////////////////////////////
// ImageFilter
//
// Abstract class and some implementations of a filter, essentially an 1D weighting function
// which is not zero for t e [-GetSupport(), GetSupport()] and zero for all other t
// The integrand is usually 1 although it is not required for this implementation,
// since the filter is renormalized when it is sampled.
//////////////////////////////////////////////////////////////////////////////////////////

internal abstract class ImageFilter
{
	// Destructor

	// Get support of this filter (+/- the range the filter function is not zero)
	public abstract float GetSupport();

	// Sample filter function at a certain point
	public abstract float GetValue(float t);
}

internal class ImageFilterBox : ImageFilter
{
	public override float GetSupport()
	{
		return 0.5f;
	}

	public override float GetValue(float t)
	{
		if (MathF.Abs(t) <= 0.5f)
			return 1.0f;
		else
			return 0.0f;
	}
}

internal class ImageFilterTriangle : ImageFilter
{
	public override float GetSupport()
	{
		return 1.0f;
	}

	public override float GetValue(float t)
	{
		t = MathF.Abs(t);

		if (t < 1.0f)
			return 1.0f - t;
		else
			return 0.0f;
	}
}

internal class ImageFilterBell : ImageFilter
{
	public override float GetSupport()
	{
		return 1.5f;
	}

	public override float GetValue(float t)
	{
		t = MathF.Abs(t);

		if (t < 0.5f)
			return 0.75f - t * t;
		else if (t < 1.5f)
		{
			t = t - 1.5f;
			return 0.5f * t * t;
		}
		else
			return 0.0f;
	}
}

internal class ImageFilterBSpline : ImageFilter
{
	public override float GetSupport()
	{
		return 2.0f;
	}

	public override float GetValue(float t)
	{
		t = MathF.Abs(t);

		if (t < 1.0f)
		{
			float tt = t * t;
			return (0.5f * tt * t) - tt + (2.0f / 3.0f);
		}
		else if (t < 2.0f)
		{
			t = 2.0f - t;
			return (1.0f / 6.0f) * (t * t * t);
		}
		else
			return 0.0f;
	}
}

internal class ImageFilterLanczos3 : ImageFilter
{
	public override float GetSupport()
	{
		return 3.0f;
	}

	public override float GetValue(float t)
	{
		t = MathF.Abs(t);

		if (t < 3.0f)
			return Sinc(t) * Sinc(t / 3.0f);
		else
			return 0.0f;
	}

	private static float Sinc(float x)
	{
		x *= JPH_PI;

		if (MathF.Abs(x) < 1.0e-5f)
			return 1.0f;

		return Sin(x) / x;
	}

}

internal class ImageFilterMitchell : ImageFilter
{
	public override float GetSupport()
	{
		return 2.0f;
	}

	public override float GetValue(float t)
	{
		float tt = t * t;
		t = MathF.Abs(t);

		if (t < 1.0f)
			return (7.0f * (t * tt) - 12.0f * tt + (16.0f / 3.0f)) / 6.0f;
		else if (t < 2.0f)
			return ((-7.0f / 3.0f) * (t * tt) + 12.0f * tt + -20.0f * t + (32.0f / 3.0f)) / 6.0f;
		else
			return 0.0f;
	}
}

//////////////////////////////////////////////////////////////////////////////////////////
// Resizing a surface
//////////////////////////////////////////////////////////////////////////////////////////

// Structure used for zooming
internal struct Contrib
{
	public int mOffset;				// Offset of this pixel (relative to start of scanline)
	public int mWeight;				// Weight of this pixel in 0.12 fixed point format
}

public static partial class TestFrameworkGlobals
{
	public const EFilter FilterBox = EFilter.FilterBox;
	public const EFilter FilterTriangle = EFilter.FilterTriangle;
	public const EFilter FilterBell = EFilter.FilterBell;
	public const EFilter FilterBSpline = EFilter.FilterBSpline;
	public const EFilter FilterLanczos3 = EFilter.FilterLanczos3;
	public const EFilter FilterMitchell = EFilter.FilterMitchell;

	private static ImageFilterBox GetFilter_box = new ImageFilterBox();
	private static ImageFilterTriangle GetFilter_triangle = new ImageFilterTriangle();
	private static ImageFilterBell GetFilter_bell = new ImageFilterBell();
	private static ImageFilterBSpline GetFilter_bspline = new ImageFilterBSpline();
	private static ImageFilterLanczos3 GetFilter_lanczos3 = new ImageFilterLanczos3();
	private static ImageFilterMitchell GetFilter_mitchell = new ImageFilterMitchell();

	private static ImageFilter GetFilter(EFilter inFilter)
	{
		switch (inFilter)
		{
			case FilterBox:
				return GetFilter_box;
			case FilterTriangle:
				return GetFilter_triangle;
			case FilterBell:
				return GetFilter_bell;
			case FilterBSpline:
				return GetFilter_bspline;
			case FilterLanczos3:
				return GetFilter_lanczos3;
			case FilterMitchell:
				return GetFilter_mitchell;
			default:
				JPH.Assert(false);
				return GetFilter_mitchell;
		}
	}

	[SkipLocalsInit]
	private static void sPrecalculateFilter(in ZoomSettings inZoomSettings, int inOldLength, int inNewLength, int inOffsetFactor, List<List<Contrib>> outContrib)
	{
		// Get filter
		ImageFilter filter = GetFilter(inZoomSettings.mFilter);

		// Get scale
		float scale = (float)inNewLength / inOldLength;

		float fwidth, fscale;
		if (scale < 1.0f)
		{
			// Minify, broaden filter
			fwidth = filter.GetSupport() / scale;
			fscale = scale;
		}
		else
		{
			// Enlarge, filter is always used as is
			fwidth = filter.GetSupport();
			fscale = 1.0f;
		}

		// Adjust filter for blur
		fwidth *= inZoomSettings.mBlur;
		fscale /= inZoomSettings.mBlur;
		float min_fwidth = 1.0f;
		if (fwidth < min_fwidth)
		{
			fwidth = min_fwidth;
			fscale = filter.GetSupport() / min_fwidth;
		}

		// Make room for a whole scanline
		outContrib.Resize(inNewLength);

		// Loop over the whole scanline
		for (int i = 0; i < inNewLength; ++i)
		{
			// Compute center and left- and rightmost pixels affected
			float center = (float)i / scale;
			int left = (int)MathF.Floor(center - fwidth);
			int right = (int)MathF.Ceiling(center + fwidth);

			// Reserve required elements
			List<Contrib> a = outContrib[i];
			a.EnsureCapacity(right - left + 1);

			// Total sum of all weights, for renormalization of the filter
			int filter_sum = 0;

			// Compute the contributions for each
			for (int source = left; source <= right; ++source)
			{
				Contrib c;
				Unsafe.SkipInit(out c);

				// Initialize the offset
				c.mOffset = source;

				// Compute weight at this position in 0.12 fixed point
				c.mWeight = (int)(4096.0f * filter.GetValue(fscale * (center - source)));
				if (c.mWeight == 0) continue;

				// Add weight to filter total
				filter_sum += c.mWeight;

				// Reflect the filter at the edges if the filter is not to be wrapped (clamp)
				if (!inZoomSettings.mWrapFilter && (c.mOffset < 0 || c.mOffset >= inOldLength))
					c.mOffset = -c.mOffset - 1;

				// Wrap the offset so that it falls within the image
				c.mOffset = (c.mOffset % inOldLength + inOldLength) % inOldLength;

				// Check that the offset falls within the image
				JPH.Assert(c.mOffset >= 0 && c.mOffset < inOldLength);

				// Multiply the offset with the specified factor
				c.mOffset *= inOffsetFactor;

				// Add the filter element
				a.Add(c);
			}

			// Normalize the filter to 0.12 fixed point
			if (filter_sum != 0)
				for (uint n = 0; n < a.Count; ++n)
				{
					ref Contrib entry = ref CollectionsMarshal.AsSpan(a)[(int)n];
					entry.mWeight = (entry.mWeight * 4096) / filter_sum;
				}
		}
	}

	private static void sZoomHorizontal(Surface inSrc, Surface ioDst, in ZoomSettings inZoomSettings)
	{
		// Check zoom parameters
		JPH.Assert(inSrc.GetHeight() == ioDst.GetHeight());
		JPH.Assert(inSrc.GetFormat() == ioDst.GetFormat());

		int width = ioDst.GetWidth();
		int height = ioDst.GetHeight();
		int components = ioDst.GetNumberOfComponents();
		int delta_s = -components;
		int delta_d = ioDst.GetBytesPerPixel() - components;

		// Pre-calculate filter contributions for a row
		List<List<Contrib>> contrib = new List<List<Contrib>>();
		sPrecalculateFilter(inZoomSettings, inSrc.GetWidth(), ioDst.GetWidth(), inSrc.GetBytesPerPixel(), contrib);

		// Do the zoom
		for (int y = 0; y < height; ++y)
		{
			ReadOnlySpan<byte> s = inSrc.GetScanLine(y);
			Span<byte> d = ioDst.GetScanLine(y);
			int sPos = 0;
			int dPos = 0;

			for (int x = 0; x < width; ++x)
			{
				List<Contrib> line = contrib[x];
				size_t line_size_min_one = (size_t)line.Count - 1;

				int c = components;
				do
				{
					int pixel = 0;

					// Apply the filter for one color component
					size_t j = line_size_min_one;
					do
					{
						ref Contrib cmp = ref CollectionsMarshal.AsSpan(line)[(int)j];
						pixel += cmp.mWeight * s[sPos + cmp.mOffset];
					}
					while (j-- != 0);

					// Clamp the pixel value
					if (pixel <= 0)
						d[dPos] = 0;
					else if (pixel >= (255 << 12))
						d[dPos] = 255;
					else
						d[dPos] = (uint8)(pixel >> 12);

					++sPos;
					++dPos;
				}
				while (--c != 0);

				// Skip unused components if there are any
				sPos += delta_s;
				dPos += delta_d;
			}
		}
	}

	private static void sZoomVertical(Surface inSrc, Surface ioDst, in ZoomSettings inZoomSettings)
	{
		// Check zoom parameters
		JPH.Assert(inSrc.GetWidth() == ioDst.GetWidth());
		JPH.Assert(inSrc.GetFormat() == ioDst.GetFormat());

		int width = ioDst.GetWidth();
		int height = ioDst.GetHeight();
		int components = ioDst.GetNumberOfComponents();
		int delta_s = inSrc.GetBytesPerPixel() - components;
		int delta_d = ioDst.GetBytesPerPixel() - components;

		// Pre-calculate filter contributions for a row
		List<List<Contrib>> contrib = new List<List<Contrib>>();
		sPrecalculateFilter(inZoomSettings, inSrc.GetHeight(), ioDst.GetHeight(), inSrc.GetStride(), contrib);

		// Do the zoom
		for (int y = 0; y < height; ++y)
		{
			// PORT-TODO(memory): offsets address every source row (stride), so this span must cover the whole surface, not scanline 0
			ReadOnlySpan<byte> s = inSrc.GetScanLine(0);
			Span<byte> d = ioDst.GetScanLine(y);
			int sPos = 0;
			int dPos = 0;
			List<Contrib> line = contrib[y];
			size_t line_size_min_one = (size_t)line.Count - 1;

			for (int x = 0; x < width; ++x)
			{
				int c = components;
				do
				{
					int pixel = 0;

					// Apply the filter for one color component
					size_t j = line_size_min_one;
					do
					{
						ref Contrib cmp = ref CollectionsMarshal.AsSpan(line)[(int)j];
						pixel += cmp.mWeight * s[sPos + cmp.mOffset];
					}
					while (j-- != 0);

					// Clamp the pixel value
					if (pixel <= 0)
						d[dPos] = 0;
					else if (pixel >= (255 << 12))
						d[dPos] = 255;
					else
						d[dPos] = (uint8)(pixel >> 12);

					++sPos;
					++dPos;
				}
				while (--c != 0);

				// Skip unused components if there are any
				sPos += delta_s;
				dPos += delta_d;
			}
		}
	}

	public static bool ZoomImage(Surface inSrc, Surface ioDst)
	{
		return ZoomImage(inSrc, ioDst, ZoomSettings.sDefault);
	}

	/// <summary>
	/// Function to resize an image
	/// </summary>
	public static bool ZoomImage(Surface inSrc, Surface ioDst, in ZoomSettings inZoomSettings)
	{
		// Get filter
		ImageFilter filter = GetFilter(inZoomSettings.mFilter);

		// Determine the temporary format that will require the least amount of components to be zoomed and the least amount of bytes pushed around
		ESurfaceFormat tmp_format;
		ESurfaceFormat src_format = inSrc.GetClosest8BitFormat();
		ESurfaceFormat dst_format = ioDst.GetClosest8BitFormat();
		FormatDescription src_desc = GetFormatDescription(src_format);
		FormatDescription dst_desc = GetFormatDescription(dst_format);
		if (src_desc.GetNumberOfComponents() < dst_desc.GetNumberOfComponents())
			tmp_format = src_format;
		else if (src_desc.GetNumberOfComponents() > dst_desc.GetNumberOfComponents())
			tmp_format = dst_format;
		else if (src_desc.GetBytesPerPixel() < dst_desc.GetBytesPerPixel())
			tmp_format = src_format;
		else
			tmp_format = dst_format;

		// Create temporary source buffer if necessary
		Surface src = inSrc;
		if (inSrc.GetFormat() != tmp_format)
		{
			Surface tmp = new SoftwareSurface(inSrc.GetWidth(), inSrc.GetHeight(), tmp_format);
			if (!BlitSurface(inSrc, tmp))
				return false;
			src = tmp;
		}

		// Create temporary destination buffer if necessary
		Surface dst = ioDst;
		if (ioDst.GetFormat() != tmp_format)
			dst = new SoftwareSurface(ioDst.GetWidth(), ioDst.GetHeight(), tmp_format);

		src.Lock(ESurfaceLockMode.Read);
		dst.Lock(ESurfaceLockMode.Write);

		if (src.GetWidth() == dst.GetWidth())
		{
			// Only vertical zoom required
			sZoomVertical(src, dst, inZoomSettings);
		}
		else if (src.GetHeight() == dst.GetHeight())
		{
			// Only horizontal zoom required
			sZoomHorizontal(src, dst, inZoomSettings);
		}
		else
		{
			// Determine most optimal order
			float operations_vh = (float)dst.GetWidth() * (filter.GetSupport() * src.GetHeight() + filter.GetSupport() * dst.GetHeight());
			float operations_hv = (float)dst.GetHeight() * (filter.GetSupport() * src.GetWidth() + filter.GetSupport() * dst.GetWidth());
			if (operations_vh < operations_hv)
			{
				// Create temporary buffer to hold the vertical scale
				Surface tmp = new SoftwareSurface(src.GetWidth(), dst.GetHeight(), tmp_format);
				tmp.Lock(ESurfaceLockMode.ReadWrite);

				// First scale vertically then horizontally
				sZoomVertical(src, tmp, inZoomSettings);
				sZoomHorizontal(tmp, dst, inZoomSettings);

				tmp.UnLock();
			}
			else
			{
				// Create temporary buffer to hold the horizontal scale
				Surface tmp = new SoftwareSurface(dst.GetWidth(), src.GetHeight(), tmp_format);
				tmp.Lock(ESurfaceLockMode.ReadWrite);

				// First scale horizontally then vertically
				sZoomHorizontal(src, tmp, inZoomSettings);
				sZoomVertical(tmp, dst, inZoomSettings);

				tmp.UnLock();
			}
		}

		src.UnLock();
		dst.UnLock();

		// Convert to destination if required
		if (dst != ioDst)
			if (!BlitSurface(dst, ioDst))
				return false;

		return true;
	}
}

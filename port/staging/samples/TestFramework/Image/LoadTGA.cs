// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

[StructLayout(LayoutKind.Sequential, Pack = 1)]
public struct TGAHeader
{
	public uint8			mIDLength;
	public uint8			mColorMapType;
	public uint8			mImageType;
	public uint16			mColorMapFirstEntryIndex;
	public uint16			mColorMapLength;
	public uint8			mColorMapEntrySize;
	public uint16			mXOrigin;
	public uint16			mYOrigin;
	public uint16			mWidth;
	public uint16			mHeight;
	public uint8			mPixelDepth;
	public uint8			mImageDescriptor;
}

/// <summary>
/// Image routines, loads a Targa (TGA) file.
/// </summary>
public static partial class TestFrameworkGlobals
{
	[SkipLocalsInit]
	public static Surface? LoadTGA(Stream inStream)
	{
		bool loaded = true;
		bool failed = false;

		// Read header
		Unsafe.SkipInit(out TGAHeader header);
		failed |= inStream.ReadAtLeast(MemoryMarshal.AsBytes(new Span<TGAHeader>(ref header)), Unsafe.SizeOf<TGAHeader>(), throwOnEndOfStream: false) < Unsafe.SizeOf<TGAHeader>();
		if (failed)
			return null;

		// Get properties
		int bytes_per_pixel = (header.mPixelDepth + 7) >> 3;
		int scan_width = bytes_per_pixel * header.mWidth;

		// Check type
		if (header.mImageType < 1 || header.mImageType > 2)
		{
			Trace("Not a readable TGA");
			return null;
		}

		// Check compression
		if ((header.mImageType == 1 && header.mColorMapType != 1) || (header.mImageType == 2 && header.mColorMapType != 0))
		{
			Trace("Not an uncompressed TGA");
			return null;
		}

		Surface? surface = null;

		if (header.mPixelDepth == 8)
		{
			// Determine pixel format
			ESurfaceFormat format;
			int pixel_size;
			switch (header.mColorMapEntrySize)
			{
			case 15:	format = ESurfaceFormat.X1R5G5B5;	pixel_size = 2;		break;
			case 16:	format = ESurfaceFormat.X1R5G5B5;	pixel_size = 2;		break;
			case 24:	format = ESurfaceFormat.R8G8B8;		pixel_size = 3;		break;
			case 32:	format = ESurfaceFormat.A8R8G8B8;	pixel_size = 4;		break;
			default:	Trace("Has invalid format");		return null;
			}

			// Seek to beginning of palette
			inStream.Seek(Unsafe.SizeOf<TGAHeader>() + header.mIDLength, SeekOrigin.Begin);

			// Load palette
			int pal_bytes = pixel_size * header.mColorMapLength;
			uint8[] palette = new uint8[pal_bytes];
			failed |= inStream.ReadAtLeast(palette, pal_bytes, throwOnEndOfStream: false) < pal_bytes;
			loaded = loaded && !failed;

			// Convert pixel data to a surface
			surface = new SoftwareSurface(header.mWidth, header.mHeight, format);
			surface.Lock(ESurfaceLockMode.Write);
			uint8[] scan_line = new uint8[scan_width];
			for (int y = header.mHeight - 1; y >= 0; --y)
			{
				// Load one scan line
				failed |= inStream.ReadAtLeast(scan_line, scan_width, throwOnEndOfStream: false) < scan_width;
				loaded = loaded && !failed;

				// Copy one scan line
				Span<uint8> in_pixel = scan_line;
				// PORT-TODO(type): GetScanLine returns void * in the source; its port return type is not given in this brief, so the row is taken as Span<uint8>
				Span<uint8> out_pixel = surface.GetScanLine(y);
				for (int x = 0; x < header.mWidth; ++x, in_pixel = in_pixel.Slice(1), out_pixel = out_pixel.Slice(pixel_size))
					palette.AsSpan((in_pixel[0] - header.mColorMapFirstEntryIndex) * pixel_size, pixel_size).CopyTo(out_pixel);
			}
			surface.UnLock();

			// Release temporaries
		}
		else
		{
			// Determine pixel format
			ESurfaceFormat format;
			switch (header.mPixelDepth)
			{
			case 15:	format = ESurfaceFormat.X1R5G5B5;	break;
			case 16:	format = ESurfaceFormat.X1R5G5B5;	break;
			case 24:	format = ESurfaceFormat.R8G8B8;		break;
			case 32:	format = ESurfaceFormat.A8R8G8B8;	break;
			default:	Trace("Invalid format");	return null;
			}

			// Convert pixel data to a surface
			surface = new SoftwareSurface(header.mWidth, header.mHeight, format, scan_width);
			surface.Lock(ESurfaceLockMode.Write);
			for (int y = header.mHeight - 1; y >= 0; --y)
			{
				// PORT-TODO(type): GetScanLine returns void * in the source; its port return type is not given in this brief, so the row is taken as Span<uint8>
				failed |= inStream.ReadAtLeast(surface.GetScanLine(y).Slice(0, scan_width), scan_width, throwOnEndOfStream: false) < scan_width;
				loaded = loaded && !failed;
			}
			surface.UnLock();
		}

		return loaded ? surface : null;
	}
}

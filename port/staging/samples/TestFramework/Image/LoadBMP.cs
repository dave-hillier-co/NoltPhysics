// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

[StructLayout(LayoutKind.Sequential, Pack = 1)]
public struct BitmapFileHeader
{
	public byte mTypeB;
	public byte mTypeM;
	public uint32 mSize;
	public uint16 mReserved1;
	public uint16 mReserved2;
	public uint32 mOffBits;
}

[StructLayout(LayoutKind.Sequential, Pack = 1)]
public struct BitmapInfoHeader
{
	public uint32 mSize;
	public uint32 mWidth;
	public uint32 mHeight;
	public uint16 mPlanes;
	public uint16 mBitCount;
	public uint32 mCompression;
	public uint32 mSizeImage;
	public uint32 mXPelsPerMeter;
	public uint32 mYPelsPerMeter;
	public uint32 mClrUsed;
	public uint32 mClrImportant;
}

public static partial class TestFrameworkGlobals
{
	/// <summary>
	/// Load a windows BMP file
	/// </summary>
	[SkipLocalsInit]
	public static Surface LoadBMP(Stream inStream)
	{
		bool loaded = true;
		bool failed = false;

		// Read bitmap info
		BitmapFileHeader bfh;
		Unsafe.SkipInit(out bfh);
		failed |= inStream.ReadAtLeast(MemoryMarshal.AsBytes(new Span<BitmapFileHeader>(ref bfh)), Unsafe.SizeOf<BitmapFileHeader>(), throwOnEndOfStream: false) < Unsafe.SizeOf<BitmapFileHeader>();
		if (failed)
			return null;
		BitmapInfoHeader bih;
		Unsafe.SkipInit(out bih);
		failed |= inStream.ReadAtLeast(MemoryMarshal.AsBytes(new Span<BitmapInfoHeader>(ref bih)), Unsafe.SizeOf<BitmapInfoHeader>(), throwOnEndOfStream: false) < Unsafe.SizeOf<BitmapInfoHeader>();
		if (failed)
			return null;

		// Get properties
		int bpp = (bih.mBitCount + 7) >> 3;
		int scan_width = (int)((bih.mWidth * (uint)bpp + 3) & (~3u));

		// Check if it is a bitmap
		if (bfh.mTypeB != 'B' || bfh.mTypeM != 'M')
		{
			Trace("Not a BMP");
			return null;
		}

		// Check if bitmap is bottom-up
		if (bih.mHeight <= 0)
		{
			Trace("Not bottom-up");
			return null;
		}

		// Check if it is not compressed
		if (bih.mCompression != 0)
		{
			Trace("Is compressed");
			return null;
		}

		Surface surface = null;

		if (bih.mBitCount == 8)
		{
			// Load palette
			uint32[] palette = new uint32[256];
			int pal_bytes = (int)(4 * (bih.mClrUsed != 0 ? bih.mClrUsed : 256));
			failed |= inStream.ReadAtLeast(MemoryMarshal.AsBytes(palette.AsSpan()).Slice(0, pal_bytes), pal_bytes, throwOnEndOfStream: false) < pal_bytes;
			loaded = loaded && !failed;

			// Seek to image data
			inStream.Seek(bfh.mOffBits, SeekOrigin.Begin);

			// Convert pixel data to a surface
			surface = new SoftwareSurface(bih.mWidth, bih.mHeight, ESurfaceFormat.X8R8G8B8);
			surface.Lock(ESurfaceLockMode.Write);
			uint8[] scan_line = new uint8[scan_width];
			for (int y = (int)(bih.mHeight - 1); y >= 0; --y)
			{
				// Load one scan line
				failed |= inStream.ReadAtLeast(scan_line.AsSpan(), scan_width, throwOnEndOfStream: false) < scan_width;
				loaded = loaded && !failed;

				// Copy one scan line
				int in_pixel = 0;
				Span<uint32> out_pixel = MemoryMarshal.Cast<byte, uint32>(surface.GetScanLine(y));
				for (uint x = 0; x < bih.mWidth; ++x, ++in_pixel)
					out_pixel[(int)x] = palette[scan_line[in_pixel]];
			}
			surface.UnLock();

			// Release temporaries
		}
		else
		{
			// Determine pixel format
			ESurfaceFormat format;
			switch (bih.mBitCount)
			{
			case 16:	format = ESurfaceFormat.X1R5G5B5;	break;
			case 24:	format = ESurfaceFormat.R8G8B8;	break;
			default:	Trace("Has invalid format");		return null;
			}

			// Seek to image data
			inStream.Seek(bfh.mOffBits, SeekOrigin.Begin);

			// Convert pixel data to a surface
			surface = new SoftwareSurface(bih.mWidth, bih.mHeight, format, scan_width);
			surface.Lock(ESurfaceLockMode.Write);
			for (int y = (int)(bih.mHeight - 1); y >= 0; --y)
			{
				failed |= inStream.ReadAtLeast(surface.GetScanLine(y).Slice(0, scan_width), scan_width, throwOnEndOfStream: false) < scan_width;
				loaded = loaded && !failed;
			}
			surface.UnLock();
		}

		return loaded ? surface : null;
	}

	/// <summary>
	/// Write a windows BMP file
	/// </summary>
	[SkipLocalsInit]
	public static bool SaveBMP(Surface inSurface, Stream inStream)
	{
		bool stored = true;

		// Convert surface if required
		Surface src = inSurface;
		Surface tmp_src = null;
		if (inSurface.GetFormat() != ESurfaceFormat.R8G8B8)
		{
			tmp_src = new SoftwareSurface(inSurface.GetWidth(), inSurface.GetHeight(), ESurfaceFormat.R8G8B8);
			BlitSurface(inSurface, tmp_src);
			src = tmp_src;
		}

		// Lock the surface
		src.Lock(ESurfaceLockMode.Read);
		JPH.Assert(src.GetStride() % 4 == 0);

		BitmapFileHeader bfh;
		Unsafe.SkipInit(out bfh);
		BitmapInfoHeader bih;
		Unsafe.SkipInit(out bih);

		// Fill in headers
		bfh.mTypeB				= (byte)'B';
		bfh.mTypeM				= (byte)'M';
		bfh.mSize				= (uint32)(Unsafe.SizeOf<BitmapFileHeader>() + Unsafe.SizeOf<BitmapInfoHeader>() + src.GetHeight() * src.GetStride());
		bfh.mReserved1			= 0;
		bfh.mReserved2			= 0;
		bfh.mOffBits			= (uint32)(Unsafe.SizeOf<BitmapFileHeader>() + Unsafe.SizeOf<BitmapInfoHeader>());

		bih.mSize				= (uint32)Unsafe.SizeOf<BitmapInfoHeader>();
		bih.mWidth				= (uint32)src.GetWidth();
		bih.mHeight				= (uint32)src.GetHeight();
		bih.mPlanes				= 1;
		bih.mBitCount			= 24;
		bih.mCompression		= 0;
		bih.mSizeImage			= (uint32)(src.GetHeight() * src.GetStride());
		bih.mXPelsPerMeter		= 300;
		bih.mYPelsPerMeter		= 300;
		bih.mClrUsed			= 0;
		bih.mClrImportant		= 0;

		// Write headers
		inStream.Write(MemoryMarshal.AsBytes(new Span<BitmapFileHeader>(ref bfh)));
		// PORT-TODO(other): a raw Stream has no fail() after a write; .NET throws on a failed write
		// stored = stored && !inStream.fail();
		inStream.Write(MemoryMarshal.AsBytes(new Span<BitmapInfoHeader>(ref bih)));
		// PORT-TODO(other): a raw Stream has no fail() after a write; .NET throws on a failed write
		// stored = stored && !inStream.fail();

		// Write image data
		for (int y = (int)(src.GetHeight() - 1); y >= 0; --y)
		{
			inStream.Write(src.GetScanLine(y).Slice(0, (int)src.GetStride()));
			// PORT-TODO(other): a raw Stream has no fail() after a write; .NET throws on a failed write
			// stored = stored && !inStream.fail();
		}

		src.UnLock();

		return stored;
	}
}

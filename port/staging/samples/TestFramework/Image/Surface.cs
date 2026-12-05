// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Possible lock modes of a Surface
/// </summary>
public enum ESurfaceLockMode : uint
{
	/// <summary>
	/// Not locked, cannot be used as a parameter
	/// </summary>
	None = 0 << 0,
	Read = 1 << 0,
	Write = 2 << 0,
	ReadWrite = Read | Write,
}

/// <summary>
/// Possible surface formats, most significant bit (MSB) first
/// </summary>
public enum ESurfaceFormat : uint
{
	/// <summary>
	/// 4 bit alpha, 4 bit luminance (grayscale)
	/// </summary>
	A4L4,
	/// <summary>
	/// 8 bit luminance (grayscale)
	/// </summary>
	L8,
	/// <summary>
	/// 8 bit alpha
	/// </summary>
	A8,
	/// <summary>
	/// 8 bit luminance and 8 bit alpha
	/// </summary>
	A8L8,
	/// <summary>
	/// 16 bit RGB
	/// </summary>
	R5G6B5,
	/// <summary>
	/// 16 bit RGB
	/// </summary>
	X1R5G5B5,
	/// <summary>
	/// 16 bit RGB
	/// </summary>
	X4R4G4B4,
	/// <summary>
	/// 16 bit RGBA
	/// </summary>
	A1R5G5B5,
	/// <summary>
	/// 16 bit RGBA
	/// </summary>
	A4R4G4B4,
	/// <summary>
	/// 24 bit RGB
	/// </summary>
	R8G8B8,
	/// <summary>
	/// 24 bit BGR
	/// </summary>
	B8G8R8,
	/// <summary>
	/// 32 bit RGB
	/// </summary>
	X8R8G8B8,
	/// <summary>
	/// 32 bit RGB
	/// </summary>
	X8B8G8R8,
	/// <summary>
	/// 32 bit RGBA
	/// </summary>
	A8R8G8B8,
	/// <summary>
	/// 32 bit BGRA
	/// </summary>
	A8B8G8R8,
	/// <summary>
	/// Invalid value
	/// </summary>
	Invalid,
	/// <summary>
	/// Number of pixel formats
	/// </summary>
	Count = Invalid,
}

/// <summary>
/// Description of a surface format
/// </summary>
public struct FormatDescription
{
	/// <summary>
	/// Constructor
	/// </summary>
	public FormatDescription(string inFormatName, int inBitsPerPixel, int inNumberOfComponents, ESurfaceFormat inClosest8BitFormat, ESurfaceFormat inClosestAlphaFormat, uint32 inRedMask, uint32 inGreenMask, uint32 inBlueMask, uint32 inAlphaMask)
	{
		mFormatName = inFormatName;
		mBitsPerPixel = inBitsPerPixel;
		mNumberOfComponents = inNumberOfComponents;
		mClosest8BitFormat = inClosest8BitFormat;
		mClosestAlphaFormat = inClosestAlphaFormat;
		mRedMask = inRedMask;
		mGreenMask = inGreenMask;
		mBlueMask = inBlueMask;
		mAlphaMask = inAlphaMask;
	}

	/// <summary>
	/// General properties
	/// </summary>
	public readonly string GetFormatName()
	{
		return mFormatName;
	}

	public readonly int GetBytesPerPixel()
	{
		return (mBitsPerPixel + 7) >> 3;
	}

	public readonly int GetNumberOfComponents()
	{
		return mNumberOfComponents;
	}

	public readonly ESurfaceFormat GetClosest8BitFormat()
	{
		return mClosest8BitFormat;
	}

	public readonly ESurfaceFormat GetClosestAlphaFormat()
	{
		return mClosestAlphaFormat;
	}

	/// <summary>
	/// Bitcounts for the various components of the image
	/// </summary>
	public readonly int GetBitsPerPixel()
	{
		return mBitsPerPixel;
	}

	public readonly int GetRedBitsPerPixel()
	{
		return (int)CountBits(mRedMask);
	}

	public readonly int GetGreenBitsPerPixel()
	{
		return (int)CountBits(mGreenMask);
	}

	public readonly int GetBlueBitsPerPixel()
	{
		return (int)CountBits(mBlueMask);
	}

	public readonly int GetAlphaBitsPerPixel()
	{
		return (int)CountBits(mAlphaMask);
	}

	public readonly int GetComponentBitCount(int inComponent)
	{
		return (int)CountBits(GetComponentMask(inComponent));
	}

	/// <summary>
	/// Bitmasks indicating the various components of the image
	/// </summary>
	public readonly uint32 GetRedMask()
	{
		return mRedMask;
	}

	public readonly uint32 GetGreenMask()
	{
		return mGreenMask;
	}

	public readonly uint32 GetBlueMask()
	{
		return mBlueMask;
	}

	public readonly uint32 GetAlphaMask()
	{
		return mAlphaMask;
	}

	// PORT-TODO(memory): *(&mRedMask + inComponent) reads the consecutive mask fields by offset from mRedMask; no C# form is decided here
	public readonly uint32 GetComponentMask(int inComponent)
	{
		return Unsafe.Add(ref Unsafe.AsRef(in mRedMask), inComponent);
	}

	/// <summary>
	/// Convert a single color
	/// </summary>
	public readonly uint32 Encode(ColorArg inColor)
	{
		uint32 col = 0;
		uint32 written_mask = 0;

		// Loop through all components
		for (int c = 0; c < 4; ++c)
		{
			// Check that we have not yet written this part of the color yet
			uint32 mask = GetComponentMask(c);
			if ((written_mask & mask) != 0) continue;
			written_mask |= mask;

			// Or in this component
			col |= (uint32)(int)Math.Round((1.0f / 255.0f) * mask * inColor.Invoke(c), MidpointRounding.AwayFromZero) & mask;
		}

		return col;
	}

	public readonly Color Decode(uint32 inColor)
	{
		Color col = new Color(0, 0, 0, 0);

		// Loop through all components
		for (int c = 0; c < 4; ++c)
		{
			uint32 mask = GetComponentMask(c);
			if (mask != 0)
			{
				uint32 shift = (uint32)CountTrailingZeros(mask);
				uint32 shifted_color = (inColor & mask) >> (int)shift;
				uint32 shifted_mask = mask >> (int)shift;
				// PORT-TODO(other): col(c) assigns through Color::operator(), which maps to Invoke, a method that returns a value; no assignable form is decided here
				col.Invoke(c) = (uint8)((255 * shifted_color + 127) / shifted_mask);
			}
			else
				// PORT-TODO(other): col(c) assigns through Color::operator(), which maps to Invoke, a method that returns a value; no assignable form is decided here
				col.Invoke(c) = 255;
		}

		return col;
	}

	private string mFormatName;
	/// <summary>
	/// Number of bits per pixel
	/// </summary>
	private int mBitsPerPixel;
	/// <summary>
	/// Number of color components per pixel
	/// </summary>
	private int mNumberOfComponents;
	/// <summary>
	/// Closest matching format that has 8 bit color components
	/// </summary>
	private ESurfaceFormat mClosest8BitFormat;
	/// <summary>
	/// Closest matching format that has an alpha channel
	/// </summary>
	private ESurfaceFormat mClosestAlphaFormat;

	/// <summary>
	/// Bitmasks indicating which bits are used by which color components
	/// </summary>
	private uint32 mRedMask;
	private uint32 mGreenMask;
	private uint32 mBlueMask;
	private uint32 mAlphaMask;
}

public static partial class TestFrameworkGlobals
{
	// Format descriptions
	private static FormatDescription[] sFormats =
	{
		//				   Description	BPP		#CMP	Closest 8 Bit				Closest Alpha				Red Mask	Green Mask	Blue Mask	Alpha Mask
		new FormatDescription("A4L4",		8,		2,		ESurfaceFormat.A8L8,		ESurfaceFormat.A4L4,		0x0000000f, 0x0000000f, 0x0000000f, 0x000000f0),
		new FormatDescription("L8",			8,		1,		ESurfaceFormat.L8,			ESurfaceFormat.A8L8,		0x000000ff,	0x000000ff,	0x000000ff, 0x00000000),
		new FormatDescription("A8",			8,		1,		ESurfaceFormat.A8,			ESurfaceFormat.A8,			0x00000000,	0x00000000,	0x00000000, 0x000000ff),
		new FormatDescription("A8L8",		16,		2,		ESurfaceFormat.A8L8,		ESurfaceFormat.A8L8,		0x000000ff, 0x000000ff, 0x000000ff, 0x0000ff00),
		new FormatDescription("R5G6B5",		16,		3,		ESurfaceFormat.R8G8B8,		ESurfaceFormat.A1R5G5B5,	0x0000f800,	0x000007e0,	0x0000001f, 0x00000000),
		new FormatDescription("X1R5G5B5",	16,		3,		ESurfaceFormat.R8G8B8,		ESurfaceFormat.A1R5G5B5,	0x00007c00,	0x000003e0,	0x0000001f, 0x00000000),
		new FormatDescription("X4R4G4B4",	16,		3,		ESurfaceFormat.R8G8B8,		ESurfaceFormat.A4R4G4B4,	0x00000f00,	0x000000f0,	0x0000000f, 0x00000000),
		new FormatDescription("A1R5G5B5",	16,		4,		ESurfaceFormat.A8R8G8B8,	ESurfaceFormat.A1R5G5B5,	0x00007c00,	0x000003e0,	0x0000001f, 0x00008000),
		new FormatDescription("A4R4G4B4",	16,		4,		ESurfaceFormat.A8R8G8B8,	ESurfaceFormat.A4R4G4B4,	0x00000f00,	0x000000f0,	0x0000000f, 0x0000f000),
		new FormatDescription("R8G8B8",		24,		3,		ESurfaceFormat.R8G8B8,		ESurfaceFormat.A8R8G8B8,	0x00ff0000,	0x0000ff00,	0x000000ff, 0x00000000),
		new FormatDescription("B8G8R8",		24,		3,		ESurfaceFormat.B8G8R8,		ESurfaceFormat.A8B8G8R8,	0x000000ff,	0x0000ff00,	0x00ff0000, 0x00000000),
		new FormatDescription("X8R8G8B8",	32,		3,		ESurfaceFormat.X8R8G8B8,	ESurfaceFormat.A8R8G8B8,	0x00ff0000,	0x0000ff00,	0x000000ff, 0x00000000),
		new FormatDescription("X8B8G8R8",	32,		3,		ESurfaceFormat.X8B8G8R8,	ESurfaceFormat.A8B8G8R8,	0x000000ff,	0x0000ff00,	0x00ff0000, 0x00000000),
		new FormatDescription("A8R8G8B8",	32,		4,		ESurfaceFormat.A8R8G8B8,	ESurfaceFormat.A8R8G8B8,	0x00ff0000,	0x0000ff00,	0x000000ff, 0xff000000),
		new FormatDescription("A8B8G8R8",	32,		4,		ESurfaceFormat.A8B8G8R8,	ESurfaceFormat.A8B8G8R8,	0x000000ff,	0x0000ff00,	0x00ff0000, 0xff000000),
		new FormatDescription("Invalid",	0,		0,		ESurfaceFormat.Invalid,		ESurfaceFormat.Invalid,		0x00000000,	0x00000000,	0x00000000, 0x00000000),
	};

	/// <summary>
	/// Get the description for a specific surface format
	/// </summary>
	public static ref readonly FormatDescription GetFormatDescription(ESurfaceFormat inFormat)
	{
		if (inFormat <= ESurfaceFormat.Invalid)
			return ref sFormats[(uint)inFormat];

		return ref sFormats[(uint)ESurfaceFormat.Invalid];
	}
}

//////////////////////////////////////////////////////////////////////////////////////////
// Surface
//
// Class that contains an image in arbitrary format
//////////////////////////////////////////////////////////////////////////////////////////

/// <summary>
/// Class that contains an image in arbitrary format
/// </summary>
public abstract class Surface
{
	/// <summary>
	/// Constructor
	/// </summary>
	public Surface(int inWidth, int inHeight, ESurfaceFormat inFormat)
	{
		mFormat = inFormat;
		mWidth = inWidth;
		mHeight = inHeight;
		mLength = 0;
		mLockMode = ESurfaceLockMode.None;
		mStride = 0;
		mData = null;
	}

	// virtual ~Surface()
	// {
	// 	JPH_ASSERT(!IsLocked());
	// 	JPH_ASSERT(mData == nullptr);
	// 	JPH_ASSERT(mStride == 0);
	// 	JPH_ASSERT(mLength == 0);
	// }

	/// <summary>
	/// Type of the image data
	/// </summary>
	public ref readonly FormatDescription GetFormatDescription()
	{
		return ref TestFrameworkGlobals.GetFormatDescription(mFormat);
	}

	public string GetFormatName()
	{
		return GetFormatDescription().GetFormatName();
	}

	public int GetBytesPerPixel()
	{
		return GetFormatDescription().GetBytesPerPixel();
	}

	public int GetNumberOfComponents()
	{
		return GetFormatDescription().GetNumberOfComponents();
	}

	public ESurfaceFormat GetClosest8BitFormat()
	{
		return GetFormatDescription().GetClosest8BitFormat();
	}

	public int GetBitsPerPixel()
	{
		return GetFormatDescription().GetBitsPerPixel();
	}

	public int GetRedBitsPerPixel()
	{
		return GetFormatDescription().GetRedBitsPerPixel();
	}

	public int GetGreenBitsPerPixel()
	{
		return GetFormatDescription().GetGreenBitsPerPixel();
	}

	public int GetBlueBitsPerPixel()
	{
		return GetFormatDescription().GetBlueBitsPerPixel();
	}

	public int GetAlphaBitsPerPixel()
	{
		return GetFormatDescription().GetAlphaBitsPerPixel();
	}

	public int GetComponentBitCount(int inComponent)
	{
		return GetFormatDescription().GetComponentBitCount(inComponent);
	}

	public uint32 GetRedMask()
	{
		return GetFormatDescription().GetRedMask();
	}

	public uint32 GetGreenMask()
	{
		return GetFormatDescription().GetGreenMask();
	}

	public uint32 GetBlueMask()
	{
		return GetFormatDescription().GetBlueMask();
	}

	public uint32 GetAlphaMask()
	{
		return GetFormatDescription().GetAlphaMask();
	}

	public uint32 GetComponentMask(int inComponent)
	{
		return GetFormatDescription().GetComponentMask(inComponent);
	}

	/// <summary>
	/// Get properties of this surface
	/// </summary>
	public ESurfaceFormat GetFormat()
	{
		return mFormat;
	}

	public int GetWidth()
	{
		return mWidth;
	}

	public int GetHeight()
	{
		return mHeight;
	}

	/// <summary>
	/// Sets the image to a specific color
	/// </summary>
	public void Clear()
	{
		Clear(Color.sBlack);
	}

	public void Clear(ColorArg inColor)
	{
		Lock(ESurfaceLockMode.Write);

		// Get image properties
		int bpp = GetBytesPerPixel();
		int width = GetWidth();
		int height = GetHeight();

		// Determine clear color
		uint32 col = GetFormatDescription().Encode(inColor);

		// Clear the image
		for (int y = 0; y < height; ++y)
		{
			Span<uint8> scanLine = GetScanLine(y);
			int d = 0;
			int d_end = width * bpp;

			while (d < d_end)
			{
				MemoryMarshal.AsBytes(new Span<uint32>(ref col)).Slice(0, bpp).CopyTo(scanLine.Slice(d));
				d += bpp;
			}
		}

		UnLock();
	}

	/// <summary>
	/// Locking functions
	/// </summary>
	public void Lock(ESurfaceLockMode inMode)
	{
		// Check if this resource can be locked
		JPH.Assert(!IsLocked());
		JPH.Assert(((uint)inMode & (uint)ESurfaceLockMode.ReadWrite) != 0);

		// Store mode
		mLockMode = inMode;

		// Lock the buffer
		HardwareLock();

		// Check that data and stride were filled in
		JPH.Assert(mData != null);
		JPH.Assert(mStride > 0);
		JPH.Assert(mLength > 0);
	}

	public void UnLock()
	{
		// Check if this resource was locked
		JPH.Assert(IsLocked());

		// Unlock the hardware resource
		HardwareUnLock();

		// Reset members, so we are sure they will be set next time
		mLockMode = ESurfaceLockMode.None;
		mStride = 0;
		mLength = 0;
		mData = null;
	}

	/// <summary>
	/// Current lock state
	/// </summary>
	public ESurfaceLockMode GetLockMode()
	{
		return mLockMode;
	}

	public bool IsLocked()
	{
		return mLockMode != ESurfaceLockMode.None;
	}

	public bool IsLockedForRead()
	{
		return ((uint)mLockMode & (uint)ESurfaceLockMode.Read) != 0;
	}

	public bool IsLockedForWrite()
	{
		return ((uint)mLockMode & (uint)ESurfaceLockMode.Write) != 0;
	}

	public bool IsLockedForReadWrite()
	{
		return IsLockedForRead() && IsLockedForWrite();
	}

	/// <summary>
	/// Access to the image data
	/// </summary>
	// const uint8 *GetData() const { JPH_ASSERT(IsLockedForRead()); return mData; }
	public uint8[] GetData()
	{
		JPH.Assert(IsLockedForWrite());
		return mData;
	}

	public int GetStride()
	{
		JPH.Assert(IsLocked());
		return mStride;
	}

	public int GetLength()
	{
		JPH.Assert(IsLocked());
		return mLength;
	}

	/// <summary>
	/// Get start of a specific scanline
	/// </summary>
	// const uint8 *GetScanLine(int inScanLine) const { JPH_ASSERT(inScanLine >= 0 && inScanLine < GetHeight()); return GetData() + inScanLine * GetStride(); }
	public Span<uint8> GetScanLine(int inScanLine)
	{
		JPH.Assert(inScanLine >= 0 && inScanLine < GetHeight());
		return GetData().AsSpan(inScanLine * GetStride());
	}

	/// <summary>
	/// These functions must be overridden by the hardware buffer
	/// </summary>
	protected abstract void HardwareLock();

	protected abstract void HardwareUnLock();

	/// <summary>
	/// Pixel format of the surface
	/// </summary>
	protected ESurfaceFormat mFormat;
	/// <summary>
	/// Width of the image
	/// </summary>
	protected int mWidth;
	/// <summary>
	/// Height of the image
	/// </summary>
	protected int mHeight;
	/// <summary>
	/// Length in bytes of the image
	/// </summary>
	protected int mLength;

	protected ESurfaceLockMode mLockMode;
	/// <summary>
	/// Width of one scanline in bytes
	/// </summary>
	protected int mStride;
	/// <summary>
	/// Pointer to image data, starting at top-left of locked rectangle
	/// </summary>
	protected uint8[] mData;
}

/// <summary>
/// Class that contains an image in arbitrary format, backed by normal memory (not device specific)
/// </summary>
public class SoftwareSurface : Surface
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SoftwareSurface(int inWidth, int inHeight, ESurfaceFormat inFormat, int inStride = 0) :
		base(inWidth, inHeight, inFormat)
	{
		// Determine stride and length
		mPixelStride = inStride == 0 ? ((mWidth * GetBytesPerPixel() + 3) & ~3) : inStride;
		mPixelLength = mPixelStride * inHeight;

		// Allocate pixel data
		JPH.Assert(mPixelLength > 0);
		mPixelData = new uint8[mPixelLength];
	}

	// virtual ~SoftwareSurface() override
	// {
	// 	delete [] mPixelData;
	// }

	/// <summary>
	/// These functions must be overridden by the hardware buffer
	/// </summary>
	protected override void HardwareLock()
	{
		// Get pointer to data
		mData = mPixelData;
		mStride = mPixelStride;
		mLength = mPixelLength;
	}

	protected override void HardwareUnLock()
	{
	}

	protected uint8[] mPixelData;
	protected int mPixelStride;
	protected int mPixelLength;
}

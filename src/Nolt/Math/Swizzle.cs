// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	/// <summary>
	/// Enum indicating which component to use when swizzling
	///
	/// Use the X component
	/// </summary>
	public const int SWIZZLE_X = 0;

	/// <summary>
	/// Use the Y component
	/// </summary>
	public const int SWIZZLE_Y = 1;

	/// <summary>
	/// Use the Z component
	/// </summary>
	public const int SWIZZLE_Z = 2;

	/// <summary>
	/// Use the W component
	/// </summary>
	public const int SWIZZLE_W = 3;

	/// <summary>
	/// We always use the Z component when we don't specifically want to initialize a value, this is consistent with what is done in Vec3(x, y, z), Vec3(Float3 &amp;) and Vec3::sLoadFloat3Unsafe
	/// </summary>
	public const int SWIZZLE_UNUSED = 2;
}

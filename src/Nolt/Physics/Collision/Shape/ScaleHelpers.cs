// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Helper functions to get properties of a scaling vector
/// </summary>
public static partial class ScaleHelpers
{
	/// <summary>
	/// Minimum valid scale value. This is used to prevent division by zero when scaling a shape with a zero scale.
	/// </summary>
	public const float cMinScale = 1.0e-6f;

	/// <summary>
	/// The tolerance used to check if components of the scale vector are the same
	/// </summary>
	public const float cScaleToleranceSq = 1.0e-8f;

	/// <summary>
	/// Test if a scale is identity
	/// </summary>
	public static bool IsNotScaled(Vec3Arg inScale)
	{
		return inScale.IsClose(Vec3.sOne(), cScaleToleranceSq);
	}

	/// <summary>
	/// Test if a scale is uniform
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public static bool IsUniformScale(Vec3Arg inScale)
	{
		return inScale.Swizzle(SWIZZLE_Y, SWIZZLE_Z, SWIZZLE_X).IsClose(inScale, cScaleToleranceSq);
	}

	/// <summary>
	/// Test if a scale is uniform in XZ
	/// </summary>
	public static bool IsUniformScaleXZ(Vec3Arg inScale)
	{
		return inScale.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X).IsClose(inScale, ScaleHelpers.cScaleToleranceSq);
	}

	/// <summary>
	/// Scale the convex radius of an object
	/// </summary>
	public static float ScaleConvexRadius(float inConvexRadius, Vec3Arg inScale)
	{
		return (cDefaultConvexRadius < inConvexRadius * inScale.Abs().ReduceMin() ? cDefaultConvexRadius : inConvexRadius * inScale.Abs().ReduceMin());
	}

	/// <summary>
	/// Test if a scale flips an object inside out (which requires flipping all normals and polygon windings)
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public static bool IsInsideOut(Vec3Arg inScale)
	{
		return (CountBits((uint)(Vec3.sLess(inScale, Vec3.sZero()).GetTrues() & 0x7)) & 1) != 0;
	}

	/// <summary>
	/// Test if any of the components of the scale have a value below cMinScale
	/// </summary>
	public static bool IsZeroScale(Vec3Arg inScale)
	{
		return Vec3.sLess(inScale.Abs(), Vec3.sReplicate(cMinScale)).TestAnyXYZTrue();
	}

	/// <summary>
	/// Ensure that the scale for each component is at least cMinScale
	/// </summary>
	public static Vec3 MakeNonZeroScale(Vec3Arg inScale)
	{
		return inScale.GetSign() * Vec3.sMax(inScale.Abs(), Vec3.sReplicate(cMinScale));
	}

	/// <summary>
	/// Get the average scale if inScale, used to make the scale uniform when a shape doesn't support non-uniform scale
	/// </summary>
	public static Vec3 MakeUniformScale(Vec3Arg inScale)
	{
		return Vec3.sReplicate((inScale.GetX() + inScale.GetY() + inScale.GetZ()) / 3.0f);
	}

	/// <summary>
	/// Average the scale in XZ, used to make the scale uniform when a shape doesn't support non-uniform scale in the XZ plane
	/// </summary>
	public static Vec3 MakeUniformScaleXZ(Vec3Arg inScale)
	{
		return 0.5f * (inScale + inScale.Swizzle(SWIZZLE_Z, SWIZZLE_Y, SWIZZLE_X));
	}

	/// <summary>
	/// Checks in scale can be rotated to child shape
	/// @param inRotation Rotation of child shape
	/// @param inScale Scale in local space of parent shape
	/// @return True if the scale is valid (no shearing introduced)
	/// </summary>
	public static bool CanScaleBeRotated(QuatArg inRotation, Vec3Arg inScale)
	{
		// inScale is a scale in local space of the shape, so the transform for the shape (ignoring translation) is: T = Mat44::sScale(inScale) * mRotation.
		// when we pass the scale to the child it needs to be local to the child, so we want T = mRotation * Mat44::sScale(ChildScale).
		// Solving for ChildScale: ChildScale = mRotation^-1 * Mat44::sScale(inScale) * mRotation = mRotation^T * Mat44::sScale(inScale) * mRotation
		// If any of the off diagonal elements are non-zero, it means the scale / rotation is not compatible.
		Mat44 r = Mat44.sRotation(inRotation);
		Mat44 child_scale = r.Multiply3x3LeftTransposed(r.PostScaled(inScale));

		// Get the columns, but zero the diagonal
		Vec4 zero = Vec4.sZero();
		Vec4 c0 = Vec4.sSelect(child_scale.GetColumn4(0), zero, new UVec4(0xffffffff, 0, 0, 0)).Abs();
		Vec4 c1 = Vec4.sSelect(child_scale.GetColumn4(1), zero, new UVec4(0, 0xffffffff, 0, 0)).Abs();
		Vec4 c2 = Vec4.sSelect(child_scale.GetColumn4(2), zero, new UVec4(0, 0, 0xffffffff, 0)).Abs();

		// Check if all elements are less than epsilon
		Vec4 epsilon = Vec4.sReplicate(1.0e-6f);
		return UVec4.sAnd(UVec4.sAnd(Vec4.sLess(c0, epsilon), Vec4.sLess(c1, epsilon)), Vec4.sLess(c2, epsilon)).TestAllTrue();
	}

	/// <summary>
	/// Adjust scale for rotated child shape
	/// @param inRotation Rotation of child shape
	/// @param inScale Scale in local space of parent shape
	/// @return Rotated scale
	/// </summary>
	public static Vec3 RotateScale(QuatArg inRotation, Vec3Arg inScale)
	{
		// Get the diagonal of mRotation^T * Mat44::sScale(inScale) * mRotation (see comment at CanScaleBeRotated)
		Mat44 r = Mat44.sRotation(inRotation);
		return r.Multiply3x3LeftTransposed(r.PostScaled(inScale)).GetDiagonal3();
	}
}

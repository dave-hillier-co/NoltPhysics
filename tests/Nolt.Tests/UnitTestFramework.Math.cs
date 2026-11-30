// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#if NOLT_MATH_TYPES

using System;
using System.Runtime.CompilerServices;
using XAssert = Xunit.Assert;

namespace Nolt.Tests;

public static partial class UnitTestFramework
{
	public static void CHECK_APPROX_EQUAL(in Vec3 lhs, in Vec3 rhs, float tolerance = 1.0e-6f,
		[CallerFilePath] string file = "", [CallerLineNumber] int line = 0)
	{
		float diff = (lhs - rhs).Length();
		if (!(diff <= tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs} inRHS={rhs} diff={diff:R} inTolerance={tolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Vec4 lhs, in Vec4 rhs, float tolerance = 1.0e-6f,
		[CallerFilePath] string file = "", [CallerLineNumber] int line = 0)
	{
		float diff = (lhs - rhs).Length();
		if (!(diff <= tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs} inRHS={rhs} diff={diff:R} inTolerance={tolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Mat44 lhs, in Mat44 rhs, float tolerance = 1.0e-6f,
		[CallerFilePath] string file = "", [CallerLineNumber] int line = 0)
	{
		if (!lhs.IsClose(rhs, tolerance * tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs} inRHS={rhs} inTolerance={tolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in DMat44 lhs, in DMat44 rhs, float tolerance = 1.0e-6f,
		[CallerFilePath] string file = "", [CallerLineNumber] int line = 0)
	{
		if (!lhs.IsClose(rhs, tolerance * tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs} inRHS={rhs} inTolerance={tolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Quat lhs, in Quat rhs, float tolerance = 1.0e-6f,
		[CallerFilePath] string file = "", [CallerLineNumber] int line = 0)
	{
		bool close = lhs.IsClose(rhs, tolerance * tolerance) || lhs.IsClose(-rhs, tolerance * tolerance);
		if (!close)
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs} inRHS={rhs} inTolerance={tolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in DVec3 lhs, in DVec3 rhs, double tolerance = 1.0e-6,
		[CallerFilePath] string file = "", [CallerLineNumber] int line = 0)
	{
		if (!lhs.IsClose(rhs, tolerance * tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs} inRHS={rhs} inTolerance={tolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Float2 lhs, in Float2 rhs, float tolerance = 1.0e-6f,
		[CallerFilePath] string file = "", [CallerLineNumber] int line = 0)
	{
		Float2 vdiff = new(lhs.x - rhs.x, lhs.y - rhs.y);
		float diff = MathF.Sqrt(Square(vdiff.x) + Square(vdiff.y));
		if (!(diff <= tolerance))
			XAssert.Fail($"{file}:{line}: CHECK_APPROX_EQUAL failed: inLHS={lhs} inRHS={rhs} diff={diff:R} inTolerance={tolerance:R}");
	}
}

#endif // NOLT_MATH_TYPES

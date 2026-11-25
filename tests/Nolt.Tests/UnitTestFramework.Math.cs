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
	public static void CHECK_APPROX_EQUAL(in Vec3 inLHS, in Vec3 inRHS, float inTolerance = 1.0e-6f,
		[CallerFilePath] string inFile = "", [CallerLineNumber] int inLine = 0)
	{
		float diff = (inLHS - inRHS).Length();
		if (!(diff <= inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS} inRHS={inRHS} diff={diff:R} inTolerance={inTolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Vec4 inLHS, in Vec4 inRHS, float inTolerance = 1.0e-6f,
		[CallerFilePath] string inFile = "", [CallerLineNumber] int inLine = 0)
	{
		float diff = (inLHS - inRHS).Length();
		if (!(diff <= inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS} inRHS={inRHS} diff={diff:R} inTolerance={inTolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Mat44 inLHS, in Mat44 inRHS, float inTolerance = 1.0e-6f,
		[CallerFilePath] string inFile = "", [CallerLineNumber] int inLine = 0)
	{
		if (!inLHS.IsClose(inRHS, inTolerance * inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS} inRHS={inRHS} inTolerance={inTolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in DMat44 inLHS, in DMat44 inRHS, float inTolerance = 1.0e-6f,
		[CallerFilePath] string inFile = "", [CallerLineNumber] int inLine = 0)
	{
		if (!inLHS.IsClose(inRHS, inTolerance * inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS} inRHS={inRHS} inTolerance={inTolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Quat inLHS, in Quat inRHS, float inTolerance = 1.0e-6f,
		[CallerFilePath] string inFile = "", [CallerLineNumber] int inLine = 0)
	{
		bool close = inLHS.IsClose(inRHS, inTolerance * inTolerance) || inLHS.IsClose(-inRHS, inTolerance * inTolerance);
		if (!close)
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS} inRHS={inRHS} inTolerance={inTolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in DVec3 inLHS, in DVec3 inRHS, double inTolerance = 1.0e-6,
		[CallerFilePath] string inFile = "", [CallerLineNumber] int inLine = 0)
	{
		if (!inLHS.IsClose(inRHS, inTolerance * inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS} inRHS={inRHS} inTolerance={inTolerance:R}");
	}

	public static void CHECK_APPROX_EQUAL(in Float2 inLHS, in Float2 inRHS, float inTolerance = 1.0e-6f,
		[CallerFilePath] string inFile = "", [CallerLineNumber] int inLine = 0)
	{
		Float2 vdiff = new Float2(inLHS.x - inRHS.x, inLHS.y - inRHS.y);
		float diff = MathF.Sqrt(Square(vdiff.x) + Square(vdiff.y));
		if (!(diff <= inTolerance))
			XAssert.Fail($"{inFile}:{inLine}: CHECK_APPROX_EQUAL failed: inLHS={inLHS} inRHS={inRHS} diff={diff:R} inTolerance={inTolerance:R}");
	}
}

#endif // NOLT_MATH_TYPES

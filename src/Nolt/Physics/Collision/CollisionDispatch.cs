// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Dispatch function, main function to handle collisions between shapes
/// </summary>
public unsafe struct CollisionDispatch
{
	/// <summary>
	/// Collide 2 shapes and pass any collision on to ioCollector
	/// @param inShape1 The first shape
	/// @param inShape2 The second shape
	/// @param inScale1 Local space scale of shape 1 (scales relative to its center of mass)
	/// @param inScale2 Local space scale of shape 2 (scales relative to its center of mass)
	/// @param inCenterOfMassTransform1 Transform to transform center of mass of shape 1 into world space
	/// @param inCenterOfMassTransform2 Transform to transform center of mass of shape 2 into world space
	/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for shape 1
	/// @param inSubShapeIDCreator2 Class that tracks the current sub shape ID for shape 2
	/// @param inCollideShapeSettings Options for the CollideShape test
	/// @param ioCollector The collector that receives the results.
	/// @param inShapeFilter allows selectively disabling collisions between pairs of (sub) shapes.
	/// </summary>
	public static void sCollideShapeVsShape(Shape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector collector, ShapeFilter shapeFilter = null)
	{
		// Port: the default argument is a stack object in the source; the allocation is kept out of line so inlined callers carry no allocation path
		shapeFilter ??= sNewDefaultShapeFilter();

		// Only test shape if it passes the shape filter
		if (shapeFilter.ShouldCollide(shape1, subShapeIDCreator1.GetID(), shape2, subShapeIDCreator2.GetID()))
			((delegate*<Shape, Shape, Vec3Arg, Vec3Arg, Mat44Arg, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, in CollideShapeSettings, CollideShapeCollector, ShapeFilter, void>)System.Runtime.CompilerServices.Unsafe.Add(ref sCollideShape[0], (int)shape1.GetSubType() * NumSubShapeTypes + (int)shape2.GetSubType()))(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, collector, shapeFilter);
	}

	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
	private static ShapeFilter sNewDefaultShapeFilter() => new ShapeFilter();

	/// <summary>
	/// Cast a shape against this shape, passes any hits found to ioCollector.
	/// Note: This version takes the shape cast in local space relative to the center of mass of inShape, take a look at sCastShapeVsShapeWorldSpace if you have a shape cast in world space.
	/// @param inShapeCastLocal The shape to cast against the other shape and its start and direction.
	/// @param inShapeCastSettings Settings for performing the cast
	/// @param inShape The shape to cast against.
	/// @param inScale Local space scale for the shape to cast against (scales relative to its center of mass).
	/// @param inShapeFilter allows selectively disabling collisions between pairs of (sub) shapes.
	/// @param inCenterOfMassTransform2 Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local hit result quantities can be transformed into world space.
	/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for the casting shape
	/// @param inSubShapeIDCreator2 Class that tracks the current sub shape ID for the shape we're casting against
	/// @param ioCollector The collector that receives the results.
	/// </summary>
	public static void sCastShapeVsShapeLocalSpace(in ShapeCast shapeCastLocal, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		// Only test shape if it passes the shape filter
		if (shapeFilter.ShouldCollide(shapeCastLocal.mShape, subShapeIDCreator1.GetID(), shape, subShapeIDCreator2.GetID()))
			((delegate*<in ShapeCast, in ShapeCastSettings, Shape, Vec3Arg, ShapeFilter, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, CastShapeCollector, void>)sCastShape[(int)shapeCastLocal.mShape.GetSubType() * NumSubShapeTypes + (int)shape.GetSubType()])(in shapeCastLocal, in shapeCastSettings, shape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	/// <summary>
	/// See: sCastShapeVsShapeLocalSpace.
	/// The only difference is that the shape cast (inShapeCastWorld) is provided in world space.
	/// Note: A shape cast contains the center of mass start of the shape, if you have the world transform of the shape you probably want to construct it using ShapeCast::sFromWorldTransform.
	/// </summary>
	public static void sCastShapeVsShapeWorldSpace(in ShapeCast shapeCastWorld, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector collector)
	{
		ShapeCast local_shape_cast = shapeCastWorld.PostTransformed(centerOfMassTransform2.InversedRotationTranslation());
		sCastShapeVsShapeLocalSpace(local_shape_cast, shapeCastSettings, shape, scale, shapeFilter, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collector);
	}

	/// <summary>
	/// Function that collides 2 shapes (see sCollideShapeVsShape)
	/// </summary>
	// using CollideShape = void (*)(const Shape *inShape1, const Shape *inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, const SubShapeIDCreator &inSubShapeIDCreator1, const SubShapeIDCreator &inSubShapeIDCreator2, const CollideShapeSettings &inCollideShapeSettings, CollideShapeCollector &ioCollector, const ShapeFilter &inShapeFilter);

	/// <summary>
	/// Function that casts a shape vs another shape (see sCastShapeVsShapeLocalSpace)
	/// </summary>
	// using CastShape = void (*)(const ShapeCast &inShapeCast, const ShapeCastSettings &inShapeCastSettings, const Shape *inShape, Vec3Arg inScale, const ShapeFilter &inShapeFilter, Mat44Arg inCenterOfMassTransform2, const SubShapeIDCreator &inSubShapeIDCreator1, const SubShapeIDCreator &inSubShapeIDCreator2, CastShapeCollector &ioCollector);

	// The lambda bodies of sInit, hoisted because C# lambdas do not convert to function pointers
	private static void sInit_UnsupportedCollideShape(Shape _, Shape __, Vec3Arg ___, Vec3Arg ____, Mat44Arg _____, Mat44Arg ______, in SubShapeIDCreator _______, in SubShapeIDCreator ________, in CollideShapeSettings _________, CollideShapeCollector __________, ShapeFilter ___________) => JPH.Assert(false, "Unsupported shape pair");

	private static void sInit_UnsupportedCastShape(in ShapeCast _, in ShapeCastSettings __, Shape ___, Vec3Arg ____, ShapeFilter _____, Mat44Arg ______, in SubShapeIDCreator _______, in SubShapeIDCreator ________, CastShapeCollector _________) => JPH.Assert(false, "Unsupported shape pair");

	/// <summary>
	/// Initialize all collision functions with a function that asserts and returns no collision
	/// </summary>
	public static void sInit()
	{
		for (uint i = 0; i < NumSubShapeTypes; ++i)
			for (uint j = 0; j < NumSubShapeTypes; ++j)
			{
				if (sCollideShape[(int)i * NumSubShapeTypes + (int)j] == 0)
					sCollideShape[(int)i * NumSubShapeTypes + (int)j] = (nint)(delegate*<Shape, Shape, Vec3Arg, Vec3Arg, Mat44Arg, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, in CollideShapeSettings, CollideShapeCollector, ShapeFilter, void>)(&sInit_UnsupportedCollideShape);

				if (sCastShape[(int)i * NumSubShapeTypes + (int)j] == 0)
					sCastShape[(int)i * NumSubShapeTypes + (int)j] = (nint)(delegate*<in ShapeCast, in ShapeCastSettings, Shape, Vec3Arg, ShapeFilter, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, CastShapeCollector, void>)(&sInit_UnsupportedCastShape);
			}
	}

	/// <summary>
	/// Register a collide shape function in the collision table
	/// </summary>
	public static void sRegisterCollideShape(EShapeSubType type1, EShapeSubType type2, delegate*<Shape, Shape, Vec3Arg, Vec3Arg, Mat44Arg, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, in CollideShapeSettings, CollideShapeCollector, ShapeFilter, void> function) => sCollideShape[(int)type1 * NumSubShapeTypes + (int)type2] = (nint)function;

	/// <summary>
	/// Register a cast shape function in the collision table
	/// </summary>
	public static void sRegisterCastShape(EShapeSubType type1, EShapeSubType type2, delegate*<in ShapeCast, in ShapeCastSettings, Shape, Vec3Arg, ShapeFilter, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, CastShapeCollector, void> function) => sCastShape[(int)type1 * NumSubShapeTypes + (int)type2] = (nint)function;

	// A collision collector that flips the collision results
	private class sReversedCollideShape_ReversedCollector : CollideShapeCollector
	{
		public sReversedCollideShape_ReversedCollector(CollideShapeCollector collector)
		{
			ResetEarlyOutFraction(collector.GetEarlyOutFraction());
			SetContext(collector.GetContext());
			mCollector = collector;
		}

		public override void AddHit(in CollideShapeResult result)
		{
			// Add the reversed hit
			mCollector.AddHit(result.Reversed());

			// If our chained collector updated its early out fraction, we need to follow
			UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
		}

		private readonly CollideShapeCollector mCollector;
	}

	/// <summary>
	/// An implementation of CollideShape that swaps inShape1 and inShape2 and swaps the result back, can be registered if the collision function only exists the other way around
	/// </summary>
	public static void sReversedCollideShape(Shape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter shapeFilter)
	{
		ReversedShapeFilter shape_filter = new(shapeFilter);
		CollideShapeCollector collector = new sReversedCollideShape_ReversedCollector(ioCollector);
		sCollideShapeVsShape(shape2, shape1, scale2, scale1, centerOfMassTransform2, centerOfMassTransform1, subShapeIDCreator2, subShapeIDCreator1, collideShapeSettings, collector, shape_filter);
	}

	// A collision collector that flips the collision results
	private class sReversedCastShape_ReversedCollector : CastShapeCollector
	{
		public sReversedCastShape_ReversedCollector(CastShapeCollector collector, Vec3Arg worldDirection)
		{
			ResetEarlyOutFraction(collector.GetEarlyOutFraction());
			SetContext(collector.GetContext());
			mCollector = collector;
			mWorldDirection = worldDirection;
		}

		public override void AddHit(in ShapeCastResult result)
		{
			// Add the reversed hit
			mCollector.AddHit(result.Reversed(mWorldDirection));

			// If our chained collector updated its early out fraction, we need to follow
			UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
		}

		private readonly CastShapeCollector mCollector;
		private Vec3 mWorldDirection;
	}

	/// <summary>
	/// An implementation of CastShape that swaps inShape1 and inShape2 and swaps the result back, can be registered if the collision function only exists the other way around
	/// </summary>
	public static void sReversedCastShape(in ShapeCast shapeCast, in ShapeCastSettings shapeCastSettings, Shape shape, Vec3Arg scale, ShapeFilter shapeFilter, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, CastShapeCollector ioCollector)
	{
		// Reverse the shape cast (shape cast is in local space to shape 2)
		Mat44 com_start_inv = shapeCast.mCenterOfMassStart.InversedRotationTranslation();
		ShapeCast local_shape_cast = new(shape, scale, com_start_inv, -com_start_inv.Multiply3x3(shapeCast.mDirection));

		// Calculate the center of mass of shape 1 at start of sweep
		Mat44 shape1_com = centerOfMassTransform2 * shapeCast.mCenterOfMassStart;

		// Calculate the world space direction vector of the shape cast
		Vec3 world_direction = -centerOfMassTransform2.Multiply3x3(shapeCast.mDirection);

		// Forward the cast
		ReversedShapeFilter shape_filter = new(shapeFilter);
		CastShapeCollector collector = new sReversedCastShape_ReversedCollector(ioCollector, world_direction);
		sCastShapeVsShapeLocalSpace(local_shape_cast, shapeCastSettings, shapeCast.mShape, shapeCast.mScale, shape_filter, shape1_com, subShapeIDCreator2, subShapeIDCreator1, collector);
	}

	[System.Runtime.CompilerServices.InlineArray((int)(NumSubShapeTypes * NumSubShapeTypes))]
	public struct sCollideShape_Array
	{
		private nint mElement0;
	}

	private static sCollideShape_Array sCollideShape;

	[System.Runtime.CompilerServices.InlineArray((int)(NumSubShapeTypes * NumSubShapeTypes))]
	public struct sCastShape_Array
	{
		private nint mElement0;
	}

	private static sCastShape_Array sCastShape;
}

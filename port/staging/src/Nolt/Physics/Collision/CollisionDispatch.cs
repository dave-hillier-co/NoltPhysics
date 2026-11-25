// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Dispatch function, main function to handle collisions between shapes
/// </summary>
public struct CollisionDispatch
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
	// PORT-TODO(other): the C++ default argument `{ }` constructs a ShapeFilter; a C# default value must be a constant, so no default is given
	public static void sCollideShapeVsShape(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Only test shape if it passes the shape filter
		if (inShapeFilter.ShouldCollide(inShape1, inSubShapeIDCreator1.GetID(), inShape2, inSubShapeIDCreator2.GetID()))
			sCollideShape[(int)inShape1.GetSubType() * NumSubShapeTypes + (int)inShape2.GetSubType()](inShape1, inShape2, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, ref ioCollector, inShapeFilter);
	}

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
	public static void sCastShapeVsShapeLocalSpace(in ShapeCast inShapeCastLocal, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		// Only test shape if it passes the shape filter
		if (inShapeFilter.ShouldCollide(inShapeCastLocal.mShape, inSubShapeIDCreator1.GetID(), inShape, inSubShapeIDCreator2.GetID()))
			sCastShape[(int)inShapeCastLocal.mShape.GetSubType() * NumSubShapeTypes + (int)inShape.GetSubType()](in inShapeCastLocal, in inShapeCastSettings, inShape, inScale, inShapeFilter, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ref ioCollector);
	}

	/// <summary>
	/// See: sCastShapeVsShapeLocalSpace.
	/// The only difference is that the shape cast (inShapeCastWorld) is provided in world space.
	/// Note: A shape cast contains the center of mass start of the shape, if you have the world transform of the shape you probably want to construct it using ShapeCast::sFromWorldTransform.
	/// </summary>
	public static void sCastShapeVsShapeWorldSpace(in ShapeCast inShapeCastWorld, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		ShapeCast local_shape_cast = inShapeCastWorld.PostTransformed(inCenterOfMassTransform2.InversedRotationTranslation());
		sCastShapeVsShapeLocalSpace(local_shape_cast, inShapeCastSettings, inShape, inScale, inShapeFilter, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, ref ioCollector);
	}

	/// <summary>
	/// Function that collides 2 shapes (see sCollideShapeVsShape)
	/// </summary>
	// using CollideShape = void (*)(const Shape *inShape1, const Shape *inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, const SubShapeIDCreator &inSubShapeIDCreator1, const SubShapeIDCreator &inSubShapeIDCreator2, const CollideShapeSettings &inCollideShapeSettings, CollideShapeCollector &ioCollector, const ShapeFilter &inShapeFilter);

	/// <summary>
	/// Function that casts a shape vs another shape (see sCastShapeVsShapeLocalSpace)
	/// </summary>
	// using CastShape = void (*)(const ShapeCast &inShapeCast, const ShapeCastSettings &inShapeCastSettings, const Shape *inShape, Vec3Arg inScale, const ShapeFilter &inShapeFilter, Mat44Arg inCenterOfMassTransform2, const SubShapeIDCreator &inSubShapeIDCreator1, const SubShapeIDCreator &inSubShapeIDCreator2, CastShapeCollector &ioCollector);

	/// <summary>
	/// Initialize all collision functions with a function that asserts and returns no collision
	/// </summary>
	public static void sInit()
	{
		// PORT-TODO(other): C# lambdas do not convert to managed function pointers (delegate*); the lambda bodies are kept as written
		for (uint i = 0; i < NumSubShapeTypes; ++i)
			for (uint j = 0; j < NumSubShapeTypes; ++j)
			{
				if (sCollideShape[(int)i * NumSubShapeTypes + (int)j] == null)
					sCollideShape[(int)i * NumSubShapeTypes + (int)j] = (Shape _, Shape _, Vec3Arg _, Vec3Arg _, Mat44Arg _, Mat44Arg _, in SubShapeIDCreator _, in SubShapeIDCreator _, in CollideShapeSettings _, ref CollideShapeCollector _, ShapeFilter _) =>
					{
						JPH.Assert(false, "Unsupported shape pair");
					};

				if (sCastShape[(int)i * NumSubShapeTypes + (int)j] == null)
					sCastShape[(int)i * NumSubShapeTypes + (int)j] = (in ShapeCast _, in ShapeCastSettings _, Shape _, Vec3Arg _, ShapeFilter _, Mat44Arg _, in SubShapeIDCreator _, in SubShapeIDCreator _, ref CastShapeCollector _) =>
					{
						JPH.Assert(false, "Unsupported shape pair");
					};
			}
	}

	/// <summary>
	/// Register a collide shape function in the collision table
	/// </summary>
	public static void sRegisterCollideShape(EShapeSubType inType1, EShapeSubType inType2, delegate*<Shape, Shape, Vec3Arg, Vec3Arg, Mat44Arg, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, in CollideShapeSettings, ref CollideShapeCollector, ShapeFilter, void> inFunction)
	{
		sCollideShape[(int)inType1 * NumSubShapeTypes + (int)inType2] = inFunction;
	}

	/// <summary>
	/// Register a cast shape function in the collision table
	/// </summary>
	public static void sRegisterCastShape(EShapeSubType inType1, EShapeSubType inType2, delegate*<in ShapeCast, in ShapeCastSettings, Shape, Vec3Arg, ShapeFilter, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, ref CastShapeCollector, void> inFunction)
	{
		sCastShape[(int)inType1 * NumSubShapeTypes + (int)inType2] = inFunction;
	}

	// A collision collector that flips the collision results
	// PORT-TODO(other): base copy-constructs CollideShapeCollector; the class has virtual methods, so it has no copy constructor to call
	private class sReversedCollideShape_ReversedCollector : CollideShapeCollector
	{
		public sReversedCollideShape_ReversedCollector(ref CollideShapeCollector ioCollector) :
			base(ioCollector)
		{
			mCollector = ioCollector;
		}

		public override void AddHit(in CollideShapeResult inResult)
		{
			// Add the reversed hit
			mCollector.AddHit(inResult.Reversed());

			// If our chained collector updated its early out fraction, we need to follow
			UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
		}

		private CollideShapeCollector mCollector;
	}

	/// <summary>
	/// An implementation of CollideShape that swaps inShape1 and inShape2 and swaps the result back, can be registered if the collision function only exists the other way around
	/// </summary>
	public static void sReversedCollideShape(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		ReversedShapeFilter shape_filter = new ReversedShapeFilter(inShapeFilter);
		// PORT-TODO(type): sCollideShapeVsShape takes its collector by ref as CollideShapeCollector; the local has the derived hoisted type
		sReversedCollideShape_ReversedCollector collector = new sReversedCollideShape_ReversedCollector(ref ioCollector);
		sCollideShapeVsShape(inShape2, inShape1, inScale2, inScale1, inCenterOfMassTransform2, inCenterOfMassTransform1, inSubShapeIDCreator2, inSubShapeIDCreator1, inCollideShapeSettings, ref collector, shape_filter);
	}

	// A collision collector that flips the collision results
	// PORT-TODO(other): base copy-constructs CastShapeCollector; the class has virtual methods, so it has no copy constructor to call
	private class sReversedCastShape_ReversedCollector : CastShapeCollector
	{
		public sReversedCastShape_ReversedCollector(ref CastShapeCollector ioCollector, Vec3Arg inWorldDirection) :
			base(ioCollector)
		{
			mCollector = ioCollector;
			mWorldDirection = inWorldDirection;
		}

		public override void AddHit(in ShapeCastResult inResult)
		{
			// Add the reversed hit
			mCollector.AddHit(inResult.Reversed(mWorldDirection));

			// If our chained collector updated its early out fraction, we need to follow
			UpdateEarlyOutFraction(mCollector.GetEarlyOutFraction());
		}

		private CastShapeCollector mCollector;
		private Vec3 mWorldDirection;
	}

	/// <summary>
	/// An implementation of CastShape that swaps inShape1 and inShape2 and swaps the result back, can be registered if the collision function only exists the other way around
	/// </summary>
	public static void sReversedCastShape(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, ref CastShapeCollector ioCollector)
	{
		// Reverse the shape cast (shape cast is in local space to shape 2)
		Mat44 com_start_inv = inShapeCast.mCenterOfMassStart.InversedRotationTranslation();
		ShapeCast local_shape_cast = new ShapeCast(inShape, inScale, com_start_inv, -com_start_inv.Multiply3x3(inShapeCast.mDirection));

		// Calculate the center of mass of shape 1 at start of sweep
		Mat44 shape1_com = inCenterOfMassTransform2 * inShapeCast.mCenterOfMassStart;

		// Calculate the world space direction vector of the shape cast
		Vec3 world_direction = -inCenterOfMassTransform2.Multiply3x3(inShapeCast.mDirection);

		// Forward the cast
		ReversedShapeFilter shape_filter = new ReversedShapeFilter(inShapeFilter);
		// PORT-TODO(type): sCastShapeVsShapeLocalSpace takes its collector by ref as CastShapeCollector; the local has the derived hoisted type
		sReversedCastShape_ReversedCollector collector = new sReversedCastShape_ReversedCollector(ref ioCollector, world_direction);
		sCastShapeVsShapeLocalSpace(local_shape_cast, inShapeCastSettings, inShapeCast.mShape, inShapeCast.mScale, shape_filter, shape1_com, inSubShapeIDCreator2, inSubShapeIDCreator1, ref collector);
	}

	[System.Runtime.CompilerServices.InlineArray(NumSubShapeTypes * NumSubShapeTypes)]
	public struct sCollideShape_Array
	{
		private delegate*<Shape, Shape, Vec3Arg, Vec3Arg, Mat44Arg, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, in CollideShapeSettings, ref CollideShapeCollector, ShapeFilter, void> mElement0;
	}

	private static sCollideShape_Array sCollideShape;

	[System.Runtime.CompilerServices.InlineArray(NumSubShapeTypes * NumSubShapeTypes)]
	public struct sCastShape_Array
	{
		private delegate*<in ShapeCast, in ShapeCastSettings, Shape, Vec3Arg, ShapeFilter, Mat44Arg, in SubShapeIDCreator, in SubShapeIDCreator, ref CastShapeCollector, void> mElement0;
	}

	private static sCastShape_Array sCastShape;
}

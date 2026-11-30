// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that constructs a DecoratedShape
/// </summary>
public abstract class DecoratedShapeSettings : ShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public DecoratedShapeSettings()
	{
	}

	/// <summary>
	/// Constructor that decorates another shape
	/// </summary>
	public DecoratedShapeSettings(ShapeSettings shape)
	{
		mInnerShape = shape;
	}

	public DecoratedShapeSettings(Shape shape)
	{
		mInnerShapePtr = shape;
	}

	/// <summary>
	/// Sub shape (either this or mShapePtr needs to be filled up)
	/// </summary>
	[Serialize(0)]
	public ShapeSettings mInnerShape;

	/// <summary>
	/// Sub shape (either this or mShape needs to be filled up)
	/// </summary>
	public Shape mInnerShapePtr;

	// Memberwise copy: not in the source
	public DecoratedShapeSettings(DecoratedShapeSettings rhs)
	{
		mInnerShape = rhs.mInnerShape;
		mInnerShapePtr = rhs.mInnerShapePtr;
	}
}

/// <summary>
/// Base class for shapes that decorate another shape with extra functionality (e.g. scale, translation etc.)
/// </summary>
public abstract class DecoratedShape : Shape
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DecoratedShape(EShapeSubType subType) : base(EShapeType.Decorated, subType)
	{
	}

	public DecoratedShape(EShapeSubType subType, Shape innerShape) : base(EShapeType.Decorated, subType)
	{
		mInnerShape = innerShape;
	}

	public DecoratedShape(EShapeSubType subType, DecoratedShapeSettings settings, out Result<Shape> result) : base(EShapeType.Decorated, subType, settings, out result)
	{
		// Check that there's a shape
		if (settings.mInnerShape == null && settings.mInnerShapePtr == null)
		{
			result.SetError("Inner shape is null!");
			return;
		}

		if (settings.mInnerShapePtr != null)
		{
			// Use provided shape
			mInnerShape = settings.mInnerShapePtr;
		}
		else
		{
			// Create child shape
			Result<Shape> child_result = settings.mInnerShape.Create();
			if (!child_result.IsValid())
			{
				result = child_result;
				return;
			}
			mInnerShape = child_result.Get();
		}
	}

	/// <summary>
	/// Access to the decorated inner shape
	/// </summary>
	public Shape GetInnerShape() => mInnerShape;

	// See Shape::MustBeStatic
	public override bool MustBeStatic() => mInnerShape.MustBeStatic();

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => mInnerShape.GetCenterOfMass();

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive() => mInnerShape.GetSubShapeIDBitsRecursive();

	// See Shape::GetLeafShape
	public override Shape GetLeafShape(in SubShapeID subShapeID, out SubShapeID remainder) => mInnerShape.GetLeafShape(subShapeID, out remainder);

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID) => mInnerShape.GetMaterial(subShapeID);

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices) => mInnerShape.GetSupportingFace(subShapeID, direction, scale, centerOfMassTransform, ref vertices);

	// See Shape::GetSubShapeUserData
	public override uint64 GetSubShapeUserData(in SubShapeID subShapeID) => mInnerShape.GetSubShapeUserData(subShapeID);

	// See Shape
	public override void SaveSubShapeState(ShapeList subShapes)
	{
		subShapes.Clear();
		subShapes.Add(mInnerShape);
	}

	public override void RestoreSubShapeState(ReadOnlySpan<ShapeRefC> subShapes)
	{
		JPH.Assert(subShapes.Length == 1);
		mInnerShape = subShapes[0];
	}

	// See Shape::GetStatsRecursive
	public override Stats GetStatsRecursive(ref HashSet<Shape> visitedShapes)
	{
		// Get own stats
		Stats stats = base.GetStatsRecursive(ref visitedShapes);

		// Add child stats
		Stats child_stats = mInnerShape.GetStatsRecursive(ref visitedShapes);
		stats.mSizeBytes += child_stats.mSizeBytes;
		stats.mNumTriangles += child_stats.mNumTriangles;

		return stats;
	}

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg scale) => mInnerShape.IsValidScale(scale);

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg scale) => mInnerShape.MakeScaleValid(scale);

	protected Shape mInnerShape;
}

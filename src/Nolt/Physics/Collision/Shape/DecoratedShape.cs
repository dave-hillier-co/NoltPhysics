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
		InnerShape = shape;
	}

	public DecoratedShapeSettings(Shape shape)
	{
		InnerShapePtr = shape;
	}

	/// <summary>
	/// Sub shape (either this or mShapePtr needs to be filled up)
	/// </summary>
	[Serialize(0, "mInnerShape")]
	public ShapeSettings InnerShape;

	/// <summary>
	/// Sub shape (either this or mShape needs to be filled up)
	/// </summary>
	public Shape InnerShapePtr;

	// Memberwise copy: not in the source
	public DecoratedShapeSettings(DecoratedShapeSettings rhs)
	{
		InnerShape = rhs.InnerShape;
		InnerShapePtr = rhs.InnerShapePtr;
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
	public DecoratedShape(ShapeSubType subType) : base(ShapeType.Decorated, subType)
	{
	}

	public DecoratedShape(ShapeSubType subType, Shape innerShape) : base(ShapeType.Decorated, subType)
	{
		InnerShape = innerShape;
	}

	public DecoratedShape(ShapeSubType subType, DecoratedShapeSettings settings, out Result<Shape> result) : base(ShapeType.Decorated, subType, settings, out result)
	{
		// Check that there's a shape
		if (settings.InnerShape == null && settings.InnerShapePtr == null)
		{
			result.SetError("Inner shape is null!");
			return;
		}

		if (settings.InnerShapePtr != null)
		{
			// Use provided shape
			InnerShape = settings.InnerShapePtr;
		}
		else
		{
			// Create child shape
			Result<Shape> childResult = settings.InnerShape.Create();
			if (!childResult.IsValid())
			{
				result = childResult;
				return;
			}
			InnerShape = childResult.Get();
		}
	}

	/// <summary>
	/// Access to the decorated inner shape
	/// </summary>
	public Shape GetInnerShape() => InnerShape;

	// See Shape::MustBeStatic
	public override bool MustBeStatic() => InnerShape.MustBeStatic();

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => InnerShape.GetCenterOfMass();

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive() => InnerShape.GetSubShapeIDBitsRecursive();

	// See Shape::GetLeafShape
	public override Shape GetLeafShape(in SubShapeID subShapeID, out SubShapeID remainder) => InnerShape.GetLeafShape(subShapeID, out remainder);

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID subShapeID) => InnerShape.GetMaterial(subShapeID);

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3 direction, Vec3 scale, Mat44 centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices) => InnerShape.GetSupportingFace(subShapeID, direction, scale, centerOfMassTransform, ref vertices);

	// See Shape::GetSubShapeUserData
	public override ulong GetSubShapeUserData(in SubShapeID subShapeID) => InnerShape.GetSubShapeUserData(subShapeID);

	// See Shape
	public override void SaveSubShapeState(ShapeList subShapes)
	{
		subShapes.Clear();
		subShapes.Add(InnerShape);
	}

	public override void RestoreSubShapeState(ReadOnlySpan<ShapeRefC> subShapes)
	{
		JPH.Assert(subShapes.Length == 1);
		InnerShape = subShapes[0];
	}

	// See Shape::GetStatsRecursive
	public override Stats GetStatsRecursive(ref HashSet<Shape> visitedShapes)
	{
		// Get own stats
		Stats stats = base.GetStatsRecursive(ref visitedShapes);

		// Add child stats
		Stats childStats = InnerShape.GetStatsRecursive(ref visitedShapes);
		stats.SizeBytes += childStats.SizeBytes;
		stats.NumTriangles += childStats.NumTriangles;

		return stats;
	}

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3 scale) => InnerShape.IsValidScale(scale);

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3 scale) => InnerShape.MakeScaleValid(scale);

	protected Shape InnerShape;
}

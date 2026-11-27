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
	public DecoratedShapeSettings(ShapeSettings inShape)
	{
		mInnerShape = inShape;
	}

	public DecoratedShapeSettings(Shape inShape)
	{
		mInnerShapePtr = inShape;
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
	public DecoratedShapeSettings(DecoratedShapeSettings inRHS)
	{
		mInnerShape = inRHS.mInnerShape;
		mInnerShapePtr = inRHS.mInnerShapePtr;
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
	public DecoratedShape(EShapeSubType inSubType) : base(EShapeType.Decorated, inSubType)
	{
	}

	public DecoratedShape(EShapeSubType inSubType, Shape inInnerShape) : base(EShapeType.Decorated, inSubType)
	{
		mInnerShape = inInnerShape;
	}

	public DecoratedShape(EShapeSubType inSubType, DecoratedShapeSettings inSettings, out Result<Shape> outResult) : base(EShapeType.Decorated, inSubType, inSettings, out outResult)
	{
		// Check that there's a shape
		if (inSettings.mInnerShape == null && inSettings.mInnerShapePtr == null)
		{
			outResult.SetError("Inner shape is null!");
			return;
		}

		if (inSettings.mInnerShapePtr != null)
		{
			// Use provided shape
			mInnerShape = inSettings.mInnerShapePtr;
		}
		else
		{
			// Create child shape
			Result<Shape> child_result = inSettings.mInnerShape.Create();
			if (!child_result.IsValid())
			{
				outResult = child_result;
				return;
			}
			mInnerShape = child_result.Get();
		}
	}

	/// <summary>
	/// Access to the decorated inner shape
	/// </summary>
	public Shape GetInnerShape()
	{
		return mInnerShape;
	}

	// See Shape::MustBeStatic
	public override bool MustBeStatic()
	{
		return mInnerShape.MustBeStatic();
	}

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass()
	{
		return mInnerShape.GetCenterOfMass();
	}

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive()
	{
		return mInnerShape.GetSubShapeIDBitsRecursive();
	}

	// See Shape::GetLeafShape
	public override Shape GetLeafShape(in SubShapeID inSubShapeID, out SubShapeID outRemainder)
	{
		return mInnerShape.GetLeafShape(inSubShapeID, out outRemainder);
	}

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID)
	{
		return mInnerShape.GetMaterial(inSubShapeID);
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		mInnerShape.GetSupportingFace(inSubShapeID, inDirection, inScale, inCenterOfMassTransform, ref outVertices);
	}

	// See Shape::GetSubShapeUserData
	public override uint64 GetSubShapeUserData(in SubShapeID inSubShapeID)
	{
		return mInnerShape.GetSubShapeUserData(inSubShapeID);
	}

	// See Shape
	public override void SaveSubShapeState(ShapeList outSubShapes)
	{
		outSubShapes.Clear();
		outSubShapes.Add(mInnerShape);
	}

	public override void RestoreSubShapeState(ReadOnlySpan<ShapeRefC> inSubShapes)
	{
		JPH.Assert(inSubShapes.Length == 1);
		mInnerShape = inSubShapes[0];
	}

	// See Shape::GetStatsRecursive
	public override Stats GetStatsRecursive(ref HashSet<Shape> ioVisitedShapes)
	{
		// Get own stats
		Stats stats = base.GetStatsRecursive(ref ioVisitedShapes);

		// Add child stats
		Stats child_stats = mInnerShape.GetStatsRecursive(ref ioVisitedShapes);
		stats.mSizeBytes += child_stats.mSizeBytes;
		stats.mNumTriangles += child_stats.mNumTriangles;

		return stats;
	}

	// See Shape::IsValidScale
	public override bool IsValidScale(Vec3Arg inScale)
	{
		return mInnerShape.IsValidScale(inScale);
	}

	// See Shape::MakeScaleValid
	public override Vec3 MakeScaleValid(Vec3Arg inScale)
	{
		return mInnerShape.MakeScaleValid(inScale);
	}

	protected Shape mInnerShape;
}

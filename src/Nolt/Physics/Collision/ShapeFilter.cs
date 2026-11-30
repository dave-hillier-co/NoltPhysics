// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Filter class
/// </summary>
public class ShapeFilter
{
	// Destructor
	// virtual ~ShapeFilter() = default;

	/// <summary>
	/// Filter function to determine if we should collide with a shape. Returns true if the filter passes.
	/// This overload is called when the query doesn't have a source shape (e.g. ray cast / collide point)
	/// @param inShape2 Shape we're colliding against
	/// @param inSubShapeIDOfShape2 The sub shape ID that will lead from the root shape to inShape2 (i.e. the shape of mBodyID2)
	/// </summary>
	public virtual bool ShouldCollide(Shape inShape2, in SubShapeID inSubShapeIDOfShape2)
	{
		return true;
	}

	/// <summary>
	/// Filter function to determine if two shapes should collide. Returns true if the filter passes.
	/// This overload is called when querying a shape vs a shape (e.g. collide object / cast object).
	/// It is called at each level of the shape hierarchy, so if you have a compound shape with a box, this function will be called twice.
	/// It will not be called on triangles that are part of another shape, i.e a mesh shape will not trigger a callback per triangle. You can filter out individual triangles in the CollisionCollector::AddHit function by their sub shape ID.
	/// @param inShape1 1st shape that is colliding
	/// @param inSubShapeIDOfShape1 The sub shape ID that will lead from the root shape to inShape1 (i.e. the shape that is used to collide or cast against shape 2)
	/// @param inShape2 2nd shape that is colliding
	/// @param inSubShapeIDOfShape2 The sub shape ID that will lead from the root shape to inShape2 (i.e. the shape of mBodyID2)
	/// </summary>
	public virtual bool ShouldCollide(Shape inShape1, in SubShapeID inSubShapeIDOfShape1, Shape inShape2, in SubShapeID inSubShapeIDOfShape2)
	{
		return true;
	}

	/// <summary>
	/// Used during NarrowPhase queries and TransformedShape queries. Set to the body ID of inShape2 before calling ShouldCollide.
	/// Provides context to the filter to indicate which body is colliding.
	/// </summary>
	public BodyID mBodyID2 = new();
}

/// <summary>
/// Helper class to reverse the order of the shapes in the ShouldCollide function
/// </summary>
public class ReversedShapeFilter : ShapeFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ReversedShapeFilter(ShapeFilter inFilter)
	{
		mFilter = inFilter;
		mBodyID2 = inFilter.mBodyID2;
	}

	public override bool ShouldCollide(Shape inShape2, in SubShapeID inSubShapeIDOfShape2)
	{
		return mFilter.ShouldCollide(inShape2, inSubShapeIDOfShape2);
	}

	public override bool ShouldCollide(Shape inShape1, in SubShapeID inSubShapeIDOfShape1, Shape inShape2, in SubShapeID inSubShapeIDOfShape2)
	{
		return mFilter.ShouldCollide(inShape2, inSubShapeIDOfShape2, inShape1, inSubShapeIDOfShape1);
	}

	private readonly ShapeFilter mFilter;
}

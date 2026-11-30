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
	/// </summary>
	/// <param name="shape2">Shape we're colliding against</param>
	/// <param name="subShapeIDOfShape2">The sub shape ID that will lead from the root shape to shape2 (i.e. the shape of BodyID2)</param>
	public virtual bool ShouldCollide(Shape shape2, in SubShapeID subShapeIDOfShape2) => true;

	/// <summary>
	/// Filter function to determine if two shapes should collide. Returns true if the filter passes.
	/// This overload is called when querying a shape vs a shape (e.g. collide object / cast object).
	/// It is called at each level of the shape hierarchy, so if you have a compound shape with a box, this function will be called twice.
	/// It will not be called on triangles that are part of another shape, i.e a mesh shape will not trigger a callback per triangle. You can filter out individual triangles in the CollisionCollector::AddHit function by their sub shape ID.
	/// </summary>
	/// <param name="shape1">1st shape that is colliding</param>
	/// <param name="subShapeIDOfShape1">The sub shape ID that will lead from the root shape to shape1 (i.e. the shape that is used to collide or cast against shape 2)</param>
	/// <param name="shape2">2nd shape that is colliding</param>
	/// <param name="subShapeIDOfShape2">The sub shape ID that will lead from the root shape to shape2 (i.e. the shape of BodyID2)</param>
	public virtual bool ShouldCollide(Shape shape1, in SubShapeID subShapeIDOfShape1, Shape shape2, in SubShapeID subShapeIDOfShape2) => true;

	/// <summary>
	/// Used during NarrowPhase queries and TransformedShape queries. Set to the body ID of shape2 before calling ShouldCollide.
	/// Provides context to the filter to indicate which body is colliding.
	/// </summary>
	public BodyID BodyID2 = new();
}

/// <summary>
/// Helper class to reverse the order of the shapes in the ShouldCollide function
/// </summary>
public class ReversedShapeFilter : ShapeFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ReversedShapeFilter(ShapeFilter filter)
	{
		_filter = filter;
		BodyID2 = filter.BodyID2;
	}

	public override bool ShouldCollide(Shape shape2, in SubShapeID subShapeIDOfShape2) => _filter.ShouldCollide(shape2, subShapeIDOfShape2);

	public override bool ShouldCollide(Shape shape1, in SubShapeID subShapeIDOfShape1, Shape shape2, in SubShapeID subShapeIDOfShape2) => _filter.ShouldCollide(shape2, subShapeIDOfShape2, shape1, subShapeIDOfShape1);

	private readonly ShapeFilter _filter;
}

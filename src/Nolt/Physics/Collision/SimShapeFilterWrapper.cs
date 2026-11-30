// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// #pragma once

namespace Nolt;

/// <summary>
/// Helper class to forward ShapeFilter calls to a SimShapeFilter
/// INTERNAL CLASS DO NOT USE!
/// </summary>
public class SimShapeFilterWrapper : ShapeFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SimShapeFilterWrapper(SimShapeFilter? filter, Body body1)
	{
		_filter = filter;
		_body1 = body1;

		// Fall back to an empty filter if no simulation shape filter is set, this reduces the virtual call to 'return true'
		_finalFilter = filter != null ? this : _default;
	}

	/// <summary>Perf: puts a wrapper that a caller keeps for several bodies into the state the constructor gives</summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public void Reinitialize(SimShapeFilter? filter, Body body1)
	{
		// Perf: a reference store into a heap object is a write barrier call, so a field that keeps its reference is not stored again.
		// The default filter's body ID is a plain store and stays reset.
		if (!ReferenceEquals(_filter, filter))
		{
			_filter = filter;
			_finalFilter = filter != null ? this : _default;
		}
		_body1 = body1;
		_body2 = null;
		_default.mBodyID2 = new BodyID();
	}

	/// <summary>Perf: drops the references when the source's stack object goes out of scope, so a wrapper that is kept for reuse keeps nothing alive</summary>
	public void ClearReferences()
	{
		// Perf: mFilter is not cleared, it belongs to the physics system that owns the state and is unchanged for the next body pair
		_body1 = null!;
		_body2 = null;
	}

	/// <summary>
	/// Forward to the simulation shape filter
	/// </summary>
	public override bool ShouldCollide(Shape shape1, in SubShapeID subShapeIDOfShape1, Shape shape2, in SubShapeID subShapeIDOfShape2) => _filter.ShouldCollide(_body1, shape1, subShapeIDOfShape1, _body2, shape2, subShapeIDOfShape2);

	/// <summary>
	/// Forward to the simulation shape filter
	/// </summary>
	public override bool ShouldCollide(Shape shape2, in SubShapeID subShapeIDOfShape2) => _filter.ShouldCollide(_body1, _body1.GetShape(), new SubShapeID(), _body2, shape2, subShapeIDOfShape2);

	/// <summary>
	/// Set the body we're colliding against
	/// </summary>
	public void SetBody2(Body body2) => _body2 = body2;

	/// <summary>
	/// Returns the actual filter to use for collision detection
	/// </summary>
	public ShapeFilter GetFilter() => _finalFilter;

	private ShapeFilter _finalFilter;
	private SimShapeFilter? _filter;
	private Body _body1;
	private Body? _body2 = null;
	private readonly ShapeFilter _default = new();
}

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
		mFilter = filter;
		mBody1 = body1;

		// Fall back to an empty filter if no simulation shape filter is set, this reduces the virtual call to 'return true'
		mFinalFilter = filter != null ? this : mDefault;
	}

	/// <summary>Perf: puts a wrapper that a caller keeps for several bodies into the state the constructor gives</summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public void Reinitialize(SimShapeFilter? filter, Body body1)
	{
		// Perf: a reference store into a heap object is a write barrier call, so a field that keeps its reference is not stored again.
		// The default filter's body ID is a plain store and stays reset.
		if (!ReferenceEquals(mFilter, filter))
		{
			mFilter = filter;
			mFinalFilter = filter != null ? this : mDefault;
		}
		mBody1 = body1;
		mBody2 = null;
		mDefault.mBodyID2 = new BodyID();
	}

	/// <summary>Perf: drops the references when the source's stack object goes out of scope, so a wrapper that is kept for reuse keeps nothing alive</summary>
	public void ClearReferences()
	{
		// Perf: mFilter is not cleared, it belongs to the physics system that owns the state and is unchanged for the next body pair
		mBody1 = null!;
		mBody2 = null;
	}

	/// <summary>
	/// Forward to the simulation shape filter
	/// </summary>
	public override bool ShouldCollide(Shape shape1, in SubShapeID subShapeIDOfShape1, Shape shape2, in SubShapeID subShapeIDOfShape2) => mFilter.ShouldCollide(mBody1, shape1, subShapeIDOfShape1, mBody2, shape2, subShapeIDOfShape2);

	/// <summary>
	/// Forward to the simulation shape filter
	/// </summary>
	public override bool ShouldCollide(Shape shape2, in SubShapeID subShapeIDOfShape2) => mFilter.ShouldCollide(mBody1, mBody1.GetShape(), new SubShapeID(), mBody2, shape2, subShapeIDOfShape2);

	/// <summary>
	/// Set the body we're colliding against
	/// </summary>
	public void SetBody2(Body body2) => mBody2 = body2;

	/// <summary>
	/// Returns the actual filter to use for collision detection
	/// </summary>
	public ShapeFilter GetFilter() => mFinalFilter;

	private ShapeFilter mFinalFilter;
	private SimShapeFilter? mFilter;
	private Body mBody1;
	private Body? mBody2 = null;
	private readonly ShapeFilter mDefault = new();
}

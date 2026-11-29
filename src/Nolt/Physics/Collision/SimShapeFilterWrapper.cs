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
	public SimShapeFilterWrapper(SimShapeFilter? inFilter, Body inBody1)
	{
		mFilter = inFilter;
		mBody1 = inBody1;

		// Fall back to an empty filter if no simulation shape filter is set, this reduces the virtual call to 'return true'
		mFinalFilter = inFilter != null ? this : mDefault;
	}

	/// <summary>Perf: puts a wrapper that a caller keeps for several bodies into the state the constructor gives</summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public void Reinitialize(SimShapeFilter? inFilter, Body inBody1)
	{
		// Perf: a reference store into a heap object is a write barrier call, so a field that keeps its reference is not stored again.
		// The default filter's body ID is a plain store and stays reset.
		if (!ReferenceEquals(mFilter, inFilter))
		{
			mFilter = inFilter;
			mFinalFilter = inFilter != null ? this : mDefault;
		}
		mBody1 = inBody1;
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
	public override bool ShouldCollide(Shape inShape1, in SubShapeID inSubShapeIDOfShape1, Shape inShape2, in SubShapeID inSubShapeIDOfShape2)
	{
		return mFilter.ShouldCollide(mBody1, inShape1, inSubShapeIDOfShape1, mBody2, inShape2, inSubShapeIDOfShape2);
	}

	/// <summary>
	/// Forward to the simulation shape filter
	/// </summary>
	public override bool ShouldCollide(Shape inShape2, in SubShapeID inSubShapeIDOfShape2)
	{
		return mFilter.ShouldCollide(mBody1, mBody1.GetShape(), new SubShapeID(), mBody2, inShape2, inSubShapeIDOfShape2);
	}

	/// <summary>
	/// Set the body we're colliding against
	/// </summary>
	public void SetBody2(Body inBody2)
	{
		mBody2 = inBody2;
	}

	/// <summary>
	/// Returns the actual filter to use for collision detection
	/// </summary>
	public ShapeFilter GetFilter()
	{
		return mFinalFilter;
	}

	private ShapeFilter mFinalFilter;
	private SimShapeFilter? mFilter;
	private Body mBody1;
	private Body? mBody2 = null;
	private ShapeFilter mDefault = new ShapeFilter();
}

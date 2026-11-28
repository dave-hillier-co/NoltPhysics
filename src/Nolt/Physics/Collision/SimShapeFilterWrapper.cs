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

	// Perf: the source constructs the wrapper on the stack per body pair; here it is a class (it derives from ShapeFilter), so one
	// instance per thread is reused instead of a new wrapper and its default filter per body pair. sAcquire takes it out of the
	// slot while in use (a nested use allocates a fresh one) and puts it into the state the constructor gives.
	[ThreadStatic] private static SimShapeFilterWrapper? sThreadInstance;

	public static SimShapeFilterWrapper sAcquire(SimShapeFilter? inFilter, Body inBody1)
	{
		SimShapeFilterWrapper? wrapper = sThreadInstance;
		if (wrapper == null)
			return new SimShapeFilterWrapper(inFilter, inBody1);
		sThreadInstance = null;
		wrapper.mFilter = inFilter;
		wrapper.mBody1 = inBody1;
		wrapper.mBody2 = null;
		wrapper.mDefault.mBodyID2 = new BodyID();
		wrapper.mFinalFilter = inFilter != null ? wrapper : wrapper.mDefault;
		return wrapper;
	}

	/// <summary>Perf: puts a wrapper that a caller keeps for several bodies into the state the constructor gives</summary>
	public void Reinitialize(SimShapeFilter? inFilter, Body inBody1)
	{
		mFilter = inFilter;
		mBody1 = inBody1;
		mBody2 = null;
		mDefault.mBodyID2 = new BodyID();
		mFinalFilter = inFilter != null ? this : mDefault;
	}

	/// <summary>Perf: returns the thread instance when the source's stack object goes out of scope, releasing its references</summary>
	public void Release()
	{
		mFilter = null;
		mBody1 = null!;
		mBody2 = null;
		sThreadInstance = this;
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

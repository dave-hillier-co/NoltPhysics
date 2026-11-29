// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class Body;

/// <summary>
/// Class function to filter out bodies, returns true if test should collide with body
/// </summary>
public class BodyFilter
{
	// Destructor

	/// <summary>
	/// Filter function. Returns true if we should collide with inBodyID
	/// </summary>
	public virtual bool ShouldCollide(in BodyID inBodyID)
	{
		return true;
	}

	/// <summary>
	/// Filter function. Returns true if we should collide with inBody (this is called after the body is locked and makes it possible to filter based on body members)
	/// </summary>
	public virtual bool ShouldCollideLocked(Body inBody)
	{
		return true;
	}
}

/// <summary>
/// A simple body filter implementation that ignores a single, specified body
/// </summary>
public class IgnoreSingleBodyFilter : BodyFilter
{
	/// <summary>
	/// Constructor, pass the body you want to ignore
	/// </summary>
	public IgnoreSingleBodyFilter(in BodyID inBodyID)
	{
		mBodyID = inBodyID;
	}

	/// <summary>
	/// Filter function. Returns true if we should collide with inBodyID
	/// </summary>
	public override bool ShouldCollide(in BodyID inBodyID)
	{
		return mBodyID != inBodyID;
	}

	private BodyID mBodyID = new BodyID();
}

/// <summary>
/// A simple body filter implementation that ignores multiple, specified bodies
/// </summary>
public class IgnoreMultipleBodiesFilter : BodyFilter
{
	/// <summary>
	/// Remove all bodies from the filter
	/// </summary>
	public void Clear()
	{
		mBodyIDs.Clear();
	}

	/// <summary>
	/// Reserve space for inSize body ID's
	/// </summary>
	public void Reserve(uint inSize)
	{
		mBodyIDs.EnsureCapacity((int)inSize);
	}

	/// <summary>
	/// Add a body to be ignored
	/// </summary>
	public void IgnoreBody(in BodyID inBodyID)
	{
		mBodyIDs.Add(inBodyID);
	}

	/// <summary>
	/// Filter function. Returns true if we should collide with inBodyID
	/// </summary>
	public override bool ShouldCollide(in BodyID inBodyID)
	{
		return mBodyIDs.IndexOf(inBodyID) == -1;
	}

	private List<BodyID> mBodyIDs = new List<BodyID>();
}

/// <summary>
/// Ignores a single body and chains the filter to another filter
/// </summary>
public class IgnoreSingleBodyFilterChained : BodyFilter
{
	/// <summary>
	/// Constructor
	/// </summary>
	public IgnoreSingleBodyFilterChained(BodyID inBodyID, BodyFilter inFilter)
	{
		mBodyID = inBodyID;
		mFilter = inFilter;
	}

	// Port: sets the filter up again, for a caller that keeps one instead of constructing it per query (the source constructs it on the stack)
	public void Init(BodyID inBodyID, BodyFilter inFilter)
	{
		mBodyID = inBodyID;
		mFilter = inFilter;
	}

	/// <summary>
	/// Filter function. Returns true if we should collide with inBodyID
	/// </summary>
	public override bool ShouldCollide(in BodyID inBodyID)
	{
		return inBodyID != mBodyID && mFilter.ShouldCollide(inBodyID);
	}

	/// <summary>
	/// Filter function. Returns true if we should collide with inBody (this is called after the body is locked and makes it possible to filter based on body members)
	/// </summary>
	public override bool ShouldCollideLocked(Body inBody)
	{
		return mFilter.ShouldCollideLocked(inBody);
	}

	private BodyID mBodyID = new BodyID();
	private BodyFilter mFilter;
}

#if JPH_DEBUG_RENDERER
/// <summary>
/// Class function to filter out bodies for debug rendering, returns true if body should be rendered
/// </summary>
public class BodyDrawFilter
{
	// Destructor

	/// <summary>
	/// Filter function. Returns true if inBody should be rendered
	/// </summary>
	public virtual bool ShouldDraw(Body inBody)
	{
		return true;
	}
}
#endif // JPH_DEBUG_RENDERER

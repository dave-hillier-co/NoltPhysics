// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class Body;
// class TransformedShape;

/// <summary>
/// Contract for the TraitsType parameter of CollisionCollector: the static constants it reads through TraitsType::
/// </summary>
// Required by C#: not in the source
public interface ICollisionCollectorTraits
{
	static abstract float InitialEarlyOutFraction { get; }
	static abstract float ShouldEarlyOutFraction { get; }
}

/// <summary>
/// Contract for the argument of the converting constructor of CollisionCollector: any CollisionCollector with the same TraitsType
/// </summary>
// Required by C#: not in the source
public interface ICollisionCollector<TraitsType> where TraitsType : ICollisionCollectorTraits
{
	float GetEarlyOutFraction();
	TransformedShape GetContext();
}

/// <summary>
/// Traits to use for CastRay
/// </summary>
public struct CollisionCollectorTraitsCastRay : ICollisionCollectorTraits
{
	/// <summary>
	/// For rays the early out fraction is the fraction along the line to order hits.
	/// </summary>
	public const float InitialEarlyOutFraction = 1.0f + FLT_EPSILON; // Furthest hit: Fraction is 1 + epsilon
	public const float ShouldEarlyOutFraction = 0.0f; // Closest hit: Fraction is 0

	// Required by C#: not in the source
	static float ICollisionCollectorTraits.InitialEarlyOutFraction => InitialEarlyOutFraction;
	static float ICollisionCollectorTraits.ShouldEarlyOutFraction => ShouldEarlyOutFraction;
}

/// <summary>
/// Traits to use for CastShape
/// </summary>
public struct CollisionCollectorTraitsCastShape : ICollisionCollectorTraits
{
	/// <summary>
	/// For rays the early out fraction is the fraction along the line to order hits.
	/// </summary>
	public const float InitialEarlyOutFraction = 1.0f + FLT_EPSILON; // Furthest hit: Fraction is 1 + epsilon
	public const float ShouldEarlyOutFraction = -FLT_MAX; // Deepest hit: Penetration is infinite

	// Required by C#: not in the source
	static float ICollisionCollectorTraits.InitialEarlyOutFraction => InitialEarlyOutFraction;
	static float ICollisionCollectorTraits.ShouldEarlyOutFraction => ShouldEarlyOutFraction;
}

/// <summary>
/// Traits to use for CollideShape
/// </summary>
public struct CollisionCollectorTraitsCollideShape : ICollisionCollectorTraits
{
	/// <summary>
	/// For shape collisions we use -penetration depth to order hits.
	/// </summary>
	public const float InitialEarlyOutFraction = FLT_MAX; // Most shallow hit: Separation is infinite
	public const float ShouldEarlyOutFraction = -FLT_MAX; // Deepest hit: Penetration is infinite

	// Required by C#: not in the source
	static float ICollisionCollectorTraits.InitialEarlyOutFraction => InitialEarlyOutFraction;
	static float ICollisionCollectorTraits.ShouldEarlyOutFraction => ShouldEarlyOutFraction;
}

/// <summary>
/// Traits to use for CollidePoint
/// </summary>
// using CollisionCollectorTraitsCollidePoint = CollisionCollectorTraitsCollideShape;

/// <summary>
/// Virtual interface that allows collecting multiple collision results
/// </summary>
public abstract class CollisionCollector<ResultTypeArg, TraitsType> : ICollisionCollector<TraitsType>, ICollectorContext where TraitsType : ICollisionCollectorTraits
{
	/// <summary>
	/// Declare ResultType so that derived classes can use it
	/// </summary>
	// using ResultType = ResultTypeArg;

	/// <summary>
	/// Default constructor
	/// </summary>
	public CollisionCollector() { }

	/// <summary>
	/// Constructor to initialize from another collector
	/// </summary>
	// template <class ResultTypeArg2>: C# has no generic constructors, so the argument is the ICollisionCollector<TraitsType> that every CollisionCollector<ResultTypeArg2, TraitsType> implements
	public CollisionCollector(ICollisionCollector<TraitsType> inRHS) { mEarlyOutFraction = inRHS.GetEarlyOutFraction(); mContext = inRHS.GetContext(); }
	// CollisionCollector(const CollisionCollector<ResultTypeArg, TraitsType> &inRHS) = default; (covered by the constructor above with ResultTypeArg2 = ResultTypeArg)

	/// <summary>
	/// Destructor
	/// </summary>
	// virtual ~CollisionCollector() = default;

	/// <summary>
	/// If you want to reuse this collector, call Reset()
	/// </summary>
	public virtual void Reset() { mEarlyOutFraction = TraitsType.InitialEarlyOutFraction; }

	/// <summary>
	/// When running a query through the NarrowPhaseQuery class, this will be called for every body that is potentially colliding.
	/// It allows collecting additional information needed by the collision collector implementation from the body under lock protection
	/// before AddHit is called (e.g. the user data pointer or the velocity of the body).
	/// </summary>
	public virtual void OnBody(Body inBody) { /* Collects nothing by default */ }

	/// <summary>
	/// When running a query through the NarrowPhaseQuery class, this will be called after all AddHit calls have been made for a particular body.
	/// </summary>
	public virtual void OnBodyEnd() { /* Does nothing by default */ }

	/// <summary>
	/// Set by the collision detection functions to the current TransformedShape that we're colliding against before calling the AddHit function.
	/// Note: Only valid during AddHit! For performance reasons, the pointer is not reset after leaving AddHit so the context may point to freed memory.
	/// </summary>
	public void SetContext(TransformedShape inContext) { mContext = inContext; }

	public TransformedShape GetContext() { return mContext; }

	/// <summary>
	/// This function can be used to set some user data on the collision collector
	/// </summary>
	public virtual void SetUserData(uint64 inUserData) { /* Does nothing by default */ }

	/// <summary>
	/// This function will be called for every hit found, it's up to the application to decide how to store the hit
	/// </summary>
	public abstract void AddHit(in ResultTypeArg inResult);

	/// <summary>
	/// Update the early out fraction (should be lower than before)
	/// </summary>
	public void UpdateEarlyOutFraction(float inFraction) { JPH.Assert(inFraction <= mEarlyOutFraction); mEarlyOutFraction = inFraction; }

	/// <summary>
	/// Reset the early out fraction to a specific value
	/// </summary>
	// The default argument TraitsType::InitialEarlyOutFraction is not a C# constant: the call without an argument is the overload below
	public void ResetEarlyOutFraction(float inFraction) { mEarlyOutFraction = inFraction; }
	public void ResetEarlyOutFraction() { ResetEarlyOutFraction(TraitsType.InitialEarlyOutFraction); }

	/// <summary>
	/// Force the collision detection algorithm to terminate as soon as possible. Call this from the AddHit function when a satisfying hit is found.
	/// </summary>
	public void ForceEarlyOut() { mEarlyOutFraction = TraitsType.ShouldEarlyOutFraction; }

	/// <summary>
	/// When true, the collector will no longer accept any additional hits and the collision detection routine should early out as soon as possible
	/// </summary>
	// Port: small function defined in the class body in the source (inline there); a separate frame under Native AOT in the mesh triangle walk
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public bool ShouldEarlyOut() { return mEarlyOutFraction <= TraitsType.ShouldEarlyOutFraction; }

	/// <summary>
	/// Get the current early out value
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public float GetEarlyOutFraction() { return mEarlyOutFraction; }

	/// <summary>
	/// Get the current early out value but make sure it's bigger than zero, this is used for shape casting as negative values are used for penetration
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public float GetPositiveEarlyOutFraction() { return (FLT_MIN < mEarlyOutFraction ? mEarlyOutFraction : FLT_MIN); }

	/// <summary>
	/// The early out fraction determines the fraction below which the collector is still accepting a hit (can be used to reduce the amount of work)
	/// </summary>
	private float mEarlyOutFraction = TraitsType.InitialEarlyOutFraction;

	/// <summary>
	/// Set by the collision detection functions to the current TransformedShape of the body that we're colliding against before calling the AddHit function
	/// </summary>
	private TransformedShape mContext = default;
}

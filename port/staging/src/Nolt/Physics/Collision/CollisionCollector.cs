// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class Body;
// class TransformedShape;

/// <summary>
/// Traits to use for CastRay
/// </summary>
public struct CollisionCollectorTraitsCastRay
{
	/// <summary>
	/// For rays the early out fraction is the fraction along the line to order hits.
	/// </summary>
	public const float InitialEarlyOutFraction = 1.0f + FLT_EPSILON; // Furthest hit: Fraction is 1 + epsilon
	public const float ShouldEarlyOutFraction = 0.0f; // Closest hit: Fraction is 0
}

/// <summary>
/// Traits to use for CastShape
/// </summary>
public struct CollisionCollectorTraitsCastShape
{
	/// <summary>
	/// For rays the early out fraction is the fraction along the line to order hits.
	/// </summary>
	public const float InitialEarlyOutFraction = 1.0f + FLT_EPSILON; // Furthest hit: Fraction is 1 + epsilon
	public const float ShouldEarlyOutFraction = -FLT_MAX; // Deepest hit: Penetration is infinite
}

/// <summary>
/// Traits to use for CollideShape
/// </summary>
public struct CollisionCollectorTraitsCollideShape
{
	/// <summary>
	/// For shape collisions we use -penetration depth to order hits.
	/// </summary>
	public const float InitialEarlyOutFraction = FLT_MAX; // Most shallow hit: Separation is infinite
	public const float ShouldEarlyOutFraction = -FLT_MAX; // Deepest hit: Penetration is infinite
}

/// <summary>
/// Traits to use for CollidePoint
/// </summary>
// using CollisionCollectorTraitsCollidePoint = CollisionCollectorTraitsCollideShape;

/// <summary>
/// Virtual interface that allows collecting multiple collision results
/// </summary>
// PORT-TODO(template): TraitsType supplies static constants through the type parameter, which needs a contract the brief does not give
public abstract class CollisionCollector<ResultTypeArg, TraitsType>
{
	/// <summary>
	/// Declare ResultType so that derived classes can use it
	/// </summary>
	// using ResultType = ResultTypeArg;

	/// <summary>
	/// Default constructor
	/// </summary>
	// CollisionCollector() = default;

	/// <summary>
	/// Constructor to initialize from another collector
	/// </summary>
	// PORT-TODO(template): C# has no generic constructors; the converting constructor from CollisionCollector<ResultTypeArg2, TraitsType> is kept as a comment
	// explicit CollisionCollector(const CollisionCollector<ResultTypeArg2, TraitsType> &inRHS) : mEarlyOutFraction(inRHS.GetEarlyOutFraction()), mContext(inRHS.GetContext()) { }
	// CollisionCollector(const CollisionCollector<ResultTypeArg, TraitsType> &inRHS) = default;

	/// <summary>
	/// Destructor
	/// </summary>
	// virtual ~CollisionCollector() = default;

	/// <summary>
	/// If you want to reuse this collector, call Reset()
	/// </summary>
	// PORT-TODO(template): reads TraitsType.InitialEarlyOutFraction through the unconstrained type parameter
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
	// PORT-TODO(type): const TransformedShape * is a nullable pointer to a struct; it is written here as a copy
	public void SetContext(TransformedShape inContext) { mContext = inContext; }

	// PORT-TODO(type): const TransformedShape * is a nullable pointer to a struct; it is written here as a copy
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
	// PORT-TODO(template): default argument reads TraitsType.InitialEarlyOutFraction, which an unconstrained type parameter cannot supply
	public void ResetEarlyOutFraction(float inFraction = TraitsType.InitialEarlyOutFraction) { mEarlyOutFraction = inFraction; }

	/// <summary>
	/// Force the collision detection algorithm to terminate as soon as possible. Call this from the AddHit function when a satisfying hit is found.
	/// </summary>
	// PORT-TODO(template): reads TraitsType.ShouldEarlyOutFraction through the unconstrained type parameter
	public void ForceEarlyOut() { mEarlyOutFraction = TraitsType.ShouldEarlyOutFraction; }

	/// <summary>
	/// When true, the collector will no longer accept any additional hits and the collision detection routine should early out as soon as possible
	/// </summary>
	// PORT-TODO(template): reads TraitsType.ShouldEarlyOutFraction through the unconstrained type parameter
	public bool ShouldEarlyOut() { return mEarlyOutFraction <= TraitsType.ShouldEarlyOutFraction; }

	/// <summary>
	/// Get the current early out value
	/// </summary>
	public float GetEarlyOutFraction() { return mEarlyOutFraction; }

	/// <summary>
	/// Get the current early out value but make sure it's bigger than zero, this is used for shape casting as negative values are used for penetration
	/// </summary>
	public float GetPositiveEarlyOutFraction() { return (FLT_MIN < mEarlyOutFraction ? mEarlyOutFraction : FLT_MIN); }

	/// <summary>
	/// The early out fraction determines the fraction below which the collector is still accepting a hit (can be used to reduce the amount of work)
	/// </summary>
	// PORT-TODO(template): initialiser reads TraitsType.InitialEarlyOutFraction through the unconstrained type parameter
	private float mEarlyOutFraction = TraitsType.InitialEarlyOutFraction;

	/// <summary>
	/// Set by the collision detection functions to the current TransformedShape of the body that we're colliding against before calling the AddHit function
	/// </summary>
	// PORT-TODO(type): nullptr initial value of a pointer to a struct; written as default
	private TransformedShape mContext = default;
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Contract for the ResultType of the collectors below that order hits: the member they call on a result
/// </summary>
// Required by C#: not in the source
public interface ICollisionCollectorResult
{
	float GetEarlyOutFraction();
}

/// <summary>
/// Simple implementation that collects all hits and optionally sorts them on distance
/// </summary>
// template <class CollectorType>: C# cannot derive from a type parameter, so CollectorType = CollisionCollector<ResultType, TraitsType> is given by its two arguments
public class AllHitCollisionCollector<ResultType, TraitsType> : CollisionCollector<ResultType, TraitsType> where TraitsType : ICollisionCollectorTraits
{
	/// <summary>
	/// Redeclare ResultType
	/// </summary>
	// using ResultType = typename CollectorType::ResultType; (ResultType is the type parameter)

	// See: CollectorType::Reset
	public override void Reset()
	{
		base.Reset();

		mHits.Clear();
	}

	// See: CollectorType::AddHit
	public override void AddHit(in ResultType inResult)
	{
		mHits.Add(inResult);
	}

	/// <summary>
	/// Order hits on closest first
	/// </summary>
	// Sort() is AllHitCollisionCollectorExtensions.Sort below: it needs ResultType : ICollisionCollectorResult, which the other result types of this collector (BodyID, BodyPair, TransformedShape) do not have

	/// <summary>
	/// Check if any hits were collected
	/// </summary>
	public bool HadHit()
	{
		return !(mHits.Count == 0);
	}

	public List<ResultType> mHits = new();
}

// Required by C#: not in the source
public static class AllHitCollisionCollectorExtensions
{
	/// <summary>
	/// Order hits on closest first
	/// </summary>
	public static void Sort<ResultType, TraitsType>(this AllHitCollisionCollector<ResultType, TraitsType> inCollector) where ResultType : ICollisionCollectorResult where TraitsType : ICollisionCollectorTraits
	{
		QuickSort(CollectionsMarshal.AsSpan(inCollector.mHits), 0, inCollector.mHits.Count, (ResultType inLHS, ResultType inRHS) => inLHS.GetEarlyOutFraction() < inRHS.GetEarlyOutFraction());
	}
}

/// <summary>
/// Simple implementation that collects the closest / deepest hit
/// </summary>
// template <class CollectorType>: C# cannot derive from a type parameter, so CollectorType = CollisionCollector<ResultType, TraitsType> is given by its two arguments
public class ClosestHitCollisionCollector<ResultType, TraitsType> : CollisionCollector<ResultType, TraitsType> where ResultType : ICollisionCollectorResult, new() where TraitsType : ICollisionCollectorTraits
{
	/// <summary>
	/// Redeclare ResultType
	/// </summary>
	// using ResultType = typename CollectorType::ResultType; (ResultType is the type parameter)

	// See: CollectorType::Reset
	public override void Reset()
	{
		base.Reset();

		mHadHit = false;
	}

	// See: CollectorType::AddHit
	public override void AddHit(in ResultType inResult)
	{
		float early_out = inResult.GetEarlyOutFraction();
		if (!mHadHit || early_out < mHit.GetEarlyOutFraction())
		{
			// Update early out fraction
			base.UpdateEarlyOutFraction(early_out);

			// Store hit
			mHit = inResult;
			mHadHit = true;
		}
	}

	/// <summary>
	/// Check if this collector has had a hit
	/// </summary>
	public bool HadHit()
	{
		return mHadHit;
	}

	public ResultType mHit = new ResultType();

	private bool mHadHit = false;
}

/// <summary>
/// Implementation that collects the closest / deepest hit for each body and optionally sorts them on distance
/// </summary>
// template <class CollectorType>: C# cannot derive from a type parameter, so CollectorType = CollisionCollector<ResultType, TraitsType> is given by its two arguments
public class ClosestHitPerBodyCollisionCollector<ResultType, TraitsType> : CollisionCollector<ResultType, TraitsType> where ResultType : ICollisionCollectorResult where TraitsType : ICollisionCollectorTraits
{
	/// <summary>
	/// Redeclare ResultType
	/// </summary>
	// using ResultType = typename CollectorType::ResultType; (ResultType is the type parameter)

	// See: CollectorType::Reset
	public override void Reset()
	{
		base.Reset();

		mHits.Clear();
		mHadHit = false;
	}

	// See: CollectorType::OnBody
	public override void OnBody(Body inBody)
	{
		// Store the early out fraction so we can restore it after we've collected all hits for this body
		mPreviousEarlyOutFraction = base.GetEarlyOutFraction();
	}

	// See: CollectorType::AddHit
	public override void AddHit(in ResultType inResult)
	{
		float early_out = inResult.GetEarlyOutFraction();
		if (!mHadHit || early_out < base.GetEarlyOutFraction())
		{
			// Update early out fraction to avoid spending work on collecting further hits for this body
			base.UpdateEarlyOutFraction(early_out);

			if (!mHadHit)
			{
				// First time we have a hit we append it to the array
				mHits.Add(inResult);
				mHadHit = true;
			}
			else
			{
				// Closer hits will override the previous one
				mHits[^1] = inResult;
			}
		}
	}

	// See: CollectorType::OnBodyEnd
	public override void OnBodyEnd()
	{
		if (mHadHit)
		{
			// Reset the early out fraction to the configured value so that we will continue
			// to collect hits at any distance for other bodies
			JPH.Assert(mPreviousEarlyOutFraction != -FLT_MAX); // Check that we got a call to OnBody
			base.ResetEarlyOutFraction(mPreviousEarlyOutFraction);
			mHadHit = false;
		}

		// For asserting purposes we reset the stored early out fraction so we can detect that OnBody was called
#if JPH_ENABLE_ASSERTS
		mPreviousEarlyOutFraction = -FLT_MAX;
#endif
	}

	/// <summary>
	/// Order hits on closest first
	/// </summary>
	public void Sort()
	{
		QuickSort(CollectionsMarshal.AsSpan(mHits), 0, mHits.Count, (ResultType inLHS, ResultType inRHS) => inLHS.GetEarlyOutFraction() < inRHS.GetEarlyOutFraction());
	}

	/// <summary>
	/// Check if any hits were collected
	/// </summary>
	public bool HadHit()
	{
		return !(mHits.Count == 0);
	}

	public List<ResultType> mHits = new();

	// Store early out fraction that was initially configured for the collector
	private float mPreviousEarlyOutFraction = -FLT_MAX;

	// Flag to indicate if we have a hit for the current body
	private bool mHadHit = false;
}

/// <summary>
/// Simple implementation that collects any hit
/// </summary>
// template <class CollectorType>: C# cannot derive from a type parameter, so CollectorType = CollisionCollector<ResultType, TraitsType> is given by its two arguments
public class AnyHitCollisionCollector<ResultType, TraitsType> : CollisionCollector<ResultType, TraitsType> where ResultType : new() where TraitsType : ICollisionCollectorTraits
{
	/// <summary>
	/// Redeclare ResultType
	/// </summary>
	// using ResultType = typename CollectorType::ResultType; (ResultType is the type parameter)

	// See: CollectorType::Reset
	public override void Reset()
	{
		base.Reset();

		mHadHit = false;
	}

	// See: CollectorType::AddHit
	public override void AddHit(in ResultType inResult)
	{
		// Test that the collector is not collecting more hits after forcing an early out
		JPH.Assert(!mHadHit);

		// Abort any further testing
		base.ForceEarlyOut();

		// Store hit
		mHit = inResult;
		mHadHit = true;
	}

	/// <summary>
	/// Check if this collector has had a hit
	/// </summary>
	public bool HadHit()
	{
		return mHadHit;
	}

	public ResultType mHit = new ResultType();

	private bool mHadHit = false;
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Simple implementation that collects all hits and optionally sorts them on distance
/// </summary>
// PORT-TODO(template): CollectorType is the base class and CollectorType.ResultType a member type; the brief gives no contract, so the base class cannot be expressed
public class AllHitCollisionCollector<CollectorType>
{
	// Redeclare ResultType: using ResultType = typename CollectorType::ResultType;

	// See: CollectorType::Reset
	public override void Reset()
	{
		base.Reset();

		mHits.Clear();
	}

	// See: CollectorType::AddHit
	public override void AddHit(in CollectorType.ResultType inResult)
	{
		mHits.Add(inResult);
	}

	/// <summary>
	/// Order hits on closest first
	/// </summary>
	public void Sort()
	{
		QuickSort(CollectionsMarshal.AsSpan(mHits), 0, mHits.Count, (CollectorType.ResultType inLHS, CollectorType.ResultType inRHS) => inLHS.GetEarlyOutFraction() < inRHS.GetEarlyOutFraction());
	}

	/// <summary>
	/// Check if any hits were collected
	/// </summary>
	public bool HadHit()
	{
		return !(mHits.Count == 0);
	}

	public List<CollectorType.ResultType> mHits = new();
}

/// <summary>
/// Simple implementation that collects the closest / deepest hit
/// </summary>
// PORT-TODO(template): CollectorType is the base class and CollectorType.ResultType a member type; the brief gives no contract, so the base class cannot be expressed
public class ClosestHitCollisionCollector<CollectorType>
{
	// Redeclare ResultType: using ResultType = typename CollectorType::ResultType;

	// See: CollectorType::Reset
	public override void Reset()
	{
		base.Reset();

		mHadHit = false;
	}

	// See: CollectorType::AddHit
	public override void AddHit(in CollectorType.ResultType inResult)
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

	public CollectorType.ResultType mHit;

	private bool mHadHit = false;
}

/// <summary>
/// Implementation that collects the closest / deepest hit for each body and optionally sorts them on distance
/// </summary>
// PORT-TODO(template): CollectorType is the base class and CollectorType.ResultType a member type; the brief gives no contract, so the base class cannot be expressed
public class ClosestHitPerBodyCollisionCollector<CollectorType>
{
	// Redeclare ResultType: using ResultType = typename CollectorType::ResultType;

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
	public override void AddHit(in CollectorType.ResultType inResult)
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
		QuickSort(CollectionsMarshal.AsSpan(mHits), 0, mHits.Count, (CollectorType.ResultType inLHS, CollectorType.ResultType inRHS) => inLHS.GetEarlyOutFraction() < inRHS.GetEarlyOutFraction());
	}

	/// <summary>
	/// Check if any hits were collected
	/// </summary>
	public bool HadHit()
	{
		return !(mHits.Count == 0);
	}

	public List<CollectorType.ResultType> mHits = new();

	// Store early out fraction that was initially configured for the collector
	private float mPreviousEarlyOutFraction = -FLT_MAX;

	// Flag to indicate if we have a hit for the current body
	private bool mHadHit = false;
}

/// <summary>
/// Simple implementation that collects any hit
/// </summary>
// PORT-TODO(template): CollectorType is the base class and CollectorType.ResultType a member type; the brief gives no contract, so the base class cannot be expressed
public class AnyHitCollisionCollector<CollectorType>
{
	// Redeclare ResultType: using ResultType = typename CollectorType::ResultType;

	// See: CollectorType::Reset
	public override void Reset()
	{
		base.Reset();

		mHadHit = false;
	}

	// See: CollectorType::AddHit
	public override void AddHit(in CollectorType.ResultType inResult)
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

	public CollectorType.ResultType mHit;

	private bool mHadHit = false;
}

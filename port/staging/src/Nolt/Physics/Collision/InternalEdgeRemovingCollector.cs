// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

//#define JPH_INTERNAL_EDGE_REMOVING_COLLECTOR_DEBUG

namespace Nolt;

/// <summary>
/// Removes internal edges from collision results. Can be used to filter out 'ghost collisions'.
/// Based on: Contact generation for meshes - Pierre Terdiman (https://www.codercorner.com/MeshContacts.pdf)
///
/// Note that this class requires that CollideSettingsBase::mActiveEdgeMode == EActiveEdgeMode::CollideWithAll
/// and CollideSettingsBase::mCollectFacesMode == ECollectFacesMode::CollectFaces.
/// </summary>
public class InternalEdgeRemovingCollector : CollideShapeCollector
{
	public const uint cMaxLocalDelayedResults = 32;
	public const uint cMaxLocalVoidedFeatures = 128;

	/// <summary>
	/// Check if a vertex is voided
	/// </summary>
	private bool IsVoided(in SubShapeID inSubShapeID, Vec3 inV)
	{
		foreach (Voided vf in mVoidedFeatures)
			if (vf.mSubShapeID == inSubShapeID
				&& inV.IsClose(Vec3.sLoadFloat3Unsafe(vf.mFeature), mVertexToleranceSq))
				return true;
		return false;
	}

	/// <summary>
	/// Add all vertices of a face to the voided features
	/// </summary>
	private void VoidFeatures(in CollideShapeResult inResult)
	{
		foreach (Vec3 v in inResult.mShape2Face)
			if (!IsVoided(inResult.mSubShapeID1, v))
			{
				Voided vf = new Voided();
				v.StoreFloat3(ref vf.mFeature);
				vf.mSubShapeID = inResult.mSubShapeID1;
				mVoidedFeatures.Add(vf);
			}
	}

	/// <summary>
	/// Call the chained collector
	/// </summary>
	private void Chain(in CollideShapeResult inResult)
	{
		// Make sure the chained collector has the same context as we do
		mChainedCollector.SetContext(GetContext());

		// Forward the hit
		mChainedCollector.AddHit(inResult);

		// If our chained collector updated its early out fraction, we need to follow
		UpdateEarlyOutFraction(mChainedCollector.GetEarlyOutFraction());
	}

	/// <summary>
	/// Call the chained collector and void all features of inResult
	/// </summary>
	private void ChainAndVoid(in CollideShapeResult inResult)
	{
		Chain(inResult);
		VoidFeatures(inResult);

	}

	/// <summary>
	/// Constructor, configures a collector to be called with all the results that do not hit internal edges
	/// </summary>
	// PORT-TODO(other): the base copy CollideShapeCollector(inChainedCollector) copies a class with virtual methods, which the rules give no copy constructor for
	public InternalEdgeRemovingCollector(CollideShapeCollector inChainedCollector, float inVertexToleranceSq) :
		base(inChainedCollector)
	{
		mChainedCollector = inChainedCollector;
		mVertexToleranceSq = inVertexToleranceSq;

		// Initialize arrays to full capacity to avoid needless reallocation calls
		mVoidedFeatures.EnsureCapacity((int)cMaxLocalVoidedFeatures);
		mDelayedResults.EnsureCapacity((int)cMaxLocalDelayedResults);
	}

	// See: CollideShapeCollector::Reset
	public override void Reset()
	{
		base.Reset();

		mChainedCollector.Reset();

		mVoidedFeatures.Clear();
		mDelayedResults.Clear();
	}

	// See: CollideShapeCollector::OnBody
	public override void OnBody(Body inBody)
	{
		// Just forward the call to our chained collector
		mChainedCollector.OnBody(inBody);
	}

	// See: CollideShapeCollector::AddHit
	public override void AddHit(in CollideShapeResult inResult)
	{
		// We only support welding when the shape is a triangle or has more vertices so that we can calculate a normal
		if (inResult.mShape2Face.Count < 3)
		{
			ChainAndVoid(inResult);
			return;
		}

		// Get the triangle normal of shape 2 face
		Vec3 triangle_normal = (inResult.mShape2Face[1] - inResult.mShape2Face[0]).Cross(inResult.mShape2Face[2] - inResult.mShape2Face[0]);
		float triangle_normal_len = triangle_normal.Length();
		if (triangle_normal_len < 1e-6f)
		{
			ChainAndVoid(inResult);
			return;
		}

		// If the triangle normal matches the contact normal within 1 degree, we can process the contact immediately
		// We make the assumption here that if the contact normal and the triangle normal align that the we're dealing with a 'face contact'
		Vec3 contact_normal = -inResult.mPenetrationAxis;
		float contact_normal_len = inResult.mPenetrationAxis.Length();
		if (triangle_normal.Dot(contact_normal) > 0.999848f * contact_normal_len * triangle_normal_len) // cos(1 degree)
		{
			ChainAndVoid(inResult);
			return;
		}

		// Delayed processing
		mDelayedResults.Add(inResult);
	}

	/// <summary>
	/// After all hits have been added, call this function to process the delayed results
	/// </summary>
	public void Flush()
	{
		// Sort on biggest penetration depth first
		using var sorted_indices = new LocalList<uint>(stackalloc uint[(int)cMaxLocalDelayedResults]);
		sorted_indices.Resize(mDelayedResults.Count);
		for (uint i = 0; i < (uint)mDelayedResults.Count; ++i)
			sorted_indices[(int)i] = i;
		// PORT-TODO(type): LocalList<T> has no span accessor in the brief; QuickSort needs a Span<uint> over sorted_indices
		QuickSort(CollectionsMarshal.AsSpan(sorted_indices), 0, sorted_indices.Count, (uint inLHS, uint inRHS) => { return mDelayedResults[(int)inLHS].mPenetrationDepth > mDelayedResults[(int)inRHS].mPenetrationDepth; });

		// Loop over all results
		for (uint i = 0; i < (uint)mDelayedResults.Count; ++i)
		{
			ref readonly CollideShapeResult r = ref CollectionsMarshal.AsSpan(mDelayedResults)[(int)sorted_indices[(int)i]];

			// Determine which vertex or which edge is the closest to the contact point
			float best_dist_sq = FLT_MAX;
			uint best_v1_idx = 0;
			uint best_v2_idx = 0;
			uint num_v = (uint)r.mShape2Face.Count;
			uint v1_idx = num_v - 1;
			Vec3 v1 = r.mShape2Face[(int)v1_idx] - r.mContactPointOn2;
			for (uint v2_idx = 0; v2_idx < num_v; ++v2_idx)
			{
				Vec3 v2 = r.mShape2Face[(int)v2_idx] - r.mContactPointOn2;
				Vec3 v1_v2 = v2 - v1;
				float denominator = v1_v2.LengthSq();
				if (denominator < Square(FLT_EPSILON))
				{
					// Degenerate, assume v1 is closest, v2 will be tested in a later iteration
					float v1_len_sq = v1.LengthSq();
					if (v1_len_sq < best_dist_sq)
					{
						best_dist_sq = v1_len_sq;
						best_v1_idx = v1_idx;
						best_v2_idx = v1_idx;
					}
				}
				else
				{
					// Taken from ClosestPoint::GetBaryCentricCoordinates
					float fraction = -v1.Dot(v1_v2) / denominator;
					if (fraction < 1.0e-6f)
					{
						// Closest lies on v1
						float v1_len_sq = v1.LengthSq();
						if (v1_len_sq < best_dist_sq)
						{
							best_dist_sq = v1_len_sq;
							best_v1_idx = v1_idx;
							best_v2_idx = v1_idx;
						}
					}
					else if (fraction < 1.0f - 1.0e-6f)
					{
						// Closest lies on the line segment v1, v2
						Vec3 closest = v1 + fraction * v1_v2;
						float closest_len_sq = closest.LengthSq();
						if (closest_len_sq < best_dist_sq)
						{
							best_dist_sq = closest_len_sq;
							best_v1_idx = v1_idx;
							best_v2_idx = v2_idx;
						}
					}
					// else closest is v2, but v2 will be tested in a later iteration
				}

				v1_idx = v2_idx;
				v1 = v2;
			}

			// Check if this vertex/edge is voided
			bool voided = IsVoided(r.mSubShapeID1, r.mShape2Face[(int)best_v1_idx])
				&& (best_v1_idx == best_v2_idx || IsVoided(r.mSubShapeID1, r.mShape2Face[(int)best_v2_idx]));


			// No voided features, accept the contact
			if (!voided)
				Chain(r);

			// Void the features of this face
			VoidFeatures(r);
		}

		// All delayed results have been processed
		mVoidedFeatures.Clear();
		mDelayedResults.Clear();
	}

	// See: CollideShapeCollector::OnBodyEnd
	public override void OnBodyEnd()
	{
		Flush();
		mChainedCollector.OnBodyEnd();
	}

	/// <summary>
	/// Version of CollisionDispatch::sCollideShapeVsShape that removes internal edges
	/// </summary>
	// PORT-TODO(other): the default `= { }` value-initialises a ShapeFilter; a C# default parameter must be a constant, so null stands in until a non-default overload is decided
	public static void sCollideShapeVsShape(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, ref CollideShapeCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		JPH.Assert(inCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideWithAll); // Won't work without colliding with all edges
		JPH.Assert(inCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces); // Won't work without collecting faces

		InternalEdgeRemovingCollector wrapper = new InternalEdgeRemovingCollector(ioCollector, inCollideShapeSettings.mInternalEdgeRemovalVertexToleranceSq);
		CollisionDispatch.sCollideShapeVsShape(inShape1, inShape2, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1, inSubShapeIDCreator2, inCollideShapeSettings, wrapper, inShapeFilter);
		wrapper.Flush();
	}

	// This algorithm tests a convex shape (shape 1) against a set of polygons (shape 2).
	// This assumption doesn't hold if the shape we're testing is a compound shape, so we must also
	// store the sub shape ID and ignore voided features that belong to another sub shape ID.
	private struct Voided
	{
		public Float3 mFeature;	// Feature that is voided (of shape 2). Read with Vec3::sLoadFloat3Unsafe so must not be the last member.
		public SubShapeID mSubShapeID;	// Sub shape ID of the shape that is colliding against the feature (of shape 1).
	}

	private CollideShapeCollector mChainedCollector;
	private List<Voided> mVoidedFeatures = new List<Voided>((int)cMaxLocalVoidedFeatures);
	private List<CollideShapeResult> mDelayedResults = new List<CollideShapeResult>((int)cMaxLocalDelayedResults);
	private float mVertexToleranceSq;	// Max squared distance to consider a vertex to be the same as another vertex, used to determine if a feature is voided
}

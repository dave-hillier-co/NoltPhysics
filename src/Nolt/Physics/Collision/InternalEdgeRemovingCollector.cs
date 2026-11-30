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
	private bool IsVoided(in SubShapeID subShapeID, Vec3 v)
	{
		foreach (Voided vf in _voidedFeatures)
			if (vf.mSubShapeID == subShapeID
				&& v.IsClose(Vec3.sLoadFloat3Unsafe(vf.mFeature), _vertexToleranceSq))
				return true;
		return false;
	}

	/// <summary>
	/// Add all vertices of a face to the voided features
	/// </summary>
	private void VoidFeatures(in CollideShapeResult result)
	{
		foreach (Vec3 v in result.mShape2Face)
			if (!IsVoided(result.mSubShapeID1, v))
			{
				Voided vf = new();
				v.StoreFloat3(out vf.mFeature);
				vf.mSubShapeID = result.mSubShapeID1;
				_voidedFeatures.Add(vf);
			}
	}

	/// <summary>
	/// Call the chained collector
	/// </summary>
	private void Chain(in CollideShapeResult result)
	{
		// Make sure the chained collector has the same context as we do
		_chainedCollector.SetContext(GetContext());

		// Forward the hit
		_chainedCollector.AddHit(result);

		// If our chained collector updated its early out fraction, we need to follow
		UpdateEarlyOutFraction(_chainedCollector.GetEarlyOutFraction());
	}

	/// <summary>
	/// Call the chained collector and void all features of inResult
	/// </summary>
	private void ChainAndVoid(in CollideShapeResult result)
	{
		Chain(result);
		VoidFeatures(result);

	}

	/// <summary>
	/// Constructor, configures a collector to be called with all the results that do not hit internal edges
	/// </summary>
	public InternalEdgeRemovingCollector(CollideShapeCollector chainedCollector, float vertexToleranceSq)
	{
		// CollideShapeCollector(inChainedCollector): copy the early out fraction and the context of the chained collector
		ResetEarlyOutFraction(chainedCollector.GetEarlyOutFraction());
		SetContext(chainedCollector.GetContext());
		_chainedCollector = chainedCollector;
		_vertexToleranceSq = vertexToleranceSq;

		// Initialize arrays to full capacity to avoid needless reallocation calls
		_voidedFeatures.EnsureCapacity((int)cMaxLocalVoidedFeatures);
		_delayedResults.EnsureCapacity((int)cMaxLocalDelayedResults);
	}

	// See: CollideShapeCollector::Reset
	public override void Reset()
	{
		base.Reset();

		_chainedCollector.Reset();

		_voidedFeatures.Clear();
		_delayedResults.Clear();
	}

	// See: CollideShapeCollector::OnBody
	public override void OnBody(Body body) =>
		// Just forward the call to our chained collector
		_chainedCollector.OnBody(body);

	// See: CollideShapeCollector::AddHit
	public override void AddHit(in CollideShapeResult result)
	{
		// We only support welding when the shape is a triangle or has more vertices so that we can calculate a normal
		if (result.mShape2Face.Count < 3)
		{
			ChainAndVoid(result);
			return;
		}

		// Get the triangle normal of shape 2 face
		Vec3 triangleNormal = (result.mShape2Face[1] - result.mShape2Face[0]).Cross(result.mShape2Face[2] - result.mShape2Face[0]);
		float triangleNormalLen = triangleNormal.Length();
		if (triangleNormalLen < 1e-6f)
		{
			ChainAndVoid(result);
			return;
		}

		// If the triangle normal matches the contact normal within 1 degree, we can process the contact immediately
		// We make the assumption here that if the contact normal and the triangle normal align that the we're dealing with a 'face contact'
		Vec3 contactNormal = -result.mPenetrationAxis;
		float contactNormalLen = result.mPenetrationAxis.Length();
		if (triangleNormal.Dot(contactNormal) > 0.999848f * contactNormalLen * triangleNormalLen) // cos(1 degree)
		{
			ChainAndVoid(result);
			return;
		}

		// Delayed processing
		_delayedResults.Add(result);
	}

	/// <summary>
	/// After all hits have been added, call this function to process the delayed results
	/// </summary>
	public void Flush()
	{
		// Sort on biggest penetration depth first
		using var sortedIndices = new LocalList<uint>(stackalloc uint[(int)cMaxLocalDelayedResults]);
		sortedIndices.Resize(_delayedResults.Count);
		for (uint i = 0; i < (uint)_delayedResults.Count; ++i)
			sortedIndices[(int)i] = i;
		QuickSort(sortedIndices.AsSpan(), 0, sortedIndices.Count, (uint lhs, uint rhs) => _delayedResults[(int)lhs].mPenetrationDepth > _delayedResults[(int)rhs].mPenetrationDepth);

		// Loop over all results
		for (uint i = 0; i < (uint)_delayedResults.Count; ++i)
		{
			ref readonly CollideShapeResult r = ref CollectionsMarshal.AsSpan(_delayedResults)[(int)sortedIndices[(int)i]];

			// Determine which vertex or which edge is the closest to the contact point
			float bestDistSq = FLT_MAX;
			uint bestV1Idx = 0;
			uint bestV2Idx = 0;
			uint numV = (uint)r.mShape2Face.Count;
			uint v1Idx = numV - 1;
			Vec3 v1 = r.mShape2Face[(int)v1Idx] - r.mContactPointOn2;
			for (uint v2Idx = 0; v2Idx < numV; ++v2Idx)
			{
				Vec3 v2 = r.mShape2Face[(int)v2Idx] - r.mContactPointOn2;
				Vec3 v1V2 = v2 - v1;
				float denominator = v1V2.LengthSq();
				if (denominator < Square(FLT_EPSILON))
				{
					// Degenerate, assume v1 is closest, v2 will be tested in a later iteration
					float v1LenSq = v1.LengthSq();
					if (v1LenSq < bestDistSq)
					{
						bestDistSq = v1LenSq;
						bestV1Idx = v1Idx;
						bestV2Idx = v1Idx;
					}
				}
				else
				{
					// Taken from ClosestPoint::GetBaryCentricCoordinates
					float fraction = -v1.Dot(v1V2) / denominator;
					if (fraction < 1.0e-6f)
					{
						// Closest lies on v1
						float v1LenSq = v1.LengthSq();
						if (v1LenSq < bestDistSq)
						{
							bestDistSq = v1LenSq;
							bestV1Idx = v1Idx;
							bestV2Idx = v1Idx;
						}
					}
					else if (fraction < 1.0f - 1.0e-6f)
					{
						// Closest lies on the line segment v1, v2
						Vec3 closest = v1 + fraction * v1V2;
						float closestLenSq = closest.LengthSq();
						if (closestLenSq < bestDistSq)
						{
							bestDistSq = closestLenSq;
							bestV1Idx = v1Idx;
							bestV2Idx = v2Idx;
						}
					}
					// else closest is v2, but v2 will be tested in a later iteration
				}

				v1Idx = v2Idx;
				v1 = v2;
			}

			// Check if this vertex/edge is voided
			bool voided = IsVoided(r.mSubShapeID1, r.mShape2Face[(int)bestV1Idx])
				&& (bestV1Idx == bestV2Idx || IsVoided(r.mSubShapeID1, r.mShape2Face[(int)bestV2Idx]));


			// No voided features, accept the contact
			if (!voided)
				Chain(r);

			// Void the features of this face
			VoidFeatures(r);
		}

		// All delayed results have been processed
		_voidedFeatures.Clear();
		_delayedResults.Clear();
	}

	// See: CollideShapeCollector::OnBodyEnd
	public override void OnBodyEnd()
	{
		Flush();
		_chainedCollector.OnBodyEnd();
	}

	/// <summary>
	/// Version of CollisionDispatch::sCollideShapeVsShape that removes internal edges
	/// </summary>
	public static void sCollideShapeVsShape(Shape shape1, Shape shape2, Vec3Arg scale1, Vec3Arg scale2, Mat44Arg centerOfMassTransform1, Mat44Arg centerOfMassTransform2, in SubShapeIDCreator subShapeIDCreator1, in SubShapeIDCreator subShapeIDCreator2, in CollideShapeSettings collideShapeSettings, ref CollideShapeCollector collector, ShapeFilter shapeFilter = null)
	{
		// The C++ default argument is a default constructed ShapeFilter
		shapeFilter ??= new ShapeFilter();

		JPH.Assert(collideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideWithAll); // Won't work without colliding with all edges
		JPH.Assert(collideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces); // Won't work without collecting faces

		InternalEdgeRemovingCollector wrapper = new(collector, collideShapeSettings.mInternalEdgeRemovalVertexToleranceSq);
		CollideShapeCollector wrapperCollector = wrapper;
		CollisionDispatch.sCollideShapeVsShape(shape1, shape2, scale1, scale2, centerOfMassTransform1, centerOfMassTransform2, subShapeIDCreator1, subShapeIDCreator2, collideShapeSettings, wrapperCollector, shapeFilter);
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

	private readonly CollideShapeCollector _chainedCollector;
	private readonly List<Voided> _voidedFeatures = new((int)cMaxLocalVoidedFeatures);
	private readonly List<CollideShapeResult> _delayedResults = new((int)cMaxLocalDelayedResults);
	private readonly float _vertexToleranceSq;	// Max squared distance to consider a vertex to be the same as another vertex, used to determine if a feature is voided
}

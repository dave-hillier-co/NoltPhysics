// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// This class defines the setup of all particles and their constraints.
/// It is used during the simulation and can be shared between multiple soft bodies.
/// </summary>
public class SoftBodySharedSettings
{
	// The source's min(a, b) and max(a, b), written as the exact expressions (b < a ? b : a) and (a < b ? b : a)
	private static T min<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> { return (b < a ? b : a); }
	private static T max<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> { return (a < b ? b : a); }

	public SoftBodySharedSettings()
	{
	}

	public SoftBodySharedSettings(SoftBodySharedSettings inRHS)
	{
		mVertices = new List<Vertex>(inRHS.mVertices);
		mFaces = new List<Face>(inRHS.mFaces);
		mEdgeConstraints = new List<Edge>(inRHS.mEdgeConstraints);
		mDihedralBendConstraints = new List<DihedralBend>(inRHS.mDihedralBendConstraints);
		mVolumeConstraints = new List<Volume>(inRHS.mVolumeConstraints);
		mSkinnedConstraints = new List<Skinned>(inRHS.mSkinnedConstraints);
		mInvBindMatrices = new List<InvBind>(inRHS.mInvBindMatrices);
		mLRAConstraints = new List<LRA>(inRHS.mLRAConstraints);
		mRodStretchShearConstraints = new List<RodStretchShear>(inRHS.mRodStretchShearConstraints);
		mRodBendTwistConstraints = new List<RodBendTwist>(inRHS.mRodBendTwistConstraints);
		mMaterials = new PhysicsMaterialList(inRHS.mMaterials);
		mClosestKinematic = new List<ClosestKinematic>(inRHS.mClosestKinematic);
		mUpdateGroups = new List<UpdateGroup>(inRHS.mUpdateGroups);
		mSkinnedConstraintNormals = new List<uint32>(inRHS.mSkinnedConstraintNormals);
	}

	/// <summary>
	/// Which type of bend constraint should be created
	/// </summary>
	public enum EBendType
	{
		/// <summary>
		/// No bend constraints will be created
		/// </summary>
		None,
		/// <summary>
		/// A simple distance constraint
		/// </summary>
		Distance,
		/// <summary>
		/// A dihedral bend constraint (most expensive, but also supports triangles that are initially not in the same plane)
		/// </summary>
		Dihedral,
	}

	/// <summary>
	/// The type of long range attachment constraint to create
	/// </summary>
	public enum ELRAType
	{
		/// <summary>
		/// Don't create a LRA constraint
		/// </summary>
		None,
		/// <summary>
		/// Create a LRA constraint based on Euclidean distance between the closest kinematic vertex and this vertex
		/// </summary>
		EuclideanDistance,
		/// <summary>
		/// Create a LRA constraint based on the geodesic distance between the closest kinematic vertex and this vertex (follows the edge constraints)
		/// </summary>
		GeodesicDistance,
	}

	/// <summary>
	/// Per vertex attributes used during the CreateConstraints function.
	/// For an edge or shear constraint, the compliance is averaged between the two attached vertices.
	/// For a bend constraint, the compliance is averaged between the two vertices on the shared edge.
	/// </summary>
	public struct VertexAttributes
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public VertexAttributes()
		{
		}

		public VertexAttributes(float inCompliance, float inShearCompliance, float inBendCompliance, ELRAType inLRAType = ELRAType.None, float inLRAMaxDistanceMultiplier = 1.0f)
		{
			mCompliance = inCompliance;
			mShearCompliance = inShearCompliance;
			mBendCompliance = inBendCompliance;
			mLRAType = inLRAType;
			mLRAMaxDistanceMultiplier = inLRAMaxDistanceMultiplier;
		}

		/// <summary>
		/// The compliance of the normal edges. Set to FLT_MAX to disable regular edges for any edge involving this vertex.
		/// </summary>
		public float mCompliance = 0.0f;
		/// <summary>
		/// The compliance of the shear edges. Set to FLT_MAX to disable shear edges for any edge involving this vertex.
		/// </summary>
		public float mShearCompliance = 0.0f;
		/// <summary>
		/// The compliance of the bend edges. Set to FLT_MAX to disable bend edges for any bend constraint involving this vertex.
		/// </summary>
		public float mBendCompliance = FLT_MAX;
		/// <summary>
		/// The type of long range attachment constraint to create.
		/// </summary>
		public ELRAType mLRAType = ELRAType.None;
		/// <summary>
		/// Multiplier for the max distance of the LRA constraint, e.g. 1.01 means the max distance is 1% longer than the calculated distance in the rest pose.
		/// </summary>
		public float mLRAMaxDistanceMultiplier = 1.0f;
	}

	// The source gives inAngleTolerance a default value of DegreesToRadians(8.0f) and inBendType a default of EBendType::Distance,
	// which are not C# constants, so the defaults are expressed as overloads.

	/// <summary>
	/// Automatically create constraints based on the faces of the soft body
	/// @param inVertexAttributes A list of attributes for each vertex (1-on-1 with mVertices, note that if the list is smaller than mVertices the last element will be repeated). This defines the properties of the constraints that are created.
	/// @param inBendType The type of bend constraint to create
	/// @param inAngleTolerance Shear edges are created when two connected triangles form a quad (are roughly in the same plane and form a square with roughly 90 degree angles). This defines the tolerance (in radians).
	/// </summary>
	public void CreateConstraints(ReadOnlySpan<VertexAttributes> inVertexAttributes)
	{
		CreateConstraints(inVertexAttributes, EBendType.Distance, DegreesToRadians(8.0f));
	}

	public void CreateConstraints(ReadOnlySpan<VertexAttributes> inVertexAttributes, EBendType inBendType)
	{
		CreateConstraints(inVertexAttributes, inBendType, DegreesToRadians(8.0f));
	}

	private struct CreateConstraints_EdgeHelper
	{
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint32 mElement0;
		}

		public mVertex_Array mVertex;
		public uint32 mEdgeIdx;
	}

	public void CreateConstraints(ReadOnlySpan<VertexAttributes> inVertexAttributes, EBendType inBendType, float inAngleTolerance)
	{
		// Create list of all edges
		List<CreateConstraints_EdgeHelper> edges = new List<CreateConstraints_EdgeHelper>();
		edges.EnsureCapacity(mFaces.Count * 3);
		for (int fi = 0; fi < mFaces.Count; ++fi)
		{
			Face f = mFaces[fi];
			for (int i = 0; i < 3; ++i)
			{
				uint32 v0 = f.mVertex[i];
				uint32 v1 = f.mVertex[(i + 1) % 3];

				CreateConstraints_EdgeHelper e = new CreateConstraints_EdgeHelper();
				e.mVertex[0] = min(v0, v1);
				e.mVertex[1] = max(v0, v1);
				e.mEdgeIdx = (uint32)fi * 3 + (uint32)i;
				edges.Add(e);
			}
		}

		// Sort the edges
		QuickSort(CollectionsMarshal.AsSpan(edges), 0, edges.Count, (CreateConstraints_EdgeHelper inLHS, CreateConstraints_EdgeHelper inRHS) => { return inLHS.mVertex[0] < inRHS.mVertex[0] || (inLHS.mVertex[0] == inRHS.mVertex[0] && inLHS.mVertex[1] < inRHS.mVertex[1]); });

		// Only add edges if one of the vertices is movable
		Action<uint32, uint32, float, float> add_edge = (uint32 inVtx1, uint32 inVtx2, float inCompliance1, float inCompliance2) => {
			if ((mVertices[(int)inVtx1].mInvMass > 0.0f || mVertices[(int)inVtx2].mInvMass > 0.0f)
				&& inCompliance1 < FLT_MAX && inCompliance2 < FLT_MAX)
			{
				Edge temp_edge = new Edge();
				temp_edge.mVertex[0] = inVtx1;
				temp_edge.mVertex[1] = inVtx2;
				temp_edge.mCompliance = 0.5f * (inCompliance1 + inCompliance2);
				temp_edge.mRestLength = (new Vec3(mVertices[(int)inVtx2].mPosition) - new Vec3(mVertices[(int)inVtx1].mPosition)).Length();
				JPH.Assert(temp_edge.mRestLength > 0.0f);
				mEdgeConstraints.Add(temp_edge);
			}
		};

		// Helper function to get the attributes of a vertex
		// (a static local function taking the span as a parameter, because a local function may not capture a span)
		static VertexAttributes attr(ReadOnlySpan<VertexAttributes> inAttributes, uint32 inVertex)
		{
			return inAttributes[(int)min(inVertex, (uint)inAttributes.Length - 1)];
		}

		// Create the constraints
		float sq_sin_tolerance = Square(Sin(inAngleTolerance));
		float sq_cos_tolerance = Square(Cos(inAngleTolerance));
		mEdgeConstraints.Clear();
		mEdgeConstraints.EnsureCapacity(edges.Count);
		for (size_t i = 0; i < (size_t)edges.Count; ++i)
		{
			CreateConstraints_EdgeHelper e0 = edges[(int)i];

			// Get attributes for the vertices of the edge
			VertexAttributes a0 = attr(inVertexAttributes, e0.mVertex[0]);
			VertexAttributes a1 = attr(inVertexAttributes, e0.mVertex[1]);

			// Flag that indicates if this edge is a shear edge (if 2 triangles form a quad-like shape and this edge is on the diagonal)
			bool is_shear = false;

			// Test if there are any shared edges
			for (size_t j = i + 1; j < (size_t)edges.Count; ++j)
			{
				CreateConstraints_EdgeHelper e1 = edges[(int)j];
				if (e0.mVertex[0] == e1.mVertex[0] && e0.mVertex[1] == e1.mVertex[1])
				{
					// Get opposing vertices
					Face f0 = mFaces[(int)(e0.mEdgeIdx / 3)];
					Face f1 = mFaces[(int)(e1.mEdgeIdx / 3)];
					uint32 vopposite0 = f0.mVertex[(int)((e0.mEdgeIdx + 2) % 3)];
					uint32 vopposite1 = f1.mVertex[(int)((e1.mEdgeIdx + 2) % 3)];
					VertexAttributes a_opposite0 = attr(inVertexAttributes, vopposite0);
					VertexAttributes a_opposite1 = attr(inVertexAttributes, vopposite1);

					// If the opposite vertices happen to be the same vertex then we have 2 triangles back to back and we skip creating shear / bend constraints
					if (vopposite0 == vopposite1)
						continue;

					// Faces should be roughly in a plane
					Vec3 n0 = (new Vec3(mVertices[(int)f0.mVertex[2]].mPosition) - new Vec3(mVertices[(int)f0.mVertex[0]].mPosition)).Cross(new Vec3(mVertices[(int)f0.mVertex[1]].mPosition) - new Vec3(mVertices[(int)f0.mVertex[0]].mPosition));
					Vec3 n1 = (new Vec3(mVertices[(int)f1.mVertex[2]].mPosition) - new Vec3(mVertices[(int)f1.mVertex[0]].mPosition)).Cross(new Vec3(mVertices[(int)f1.mVertex[1]].mPosition) - new Vec3(mVertices[(int)f1.mVertex[0]].mPosition));
					float n0_dot_n1 = n0.Dot(n1);
					if (n0_dot_n1 > 0.0f
						&& Square(n0_dot_n1) > sq_cos_tolerance * n0.LengthSq() * n1.LengthSq())
					{
						// Faces should approximately form a quad
						Vec3 e0_dir = new Vec3(mVertices[(int)vopposite0].mPosition) - new Vec3(mVertices[(int)e0.mVertex[0]].mPosition);
						Vec3 e1_dir = new Vec3(mVertices[(int)vopposite1].mPosition) - new Vec3(mVertices[(int)e0.mVertex[0]].mPosition);
						if (Square(e0_dir.Dot(e1_dir)) < sq_sin_tolerance * e0_dir.LengthSq() * e1_dir.LengthSq())
						{
							// Shear constraint
							add_edge(vopposite0, vopposite1, a_opposite0.mShearCompliance, a_opposite1.mShearCompliance);
							is_shear = true;
						}
					}

					// Bend constraint
					switch (inBendType)
					{
					case EBendType.None:
						// Do nothing
						break;

					case EBendType.Distance:
						// Create an edge constraint to represent the bend constraint
						// Use the bend compliance of the shared edge
						if (!is_shear)
							add_edge(vopposite0, vopposite1, a0.mBendCompliance, a1.mBendCompliance);
						break;

					case EBendType.Dihedral:
						// Test if both opposite vertices are free to move
						if ((mVertices[(int)vopposite0].mInvMass > 0.0f || mVertices[(int)vopposite1].mInvMass > 0.0f)
							&& a0.mBendCompliance < FLT_MAX && a1.mBendCompliance < FLT_MAX)
						{
							// Create a bend constraint
							// Use the bend compliance of the shared edge
							mDihedralBendConstraints.Add(new DihedralBend(e0.mVertex[0], e0.mVertex[1], vopposite0, vopposite1, 0.5f * (a0.mBendCompliance + a1.mBendCompliance)));
						}
						break;
					}
				}
				else
				{
					// Start iterating from the first non-shared edge
					i = j - 1;
					break;
				}
			}

			// Create a edge constraint for the current edge
			add_edge(e0.mVertex[0], e0.mVertex[1], is_shear? a0.mShearCompliance : a0.mCompliance, is_shear? a1.mShearCompliance : a1.mCompliance);
		}
		mEdgeConstraints.TrimExcess();

		// Calculate the initial angle for all bend constraints
		CalculateBendConstraintConstants();

		// Check if any vertices have LRA constraints
		bool has_lra_constraints = false;
		for (int va_idx = 0; va_idx < inVertexAttributes.Length; ++va_idx)
			if (inVertexAttributes[va_idx].mLRAType != ELRAType.None)
			{
				has_lra_constraints = true;
				break;
			}
		if (has_lra_constraints)
		{
			// Ensure we have calculated the closest kinematic vertex for each vertex
			CalculateClosestKinematic();

			// Find non-kinematic vertices
			for (uint32 v = 0; v < (uint32)mVertices.Count; ++v)
				if (mVertices[(int)v].mInvMass > 0.0f)
				{
					// Check if a closest vertex was found
					uint32 closest = mClosestKinematic[(int)v].mVertex;
					if (closest != 0xffffffff)
					{
						// Check which LRA constraint to create
						VertexAttributes va = attr(inVertexAttributes, v);
						switch (va.mLRAType)
						{
						case ELRAType.None:
							break;

						case ELRAType.EuclideanDistance:
							mLRAConstraints.Add(new LRA(closest, v, va.mLRAMaxDistanceMultiplier * (new Vec3(mVertices[(int)closest].mPosition) - new Vec3(mVertices[(int)v].mPosition)).Length()));
							break;

						case ELRAType.GeodesicDistance:
							mLRAConstraints.Add(new LRA(closest, v, va.mLRAMaxDistanceMultiplier * mClosestKinematic[(int)v].mDistance));
							break;
						}
					}
				}
		}
	}

	/// <summary>
	/// Calculate the initial lengths of all springs of the edges of this soft body (if you use CreateConstraint, this is already done)
	/// </summary>
	public void CalculateEdgeLengths()
	{
		foreach (ref Edge e in CollectionsMarshal.AsSpan(mEdgeConstraints))
		{
			JPH.Assert(e.mVertex[0] != e.mVertex[1], "Edges need to connect 2 different vertices");
			e.mRestLength = (new Vec3(mVertices[(int)e.mVertex[1]].mPosition) - new Vec3(mVertices[(int)e.mVertex[0]].mPosition)).Length();
			JPH.Assert(e.mRestLength > 0.0f);
		}
	}

	private struct CalculateRodProperties_Entry
	{
		public uint32 mFrom;	// Rod we're coming from
		public uint32 mTo;	// Rod we're going to
	}

	/// <summary>
	/// Calculate the properties of the rods
	/// Note that this can swap mVertex of the RodStretchShear constraints if two rods are connected through a RodBendTwist constraint but point in opposite directions.
	/// </summary>
	public void CalculateRodProperties()
	{
		// Mark connections through bend twist constraints
		List<List<uint32>> connections = new List<List<uint32>>();
		for (int ci = 0; ci < mRodStretchShearConstraints.Count; ++ci)
			connections.Add(new List<uint32>());
		foreach (RodBendTwist c in mRodBendTwistConstraints)
		{
			JPH.Assert(c.mRod[0] != c.mRod[1], "A bend twist constraint needs to be attached to different rods");
			connections[(int)c.mRod[1]].Add(c.mRod[0]);
			connections[(int)c.mRod[0]].Add(c.mRod[1]);
		}

		// Now calculate the Bishop frames for all rods
		List<CalculateRodProperties_Entry> stack = new List<CalculateRodProperties_Entry>();
		stack.EnsureCapacity(mRodStretchShearConstraints.Count);
		for (uint32 r0_idx = 0; r0_idx < mRodStretchShearConstraints.Count; ++r0_idx)
		{
			ref RodStretchShear r0 = ref CollectionsMarshal.AsSpan(mRodStretchShearConstraints)[(int)r0_idx];

			// Do not calculate a 2nd time
			if (r0.mBishop == Quat.sZero())
			{
				// Calculate the frame for this rod
				{
					Vec3 tangent = new Vec3(mVertices[(int)r0.mVertex[1]].mPosition) - new Vec3(mVertices[(int)r0.mVertex[0]].mPosition);
					r0.mLength = tangent.Length();
					JPH.Assert(r0.mLength > 0.0f, "Rods of zero length are not supported!");
					tangent /= r0.mLength;
					Vec3 normal = tangent.GetNormalizedPerpendicular();
					Vec3 binormal = tangent.Cross(normal);
					r0.mBishop = new Mat44(new Vec4(normal, 0), new Vec4(binormal, 0), new Vec4(tangent, 0), new Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();
				}

				// Add connected rods to the stack if they haven't been calculated yet
				foreach (uint32 r1_idx in connections[(int)r0_idx])
					if (mRodStretchShearConstraints[(int)r1_idx].mBishop == Quat.sZero())
						stack.Add(new CalculateRodProperties_Entry { mFrom = r0_idx, mTo = r1_idx });

				// Now connect the bishop frame for all connected rods on the stack
				// This follows the procedure outlined in "Discrete Elastic Rods" - M. Bergou et al.
				// See: https://www.cs.columbia.edu/cg/pdfs/143-rods.pdf
				while (stack.Count != 0)
				{
					uint32 r1_idx = stack[^1].mFrom;
					uint32 r2_idx = stack[^1].mTo;
					stack.RemoveAt(stack.Count - 1);

					RodStretchShear r1 = mRodStretchShearConstraints[(int)r1_idx];
					ref RodStretchShear r2 = ref CollectionsMarshal.AsSpan(mRodStretchShearConstraints)[(int)r2_idx];

					// Get the normal and tangent of the first rod's Bishop frame (that was already calculated)
					Mat44 r1_frame = Mat44.sRotation(r1.mBishop);
					Vec3 tangent1 = r1_frame.GetAxisZ();
					Vec3 normal1 = r1_frame.GetAxisX();

					// Calculate the Bishop frame for the 2nd rod
					Vec3 tangent2 = new Vec3(mVertices[(int)r2.mVertex[1]].mPosition) - new Vec3(mVertices[(int)r2.mVertex[0]].mPosition);
					if (tangent1.Dot(tangent2) < 0.0f)
					{
						// Edge is oriented in the opposite direction of the previous edge, flip it
						(r2.mVertex[0], r2.mVertex[1]) = (r2.mVertex[1], r2.mVertex[0]);
						tangent2 = -tangent2;
					}
					r2.mLength = tangent2.Length();
					JPH.Assert(r2.mLength > 0.0f, "Rods of zero length are not supported!");
					tangent2 /= r2.mLength;
					Vec3 t1_cross_t2 = tangent1.Cross(tangent2);
					float sin_angle = t1_cross_t2.Length();
					Vec3 normal2 = normal1;
					if (sin_angle > 1.0e-6f)
					{
						t1_cross_t2 /= sin_angle;
						normal2 = Quat.sRotation(t1_cross_t2, ASin(sin_angle)) * normal2;
					}
					Vec3 binormal2 = tangent2.Cross(normal2);
					r2.mBishop = new Mat44(new Vec4(normal2, 0), new Vec4(binormal2, 0), new Vec4(tangent2, 0), new Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();

					// Add connected rods to the stack if they haven't been calculated yet
					foreach (uint32 r3_idx in connections[(int)r2_idx])
						if (mRodStretchShearConstraints[(int)r3_idx].mBishop == Quat.sZero())
							stack.Add(new CalculateRodProperties_Entry { mFrom = r2_idx, mTo = r3_idx });
				}
			}
		}

		// Calculate inverse mass for all rods by taking the minimum inverse mass (aka the heaviest vertex) of both vertices
		foreach (ref RodStretchShear r in CollectionsMarshal.AsSpan(mRodStretchShearConstraints))
		{
			JPH.Assert(r.mVertex[0] != r.mVertex[1], "A rod stretch shear constraint requires two different vertices");
			r.mInvMass = min(mVertices[(int)r.mVertex[0]].mInvMass, mVertices[(int)r.mVertex[1]].mInvMass);
		}

		// Calculate the initial rotation between the rods
		foreach (ref RodBendTwist r in CollectionsMarshal.AsSpan(mRodBendTwistConstraints))
			r.mOmega0 = (mRodStretchShearConstraints[(int)r.mRod[0]].mBishop.Conjugated() * mRodStretchShearConstraints[(int)r.mRod[1]].mBishop).Normalized();
	}

	/// <summary>
	/// Calculate the max lengths for the long range attachment constraints based on Euclidean distance (if you use CreateConstraints, this is already done)
	/// @param inMaxDistanceMultiplier Multiplier for the max distance of the LRA constraint, e.g. 1.01 means the max distance is 1% longer than the calculated distance in the rest pose.
	/// </summary>
	public void CalculateLRALengths(float inMaxDistanceMultiplier = 1.0f)
	{
		foreach (ref LRA l in CollectionsMarshal.AsSpan(mLRAConstraints))
		{
			JPH.Assert(l.mVertex[0] != l.mVertex[1], "LRA constraints need to connect 2 different vertices");
			l.mMaxDistance = inMaxDistanceMultiplier * (new Vec3(mVertices[(int)l.mVertex[1]].mPosition) - new Vec3(mVertices[(int)l.mVertex[0]].mPosition)).Length();
			JPH.Assert(l.mMaxDistance > 0.0f);
		}
	}

	/// <summary>
	/// Calculate the constants for the bend constraints (if you use CreateConstraints, this is already done)
	/// </summary>
	public void CalculateBendConstraintConstants()
	{
		foreach (ref DihedralBend b in CollectionsMarshal.AsSpan(mDihedralBendConstraints))
		{
			JPH.Assert(b.mVertex[0] != b.mVertex[1] && b.mVertex[0] != b.mVertex[2] && b.mVertex[0] != b.mVertex[3]
				&& b.mVertex[1] != b.mVertex[2] && b.mVertex[1] != b.mVertex[3]
				&& b.mVertex[2] != b.mVertex[3], "Bend constraints need 4 different vertices");

			// Get positions
			Vec3 x0 = new Vec3(mVertices[(int)b.mVertex[0]].mPosition);
			Vec3 x1 = new Vec3(mVertices[(int)b.mVertex[1]].mPosition);
			Vec3 x2 = new Vec3(mVertices[(int)b.mVertex[2]].mPosition);
			Vec3 x3 = new Vec3(mVertices[(int)b.mVertex[3]].mPosition);

			/*
			   x2
			e1/  \e3
			 /    \
			x0----x1
			 \ e0 /
			e2\  /e4
			   x3
			*/

			// Calculate edges
			Vec3 e0 = x1 - x0;
			Vec3 e1 = x2 - x0;
			Vec3 e2 = x3 - x0;

			// Normals of both triangles
			Vec3 n1 = e0.Cross(e1);
			Vec3 n2 = e2.Cross(e0);
			float denom = Sqrt(n1.LengthSq() * n2.LengthSq());
			if (denom < 1.0e-12f)
				b.mInitialAngle = 0.0f;
			else
			{
				float sign = Sign(n2.Cross(n1).Dot(e0));
				b.mInitialAngle = sign * ACosApproximate(n1.Dot(n2) / denom); // Runtime uses the approximation too
			}
		}
	}

	/// <summary>
	/// Calculates the initial volume of all tetrahedra of this soft body
	/// </summary>
	public void CalculateVolumeConstraintVolumes()
	{
		foreach (ref Volume v in CollectionsMarshal.AsSpan(mVolumeConstraints))
		{
			JPH.Assert(v.mVertex[0] != v.mVertex[1] && v.mVertex[0] != v.mVertex[2] && v.mVertex[0] != v.mVertex[3]
				&& v.mVertex[1] != v.mVertex[2] && v.mVertex[1] != v.mVertex[3]
				&& v.mVertex[2] != v.mVertex[3], "Volume constraints need 4 different vertices");

			Vec3 x1 = new Vec3(mVertices[(int)v.mVertex[0]].mPosition);
			Vec3 x2 = new Vec3(mVertices[(int)v.mVertex[1]].mPosition);
			Vec3 x3 = new Vec3(mVertices[(int)v.mVertex[2]].mPosition);
			Vec3 x4 = new Vec3(mVertices[(int)v.mVertex[3]].mPosition);

			Vec3 x1x2 = x2 - x1;
			Vec3 x1x3 = x3 - x1;
			Vec3 x1x4 = x4 - x1;

			v.mSixRestVolume = MathF.Abs(x1x2.Cross(x1x3).Dot(x1x4));
		}
	}

	/// <summary>
	/// Calculate information needed to be able to calculate the skinned constraint normals at run-time
	/// </summary>
	public void CalculateSkinnedConstraintNormals()
	{
		// Clear any previous results
		mSkinnedConstraintNormals.Clear();

		// If there are no skinned constraints, we're done
		if (mSkinnedConstraints.Count == 0)
			return;

		// First collect all vertices that are skinned
		// using VertexIndexSet = UnorderedSet<uint32>;
		UnorderedSet<uint32> skinned_vertices = new UnorderedSet<uint32>();
		skinned_vertices.reserve((uint32)mSkinnedConstraints.Count);
		foreach (Skinned s in mSkinnedConstraints)
			skinned_vertices.insert(s.mVertex);

		// Now collect all faces that connect only to skinned vertices
		// using ConnectedFacesMap = UnorderedMap<uint32, VertexIndexSet>;
		UnorderedMap<uint32, UnorderedSet<uint32>> connected_faces = new UnorderedMap<uint32, UnorderedSet<uint32>>();
		connected_faces.reserve((uint32)mVertices.Count);
		for (int fi = 0; fi < mFaces.Count; ++fi)
		{
			Face f = mFaces[fi];

			// Must connect to only skinned vertices
			bool valid = true;
			foreach (uint32 v in f.mVertex)
				valid &= skinned_vertices.find(v) != skinned_vertices.cend();
			if (!valid)
				continue;

			// Store faces that connect to vertices
			foreach (uint32 v in f.mVertex)
			{
				// Port: the source's operator [] default constructs the set; the C# indexer inserts null
				ref UnorderedSet<uint32> connected_faces_ref = ref connected_faces[v];
				connected_faces_ref ??= new UnorderedSet<uint32>();
				connected_faces_ref.insert((uint32)fi);
			}
		}

		// Populate the list of connecting faces per skinned vertex
		mSkinnedConstraintNormals.EnsureCapacity(mFaces.Count);
		foreach (ref Skinned s in CollectionsMarshal.AsSpan(mSkinnedConstraints))
		{
			uint32 start = (uint32)mSkinnedConstraintNormals.Count;
			JPH.Assert((start >> 24) == 0);
			UnorderedMap<uint32, UnorderedSet<uint32>>.const_iterator connected_faces_it = connected_faces.find(s.mVertex);
			if (connected_faces_it != connected_faces.cend())
			{
				UnorderedSet<uint32> faces = connected_faces_it.GetValue().Item2;
				uint32 num = (uint32)faces.size();
				JPH.Assert(num < 256);
				foreach (uint32 face in faces)
					mSkinnedConstraintNormals.Add(face);
				QuickSort(CollectionsMarshal.AsSpan(mSkinnedConstraintNormals), (int)start, (int)(start + num));
				s.mNormalInfo = start + (num << 24);
			}
			else
				s.mNormalInfo = 0;
		}
		mSkinnedConstraintNormals.TrimExcess();
	}

	/// <summary>
	/// Information about the optimization of the soft body, the indices of certain elements may have changed.
	/// </summary>
	public class OptimizationResults
	{
		public OptimizationResults()
		{
		}

		public OptimizationResults(OptimizationResults inRHS)
		{
			mEdgeRemap = new List<uint>(inRHS.mEdgeRemap);
			mLRARemap = new List<uint>(inRHS.mLRARemap);
			mRodStretchShearConstraintRemap = new List<uint>(inRHS.mRodStretchShearConstraintRemap);
			mRodBendTwistConstraintRemap = new List<uint>(inRHS.mRodBendTwistConstraintRemap);
			mDihedralBendRemap = new List<uint>(inRHS.mDihedralBendRemap);
			mVolumeRemap = new List<uint>(inRHS.mVolumeRemap);
			mSkinnedRemap = new List<uint>(inRHS.mSkinnedRemap);
		}

		/// <summary>
		/// Maps old edge index to new edge index
		/// </summary>
		public List<uint> mEdgeRemap = new List<uint>();
		/// <summary>
		/// Maps old LRA index to new LRA index
		/// </summary>
		public List<uint> mLRARemap = new List<uint>();
		/// <summary>
		/// Maps old rod stretch shear constraint index to new stretch shear rod constraint index
		/// </summary>
		public List<uint> mRodStretchShearConstraintRemap = new List<uint>();
		/// <summary>
		/// Maps old rod bend twist constraint index to new bend twist rod constraint index
		/// </summary>
		public List<uint> mRodBendTwistConstraintRemap = new List<uint>();
		/// <summary>
		/// Maps old dihedral bend index to new dihedral bend index
		/// </summary>
		public List<uint> mDihedralBendRemap = new List<uint>();
		/// <summary>
		/// Maps old volume constraint index to new volume constraint index
		/// </summary>
		public List<uint> mVolumeRemap = new List<uint>();
		/// <summary>
		/// Maps old skinned constraint index to new skinned constraint index
		/// </summary>
		public List<uint> mSkinnedRemap = new List<uint>();
	}

	private struct Optimize_Connection
	{
		public uint32 mVertex;
		public uint32 mCount;
	}

	private class Optimize_Group
	{
		public Optimize_Group()
		{
		}

		public Optimize_Group(Optimize_Group inRHS)
		{
			mEdgeConstraints = new List<uint>(inRHS.mEdgeConstraints);
			mLRAConstraints = new List<uint>(inRHS.mLRAConstraints);
			mRodStretchShearConstraints = new List<uint>(inRHS.mRodStretchShearConstraints);
			mRodBendTwistConstraints = new List<uint>(inRHS.mRodBendTwistConstraints);
			mDihedralBendConstraints = new List<uint>(inRHS.mDihedralBendConstraints);
			mVolumeConstraints = new List<uint>(inRHS.mVolumeConstraints);
			mSkinnedConstraints = new List<uint>(inRHS.mSkinnedConstraints);
		}

		public uint GetSize()
		{
			return (uint)mEdgeConstraints.Count + (uint)mLRAConstraints.Count + (uint)mRodStretchShearConstraints.Count + (uint)mRodBendTwistConstraints.Count + (uint)mDihedralBendConstraints.Count + (uint)mVolumeConstraints.Count + (uint)mSkinnedConstraints.Count;
		}

		public List<uint> mEdgeConstraints = new List<uint>();
		public List<uint> mLRAConstraints = new List<uint>();
		public List<uint> mRodStretchShearConstraints = new List<uint>();
		public List<uint> mRodBendTwistConstraints = new List<uint>();
		public List<uint> mDihedralBendConstraints = new List<uint>();
		public List<uint> mVolumeConstraints = new List<uint>();
		public List<uint> mSkinnedConstraints = new List<uint>();
	}

	/// <summary>
	/// Optimize the soft body settings for simulation. This will reorder constraints so they can be executed in parallel.
	/// </summary>
	public void Optimize(OptimizationResults outResults)
	{
		// Clear any previous results
		mUpdateGroups.Clear();

		// Create a list of connected vertices
		List<List<Optimize_Connection>> connectivity = new List<List<Optimize_Connection>>();
		for (int ci = 0; ci < mVertices.Count; ++ci)
			connectivity.Add(new List<Optimize_Connection>());
		Action<uint, uint> add_connection = (uint inV1, uint inV2) => {
				for (int i = 0; i < 2; ++i)
				{
					bool found = false;
					foreach (ref Optimize_Connection c in CollectionsMarshal.AsSpan(connectivity[(int)inV1]))
						if (c.mVertex == inV2)
						{
							c.mCount++;
							found = true;
							break;
						}
					if (!found)
						connectivity[(int)inV1].Add(new Optimize_Connection { mVertex = inV2, mCount = 1 });

					(inV1, inV2) = (inV2, inV1);
				}
			};
		foreach (Edge c in mEdgeConstraints)
			add_connection(c.mVertex[0], c.mVertex[1]);
		foreach (LRA c in mLRAConstraints)
			add_connection(c.mVertex[0], c.mVertex[1]);
		foreach (RodStretchShear c in mRodStretchShearConstraints)
			add_connection(c.mVertex[0], c.mVertex[1]);
		foreach (RodBendTwist c in mRodBendTwistConstraints)
		{
			add_connection(mRodStretchShearConstraints[(int)c.mRod[0]].mVertex[0], mRodStretchShearConstraints[(int)c.mRod[1]].mVertex[0]);
			add_connection(mRodStretchShearConstraints[(int)c.mRod[0]].mVertex[1], mRodStretchShearConstraints[(int)c.mRod[1]].mVertex[0]);
			add_connection(mRodStretchShearConstraints[(int)c.mRod[0]].mVertex[0], mRodStretchShearConstraints[(int)c.mRod[1]].mVertex[1]);
			add_connection(mRodStretchShearConstraints[(int)c.mRod[0]].mVertex[1], mRodStretchShearConstraints[(int)c.mRod[1]].mVertex[1]);
		}
		foreach (DihedralBend c in mDihedralBendConstraints)
		{
			add_connection(c.mVertex[0], c.mVertex[1]);
			add_connection(c.mVertex[0], c.mVertex[2]);
			add_connection(c.mVertex[0], c.mVertex[3]);
			add_connection(c.mVertex[1], c.mVertex[2]);
			add_connection(c.mVertex[1], c.mVertex[3]);
			add_connection(c.mVertex[2], c.mVertex[3]);
		}
		foreach (Volume c in mVolumeConstraints)
		{
			add_connection(c.mVertex[0], c.mVertex[1]);
			add_connection(c.mVertex[0], c.mVertex[2]);
			add_connection(c.mVertex[0], c.mVertex[3]);
			add_connection(c.mVertex[1], c.mVertex[2]);
			add_connection(c.mVertex[1], c.mVertex[3]);
			add_connection(c.mVertex[2], c.mVertex[3]);
		}
		// Skinned constraints only update 1 vertex, so we don't need special logic here

		// Maps each of the vertices to a group index
		List<int> group_idx = new List<int>();
		group_idx.Resize(mVertices.Count, -1);

		// Which group we are currently filling and its vertices
		int current_group_idx = 0;
		List<uint> current_group = new List<uint>();

		// Start greedy algorithm to group vertices
		for (;;)
		{
			// Find the bounding box of the ungrouped vertices
			AABox bounds = new AABox();
			for (uint i = 0; i < (uint)mVertices.Count; ++i)
				if (group_idx[(int)i] == -1)
					bounds.Encapsulate(new Vec3(mVertices[(int)i].mPosition));

			// If the bounds are invalid, it means that there were no ungrouped vertices
			if (!bounds.IsValid())
				break;

			// Determine longest and shortest axis
			Vec3 bounds_size = bounds.GetSize();
			uint max_axis = (uint)bounds_size.GetHighestComponentIndex();
			uint min_axis = (uint)bounds_size.GetLowestComponentIndex();
			if (min_axis == max_axis)
				min_axis = (min_axis + 1) % 3;
			uint mid_axis = 3 - min_axis - max_axis;

			// Find the vertex that has the lowest value on the axis with the largest extent
			uint current_vertex = UINT_MAX;
			Float3 current_vertex_position = new Float3(FLT_MAX, FLT_MAX, FLT_MAX);
			for (uint i = 0; i < (uint)mVertices.Count; ++i)
				if (group_idx[(int)i] == -1)
				{
					Float3 vertex_position = mVertices[(int)i].mPosition;
					float max_axis_value = vertex_position[(int)max_axis];
					float mid_axis_value = vertex_position[(int)mid_axis];
					float min_axis_value = vertex_position[(int)min_axis];

					if (max_axis_value < current_vertex_position[(int)max_axis]
						|| (max_axis_value == current_vertex_position[(int)max_axis]
							&& (mid_axis_value < current_vertex_position[(int)mid_axis]
								|| (mid_axis_value == current_vertex_position[(int)mid_axis]
									&& min_axis_value < current_vertex_position[(int)min_axis]))))
					{
						current_vertex_position = mVertices[(int)i].mPosition;
						current_vertex = i;
					}
				}
			if (current_vertex == UINT_MAX)
				break;

			// Initialize the current group with 1 vertex
			current_group.Add(current_vertex);
			group_idx[(int)current_vertex] = current_group_idx;

			// Fill up the group
			for (;;)
			{
				// Find the vertex that is most connected to the current group
				uint best_vertex = UINT_MAX;
				uint best_num_connections = 0;
				float best_dist_sq = FLT_MAX;
				for (uint i = 0; i < (uint)current_group.Count; ++i) // For all vertices in the current group
					foreach (Optimize_Connection c in connectivity[(int)current_group[(int)i]]) // For all connections to other vertices
					{
						uint v = c.mVertex;
						if (group_idx[(int)v] == -1) // Ungrouped vertices only
						{
							// Count the number of connections to this group
							uint num_connections = 0;
							foreach (Optimize_Connection v2 in connectivity[(int)v])
								if (group_idx[(int)v2.mVertex] == current_group_idx)
									num_connections += v2.mCount;

							// Calculate distance to group centroid
							float dist_sq = (new Vec3(mVertices[(int)v].mPosition) - new Vec3(mVertices[(int)current_group[0]].mPosition)).LengthSq();

							if (best_vertex == UINT_MAX
								|| num_connections > best_num_connections
								|| (num_connections == best_num_connections && dist_sq < best_dist_sq))
							{
								best_vertex = v;
								best_num_connections = num_connections;
								best_dist_sq = dist_sq;
							}
						}
					}

				// Add the best vertex to the current group
				if (best_vertex != UINT_MAX)
				{
					current_group.Add(best_vertex);
					group_idx[(int)best_vertex] = current_group_idx;
				}

				// Create a new group?
				if (current_group.Count >= SoftBodyUpdateContext.cVertexConstraintBatch // If full, yes
					|| (current_group.Count > SoftBodyUpdateContext.cVertexConstraintBatch / 2 && best_vertex == UINT_MAX)) // If half full and we found no connected vertex, yes
				{
					current_group.Clear();
					current_group_idx++;
					break;
				}

				// If we didn't find a connected vertex, we need to find a new starting vertex
				if (best_vertex == UINT_MAX)
					break;
			}
		}

		// If the last group is more than half full, we'll keep it as a separate group, otherwise we merge it with the 'non parallel' group
		if (current_group.Count > SoftBodyUpdateContext.cVertexConstraintBatch / 2)
			++current_group_idx;

		// We no longer need the current group array, free the memory
		current_group.Clear();
		current_group.TrimExcess();

		// We're done with the connectivity list, free the memory
		connectivity.Clear();
		connectivity.TrimExcess();

		// Assign the constraints to their groups
		List<Optimize_Group> groups = new List<Optimize_Group>();
		for (int gi = 0; gi < current_group_idx + 1; ++gi) // + non parallel group
			groups.Add(new Optimize_Group());
		for (int ei = 0; ei < mEdgeConstraints.Count; ++ei)
		{
			Edge e = mEdgeConstraints[ei];
			int g1 = group_idx[(int)e.mVertex[0]];
			int g2 = group_idx[(int)e.mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0);
			if (g1 == g2) // In the same group
				groups[g1].mEdgeConstraints.Add((uint)ei);
			else // In different groups -> parallel group
				groups[^1].mEdgeConstraints.Add((uint)ei);
		}
		for (int li = 0; li < mLRAConstraints.Count; ++li)
		{
			LRA l = mLRAConstraints[li];
			int g1 = group_idx[(int)l.mVertex[0]];
			int g2 = group_idx[(int)l.mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0);
			if (g1 == g2) // In the same group
				groups[g1].mLRAConstraints.Add((uint)li);
			else // In different groups -> parallel group
				groups[^1].mLRAConstraints.Add((uint)li);
		}
		for (int ri = 0; ri < mRodStretchShearConstraints.Count; ++ri)
		{
			RodStretchShear r = mRodStretchShearConstraints[ri];
			int g1 = group_idx[(int)r.mVertex[0]];
			int g2 = group_idx[(int)r.mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0);
			if (g1 == g2) // In the same group
				groups[g1].mRodStretchShearConstraints.Add((uint)ri);
			else // In different groups -> parallel group
				groups[^1].mRodStretchShearConstraints.Add((uint)ri);
		}
		for (int ri = 0; ri < mRodBendTwistConstraints.Count; ++ri)
		{
			RodBendTwist r = mRodBendTwistConstraints[ri];
			int g1 = group_idx[(int)mRodStretchShearConstraints[(int)r.mRod[0]].mVertex[0]];
			int g2 = group_idx[(int)mRodStretchShearConstraints[(int)r.mRod[0]].mVertex[1]];
			int g3 = group_idx[(int)mRodStretchShearConstraints[(int)r.mRod[1]].mVertex[0]];
			int g4 = group_idx[(int)mRodStretchShearConstraints[(int)r.mRod[1]].mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0 && g3 >= 0 && g4 >= 0);
			if (g1 == g2 && g1 == g3 && g1 == g4) // In the same group
				groups[g1].mRodBendTwistConstraints.Add((uint)ri);
			else // In different groups -> parallel group
				groups[^1].mRodBendTwistConstraints.Add((uint)ri);
		}
		for (int di = 0; di < mDihedralBendConstraints.Count; ++di)
		{
			DihedralBend d = mDihedralBendConstraints[di];
			int g1 = group_idx[(int)d.mVertex[0]];
			int g2 = group_idx[(int)d.mVertex[1]];
			int g3 = group_idx[(int)d.mVertex[2]];
			int g4 = group_idx[(int)d.mVertex[3]];
			JPH.Assert(g1 >= 0 && g2 >= 0 && g3 >= 0 && g4 >= 0);
			if (g1 == g2 && g1 == g3 && g1 == g4) // In the same group
				groups[g1].mDihedralBendConstraints.Add((uint)di);
			else // In different groups -> parallel group
				groups[^1].mDihedralBendConstraints.Add((uint)di);
		}
		for (int vi = 0; vi < mVolumeConstraints.Count; ++vi)
		{
			Volume v = mVolumeConstraints[vi];
			int g1 = group_idx[(int)v.mVertex[0]];
			int g2 = group_idx[(int)v.mVertex[1]];
			int g3 = group_idx[(int)v.mVertex[2]];
			int g4 = group_idx[(int)v.mVertex[3]];
			JPH.Assert(g1 >= 0 && g2 >= 0 && g3 >= 0 && g4 >= 0);
			if (g1 == g2 && g1 == g3 && g1 == g4) // In the same group
				groups[g1].mVolumeConstraints.Add((uint)vi);
			else // In different groups -> parallel group
				groups[^1].mVolumeConstraints.Add((uint)vi);
		}
		for (int si = 0; si < mSkinnedConstraints.Count; ++si)
		{
			Skinned s = mSkinnedConstraints[si];
			int g1 = group_idx[(int)s.mVertex];
			JPH.Assert(g1 >= 0);
			groups[g1].mSkinnedConstraints.Add((uint)si);
		}

		// Sort the parallel groups from big to small (this means the big groups will be scheduled first and have more time to complete)
		QuickSort(CollectionsMarshal.AsSpan(groups), 0, groups.Count - 1, (Optimize_Group inLHS, Optimize_Group inRHS) => { return inLHS.GetSize() > inRHS.GetSize(); });

		// Make sure we know the closest kinematic vertex so we can sort
		CalculateClosestKinematic();

		// Sort within each group
		foreach (Optimize_Group group in groups)
		{
			// Sort the edge constraints
			QuickSort(CollectionsMarshal.AsSpan(group.mEdgeConstraints), 0, group.mEdgeConstraints.Count, (uint inLHS, uint inRHS) =>
				{
					Edge e1 = mEdgeConstraints[(int)inLHS];
					Edge e2 = mEdgeConstraints[(int)inRHS];

					// First sort so that the edge with the smallest distance to a kinematic vertex comes first
					float d1 = min(mClosestKinematic[(int)e1.mVertex[0]].mDistance, mClosestKinematic[(int)e1.mVertex[1]].mDistance);
					float d2 = min(mClosestKinematic[(int)e2.mVertex[0]].mDistance, mClosestKinematic[(int)e2.mVertex[1]].mDistance);
					if (d1 != d2)
						return d1 < d2;

					// Order the edges so that the ones with the smallest index go first (hoping to get better cache locality when we process the edges).
					// Note we could also re-order the vertices but that would be much more of a burden to the end user
					uint32 m1 = e1.GetMinVertexIndex();
					uint32 m2 = e2.GetMinVertexIndex();
					if (m1 != m2)
						return m1 < m2;

					return inLHS < inRHS;
				});

			// Sort the LRA constraints
			QuickSort(CollectionsMarshal.AsSpan(group.mLRAConstraints), 0, group.mLRAConstraints.Count, (uint inLHS, uint inRHS) =>
				{
					LRA l1 = mLRAConstraints[(int)inLHS];
					LRA l2 = mLRAConstraints[(int)inRHS];

					// First sort so that the longest constraint comes first (meaning the shortest constraint has the most influence on the end result)
					// Most of the time there will be a single LRA constraint per vertex and since the LRA constraint only modifies a single vertex,
					// updating one constraint will not violate another constraint.
					if (l1.mMaxDistance != l2.mMaxDistance)
						return l1.mMaxDistance > l2.mMaxDistance;

					// Order constraints so that the ones with the smallest index go first
					uint32 m1 = l1.GetMinVertexIndex();
					uint32 m2 = l2.GetMinVertexIndex();
					if (m1 != m2)
						return m1 < m2;

					return inLHS < inRHS;
				});

			// Sort the rod stretch shear constraints
			QuickSort(CollectionsMarshal.AsSpan(group.mRodStretchShearConstraints), 0, group.mRodStretchShearConstraints.Count, (uint inLHS, uint inRHS) =>
				{
					RodStretchShear r1 = mRodStretchShearConstraints[(int)inLHS];
					RodStretchShear r2 = mRodStretchShearConstraints[(int)inRHS];

					// First sort so that the rod with the smallest distance to a kinematic vertex comes first
					float d1 = min(mClosestKinematic[(int)r1.mVertex[0]].mDistance, mClosestKinematic[(int)r1.mVertex[1]].mDistance);
					float d2 = min(mClosestKinematic[(int)r2.mVertex[0]].mDistance, mClosestKinematic[(int)r2.mVertex[1]].mDistance);
					if (d1 != d2)
						return d1 < d2;

					// Then sort on the rod that connects to the smallest kinematic vertex
					uint32 m1 = min(mClosestKinematic[(int)r1.mVertex[0]].mVertex, mClosestKinematic[(int)r1.mVertex[1]].mVertex);
					uint32 m2 = min(mClosestKinematic[(int)r2.mVertex[0]].mVertex, mClosestKinematic[(int)r2.mVertex[1]].mVertex);
					if (m1 != m2)
						return m1 < m2;

					// Order the rods so that the ones with the smallest index go first (hoping to get better cache locality when we process the rods).
					m1 = r1.GetMinVertexIndex();
					m2 = r2.GetMinVertexIndex();
					if (m1 != m2)
						return m1 < m2;

					return inLHS < inRHS;
				});

			// Sort the rod bend twist constraints
			QuickSort(CollectionsMarshal.AsSpan(group.mRodBendTwistConstraints), 0, group.mRodBendTwistConstraints.Count, (uint inLHS, uint inRHS) =>
				{
					RodBendTwist b1 = mRodBendTwistConstraints[(int)inLHS];
					RodStretchShear b1_r1 = mRodStretchShearConstraints[(int)b1.mRod[0]];
					RodStretchShear b1_r2 = mRodStretchShearConstraints[(int)b1.mRod[1]];

					RodBendTwist b2 = mRodBendTwistConstraints[(int)inRHS];
					RodStretchShear b2_r1 = mRodStretchShearConstraints[(int)b2.mRod[0]];
					RodStretchShear b2_r2 = mRodStretchShearConstraints[(int)b2.mRod[1]];

					// First sort so that the rod with the smallest number of hops to a kinematic vertex comes first.
					// Note that we don't use distance because of the bilateral interleaving below.
					uint32 m1 = min(
								min(mClosestKinematic[(int)b1_r1.mVertex[0]].mHops, mClosestKinematic[(int)b1_r1.mVertex[1]].mHops),
								min(mClosestKinematic[(int)b1_r2.mVertex[0]].mHops, mClosestKinematic[(int)b1_r2.mVertex[1]].mHops));
					uint32 m2 = min(
								min(mClosestKinematic[(int)b2_r1.mVertex[0]].mHops, mClosestKinematic[(int)b2_r1.mVertex[1]].mHops),
								min(mClosestKinematic[(int)b2_r2.mVertex[0]].mHops, mClosestKinematic[(int)b2_r2.mVertex[1]].mHops));
					if (m1 != m2)
						return m1 < m2;

					// Then sort on the rod that connects to the kinematic vertex with lowest index.
					// This ensures that we consistently order the rods that are attached to other kinematic constraints.
					// Again, this helps bilateral interleaving below.
					m1 = min(
								min(mClosestKinematic[(int)b1_r1.mVertex[0]].mVertex, mClosestKinematic[(int)b1_r1.mVertex[1]].mVertex),
								min(mClosestKinematic[(int)b1_r2.mVertex[0]].mVertex, mClosestKinematic[(int)b1_r2.mVertex[1]].mVertex));
					m2 = min(
								min(mClosestKinematic[(int)b2_r1.mVertex[0]].mVertex, mClosestKinematic[(int)b2_r1.mVertex[1]].mVertex),
								min(mClosestKinematic[(int)b2_r2.mVertex[0]].mVertex, mClosestKinematic[(int)b2_r2.mVertex[1]].mVertex));
					if (m1 != m2)
						return m1 < m2;

					// Finally order so that the smallest vertex index goes first
					m1 = min(b1_r1.GetMinVertexIndex(), b1_r2.GetMinVertexIndex());
					m2 = min(b2_r1.GetMinVertexIndex(), b2_r2.GetMinVertexIndex());
					if (m1 != m2)
						return m1 < m2;

					return inLHS < inRHS;
				});

			// Bilateral interleaving, see figure 4 of "Position and Orientation Based Cosserat Rods" - Kugelstadt and Schoemer - SIGGRAPH 2016
			// Keeping the twist constraints sorted often results in an unstable simulation
			for (size_t i = 1, s = (size_t)group.mRodBendTwistConstraints.Count, s2 = s >> 1; i < s2; i += 2)
				(group.mRodBendTwistConstraints[(int)i], group.mRodBendTwistConstraints[(int)(s - i)]) = (group.mRodBendTwistConstraints[(int)(s - i)], group.mRodBendTwistConstraints[(int)i]);

			// Sort the dihedral bend constraints
			QuickSort(CollectionsMarshal.AsSpan(group.mDihedralBendConstraints), 0, group.mDihedralBendConstraints.Count, (uint inLHS, uint inRHS) =>
			{
				DihedralBend b1 = mDihedralBendConstraints[(int)inLHS];
				DihedralBend b2 = mDihedralBendConstraints[(int)inRHS];

				// First sort so that the constraint with the smallest distance to a kinematic vertex comes first
				float d1 = min(
							min(mClosestKinematic[(int)b1.mVertex[0]].mDistance, mClosestKinematic[(int)b1.mVertex[1]].mDistance),
							min(mClosestKinematic[(int)b1.mVertex[2]].mDistance, mClosestKinematic[(int)b1.mVertex[3]].mDistance));
				float d2 = min(
							min(mClosestKinematic[(int)b2.mVertex[0]].mDistance, mClosestKinematic[(int)b2.mVertex[1]].mDistance),
							min(mClosestKinematic[(int)b2.mVertex[2]].mDistance, mClosestKinematic[(int)b2.mVertex[3]].mDistance));
				if (d1 != d2)
					return d1 < d2;

				// Finally order so that the smallest vertex index goes first
				uint32 m1 = b1.GetMinVertexIndex();
				uint32 m2 = b2.GetMinVertexIndex();
				if (m1 != m2)
					return m1 < m2;

				return inLHS < inRHS;
			});

			// Sort the volume constraints
			QuickSort(CollectionsMarshal.AsSpan(group.mVolumeConstraints), 0, group.mVolumeConstraints.Count, (uint inLHS, uint inRHS) =>
			{
				Volume v1 = mVolumeConstraints[(int)inLHS];
				Volume v2 = mVolumeConstraints[(int)inRHS];

				// First sort so that the constraint with the smallest distance to a kinematic vertex comes first
				float d1 = min(
							min(mClosestKinematic[(int)v1.mVertex[0]].mDistance, mClosestKinematic[(int)v1.mVertex[1]].mDistance),
							min(mClosestKinematic[(int)v1.mVertex[2]].mDistance, mClosestKinematic[(int)v1.mVertex[3]].mDistance));
				float d2 = min(
							min(mClosestKinematic[(int)v2.mVertex[0]].mDistance, mClosestKinematic[(int)v2.mVertex[1]].mDistance),
							min(mClosestKinematic[(int)v2.mVertex[2]].mDistance, mClosestKinematic[(int)v2.mVertex[3]].mDistance));
				if (d1 != d2)
					return d1 < d2;

				// Order constraints so that the ones with the smallest index go first
				uint32 m1 = v1.GetMinVertexIndex();
				uint32 m2 = v2.GetMinVertexIndex();
				if (m1 != m2)
					return m1 < m2;

				return inLHS < inRHS;
			});

			// Sort the skinned constraints
			QuickSort(CollectionsMarshal.AsSpan(group.mSkinnedConstraints), 0, group.mSkinnedConstraints.Count, (uint inLHS, uint inRHS) =>
				{
					Skinned s1 = mSkinnedConstraints[(int)inLHS];
					Skinned s2 = mSkinnedConstraints[(int)inRHS];

					// Order the skinned constraints so that the ones with the smallest index go first (hoping to get better cache locality when we process the edges).
					if (s1.mVertex != s2.mVertex)
						return s1.mVertex < s2.mVertex;

					return inLHS < inRHS;
				});
		}

		// Temporary store constraints as we reorder them
		List<Edge> temp_edges = new List<Edge>();
		(temp_edges, mEdgeConstraints) = (mEdgeConstraints, temp_edges);
		mEdgeConstraints.EnsureCapacity(temp_edges.Count);
		outResults.mEdgeRemap.Resize(temp_edges.Count, ~(uint)0);

		List<LRA> temp_lra = new List<LRA>();
		(temp_lra, mLRAConstraints) = (mLRAConstraints, temp_lra);
		mLRAConstraints.EnsureCapacity(temp_lra.Count);
		outResults.mLRARemap.Resize(temp_lra.Count, ~(uint)0);

		List<RodStretchShear> temp_rod_stretch_shear = new List<RodStretchShear>();
		(temp_rod_stretch_shear, mRodStretchShearConstraints) = (mRodStretchShearConstraints, temp_rod_stretch_shear);
		mRodStretchShearConstraints.EnsureCapacity(temp_rod_stretch_shear.Count);
		outResults.mRodStretchShearConstraintRemap.Resize(temp_rod_stretch_shear.Count, ~(uint)0);

		List<RodBendTwist> temp_rod_bend_twist = new List<RodBendTwist>();
		(temp_rod_bend_twist, mRodBendTwistConstraints) = (mRodBendTwistConstraints, temp_rod_bend_twist);
		mRodBendTwistConstraints.EnsureCapacity(temp_rod_bend_twist.Count);
		outResults.mRodBendTwistConstraintRemap.Resize(temp_rod_bend_twist.Count, ~(uint)0);

		List<DihedralBend> temp_dihedral_bend = new List<DihedralBend>();
		(temp_dihedral_bend, mDihedralBendConstraints) = (mDihedralBendConstraints, temp_dihedral_bend);
		mDihedralBendConstraints.EnsureCapacity(temp_dihedral_bend.Count);
		outResults.mDihedralBendRemap.Resize(temp_dihedral_bend.Count, ~(uint)0);

		List<Volume> temp_volume = new List<Volume>();
		(temp_volume, mVolumeConstraints) = (mVolumeConstraints, temp_volume);
		mVolumeConstraints.EnsureCapacity(temp_volume.Count);
		outResults.mVolumeRemap.Resize(temp_volume.Count, ~(uint)0);

		List<Skinned> temp_skinned = new List<Skinned>();
		(temp_skinned, mSkinnedConstraints) = (mSkinnedConstraints, temp_skinned);
		mSkinnedConstraints.EnsureCapacity(temp_skinned.Count);
		outResults.mSkinnedRemap.Resize(temp_skinned.Count, ~(uint)0);

		// Finalize update groups
		foreach (Optimize_Group group in groups)
		{
			// Reorder edge constraints for this group
			foreach (uint idx in group.mEdgeConstraints)
			{
				outResults.mEdgeRemap[(int)idx] = (uint)mEdgeConstraints.Count;
				mEdgeConstraints.Add(temp_edges[(int)idx]);
			}

			// Reorder LRA constraints for this group
			foreach (uint idx in group.mLRAConstraints)
			{
				outResults.mLRARemap[(int)idx] = (uint)mLRAConstraints.Count;
				mLRAConstraints.Add(temp_lra[(int)idx]);
			}

			// Reorder rod stretch shear constraints for this group
			foreach (uint idx in group.mRodStretchShearConstraints)
			{
				outResults.mRodStretchShearConstraintRemap[(int)idx] = (uint)mRodStretchShearConstraints.Count;
				mRodStretchShearConstraints.Add(temp_rod_stretch_shear[(int)idx]);
			}

			// Reorder rod bend twist constraints for this group
			foreach (uint idx in group.mRodBendTwistConstraints)
			{
				outResults.mRodBendTwistConstraintRemap[(int)idx] = (uint)mRodBendTwistConstraints.Count;
				mRodBendTwistConstraints.Add(temp_rod_bend_twist[(int)idx]);
			}

			// Reorder dihedral bend constraints for this group
			foreach (uint idx in group.mDihedralBendConstraints)
			{
				outResults.mDihedralBendRemap[(int)idx] = (uint)mDihedralBendConstraints.Count;
				mDihedralBendConstraints.Add(temp_dihedral_bend[(int)idx]);
			}

			// Reorder volume constraints for this group
			foreach (uint idx in group.mVolumeConstraints)
			{
				outResults.mVolumeRemap[(int)idx] = (uint)mVolumeConstraints.Count;
				mVolumeConstraints.Add(temp_volume[(int)idx]);
			}

			// Reorder skinned constraints for this group
			foreach (uint idx in group.mSkinnedConstraints)
			{
				outResults.mSkinnedRemap[(int)idx] = (uint)mSkinnedConstraints.Count;
				mSkinnedConstraints.Add(temp_skinned[(int)idx]);
			}

			// Store end indices
			mUpdateGroups.Add(new UpdateGroup { mEdgeEndIndex = (uint)mEdgeConstraints.Count, mLRAEndIndex = (uint)mLRAConstraints.Count, mRodStretchShearEndIndex = (uint)mRodStretchShearConstraints.Count, mRodBendTwistEndIndex = (uint)mRodBendTwistConstraints.Count, mDihedralBendEndIndex = (uint)mDihedralBendConstraints.Count, mVolumeEndIndex = (uint)mVolumeConstraints.Count, mSkinnedEndIndex = (uint)mSkinnedConstraints.Count });
		}

		// Remap bend twist indices because mRodStretchShearConstraints has been reordered
		foreach (ref RodBendTwist r in CollectionsMarshal.AsSpan(mRodBendTwistConstraints))
			for (int i = 0; i < 2; ++i)
				r.mRod[i] = outResults.mRodStretchShearConstraintRemap[(int)r.mRod[i]];

		// Free closest kinematic buffer
		mClosestKinematic.Clear();
		mClosestKinematic.TrimExcess();
	}

	/// <summary>
	/// Optimize the soft body settings without results
	/// </summary>
	public void Optimize() { OptimizationResults results = new OptimizationResults(); Optimize(results); }

	/// <summary>
	/// Clone this object
	/// </summary>
	public SoftBodySharedSettings Clone()
	{
		SoftBodySharedSettings clone = new SoftBodySharedSettings();
		clone.mVertices = new List<Vertex>(mVertices);
		clone.mFaces = new List<Face>(mFaces);
		clone.mEdgeConstraints = new List<Edge>(mEdgeConstraints);
		clone.mDihedralBendConstraints = new List<DihedralBend>(mDihedralBendConstraints);
		clone.mVolumeConstraints = new List<Volume>(mVolumeConstraints);
		clone.mSkinnedConstraints = new List<Skinned>(mSkinnedConstraints);
		clone.mSkinnedConstraintNormals = new List<uint32>(mSkinnedConstraintNormals);
		clone.mInvBindMatrices = new List<InvBind>(mInvBindMatrices);
		clone.mLRAConstraints = new List<LRA>(mLRAConstraints);
		clone.mRodStretchShearConstraints = new List<RodStretchShear>(mRodStretchShearConstraints);
		clone.mRodBendTwistConstraints = new List<RodBendTwist>(mRodBendTwistConstraints);
		clone.mMaterials = new PhysicsMaterialList(mMaterials);
		clone.mUpdateGroups = new List<UpdateGroup>(mUpdateGroups);
		return clone;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Doesn't store the material list.
	/// </summary>
	public void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(mVertices);
		inStream.Write(mFaces);
		inStream.Write(mEdgeConstraints);
		inStream.Write(mDihedralBendConstraints);
		inStream.Write(mVolumeConstraints);
		inStream.Write(mSkinnedConstraints);
		inStream.Write(mSkinnedConstraintNormals);
		inStream.Write(mLRAConstraints);
		inStream.Write(mUpdateGroups);

		// Can't write mRodStretchShearConstraints directly because the class contains padding
		inStream.Write(mRodStretchShearConstraints, (in RodStretchShear inElement, StreamOut inS) => {
			inS.Write(inElement.mVertex);
			inS.Write(inElement.mLength);
			inS.Write(inElement.mInvMass);
			inS.Write(inElement.mCompliance);
			inS.Write(inElement.mBishop);
		});

		// Can't write mRodBendTwistConstraints directly because the class contains padding
		inStream.Write(mRodBendTwistConstraints, (in RodBendTwist inElement, StreamOut inS) => {
			inS.Write(inElement.mRod);
			inS.Write(inElement.mCompliance);
			inS.Write(inElement.mOmega0);
		});

		// Can't write mInvBindMatrices directly because the class contains padding
		inStream.Write(mInvBindMatrices, (in InvBind inElement, StreamOut inS) => {
			inS.Write(inElement.mJointIndex);
			inS.Write(inElement.mInvBind);
		});
	}

	/// <summary>
	/// Restore the state of this object from inStream. Doesn't restore the material list.
	/// </summary>
	public void RestoreBinaryState(StreamIn inStream)
	{
		inStream.Read(ref mVertices);
		inStream.Read(ref mFaces);
		inStream.Read(ref mEdgeConstraints);
		inStream.Read(ref mDihedralBendConstraints);
		inStream.Read(ref mVolumeConstraints);
		inStream.Read(ref mSkinnedConstraints);
		inStream.Read(ref mSkinnedConstraintNormals);
		inStream.Read(ref mLRAConstraints);
		inStream.Read(ref mUpdateGroups);

		inStream.Read(mRodStretchShearConstraints, (StreamIn inS, ref RodStretchShear outElement) => {
			inS.Read(ref outElement.mVertex);
			inS.Read(ref outElement.mLength);
			inS.Read(ref outElement.mInvMass);
			inS.Read(ref outElement.mCompliance);
			inS.Read(ref outElement.mBishop);
		});

		inStream.Read(mRodBendTwistConstraints, (StreamIn inS, ref RodBendTwist outElement) => {
			inS.Read(ref outElement.mRod);
			inS.Read(ref outElement.mCompliance);
			inS.Read(ref outElement.mOmega0);
		});

		inStream.Read(mInvBindMatrices, (StreamIn inS, ref InvBind outElement) => {
			inS.Read(ref outElement.mJointIndex);
			inS.Read(ref outElement.mInvBind);
		});
	}

	// using SharedSettingsToIDMap = StreamUtils::ObjectToIDMap<SoftBodySharedSettings>;
	// using IDToSharedSettingsMap = StreamUtils::IDToObjectMap<SoftBodySharedSettings>;
	// using MaterialToIDMap = StreamUtils::ObjectToIDMap<PhysicsMaterial>;
	// using IDToMaterialMap = StreamUtils::IDToObjectMap<PhysicsMaterial>;

	/// <summary>
	/// Save this shared settings and its materials. Pass in an empty map ioSettingsMap / ioMaterialMap or reuse the same map while saving multiple settings objects to the same stream in order to avoid writing duplicates.
	/// </summary>
	public void SaveWithMaterials(StreamOut inStream, Dictionary<SoftBodySharedSettings, uint32> ioSettingsMap, Dictionary<PhysicsMaterial, uint32> ioMaterialMap)
	{
		if (!ioSettingsMap.TryGetValue(this, out uint32 settings_iter))
		{
			// Write settings ID
			uint32 settings_id = (uint32)ioSettingsMap.Count;
			ioSettingsMap[this] = settings_id;
			inStream.Write(settings_id);

			// Write the settings
			SaveBinaryState(inStream);

			// Write materials
			StreamUtils.SaveObjectArray(inStream, mMaterials, ioMaterialMap);
		}
		else
		{
			// Known settings, just write the ID
			inStream.Write(settings_iter);
		}
	}

	// using SettingsResult = Result<Ref<SoftBodySharedSettings>>;

	/// <summary>
	/// Restore a shape and materials. Pass in an empty map in ioSettingsMap / ioMaterialMap or reuse the same map while reading multiple settings objects from the same stream in order to restore duplicates.
	/// </summary>
	public static Result<SoftBodySharedSettings> sRestoreWithMaterials(StreamIn inStream, List<SoftBodySharedSettings> ioSettingsMap, List<PhysicsMaterial> ioMaterialMap)
	{
		Result<SoftBodySharedSettings> result = new Result<SoftBodySharedSettings>();

		// Read settings id
		uint32 settings_id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
		inStream.Read(ref settings_id);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to read settings id");
			return result;
		}

		// Check nullptr settings
		if (settings_id == ~(uint32)0)
		{
			result.Set(null);
			return result;
		}

		// Check if we already read this settings
		if (settings_id < ioSettingsMap.Count)
		{
			result.Set(ioSettingsMap[(int)settings_id]);
			return result;
		}

		// Create new object
		SoftBodySharedSettings settings = new SoftBodySharedSettings();

		// Read state
		settings.RestoreBinaryState(inStream);

		// Read materials
		var mlresult = StreamUtils.RestoreObjectArray(inStream, ref ioMaterialMap);
		if (mlresult.HasError())
		{
			result.SetError(mlresult.GetError());
			return result;
		}
		settings.mMaterials = mlresult.Get();

		// Add the settings to the map
		ioSettingsMap.Add(settings);

		result.Set(settings);
		return result;
	}

	/// <summary>
	/// Create a cube. This can be used to create a simple soft body for testing purposes.
	/// It will contain edge constraints, volume constraints and faces.
	/// @param inGridSize Number of points along each axis
	/// @param inGridSpacing Distance between points
	/// </summary>
	public static SoftBodySharedSettings sCreateCube(uint inGridSize, float inGridSpacing)
	{
		Vec3 cOffset = Vec3.sReplicate(-0.5f * inGridSpacing * (inGridSize - 1));

		// Create settings
		SoftBodySharedSettings settings = new SoftBodySharedSettings();
		for (uint z = 0; z < inGridSize; ++z)
			for (uint y = 0; y < inGridSize; ++y)
				for (uint x = 0; x < inGridSize; ++x)
				{
					SoftBodySharedSettings.Vertex v = new SoftBodySharedSettings.Vertex();
					(cOffset + Vec3.sReplicate(inGridSpacing) * new Vec3((float)x, (float)y, (float)z)).StoreFloat3(out v.mPosition);
					settings.mVertices.Add(v);
				}

		// Function to get the vertex index of a point on the cube
		Func<uint, uint, uint, uint> vertex_index = (uint inX, uint inY, uint inZ) =>
		{
			return inX + inY * inGridSize + inZ * inGridSize * inGridSize;
		};

		// Create edges
		for (uint z = 0; z < inGridSize; ++z)
			for (uint y = 0; y < inGridSize; ++y)
				for (uint x = 0; x < inGridSize; ++x)
				{
					SoftBodySharedSettings.Edge e = new SoftBodySharedSettings.Edge();
					e.mVertex[0] = vertex_index(x, y, z);
					if (x < inGridSize - 1)
					{
						e.mVertex[1] = vertex_index(x + 1, y, z);
						settings.mEdgeConstraints.Add(e);
					}
					if (y < inGridSize - 1)
					{
						e.mVertex[1] = vertex_index(x, y + 1, z);
						settings.mEdgeConstraints.Add(e);
					}
					if (z < inGridSize - 1)
					{
						e.mVertex[1] = vertex_index(x, y, z + 1);
						settings.mEdgeConstraints.Add(e);
					}
				}
		settings.CalculateEdgeLengths();

		// Tetrahedrons to fill a cube
		// (the C array int[6][4][3] is one flat span indexed [(t * 4 + i) * 3 + k])
		Span<int> tetra_indices = [
			0, 0, 0,  0, 1, 1,  0, 0, 1,  1, 1, 1,
			0, 0, 0,  0, 1, 0,  0, 1, 1,  1, 1, 1,
			0, 0, 0,  0, 0, 1,  1, 0, 1,  1, 1, 1,
			0, 0, 0,  1, 0, 1,  1, 0, 0,  1, 1, 1,
			0, 0, 0,  1, 1, 0,  0, 1, 0,  1, 1, 1,
			0, 0, 0,  1, 0, 0,  1, 1, 0,  1, 1, 1
		];

		// Create volume constraints
		for (uint z = 0; z < inGridSize - 1; ++z)
			for (uint y = 0; y < inGridSize - 1; ++y)
				for (uint x = 0; x < inGridSize - 1; ++x)
					for (uint t = 0; t < 6; ++t)
					{
						SoftBodySharedSettings.Volume v = new SoftBodySharedSettings.Volume();
						for (uint i = 0; i < 4; ++i)
							v.mVertex[(int)i] = vertex_index(x + (uint)tetra_indices[(int)((t * 4 + i) * 3 + 0)], y + (uint)tetra_indices[(int)((t * 4 + i) * 3 + 1)], z + (uint)tetra_indices[(int)((t * 4 + i) * 3 + 2)]);
						settings.mVolumeConstraints.Add(v);
					}

		settings.CalculateVolumeConstraintVolumes();

		// Create faces
		for (uint y = 0; y < inGridSize - 1; ++y)
			for (uint x = 0; x < inGridSize - 1; ++x)
			{
				SoftBodySharedSettings.Face f = new SoftBodySharedSettings.Face();

				// Face 1
				f.mVertex[0] = vertex_index(x, y, 0);
				f.mVertex[1] = vertex_index(x, y + 1, 0);
				f.mVertex[2] = vertex_index(x + 1, y + 1, 0);
				settings.AddFace(f);

				f.mVertex[1] = vertex_index(x + 1, y + 1, 0);
				f.mVertex[2] = vertex_index(x + 1, y, 0);
				settings.AddFace(f);

				// Face 2
				f.mVertex[0] = vertex_index(x, y, inGridSize - 1);
				f.mVertex[1] = vertex_index(x + 1, y + 1, inGridSize - 1);
				f.mVertex[2] = vertex_index(x, y + 1, inGridSize - 1);
				settings.AddFace(f);

				f.mVertex[1] = vertex_index(x + 1, y, inGridSize - 1);
				f.mVertex[2] = vertex_index(x + 1, y + 1, inGridSize - 1);
				settings.AddFace(f);

				// Face 3
				f.mVertex[0] = vertex_index(x, 0, y);
				f.mVertex[1] = vertex_index(x + 1, 0, y + 1);
				f.mVertex[2] = vertex_index(x, 0, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertex_index(x + 1, 0, y);
				f.mVertex[2] = vertex_index(x + 1, 0, y + 1);
				settings.AddFace(f);

				// Face 4
				f.mVertex[0] = vertex_index(x, inGridSize - 1, y);
				f.mVertex[1] = vertex_index(x, inGridSize - 1, y + 1);
				f.mVertex[2] = vertex_index(x + 1, inGridSize - 1, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertex_index(x + 1, inGridSize - 1, y + 1);
				f.mVertex[2] = vertex_index(x + 1, inGridSize - 1, y);
				settings.AddFace(f);

				// Face 5
				f.mVertex[0] = vertex_index(0, x, y);
				f.mVertex[1] = vertex_index(0, x, y + 1);
				f.mVertex[2] = vertex_index(0, x + 1, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertex_index(0, x + 1, y + 1);
				f.mVertex[2] = vertex_index(0, x + 1, y);
				settings.AddFace(f);

				// Face 6
				f.mVertex[0] = vertex_index(inGridSize - 1, x, y);
				f.mVertex[1] = vertex_index(inGridSize - 1, x + 1, y + 1);
				f.mVertex[2] = vertex_index(inGridSize - 1, x, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertex_index(inGridSize - 1, x + 1, y);
				f.mVertex[2] = vertex_index(inGridSize - 1, x + 1, y + 1);
				settings.AddFace(f);
			}

		// Optimize the settings
		settings.Optimize();

		return settings;
	}

	/// <summary>
	/// A vertex is a particle, the data in this structure is only used during creation of the soft body and not during simulation
	/// </summary>
	public struct Vertex
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Vertex()
		{
		}

		// The source default of inVelocity is Float3(0, 0, 0), which equals default(Float3)
		public Vertex(in Float3 inPosition, in Float3 inVelocity = default, float inInvMass = 1.0f)
		{
			mPosition = inPosition;
			mVelocity = inVelocity;
			mInvMass = inInvMass;
		}

		/// <summary>
		/// Initial position of the vertex
		/// </summary>
		[Serialize(0)]
		public Float3 mPosition = new Float3(0, 0, 0);
		/// <summary>
		/// Initial velocity of the vertex
		/// </summary>
		[Serialize(1)]
		public Float3 mVelocity = new Float3(0, 0, 0);
		/// <summary>
		/// Initial inverse of the mass of the vertex
		/// </summary>
		[Serialize(2)]
		public float mInvMass = 1.0f;
	}

	/// <summary>
	/// A face defines the surface of the body
	/// </summary>
	public struct Face
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Face()
		{
		}

		public Face(uint32 inVertex1, uint32 inVertex2, uint32 inVertex3, uint32 inMaterialIndex = 0)
		{
			mVertex[0] = inVertex1;
			mVertex[1] = inVertex2;
			mVertex[2] = inVertex3;
			mMaterialIndex = inMaterialIndex;
		}

		/// <summary>
		/// Check if this is a degenerate face (a face which points to the same vertex twice)
		/// </summary>
		public readonly bool IsDegenerate() { return mVertex[0] == mVertex[1] || mVertex[0] == mVertex[2] || mVertex[1] == mVertex[2]; }

		/// <summary>
		/// Indices of the vertices that form the face
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(3)]
		public struct mVertex_Array
		{
			private uint32 mElement0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Index of the material of the face in SoftBodySharedSettings::mMaterials
		/// </summary>
		[Serialize(1)]
		public uint32 mMaterialIndex = 0;
	}

	/// <summary>
	/// An edge keeps two vertices at a constant distance using a spring: |x1 - x2| = rest length
	/// </summary>
	public struct Edge
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Edge()
		{
		}

		public Edge(uint32 inVertex1, uint32 inVertex2, float inCompliance = 0.0f)
		{
			mVertex[0] = inVertex1;
			mVertex[1] = inVertex2;
			mCompliance = inCompliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint32 GetMinVertexIndex() { return min(mVertex[0], mVertex[1]); }

		/// <summary>
		/// Indices of the vertices that form the edge
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint32 mElement0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Rest length of the spring, calculated by CalculateEdgeLengths
		/// </summary>
		[Serialize(1)]
		public float mRestLength = 1.0f;
		/// <summary>
		/// Inverse of the stiffness of the spring
		/// </summary>
		[Serialize(2)]
		public float mCompliance = 0.0f;
	}

	/// <summary>
	/// A dihedral bend constraint keeps the angle between two triangles constant along their shared edge.
	///
	///        x2
	///       /  \
	///      / t0 \
	///     x0----x1
	///      \ t1 /
	///       \  /
	///        x3
	///
	/// x0..x3 are the vertices, t0 and t1 are the triangles that share the edge x0..x1
	///
	/// Based on:
	/// - "Position Based Dynamics" - Matthias Muller et al.
	/// - "Strain Based Dynamics" - Matthias Muller et al.
	/// - "Simulation of Clothing with Folds and Wrinkles" - R. Bridson et al.
	/// </summary>
	public struct DihedralBend
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public DihedralBend()
		{
		}

		public DihedralBend(uint32 inVertex1, uint32 inVertex2, uint32 inVertex3, uint32 inVertex4, float inCompliance = 0.0f)
		{
			mVertex[0] = inVertex1;
			mVertex[1] = inVertex2;
			mVertex[2] = inVertex3;
			mVertex[3] = inVertex4;
			mCompliance = inCompliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint32 GetMinVertexIndex() { return min(min(mVertex[0], mVertex[1]), min(mVertex[2], mVertex[3])); }

		/// <summary>
		/// Indices of the vertices of the 2 triangles that share an edge (the first 2 vertices are the shared edge)
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mVertex_Array
		{
			private uint32 mElement0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Inverse of the stiffness of the constraint
		/// </summary>
		[Serialize(1)]
		public float mCompliance = 0.0f;
		/// <summary>
		/// Initial angle between the normals of the triangles (pi - dihedral angle), calculated by CalculateBendConstraintConstants
		/// </summary>
		[Serialize(2)]
		public float mInitialAngle = 0.0f;
	}

	/// <summary>
	/// Volume constraint, keeps the volume of a tetrahedron constant
	/// </summary>
	public struct Volume
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Volume()
		{
		}

		public Volume(uint32 inVertex1, uint32 inVertex2, uint32 inVertex3, uint32 inVertex4, float inCompliance = 0.0f)
		{
			mVertex[0] = inVertex1;
			mVertex[1] = inVertex2;
			mVertex[2] = inVertex3;
			mVertex[3] = inVertex4;
			mCompliance = inCompliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint32 GetMinVertexIndex() { return min(min(mVertex[0], mVertex[1]), min(mVertex[2], mVertex[3])); }

		/// <summary>
		/// Indices of the vertices that form the tetrahedron
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mVertex_Array
		{
			private uint32 mElement0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// 6 times the rest volume of the tetrahedron, calculated by CalculateVolumeConstraintVolumes
		/// </summary>
		[Serialize(1)]
		public float mSixRestVolume = 1.0f;
		/// <summary>
		/// Inverse of the stiffness of the constraint
		/// </summary>
		[Serialize(2)]
		public float mCompliance = 0.0f;
	}

	/// <summary>
	/// An inverse bind matrix take a skinned vertex from its bind pose into joint local space
	/// </summary>
	public struct InvBind
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public InvBind()
		{
		}

		public InvBind(uint32 inJointIndex, Mat44Arg inInvBind)
		{
			mJointIndex = inJointIndex;
			mInvBind = inInvBind;
		}

		/// <summary>
		/// Joint index to which this is attached
		/// </summary>
		[Serialize(0)]
		public uint32 mJointIndex = 0;
		/// <summary>
		/// The inverse bind matrix, this takes a vertex in its bind pose (Vertex::mPosition) to joint local space
		/// </summary>
		[Serialize(1)]
		public Mat44 mInvBind = Mat44.sIdentity();
	}

	/// <summary>
	/// A joint and its skin weight
	/// </summary>
	public struct SkinWeight
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public SkinWeight()
		{
		}

		public SkinWeight(uint32 inInvBindIndex, float inWeight)
		{
			mInvBindIndex = inInvBindIndex;
			mWeight = inWeight;
		}

		/// <summary>
		/// Index in mInvBindMatrices
		/// </summary>
		[Serialize(0)]
		public uint32 mInvBindIndex = 0;
		/// <summary>
		/// Weight with which it is skinned
		/// </summary>
		[Serialize(1)]
		public float mWeight = 0.0f;
	}

	/// <summary>
	/// A constraint that skins a vertex to joints and limits the distance that the simulated vertex can travel from this vertex
	/// </summary>
	public struct Skinned
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Skinned()
		{
		}

		public Skinned(uint32 inVertex, float inMaxDistance, float inBackStopDistance, float inBackStopRadius)
		{
			mVertex = inVertex;
			mMaxDistance = inMaxDistance;
			mBackStopDistance = inBackStopDistance;
			mBackStopRadius = inBackStopRadius;
		}

		/// <summary>
		/// Normalize the weights so that they add up to 1
		/// </summary>
		public void NormalizeWeights()
		{
			// Get the total weight
			float total = 0.0f;
			foreach (SkinWeight w in mWeights)
				total += w.mWeight;

			// Normalize
			if (total > 0.0f)
			{
				Span<SkinWeight> weights = mWeights;
				foreach (ref SkinWeight w in weights)
					w.mWeight /= total;
			}
		}

		/// <summary>
		/// Maximum number of skin weights
		/// </summary>
		public const uint cMaxSkinWeights = 4;

		/// <summary>
		/// Index in mVertices which indicates which vertex is being skinned
		/// </summary>
		[Serialize(0)]
		public uint32 mVertex = 0;
		/// <summary>
		/// Skin weights, the bind pose of the vertex is assumed to be stored in Vertex::mPosition. The first weight that is zero indicates the end of the list. Weights should add up to 1.
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray((int)cMaxSkinWeights)]
		public struct mWeights_Array
		{
			private SkinWeight mElement0;
		}

		[Serialize(1)]
		public mWeights_Array mWeights;
		/// <summary>
		/// Maximum distance that this vertex can reach from the skinned vertex, disabled when FLT_MAX. 0 when you want to hard skin the vertex to the skinned vertex.
		/// </summary>
		[Serialize(2)]
		public float mMaxDistance = FLT_MAX;
		/// <summary>
		/// Disabled if mBackStopDistance >= mMaxDistance. The faces surrounding mVertex determine an average normal. mBackStopDistance behind the vertex in the opposite direction of this normal, the back stop sphere starts. The simulated vertex will be pushed out of this sphere and it can be used to approximate the volume of the skinned mesh behind the skinned vertex.
		/// </summary>
		[Serialize(3)]
		public float mBackStopDistance = FLT_MAX;
		/// <summary>
		/// Radius of the backstop sphere. By default this is a fairly large radius so the sphere approximates a plane.
		/// </summary>
		[Serialize(4)]
		public float mBackStopRadius = 40.0f;
		/// <summary>
		/// Information needed to calculate the normal of this vertex, lowest 24 bit is start index in mSkinnedConstraintNormals, highest 8 bit is number of faces (generated by CalculateSkinnedConstraintNormals)
		/// </summary>
		public uint32 mNormalInfo = 0;
	}

	/// <summary>
	/// A long range attachment constraint, this is a constraint that sets a max distance between a kinematic vertex and a dynamic vertex
	/// See: "Long Range Attachments - A Method to Simulate Inextensible Clothing in Computer Games", Tae-Yong Kim, Nuttapong Chentanez and Matthias Mueller-Fischer
	/// </summary>
	public struct LRA
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public LRA()
		{
		}

		public LRA(uint32 inVertex1, uint32 inVertex2, float inMaxDistance)
		{
			mVertex[0] = inVertex1;
			mVertex[1] = inVertex2;
			mMaxDistance = inMaxDistance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint32 GetMinVertexIndex() { return min(mVertex[0], mVertex[1]); }

		/// <summary>
		/// The vertices that are connected. The first vertex should be kinematic, the 2nd dynamic.
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint32 mElement0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// The maximum distance between the vertices, calculated by CalculateLRALengths
		/// </summary>
		[Serialize(1)]
		public float mMaxDistance = 0.0f;
	}

	/// <summary>
	/// A discrete Cosserat rod connects two particles with a rigid rod that has fixed length and inertia.
	/// A rod can be used instead of an Edge to constraint two vertices. The orientation of the rod can be
	/// used to orient geometry attached to the rod (e.g. a plant leaf). Note that each rod needs to be constrained
	/// by at least one RodBendTwist constraint in order to constrain the rotation of the rod. If you don't do
	/// this then the orientation is likely to rotate around the rod axis with constant velocity.
	/// Based on "Position and Orientation Based Cosserat Rods" - Kugelstadt and Schoemer - SIGGRAPH 2016
	/// See: https://www.researchgate.net/publication/325597548_Position_and_Orientation_Based_Cosserat_Rods
	/// </summary>
	public struct RodStretchShear
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public RodStretchShear()
		{
		}

		public RodStretchShear(uint32 inVertex1, uint32 inVertex2, float inCompliance = 0.0f)
		{
			mVertex[0] = inVertex1;
			mVertex[1] = inVertex2;
			mCompliance = inCompliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint32 GetMinVertexIndex() { return min(mVertex[0], mVertex[1]); }

		/// <summary>
		/// Indices of the vertices that form the rod
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint32 mElement0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Fixed length of the rod, calculated by CalculateRodProperties
		/// </summary>
		[Serialize(1)]
		public float mLength = 1.0f;
		/// <summary>
		/// Inverse of the mass of the rod (0 for static rods), calculated by CalculateRodProperties but can be overridden afterwards
		/// </summary>
		[Serialize(2)]
		public float mInvMass = 1.0f;
		/// <summary>
		/// Inverse of the stiffness of the rod
		/// </summary>
		[Serialize(3)]
		public float mCompliance = 0.0f;
		/// <summary>
		/// The Bishop frame of the rod (the rotation of the rod in its rest pose so that it has zero twist towards adjacent rods), calculated by CalculateRodProperties
		/// </summary>
		[Serialize(4)]
		public Quat mBishop = Quat.sZero();
	}

	/// <summary>
	/// A constraint that connects two Cosserat rods and limits bend and twist between the rods.
	/// </summary>
	public struct RodBendTwist
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public RodBendTwist()
		{
		}

		public RodBendTwist(uint32 inRod1, uint32 inRod2, float inCompliance = 0.0f)
		{
			mRod[0] = inRod1;
			mRod[1] = inRod2;
			mCompliance = inCompliance;
		}

		/// <summary>
		/// Indices of rods that are constrained (index in mRodStretchShearConstraints)
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mRod_Array
		{
			private uint32 mElement0;
		}

		[Serialize(0)]
		public mRod_Array mRod;
		/// <summary>
		/// Inverse of the stiffness of the rod
		/// </summary>
		[Serialize(1)]
		public float mCompliance = 0.0f;
		/// <summary>
		/// The initial rotation between the rods: rod1.mBishop.Conjugated() * rod2.mBishop, calculated by CalculateRodProperties
		/// </summary>
		[Serialize(2)]
		public Quat mOmega0 = Quat.sZero();
	}

	/// <summary>
	/// Add a face to this soft body
	/// </summary>
	public void AddFace(in Face inFace) { JPH.Assert(!inFace.IsDegenerate()); mFaces.Add(inFace); }

	/// <summary>
	/// The list of vertices or particles of the body
	/// </summary>
	[Serialize(0)]
	public List<Vertex> mVertices = new List<Vertex>();
	/// <summary>
	/// The list of faces of the body
	/// </summary>
	[Serialize(1)]
	public List<Face> mFaces = new List<Face>();
	/// <summary>
	/// The list of edges or springs of the body
	/// </summary>
	[Serialize(2)]
	public List<Edge> mEdgeConstraints = new List<Edge>();
	/// <summary>
	/// The list of dihedral bend constraints of the body
	/// </summary>
	[Serialize(3)]
	public List<DihedralBend> mDihedralBendConstraints = new List<DihedralBend>();
	/// <summary>
	/// The list of volume constraints of the body that keep the volume of tetrahedra in the soft body constant
	/// </summary>
	[Serialize(4)]
	public List<Volume> mVolumeConstraints = new List<Volume>();
	/// <summary>
	/// The list of vertices that are constrained to a skinned vertex
	/// </summary>
	[Serialize(5)]
	public List<Skinned> mSkinnedConstraints = new List<Skinned>();
	/// <summary>
	/// The list of inverse bind matrices for skinning vertices
	/// </summary>
	[Serialize(6)]
	public List<InvBind> mInvBindMatrices = new List<InvBind>();
	/// <summary>
	/// The list of long range attachment constraints
	/// </summary>
	[Serialize(7)]
	public List<LRA> mLRAConstraints = new List<LRA>();
	/// <summary>
	/// The list of Cosserat rod constraints that connect two vertices and that limit stretch and shear
	/// </summary>
	[Serialize(8)]
	public List<RodStretchShear> mRodStretchShearConstraints = new List<RodStretchShear>();
	/// <summary>
	/// The list of Cosserat rod constraints that connect two rods and limit the bend and twist
	/// </summary>
	[Serialize(9)]
	public List<RodBendTwist> mRodBendTwistConstraints = new List<RodBendTwist>();
	/// <summary>
	/// The materials of the faces of the body, referenced by Face::mMaterialIndex
	/// </summary>
	[Serialize(10)]
	public PhysicsMaterialList mMaterials = [PhysicsMaterial.sDefault];

	// friend class SoftBodyMotionProperties;

	/// <summary>
	/// Tracks the closest kinematic vertex
	/// </summary>
	internal struct ClosestKinematic
	{
		public ClosestKinematic()
		{
		}

		/// <summary>
		/// Vertex index of closest kinematic vertex
		/// </summary>
		public uint32 mVertex = 0xffffffff;
		/// <summary>
		/// Number of hops to the closest kinematic vertex
		/// </summary>
		public uint32 mHops = 0xffffffff;
		/// <summary>
		/// Distance to the closest kinematic vertex
		/// </summary>
		public float mDistance = FLT_MAX;
	}

	/// <summary>
	/// Tracks the end indices of the various constraint groups
	/// </summary>
	internal struct UpdateGroup
	{
		/// <summary>
		/// The end index of the edge constraints in this group
		/// </summary>
		public uint mEdgeEndIndex;
		/// <summary>
		/// The end index of the LRA constraints in this group
		/// </summary>
		public uint mLRAEndIndex;
		/// <summary>
		/// The end index of the rod stretch shear constraints in this group
		/// </summary>
		public uint mRodStretchShearEndIndex;
		/// <summary>
		/// The end index of the rod bend twist constraints in this group
		/// </summary>
		public uint mRodBendTwistEndIndex;
		/// <summary>
		/// The end index of the dihedral bend constraints in this group
		/// </summary>
		public uint mDihedralBendEndIndex;
		/// <summary>
		/// The end index of the volume constraints in this group
		/// </summary>
		public uint mVolumeEndIndex;
		/// <summary>
		/// The end index of the skinned constraints in this group
		/// </summary>
		public uint mSkinnedEndIndex;
	}

	/// <summary>
	/// The closest kinematic vertex to each vertex in mVertices
	/// </summary>
	internal List<ClosestKinematic> mClosestKinematic = new List<ClosestKinematic>();
	/// <summary>
	/// The end indices for each group of constraints that can be updated in parallel
	/// </summary>
	internal List<UpdateGroup> mUpdateGroups = new List<UpdateGroup>();
	/// <summary>
	/// A list of indices in the mFaces array used by mSkinnedConstraints, calculated by CalculateSkinnedConstraintNormals
	/// </summary>
	internal List<uint32> mSkinnedConstraintNormals = new List<uint32>();

	private struct CalculateClosestKinematic_Open
	{
		// Order so that we get the shortest distance first
		public static bool operator <(in CalculateClosestKinematic_Open inLHS, in CalculateClosestKinematic_Open inRHS)
		{
			return inLHS.mDistance > inRHS.mDistance;
		}

		// Required by C#: not in the source
		public static bool operator >(in CalculateClosestKinematic_Open inLHS, in CalculateClosestKinematic_Open inRHS)
		{
			return inRHS < inLHS;
		}

		public uint32 mVertex;
		public float mDistance;
	}

	/// <summary>
	/// Calculate the closest kinematic vertex array
	/// </summary>
	internal void CalculateClosestKinematic()
	{
		// Check if we already calculated this
		if (mClosestKinematic.Count != 0)
			return;

		// Reserve output size
		mClosestKinematic.Resize(mVertices.Count, new ClosestKinematic());
		Span<ClosestKinematic> closest_kinematic = CollectionsMarshal.AsSpan(mClosestKinematic);

		// Create a list of connected vertices
		List<List<uint32>> connectivity = new List<List<uint32>>();
		for (int ci = 0; ci < mVertices.Count; ++ci)
			connectivity.Add(new List<uint32>());
		foreach (Edge e in mEdgeConstraints)
		{
			connectivity[(int)e.mVertex[0]].Add(e.mVertex[1]);
			connectivity[(int)e.mVertex[1]].Add(e.mVertex[0]);
		}
		foreach (RodStretchShear r in mRodStretchShearConstraints)
		{
			connectivity[(int)r.mVertex[0]].Add(r.mVertex[1]);
			connectivity[(int)r.mVertex[1]].Add(r.mVertex[0]);
		}

		// Use Dijkstra's algorithm to find the closest kinematic vertex for each vertex
		// See: https://en.wikipedia.org/wiki/Dijkstra's_algorithm
		//
		// An element in the open list (see CalculateClosestKinematic_Open)

		// Start with all kinematic elements
		List<CalculateClosestKinematic_Open> to_visit = new List<CalculateClosestKinematic_Open>();
		for (uint32 v = 0; v < mVertices.Count; ++v)
			if (mVertices[(int)v].mInvMass == 0.0f)
			{
				closest_kinematic[(int)v].mVertex = v;
				closest_kinematic[(int)v].mHops = 0;
				closest_kinematic[(int)v].mDistance = 0.0f;
				to_visit.Add(new CalculateClosestKinematic_Open { mVertex = v, mDistance = 0.0f });
				BinaryHeapPush(CollectionsMarshal.AsSpan(to_visit), 0, to_visit.Count, (CalculateClosestKinematic_Open inLHS, CalculateClosestKinematic_Open inRHS) => { return inLHS < inRHS; });
			}

		// Visit all vertices remembering the closest kinematic vertex and its distance
#if JPH_ENABLE_ASSERTS
		float last_closest = 0.0f;
#endif
		while (to_visit.Count != 0)
		{
			// Pop element from the open list
			BinaryHeapPop(CollectionsMarshal.AsSpan(to_visit), 0, to_visit.Count, (CalculateClosestKinematic_Open inLHS, CalculateClosestKinematic_Open inRHS) => { return inLHS < inRHS; });
			CalculateClosestKinematic_Open current = to_visit[^1];
			to_visit.RemoveAt(to_visit.Count - 1);
#if JPH_ENABLE_ASSERTS
			JPH.Assert(current.mDistance >= last_closest);
			last_closest = current.mDistance;
#endif

			// Loop through all of its connected vertices
			foreach (uint32 v in connectivity[(int)current.mVertex])
			{
				// Calculate distance from the current vertex to this target vertex and check if it is smaller
				float new_distance = current.mDistance + (new Vec3(mVertices[(int)v].mPosition) - new Vec3(mVertices[(int)current.mVertex].mPosition)).Length();
				if (new_distance < closest_kinematic[(int)v].mDistance)
				{
					// Remember new closest vertex
					closest_kinematic[(int)v].mVertex = closest_kinematic[(int)current.mVertex].mVertex;
					closest_kinematic[(int)v].mHops = closest_kinematic[(int)current.mVertex].mHops + 1;
					closest_kinematic[(int)v].mDistance = new_distance;
					to_visit.Add(new CalculateClosestKinematic_Open { mVertex = v, mDistance = new_distance });
					BinaryHeapPush(CollectionsMarshal.AsSpan(to_visit), 0, to_visit.Count, (CalculateClosestKinematic_Open inLHS, CalculateClosestKinematic_Open inRHS) => { return inLHS < inRHS; });
				}
			}
		}
	}
}

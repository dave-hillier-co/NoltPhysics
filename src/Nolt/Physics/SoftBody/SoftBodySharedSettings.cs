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
	private static T min<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> => (b < a ? b : a);
	private static T max<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> => (a < b ? b : a);

	public SoftBodySharedSettings()
	{
	}

	public SoftBodySharedSettings(SoftBodySharedSettings rhs)
	{
		Vertices = new List<Vertex>(rhs.Vertices);
		Faces = new List<Face>(rhs.Faces);
		EdgeConstraints = new List<Edge>(rhs.EdgeConstraints);
		DihedralBendConstraints = new List<DihedralBend>(rhs.DihedralBendConstraints);
		VolumeConstraints = new List<Volume>(rhs.VolumeConstraints);
		SkinnedConstraints = new List<Skinned>(rhs.SkinnedConstraints);
		InvBindMatrices = new List<InvBind>(rhs.InvBindMatrices);
		LRAConstraints = new List<LRA>(rhs.LRAConstraints);
		RodStretchShearConstraints = new List<RodStretchShear>(rhs.RodStretchShearConstraints);
		RodBendTwistConstraints = new List<RodBendTwist>(rhs.RodBendTwistConstraints);
		Materials = new PhysicsMaterialList(rhs.Materials);
		_closestKinematic = new List<ClosestKinematic>(rhs._closestKinematic);
		_updateGroups = new List<UpdateGroup>(rhs._updateGroups);
		_skinnedConstraintNormals = new List<uint>(rhs._skinnedConstraintNormals);
	}

	/// <summary>
	/// Which type of bend constraint should be created
	/// </summary>
	public enum BendType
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
	public enum LRAType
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

		public VertexAttributes(float compliance, float shearCompliance, float bendCompliance, LRAType lraType = LRAType.None, float lraMaxDistanceMultiplier = 1.0f)
		{
			Compliance = compliance;
			ShearCompliance = shearCompliance;
			BendCompliance = bendCompliance;
			mLRAType = lraType;
			LRAMaxDistanceMultiplier = lraMaxDistanceMultiplier;
		}

		/// <summary>
		/// The compliance of the normal edges. Set to FLT_MAX to disable regular edges for any edge involving this vertex.
		/// </summary>
		public float Compliance = 0.0f;
		/// <summary>
		/// The compliance of the shear edges. Set to FLT_MAX to disable shear edges for any edge involving this vertex.
		/// </summary>
		public float ShearCompliance = 0.0f;
		/// <summary>
		/// The compliance of the bend edges. Set to FLT_MAX to disable bend edges for any bend constraint involving this vertex.
		/// </summary>
		public float BendCompliance = FLT_MAX;
		/// <summary>
		/// The type of long range attachment constraint to create.
		/// </summary>
		public LRAType mLRAType = LRAType.None;
		/// <summary>
		/// Multiplier for the max distance of the LRA constraint, e.g. 1.01 means the max distance is 1% longer than the calculated distance in the rest pose.
		/// </summary>
		public float LRAMaxDistanceMultiplier = 1.0f;
	}

	// The source gives inAngleTolerance a default value of DegreesToRadians(8.0f) and inBendType a default of EBendType::Distance,
	// which are not C# constants, so the defaults are expressed as overloads.

	/// <summary>
	/// Automatically create constraints based on the faces of the soft body
	/// @param inVertexAttributes A list of attributes for each vertex (1-on-1 with mVertices, note that if the list is smaller than mVertices the last element will be repeated). This defines the properties of the constraints that are created.
	/// @param inBendType The type of bend constraint to create
	/// @param inAngleTolerance Shear edges are created when two connected triangles form a quad (are roughly in the same plane and form a square with roughly 90 degree angles). This defines the tolerance (in radians).
	/// </summary>
	public void CreateConstraints(ReadOnlySpan<VertexAttributes> vertexAttributes) => CreateConstraints(vertexAttributes, BendType.Distance, DegreesToRadians(8.0f));

	public void CreateConstraints(ReadOnlySpan<VertexAttributes> vertexAttributes, BendType bendType) => CreateConstraints(vertexAttributes, bendType, DegreesToRadians(8.0f));

	private struct CreateConstraints_EdgeHelper
	{
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint _element0;
		}

		public mVertex_Array mVertex;
		public uint EdgeIdx;
	}

	public void CreateConstraints(ReadOnlySpan<VertexAttributes> vertexAttributes, BendType bendType, float angleTolerance)
	{
		// Create list of all edges
		List<CreateConstraints_EdgeHelper> edges = new();
		edges.EnsureCapacity(Faces.Count * 3);
		for (int fi = 0; fi < Faces.Count; ++fi)
		{
			Face f = Faces[fi];
			for (int i = 0; i < 3; ++i)
			{
				uint v0 = f.mVertex[i];
				uint v1 = f.mVertex[(i + 1) % 3];

				CreateConstraints_EdgeHelper e = new();
				e.mVertex[0] = min(v0, v1);
				e.mVertex[1] = max(v0, v1);
				e.EdgeIdx = (uint)fi * 3 + (uint)i;
				edges.Add(e);
			}
		}

		// Sort the edges
		QuickSort(CollectionsMarshal.AsSpan(edges), 0, edges.Count, (CreateConstraints_EdgeHelper lhs, CreateConstraints_EdgeHelper rhs) => lhs.mVertex[0] < rhs.mVertex[0] || (lhs.mVertex[0] == rhs.mVertex[0] && lhs.mVertex[1] < rhs.mVertex[1]));

		// Only add edges if one of the vertices is movable
		Action<uint, uint, float, float> addEdge = (uint vtx1, uint vtx2, float compliance1, float compliance2) => {
			if ((Vertices[(int)vtx1].InvMass > 0.0f || Vertices[(int)vtx2].InvMass > 0.0f)
				&& compliance1 < FLT_MAX && compliance2 < FLT_MAX)
			{
				Edge tempEdge = new();
				tempEdge.mVertex[0] = vtx1;
				tempEdge.mVertex[1] = vtx2;
				tempEdge.Compliance = 0.5f * (compliance1 + compliance2);
				tempEdge.RestLength = (new Vec3(Vertices[(int)vtx2].Position) - new Vec3(Vertices[(int)vtx1].Position)).Length();
				JPH.Assert(tempEdge.RestLength > 0.0f);
				EdgeConstraints.Add(tempEdge);
			}
		};

		// Helper function to get the attributes of a vertex
		// (a static local function taking the span as a parameter, because a local function may not capture a span)
		static VertexAttributes attr(ReadOnlySpan<VertexAttributes> attributes, uint vertex) => attributes[(int)min(vertex, (uint)attributes.Length - 1)];

		// Create the constraints
		float sqSinTolerance = Square(Sin(angleTolerance));
		float sqCosTolerance = Square(Cos(angleTolerance));
		EdgeConstraints.Clear();
		EdgeConstraints.EnsureCapacity(edges.Count);
		for (nuint i = 0; i < (nuint)edges.Count; ++i)
		{
			CreateConstraints_EdgeHelper e0 = edges[(int)i];

			// Get attributes for the vertices of the edge
			VertexAttributes a0 = attr(vertexAttributes, e0.mVertex[0]);
			VertexAttributes a1 = attr(vertexAttributes, e0.mVertex[1]);

			// Flag that indicates if this edge is a shear edge (if 2 triangles form a quad-like shape and this edge is on the diagonal)
			bool isShear = false;

			// Test if there are any shared edges
			for (nuint j = i + 1; j < (nuint)edges.Count; ++j)
			{
				CreateConstraints_EdgeHelper e1 = edges[(int)j];
				if (e0.mVertex[0] == e1.mVertex[0] && e0.mVertex[1] == e1.mVertex[1])
				{
					// Get opposing vertices
					Face f0 = Faces[(int)(e0.EdgeIdx / 3)];
					Face f1 = Faces[(int)(e1.EdgeIdx / 3)];
					uint vopposite0 = f0.mVertex[(int)((e0.EdgeIdx + 2) % 3)];
					uint vopposite1 = f1.mVertex[(int)((e1.EdgeIdx + 2) % 3)];
					VertexAttributes aOpposite0 = attr(vertexAttributes, vopposite0);
					VertexAttributes aOpposite1 = attr(vertexAttributes, vopposite1);

					// If the opposite vertices happen to be the same vertex then we have 2 triangles back to back and we skip creating shear / bend constraints
					if (vopposite0 == vopposite1)
						continue;

					// Faces should be roughly in a plane
					Vec3 n0 = (new Vec3(Vertices[(int)f0.mVertex[2]].Position) - new Vec3(Vertices[(int)f0.mVertex[0]].Position)).Cross(new Vec3(Vertices[(int)f0.mVertex[1]].Position) - new Vec3(Vertices[(int)f0.mVertex[0]].Position));
					Vec3 n1 = (new Vec3(Vertices[(int)f1.mVertex[2]].Position) - new Vec3(Vertices[(int)f1.mVertex[0]].Position)).Cross(new Vec3(Vertices[(int)f1.mVertex[1]].Position) - new Vec3(Vertices[(int)f1.mVertex[0]].Position));
					float n0DotN1 = n0.Dot(n1);
					if (n0DotN1 > 0.0f
						&& Square(n0DotN1) > sqCosTolerance * n0.LengthSq() * n1.LengthSq())
					{
						// Faces should approximately form a quad
						Vec3 e0Dir = new Vec3(Vertices[(int)vopposite0].Position) - new Vec3(Vertices[(int)e0.mVertex[0]].Position);
						Vec3 e1Dir = new Vec3(Vertices[(int)vopposite1].Position) - new Vec3(Vertices[(int)e0.mVertex[0]].Position);
						if (Square(e0Dir.Dot(e1Dir)) < sqSinTolerance * e0Dir.LengthSq() * e1Dir.LengthSq())
						{
							// Shear constraint
							addEdge(vopposite0, vopposite1, aOpposite0.ShearCompliance, aOpposite1.ShearCompliance);
							isShear = true;
						}
					}

					// Bend constraint
					switch (bendType)
					{
					case BendType.None:
						// Do nothing
						break;

					case BendType.Distance:
						// Create an edge constraint to represent the bend constraint
						// Use the bend compliance of the shared edge
						if (!isShear)
							addEdge(vopposite0, vopposite1, a0.BendCompliance, a1.BendCompliance);
						break;

					case BendType.Dihedral:
						// Test if both opposite vertices are free to move
						if ((Vertices[(int)vopposite0].InvMass > 0.0f || Vertices[(int)vopposite1].InvMass > 0.0f)
							&& a0.BendCompliance < FLT_MAX && a1.BendCompliance < FLT_MAX)
						{
							// Create a bend constraint
							// Use the bend compliance of the shared edge
							DihedralBendConstraints.Add(new DihedralBend(e0.mVertex[0], e0.mVertex[1], vopposite0, vopposite1, 0.5f * (a0.BendCompliance + a1.BendCompliance)));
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
			addEdge(e0.mVertex[0], e0.mVertex[1], isShear? a0.ShearCompliance : a0.Compliance, isShear? a1.ShearCompliance : a1.Compliance);
		}
		EdgeConstraints.TrimExcess();

		// Calculate the initial angle for all bend constraints
		CalculateBendConstraintConstants();

		// Check if any vertices have LRA constraints
		bool hasLraConstraints = false;
		for (int vaIdx = 0; vaIdx < vertexAttributes.Length; ++vaIdx)
			if (vertexAttributes[vaIdx].mLRAType != LRAType.None)
			{
				hasLraConstraints = true;
				break;
			}
		if (hasLraConstraints)
		{
			// Ensure we have calculated the closest kinematic vertex for each vertex
			CalculateClosestKinematic();

			// Find non-kinematic vertices
			for (uint v = 0; v < (uint)Vertices.Count; ++v)
				if (Vertices[(int)v].InvMass > 0.0f)
				{
					// Check if a closest vertex was found
					uint closest = _closestKinematic[(int)v].mVertex;
					if (closest != 0xffffffff)
					{
						// Check which LRA constraint to create
						VertexAttributes va = attr(vertexAttributes, v);
						switch (va.mLRAType)
						{
						case LRAType.None:
							break;

						case LRAType.EuclideanDistance:
							LRAConstraints.Add(new LRA(closest, v, va.LRAMaxDistanceMultiplier * (new Vec3(Vertices[(int)closest].Position) - new Vec3(Vertices[(int)v].Position)).Length()));
							break;

						case LRAType.GeodesicDistance:
							LRAConstraints.Add(new LRA(closest, v, va.LRAMaxDistanceMultiplier * _closestKinematic[(int)v].Distance));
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
		foreach (ref Edge e in CollectionsMarshal.AsSpan(EdgeConstraints))
		{
			JPH.Assert(e.mVertex[0] != e.mVertex[1], "Edges need to connect 2 different vertices");
			e.RestLength = (new Vec3(Vertices[(int)e.mVertex[1]].Position) - new Vec3(Vertices[(int)e.mVertex[0]].Position)).Length();
			JPH.Assert(e.RestLength > 0.0f);
		}
	}

	private struct CalculateRodProperties_Entry
	{
		public uint From;	// Rod we're coming from
		public uint To;	// Rod we're going to
	}

	/// <summary>
	/// Calculate the properties of the rods
	/// Note that this can swap mVertex of the RodStretchShear constraints if two rods are connected through a RodBendTwist constraint but point in opposite directions.
	/// </summary>
	public void CalculateRodProperties()
	{
		// Mark connections through bend twist constraints
		List<List<uint>> connections = new();
		for (int ci = 0; ci < RodStretchShearConstraints.Count; ++ci)
			connections.Add(new List<uint>());
		foreach (RodBendTwist c in RodBendTwistConstraints)
		{
			JPH.Assert(c.Rod[0] != c.Rod[1], "A bend twist constraint needs to be attached to different rods");
			connections[(int)c.Rod[1]].Add(c.Rod[0]);
			connections[(int)c.Rod[0]].Add(c.Rod[1]);
		}

		// Now calculate the Bishop frames for all rods
		List<CalculateRodProperties_Entry> stack = new();
		stack.EnsureCapacity(RodStretchShearConstraints.Count);
		for (uint r0Idx = 0; r0Idx < RodStretchShearConstraints.Count; ++r0Idx)
		{
			ref RodStretchShear r0 = ref CollectionsMarshal.AsSpan(RodStretchShearConstraints)[(int)r0Idx];

			// Do not calculate a 2nd time
			if (r0.Bishop == Quat.Zero())
			{
				// Calculate the frame for this rod
				{
					Vec3 tangent = new Vec3(Vertices[(int)r0.mVertex[1]].Position) - new Vec3(Vertices[(int)r0.mVertex[0]].Position);
					r0.Length = tangent.Length();
					JPH.Assert(r0.Length > 0.0f, "Rods of zero length are not supported!");
					tangent /= r0.Length;
					Vec3 normal = tangent.GetNormalizedPerpendicular();
					Vec3 binormal = tangent.Cross(normal);
					r0.Bishop = new Mat44(new Vec4(normal, 0), new Vec4(binormal, 0), new Vec4(tangent, 0), new Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();
				}

				// Add connected rods to the stack if they haven't been calculated yet
				foreach (uint r1Idx in connections[(int)r0Idx])
					if (RodStretchShearConstraints[(int)r1Idx].Bishop == Quat.Zero())
						stack.Add(new CalculateRodProperties_Entry { From = r0Idx, To = r1Idx });

				// Now connect the bishop frame for all connected rods on the stack
				// This follows the procedure outlined in "Discrete Elastic Rods" - M. Bergou et al.
				// See: https://www.cs.columbia.edu/cg/pdfs/143-rods.pdf
				while (stack.Count != 0)
				{
					uint r1Idx = stack[^1].From;
					uint r2Idx = stack[^1].To;
					stack.RemoveAt(stack.Count - 1);

					RodStretchShear r1 = RodStretchShearConstraints[(int)r1Idx];
					ref RodStretchShear r2 = ref CollectionsMarshal.AsSpan(RodStretchShearConstraints)[(int)r2Idx];

					// Get the normal and tangent of the first rod's Bishop frame (that was already calculated)
					Mat44 r1Frame = Mat44.Rotation(r1.Bishop);
					Vec3 tangent1 = r1Frame.GetAxisZ();
					Vec3 normal1 = r1Frame.GetAxisX();

					// Calculate the Bishop frame for the 2nd rod
					Vec3 tangent2 = new Vec3(Vertices[(int)r2.mVertex[1]].Position) - new Vec3(Vertices[(int)r2.mVertex[0]].Position);
					if (tangent1.Dot(tangent2) < 0.0f)
					{
						// Edge is oriented in the opposite direction of the previous edge, flip it
						(r2.mVertex[0], r2.mVertex[1]) = (r2.mVertex[1], r2.mVertex[0]);
						tangent2 = -tangent2;
					}
					r2.Length = tangent2.Length();
					JPH.Assert(r2.Length > 0.0f, "Rods of zero length are not supported!");
					tangent2 /= r2.Length;
					Vec3 t1CrossT2 = tangent1.Cross(tangent2);
					float sinAngle = t1CrossT2.Length();
					Vec3 normal2 = normal1;
					if (sinAngle > 1.0e-6f)
					{
						t1CrossT2 /= sinAngle;
						normal2 = Quat.Rotation(t1CrossT2, ASin(sinAngle)) * normal2;
					}
					Vec3 binormal2 = tangent2.Cross(normal2);
					r2.Bishop = new Mat44(new Vec4(normal2, 0), new Vec4(binormal2, 0), new Vec4(tangent2, 0), new Vec4(0, 0, 0, 1)).GetQuaternion().Normalized();

					// Add connected rods to the stack if they haven't been calculated yet
					foreach (uint r3Idx in connections[(int)r2Idx])
						if (RodStretchShearConstraints[(int)r3Idx].Bishop == Quat.Zero())
							stack.Add(new CalculateRodProperties_Entry { From = r2Idx, To = r3Idx });
				}
			}
		}

		// Calculate inverse mass for all rods by taking the minimum inverse mass (aka the heaviest vertex) of both vertices
		foreach (ref RodStretchShear r in CollectionsMarshal.AsSpan(RodStretchShearConstraints))
		{
			JPH.Assert(r.mVertex[0] != r.mVertex[1], "A rod stretch shear constraint requires two different vertices");
			r.InvMass = min(Vertices[(int)r.mVertex[0]].InvMass, Vertices[(int)r.mVertex[1]].InvMass);
		}

		// Calculate the initial rotation between the rods
		foreach (ref RodBendTwist r in CollectionsMarshal.AsSpan(RodBendTwistConstraints))
			r.Omega0 = (RodStretchShearConstraints[(int)r.Rod[0]].Bishop.Conjugated() * RodStretchShearConstraints[(int)r.Rod[1]].Bishop).Normalized();
	}

	/// <summary>
	/// Calculate the max lengths for the long range attachment constraints based on Euclidean distance (if you use CreateConstraints, this is already done)
	/// @param inMaxDistanceMultiplier Multiplier for the max distance of the LRA constraint, e.g. 1.01 means the max distance is 1% longer than the calculated distance in the rest pose.
	/// </summary>
	public void CalculateLRALengths(float maxDistanceMultiplier = 1.0f)
	{
		foreach (ref LRA l in CollectionsMarshal.AsSpan(LRAConstraints))
		{
			JPH.Assert(l.mVertex[0] != l.mVertex[1], "LRA constraints need to connect 2 different vertices");
			l.MaxDistance = maxDistanceMultiplier * (new Vec3(Vertices[(int)l.mVertex[1]].Position) - new Vec3(Vertices[(int)l.mVertex[0]].Position)).Length();
			JPH.Assert(l.MaxDistance > 0.0f);
		}
	}

	/// <summary>
	/// Calculate the constants for the bend constraints (if you use CreateConstraints, this is already done)
	/// </summary>
	public void CalculateBendConstraintConstants()
	{
		foreach (ref DihedralBend b in CollectionsMarshal.AsSpan(DihedralBendConstraints))
		{
			JPH.Assert(b.mVertex[0] != b.mVertex[1] && b.mVertex[0] != b.mVertex[2] && b.mVertex[0] != b.mVertex[3]
				&& b.mVertex[1] != b.mVertex[2] && b.mVertex[1] != b.mVertex[3]
				&& b.mVertex[2] != b.mVertex[3], "Bend constraints need 4 different vertices");

			// Get positions
			Vec3 x0 = new(Vertices[(int)b.mVertex[0]].Position);
			Vec3 x1 = new(Vertices[(int)b.mVertex[1]].Position);
			Vec3 x2 = new(Vertices[(int)b.mVertex[2]].Position);
			Vec3 x3 = new(Vertices[(int)b.mVertex[3]].Position);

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
				b.InitialAngle = 0.0f;
			else
			{
				float sign = Sign(n2.Cross(n1).Dot(e0));
				b.InitialAngle = sign * ACosApproximate(n1.Dot(n2) / denom); // Runtime uses the approximation too
			}
		}
	}

	/// <summary>
	/// Calculates the initial volume of all tetrahedra of this soft body
	/// </summary>
	public void CalculateVolumeConstraintVolumes()
	{
		foreach (ref Volume v in CollectionsMarshal.AsSpan(VolumeConstraints))
		{
			JPH.Assert(v.mVertex[0] != v.mVertex[1] && v.mVertex[0] != v.mVertex[2] && v.mVertex[0] != v.mVertex[3]
				&& v.mVertex[1] != v.mVertex[2] && v.mVertex[1] != v.mVertex[3]
				&& v.mVertex[2] != v.mVertex[3], "Volume constraints need 4 different vertices");

			Vec3 x1 = new(Vertices[(int)v.mVertex[0]].Position);
			Vec3 x2 = new(Vertices[(int)v.mVertex[1]].Position);
			Vec3 x3 = new(Vertices[(int)v.mVertex[2]].Position);
			Vec3 x4 = new(Vertices[(int)v.mVertex[3]].Position);

			Vec3 x1x2 = x2 - x1;
			Vec3 x1x3 = x3 - x1;
			Vec3 x1x4 = x4 - x1;

			v.SixRestVolume = MathF.Abs(x1x2.Cross(x1x3).Dot(x1x4));
		}
	}

	/// <summary>
	/// Calculate information needed to be able to calculate the skinned constraint normals at run-time
	/// </summary>
	public void CalculateSkinnedConstraintNormals()
	{
		// Clear any previous results
		_skinnedConstraintNormals.Clear();

		// If there are no skinned constraints, we're done
		if (SkinnedConstraints.Count == 0)
			return;

		// First collect all vertices that are skinned
		// using VertexIndexSet = UnorderedSet<uint32>;
		UnorderedSet<uint> skinnedVertices = new();
		skinnedVertices.reserve((uint)SkinnedConstraints.Count);
		foreach (Skinned s in SkinnedConstraints)
			skinnedVertices.insert(s.mVertex);

		// Now collect all faces that connect only to skinned vertices
		// using ConnectedFacesMap = UnorderedMap<uint32, VertexIndexSet>;
		UnorderedMap<uint, UnorderedSet<uint>> connectedFaces = new();
		connectedFaces.reserve((uint)Vertices.Count);
		for (int fi = 0; fi < Faces.Count; ++fi)
		{
			Face f = Faces[fi];

			// Must connect to only skinned vertices
			bool valid = true;
			foreach (uint v in f.mVertex)
				valid &= skinnedVertices.find(v) != skinnedVertices.cend();
			if (!valid)
				continue;

			// Store faces that connect to vertices
			foreach (uint v in f.mVertex)
			{
				// Port: the source's operator [] default constructs the set; the C# indexer inserts null
				ref UnorderedSet<uint> connectedFacesRef = ref connectedFaces[v];
				connectedFacesRef ??= new UnorderedSet<uint>();
				connectedFacesRef.insert((uint)fi);
			}
		}

		// Populate the list of connecting faces per skinned vertex
		_skinnedConstraintNormals.EnsureCapacity(Faces.Count);
		foreach (ref Skinned s in CollectionsMarshal.AsSpan(SkinnedConstraints))
		{
			uint start = (uint)_skinnedConstraintNormals.Count;
			JPH.Assert((start >> 24) == 0);
			UnorderedMap<uint, UnorderedSet<uint>>.const_iterator connectedFacesIt = connectedFaces.find(s.mVertex);
			if (connectedFacesIt != connectedFaces.cend())
			{
				UnorderedSet<uint> faces = connectedFacesIt.GetValue().Item2;
				uint num = (uint)faces.size();
				JPH.Assert(num < 256);
				foreach (uint face in faces)
					_skinnedConstraintNormals.Add(face);
				QuickSort(CollectionsMarshal.AsSpan(_skinnedConstraintNormals), (int)start, (int)(start + num));
				s.NormalInfo = start + (num << 24);
			}
			else
				s.NormalInfo = 0;
		}
		_skinnedConstraintNormals.TrimExcess();
	}

	/// <summary>
	/// Information about the optimization of the soft body, the indices of certain elements may have changed.
	/// </summary>
	public class OptimizationResults
	{
		public OptimizationResults()
		{
		}

		public OptimizationResults(OptimizationResults rhs)
		{
			EdgeRemap = new List<uint>(rhs.EdgeRemap);
			LRARemap = new List<uint>(rhs.LRARemap);
			RodStretchShearConstraintRemap = new List<uint>(rhs.RodStretchShearConstraintRemap);
			RodBendTwistConstraintRemap = new List<uint>(rhs.RodBendTwistConstraintRemap);
			DihedralBendRemap = new List<uint>(rhs.DihedralBendRemap);
			VolumeRemap = new List<uint>(rhs.VolumeRemap);
			SkinnedRemap = new List<uint>(rhs.SkinnedRemap);
		}

		/// <summary>
		/// Maps old edge index to new edge index
		/// </summary>
		public List<uint> EdgeRemap = new();
		/// <summary>
		/// Maps old LRA index to new LRA index
		/// </summary>
		public List<uint> LRARemap = new();
		/// <summary>
		/// Maps old rod stretch shear constraint index to new stretch shear rod constraint index
		/// </summary>
		public List<uint> RodStretchShearConstraintRemap = new();
		/// <summary>
		/// Maps old rod bend twist constraint index to new bend twist rod constraint index
		/// </summary>
		public List<uint> RodBendTwistConstraintRemap = new();
		/// <summary>
		/// Maps old dihedral bend index to new dihedral bend index
		/// </summary>
		public List<uint> DihedralBendRemap = new();
		/// <summary>
		/// Maps old volume constraint index to new volume constraint index
		/// </summary>
		public List<uint> VolumeRemap = new();
		/// <summary>
		/// Maps old skinned constraint index to new skinned constraint index
		/// </summary>
		public List<uint> SkinnedRemap = new();
	}

	private struct Optimize_Connection
	{
		public uint mVertex;
		public uint Count;
	}

	private class Optimize_Group
	{
		public Optimize_Group()
		{
		}

		public Optimize_Group(Optimize_Group rhs)
		{
			EdgeConstraints = new List<uint>(rhs.EdgeConstraints);
			LRAConstraints = new List<uint>(rhs.LRAConstraints);
			RodStretchShearConstraints = new List<uint>(rhs.RodStretchShearConstraints);
			RodBendTwistConstraints = new List<uint>(rhs.RodBendTwistConstraints);
			DihedralBendConstraints = new List<uint>(rhs.DihedralBendConstraints);
			VolumeConstraints = new List<uint>(rhs.VolumeConstraints);
			SkinnedConstraints = new List<uint>(rhs.SkinnedConstraints);
		}

		public uint GetSize() => (uint)EdgeConstraints.Count + (uint)LRAConstraints.Count + (uint)RodStretchShearConstraints.Count + (uint)RodBendTwistConstraints.Count + (uint)DihedralBendConstraints.Count + (uint)VolumeConstraints.Count + (uint)SkinnedConstraints.Count;

		public List<uint> EdgeConstraints = new();
		public List<uint> LRAConstraints = new();
		public List<uint> RodStretchShearConstraints = new();
		public List<uint> RodBendTwistConstraints = new();
		public List<uint> DihedralBendConstraints = new();
		public List<uint> VolumeConstraints = new();
		public List<uint> SkinnedConstraints = new();
	}

	/// <summary>
	/// Optimize the soft body settings for simulation. This will reorder constraints so they can be executed in parallel.
	/// </summary>
	public void Optimize(OptimizationResults results)
	{
		// Clear any previous results
		_updateGroups.Clear();

		// Create a list of connected vertices
		List<List<Optimize_Connection>> connectivity = new();
		for (int ci = 0; ci < Vertices.Count; ++ci)
			connectivity.Add(new List<Optimize_Connection>());
		Action<uint, uint> addConnection = (uint inV1, uint inV2) => {
				for (int i = 0; i < 2; ++i)
				{
					bool found = false;
					foreach (ref Optimize_Connection c in CollectionsMarshal.AsSpan(connectivity[(int)inV1]))
						if (c.mVertex == inV2)
						{
							c.Count++;
							found = true;
							break;
						}
					if (!found)
						connectivity[(int)inV1].Add(new Optimize_Connection { mVertex = inV2, Count = 1 });

					(inV1, inV2) = (inV2, inV1);
				}
			};
		foreach (Edge c in EdgeConstraints)
			addConnection(c.mVertex[0], c.mVertex[1]);
		foreach (LRA c in LRAConstraints)
			addConnection(c.mVertex[0], c.mVertex[1]);
		foreach (RodStretchShear c in RodStretchShearConstraints)
			addConnection(c.mVertex[0], c.mVertex[1]);
		foreach (RodBendTwist c in RodBendTwistConstraints)
		{
			addConnection(RodStretchShearConstraints[(int)c.Rod[0]].mVertex[0], RodStretchShearConstraints[(int)c.Rod[1]].mVertex[0]);
			addConnection(RodStretchShearConstraints[(int)c.Rod[0]].mVertex[1], RodStretchShearConstraints[(int)c.Rod[1]].mVertex[0]);
			addConnection(RodStretchShearConstraints[(int)c.Rod[0]].mVertex[0], RodStretchShearConstraints[(int)c.Rod[1]].mVertex[1]);
			addConnection(RodStretchShearConstraints[(int)c.Rod[0]].mVertex[1], RodStretchShearConstraints[(int)c.Rod[1]].mVertex[1]);
		}
		foreach (DihedralBend c in DihedralBendConstraints)
		{
			addConnection(c.mVertex[0], c.mVertex[1]);
			addConnection(c.mVertex[0], c.mVertex[2]);
			addConnection(c.mVertex[0], c.mVertex[3]);
			addConnection(c.mVertex[1], c.mVertex[2]);
			addConnection(c.mVertex[1], c.mVertex[3]);
			addConnection(c.mVertex[2], c.mVertex[3]);
		}
		foreach (Volume c in VolumeConstraints)
		{
			addConnection(c.mVertex[0], c.mVertex[1]);
			addConnection(c.mVertex[0], c.mVertex[2]);
			addConnection(c.mVertex[0], c.mVertex[3]);
			addConnection(c.mVertex[1], c.mVertex[2]);
			addConnection(c.mVertex[1], c.mVertex[3]);
			addConnection(c.mVertex[2], c.mVertex[3]);
		}
		// Skinned constraints only update 1 vertex, so we don't need special logic here

		// Maps each of the vertices to a group index
		List<int> groupIdx = new();
		groupIdx.Resize(Vertices.Count, -1);

		// Which group we are currently filling and its vertices
		int currentGroupIdx = 0;
		List<uint> currentGroup = new();

		// Start greedy algorithm to group vertices
		for (;;)
		{
			// Find the bounding box of the ungrouped vertices
			AABox bounds = new();
			for (uint i = 0; i < (uint)Vertices.Count; ++i)
				if (groupIdx[(int)i] == -1)
					bounds.Encapsulate(new Vec3(Vertices[(int)i].Position));

			// If the bounds are invalid, it means that there were no ungrouped vertices
			if (!bounds.IsValid())
				break;

			// Determine longest and shortest axis
			Vec3 boundsSize = bounds.GetSize();
			uint maxAxis = (uint)boundsSize.GetHighestComponentIndex();
			uint minAxis = (uint)boundsSize.GetLowestComponentIndex();
			if (minAxis == maxAxis)
				minAxis = (minAxis + 1) % 3;
			uint midAxis = 3 - minAxis - maxAxis;

			// Find the vertex that has the lowest value on the axis with the largest extent
			uint currentVertex = UINT_MAX;
			Float3 currentVertexPosition = new(FLT_MAX, FLT_MAX, FLT_MAX);
			for (uint i = 0; i < (uint)Vertices.Count; ++i)
				if (groupIdx[(int)i] == -1)
				{
					Float3 vertexPosition = Vertices[(int)i].Position;
					float maxAxisValue = vertexPosition[(int)maxAxis];
					float midAxisValue = vertexPosition[(int)midAxis];
					float minAxisValue = vertexPosition[(int)minAxis];

					if (maxAxisValue < currentVertexPosition[(int)maxAxis]
						|| (maxAxisValue == currentVertexPosition[(int)maxAxis]
							&& (midAxisValue < currentVertexPosition[(int)midAxis]
								|| (midAxisValue == currentVertexPosition[(int)midAxis]
									&& minAxisValue < currentVertexPosition[(int)minAxis]))))
					{
						currentVertexPosition = Vertices[(int)i].Position;
						currentVertex = i;
					}
				}
			if (currentVertex == UINT_MAX)
				break;

			// Initialize the current group with 1 vertex
			currentGroup.Add(currentVertex);
			groupIdx[(int)currentVertex] = currentGroupIdx;

			// Fill up the group
			for (;;)
			{
				// Find the vertex that is most connected to the current group
				uint bestVertex = UINT_MAX;
				uint bestNumConnections = 0;
				float bestDistSq = FLT_MAX;
				for (uint i = 0; i < (uint)currentGroup.Count; ++i) // For all vertices in the current group
					foreach (Optimize_Connection c in connectivity[(int)currentGroup[(int)i]]) // For all connections to other vertices
					{
						uint v = c.mVertex;
						if (groupIdx[(int)v] == -1) // Ungrouped vertices only
						{
							// Count the number of connections to this group
							uint numConnections = 0;
							foreach (Optimize_Connection v2 in connectivity[(int)v])
								if (groupIdx[(int)v2.mVertex] == currentGroupIdx)
									numConnections += v2.Count;

							// Calculate distance to group centroid
							float distSq = (new Vec3(Vertices[(int)v].Position) - new Vec3(Vertices[(int)currentGroup[0]].Position)).LengthSq();

							if (bestVertex == UINT_MAX
								|| numConnections > bestNumConnections
								|| (numConnections == bestNumConnections && distSq < bestDistSq))
							{
								bestVertex = v;
								bestNumConnections = numConnections;
								bestDistSq = distSq;
							}
						}
					}

				// Add the best vertex to the current group
				if (bestVertex != UINT_MAX)
				{
					currentGroup.Add(bestVertex);
					groupIdx[(int)bestVertex] = currentGroupIdx;
				}

				// Create a new group?
				if (currentGroup.Count >= SoftBodyUpdateContext.VertexConstraintBatch // If full, yes
					|| (currentGroup.Count > SoftBodyUpdateContext.VertexConstraintBatch / 2 && bestVertex == UINT_MAX)) // If half full and we found no connected vertex, yes
				{
					currentGroup.Clear();
					currentGroupIdx++;
					break;
				}

				// If we didn't find a connected vertex, we need to find a new starting vertex
				if (bestVertex == UINT_MAX)
					break;
			}
		}

		// If the last group is more than half full, we'll keep it as a separate group, otherwise we merge it with the 'non parallel' group
		if (currentGroup.Count > SoftBodyUpdateContext.VertexConstraintBatch / 2)
			++currentGroupIdx;

		// We no longer need the current group array, free the memory
		currentGroup.Clear();
		currentGroup.TrimExcess();

		// We're done with the connectivity list, free the memory
		connectivity.Clear();
		connectivity.TrimExcess();

		// Assign the constraints to their groups
		List<Optimize_Group> groups = new();
		for (int gi = 0; gi < currentGroupIdx + 1; ++gi) // + non parallel group
			groups.Add(new Optimize_Group());
		for (int ei = 0; ei < EdgeConstraints.Count; ++ei)
		{
			Edge e = EdgeConstraints[ei];
			int g1 = groupIdx[(int)e.mVertex[0]];
			int g2 = groupIdx[(int)e.mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0);
			if (g1 == g2) // In the same group
				groups[g1].EdgeConstraints.Add((uint)ei);
			else // In different groups -> parallel group
				groups[^1].EdgeConstraints.Add((uint)ei);
		}
		for (int li = 0; li < LRAConstraints.Count; ++li)
		{
			LRA l = LRAConstraints[li];
			int g1 = groupIdx[(int)l.mVertex[0]];
			int g2 = groupIdx[(int)l.mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0);
			if (g1 == g2) // In the same group
				groups[g1].LRAConstraints.Add((uint)li);
			else // In different groups -> parallel group
				groups[^1].LRAConstraints.Add((uint)li);
		}
		for (int ri = 0; ri < RodStretchShearConstraints.Count; ++ri)
		{
			RodStretchShear r = RodStretchShearConstraints[ri];
			int g1 = groupIdx[(int)r.mVertex[0]];
			int g2 = groupIdx[(int)r.mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0);
			if (g1 == g2) // In the same group
				groups[g1].RodStretchShearConstraints.Add((uint)ri);
			else // In different groups -> parallel group
				groups[^1].RodStretchShearConstraints.Add((uint)ri);
		}
		for (int ri = 0; ri < RodBendTwistConstraints.Count; ++ri)
		{
			RodBendTwist r = RodBendTwistConstraints[ri];
			int g1 = groupIdx[(int)RodStretchShearConstraints[(int)r.Rod[0]].mVertex[0]];
			int g2 = groupIdx[(int)RodStretchShearConstraints[(int)r.Rod[0]].mVertex[1]];
			int g3 = groupIdx[(int)RodStretchShearConstraints[(int)r.Rod[1]].mVertex[0]];
			int g4 = groupIdx[(int)RodStretchShearConstraints[(int)r.Rod[1]].mVertex[1]];
			JPH.Assert(g1 >= 0 && g2 >= 0 && g3 >= 0 && g4 >= 0);
			if (g1 == g2 && g1 == g3 && g1 == g4) // In the same group
				groups[g1].RodBendTwistConstraints.Add((uint)ri);
			else // In different groups -> parallel group
				groups[^1].RodBendTwistConstraints.Add((uint)ri);
		}
		for (int di = 0; di < DihedralBendConstraints.Count; ++di)
		{
			DihedralBend d = DihedralBendConstraints[di];
			int g1 = groupIdx[(int)d.mVertex[0]];
			int g2 = groupIdx[(int)d.mVertex[1]];
			int g3 = groupIdx[(int)d.mVertex[2]];
			int g4 = groupIdx[(int)d.mVertex[3]];
			JPH.Assert(g1 >= 0 && g2 >= 0 && g3 >= 0 && g4 >= 0);
			if (g1 == g2 && g1 == g3 && g1 == g4) // In the same group
				groups[g1].DihedralBendConstraints.Add((uint)di);
			else // In different groups -> parallel group
				groups[^1].DihedralBendConstraints.Add((uint)di);
		}
		for (int vi = 0; vi < VolumeConstraints.Count; ++vi)
		{
			Volume v = VolumeConstraints[vi];
			int g1 = groupIdx[(int)v.mVertex[0]];
			int g2 = groupIdx[(int)v.mVertex[1]];
			int g3 = groupIdx[(int)v.mVertex[2]];
			int g4 = groupIdx[(int)v.mVertex[3]];
			JPH.Assert(g1 >= 0 && g2 >= 0 && g3 >= 0 && g4 >= 0);
			if (g1 == g2 && g1 == g3 && g1 == g4) // In the same group
				groups[g1].VolumeConstraints.Add((uint)vi);
			else // In different groups -> parallel group
				groups[^1].VolumeConstraints.Add((uint)vi);
		}
		for (int si = 0; si < SkinnedConstraints.Count; ++si)
		{
			Skinned s = SkinnedConstraints[si];
			int g1 = groupIdx[(int)s.mVertex];
			JPH.Assert(g1 >= 0);
			groups[g1].SkinnedConstraints.Add((uint)si);
		}

		// Sort the parallel groups from big to small (this means the big groups will be scheduled first and have more time to complete)
		QuickSort(CollectionsMarshal.AsSpan(groups), 0, groups.Count - 1, (Optimize_Group lhs, Optimize_Group rhs) => lhs.GetSize() > rhs.GetSize());

		// Make sure we know the closest kinematic vertex so we can sort
		CalculateClosestKinematic();

		// Sort within each group
		foreach (Optimize_Group group in groups)
		{
			// Sort the edge constraints
			QuickSort(CollectionsMarshal.AsSpan(group.EdgeConstraints), 0, group.EdgeConstraints.Count, (uint lhs, uint rhs) =>
				{
					Edge e1 = EdgeConstraints[(int)lhs];
					Edge e2 = EdgeConstraints[(int)rhs];

					// First sort so that the edge with the smallest distance to a kinematic vertex comes first
					float d1 = min(_closestKinematic[(int)e1.mVertex[0]].Distance, _closestKinematic[(int)e1.mVertex[1]].Distance);
					float d2 = min(_closestKinematic[(int)e2.mVertex[0]].Distance, _closestKinematic[(int)e2.mVertex[1]].Distance);
					if (d1 != d2)
						return d1 < d2;

					// Order the edges so that the ones with the smallest index go first (hoping to get better cache locality when we process the edges).
					// Note we could also re-order the vertices but that would be much more of a burden to the end user
					uint m1 = e1.GetMinVertexIndex();
					uint m2 = e2.GetMinVertexIndex();
					if (m1 != m2)
						return m1 < m2;

					return lhs < rhs;
				});

			// Sort the LRA constraints
			QuickSort(CollectionsMarshal.AsSpan(group.LRAConstraints), 0, group.LRAConstraints.Count, (uint lhs, uint rhs) =>
				{
					LRA l1 = LRAConstraints[(int)lhs];
					LRA l2 = LRAConstraints[(int)rhs];

					// First sort so that the longest constraint comes first (meaning the shortest constraint has the most influence on the end result)
					// Most of the time there will be a single LRA constraint per vertex and since the LRA constraint only modifies a single vertex,
					// updating one constraint will not violate another constraint.
					if (l1.MaxDistance != l2.MaxDistance)
						return l1.MaxDistance > l2.MaxDistance;

					// Order constraints so that the ones with the smallest index go first
					uint m1 = l1.GetMinVertexIndex();
					uint m2 = l2.GetMinVertexIndex();
					if (m1 != m2)
						return m1 < m2;

					return lhs < rhs;
				});

			// Sort the rod stretch shear constraints
			QuickSort(CollectionsMarshal.AsSpan(group.RodStretchShearConstraints), 0, group.RodStretchShearConstraints.Count, (uint lhs, uint rhs) =>
				{
					RodStretchShear r1 = RodStretchShearConstraints[(int)lhs];
					RodStretchShear r2 = RodStretchShearConstraints[(int)rhs];

					// First sort so that the rod with the smallest distance to a kinematic vertex comes first
					float d1 = min(_closestKinematic[(int)r1.mVertex[0]].Distance, _closestKinematic[(int)r1.mVertex[1]].Distance);
					float d2 = min(_closestKinematic[(int)r2.mVertex[0]].Distance, _closestKinematic[(int)r2.mVertex[1]].Distance);
					if (d1 != d2)
						return d1 < d2;

					// Then sort on the rod that connects to the smallest kinematic vertex
					uint m1 = min(_closestKinematic[(int)r1.mVertex[0]].mVertex, _closestKinematic[(int)r1.mVertex[1]].mVertex);
					uint m2 = min(_closestKinematic[(int)r2.mVertex[0]].mVertex, _closestKinematic[(int)r2.mVertex[1]].mVertex);
					if (m1 != m2)
						return m1 < m2;

					// Order the rods so that the ones with the smallest index go first (hoping to get better cache locality when we process the rods).
					m1 = r1.GetMinVertexIndex();
					m2 = r2.GetMinVertexIndex();
					if (m1 != m2)
						return m1 < m2;

					return lhs < rhs;
				});

			// Sort the rod bend twist constraints
			QuickSort(CollectionsMarshal.AsSpan(group.RodBendTwistConstraints), 0, group.RodBendTwistConstraints.Count, (uint lhs, uint rhs) =>
				{
					RodBendTwist b1 = RodBendTwistConstraints[(int)lhs];
					RodStretchShear b1R1 = RodStretchShearConstraints[(int)b1.Rod[0]];
					RodStretchShear b1R2 = RodStretchShearConstraints[(int)b1.Rod[1]];

					RodBendTwist b2 = RodBendTwistConstraints[(int)rhs];
					RodStretchShear b2R1 = RodStretchShearConstraints[(int)b2.Rod[0]];
					RodStretchShear b2R2 = RodStretchShearConstraints[(int)b2.Rod[1]];

					// First sort so that the rod with the smallest number of hops to a kinematic vertex comes first.
					// Note that we don't use distance because of the bilateral interleaving below.
					uint m1 = min(
								min(_closestKinematic[(int)b1R1.mVertex[0]].Hops, _closestKinematic[(int)b1R1.mVertex[1]].Hops),
								min(_closestKinematic[(int)b1R2.mVertex[0]].Hops, _closestKinematic[(int)b1R2.mVertex[1]].Hops));
					uint m2 = min(
								min(_closestKinematic[(int)b2R1.mVertex[0]].Hops, _closestKinematic[(int)b2R1.mVertex[1]].Hops),
								min(_closestKinematic[(int)b2R2.mVertex[0]].Hops, _closestKinematic[(int)b2R2.mVertex[1]].Hops));
					if (m1 != m2)
						return m1 < m2;

					// Then sort on the rod that connects to the kinematic vertex with lowest index.
					// This ensures that we consistently order the rods that are attached to other kinematic constraints.
					// Again, this helps bilateral interleaving below.
					m1 = min(
								min(_closestKinematic[(int)b1R1.mVertex[0]].mVertex, _closestKinematic[(int)b1R1.mVertex[1]].mVertex),
								min(_closestKinematic[(int)b1R2.mVertex[0]].mVertex, _closestKinematic[(int)b1R2.mVertex[1]].mVertex));
					m2 = min(
								min(_closestKinematic[(int)b2R1.mVertex[0]].mVertex, _closestKinematic[(int)b2R1.mVertex[1]].mVertex),
								min(_closestKinematic[(int)b2R2.mVertex[0]].mVertex, _closestKinematic[(int)b2R2.mVertex[1]].mVertex));
					if (m1 != m2)
						return m1 < m2;

					// Finally order so that the smallest vertex index goes first
					m1 = min(b1R1.GetMinVertexIndex(), b1R2.GetMinVertexIndex());
					m2 = min(b2R1.GetMinVertexIndex(), b2R2.GetMinVertexIndex());
					if (m1 != m2)
						return m1 < m2;

					return lhs < rhs;
				});

			// Bilateral interleaving, see figure 4 of "Position and Orientation Based Cosserat Rods" - Kugelstadt and Schoemer - SIGGRAPH 2016
			// Keeping the twist constraints sorted often results in an unstable simulation
			for (nuint i = 1, s = (nuint)group.RodBendTwistConstraints.Count, s2 = s >> 1; i < s2; i += 2)
				(group.RodBendTwistConstraints[(int)i], group.RodBendTwistConstraints[(int)(s - i)]) = (group.RodBendTwistConstraints[(int)(s - i)], group.RodBendTwistConstraints[(int)i]);

			// Sort the dihedral bend constraints
			QuickSort(CollectionsMarshal.AsSpan(group.DihedralBendConstraints), 0, group.DihedralBendConstraints.Count, (uint lhs, uint rhs) =>
			{
				DihedralBend b1 = DihedralBendConstraints[(int)lhs];
				DihedralBend b2 = DihedralBendConstraints[(int)rhs];

				// First sort so that the constraint with the smallest distance to a kinematic vertex comes first
				float d1 = min(
							min(_closestKinematic[(int)b1.mVertex[0]].Distance, _closestKinematic[(int)b1.mVertex[1]].Distance),
							min(_closestKinematic[(int)b1.mVertex[2]].Distance, _closestKinematic[(int)b1.mVertex[3]].Distance));
				float d2 = min(
							min(_closestKinematic[(int)b2.mVertex[0]].Distance, _closestKinematic[(int)b2.mVertex[1]].Distance),
							min(_closestKinematic[(int)b2.mVertex[2]].Distance, _closestKinematic[(int)b2.mVertex[3]].Distance));
				if (d1 != d2)
					return d1 < d2;

				// Finally order so that the smallest vertex index goes first
				uint m1 = b1.GetMinVertexIndex();
				uint m2 = b2.GetMinVertexIndex();
				if (m1 != m2)
					return m1 < m2;

				return lhs < rhs;
			});

			// Sort the volume constraints
			QuickSort(CollectionsMarshal.AsSpan(group.VolumeConstraints), 0, group.VolumeConstraints.Count, (uint lhs, uint rhs) =>
			{
				Volume v1 = VolumeConstraints[(int)lhs];
				Volume v2 = VolumeConstraints[(int)rhs];

				// First sort so that the constraint with the smallest distance to a kinematic vertex comes first
				float d1 = min(
							min(_closestKinematic[(int)v1.mVertex[0]].Distance, _closestKinematic[(int)v1.mVertex[1]].Distance),
							min(_closestKinematic[(int)v1.mVertex[2]].Distance, _closestKinematic[(int)v1.mVertex[3]].Distance));
				float d2 = min(
							min(_closestKinematic[(int)v2.mVertex[0]].Distance, _closestKinematic[(int)v2.mVertex[1]].Distance),
							min(_closestKinematic[(int)v2.mVertex[2]].Distance, _closestKinematic[(int)v2.mVertex[3]].Distance));
				if (d1 != d2)
					return d1 < d2;

				// Order constraints so that the ones with the smallest index go first
				uint m1 = v1.GetMinVertexIndex();
				uint m2 = v2.GetMinVertexIndex();
				if (m1 != m2)
					return m1 < m2;

				return lhs < rhs;
			});

			// Sort the skinned constraints
			QuickSort(CollectionsMarshal.AsSpan(group.SkinnedConstraints), 0, group.SkinnedConstraints.Count, (uint lhs, uint rhs) =>
				{
					Skinned s1 = SkinnedConstraints[(int)lhs];
					Skinned s2 = SkinnedConstraints[(int)rhs];

					// Order the skinned constraints so that the ones with the smallest index go first (hoping to get better cache locality when we process the edges).
					if (s1.mVertex != s2.mVertex)
						return s1.mVertex < s2.mVertex;

					return lhs < rhs;
				});
		}

		// Temporary store constraints as we reorder them
		List<Edge> tempEdges = new();
		(tempEdges, EdgeConstraints) = (EdgeConstraints, tempEdges);
		EdgeConstraints.EnsureCapacity(tempEdges.Count);
		results.EdgeRemap.Resize(tempEdges.Count, ~(uint)0);

		List<LRA> tempLra = new();
		(tempLra, LRAConstraints) = (LRAConstraints, tempLra);
		LRAConstraints.EnsureCapacity(tempLra.Count);
		results.LRARemap.Resize(tempLra.Count, ~(uint)0);

		List<RodStretchShear> tempRodStretchShear = new();
		(tempRodStretchShear, RodStretchShearConstraints) = (RodStretchShearConstraints, tempRodStretchShear);
		RodStretchShearConstraints.EnsureCapacity(tempRodStretchShear.Count);
		results.RodStretchShearConstraintRemap.Resize(tempRodStretchShear.Count, ~(uint)0);

		List<RodBendTwist> tempRodBendTwist = new();
		(tempRodBendTwist, RodBendTwistConstraints) = (RodBendTwistConstraints, tempRodBendTwist);
		RodBendTwistConstraints.EnsureCapacity(tempRodBendTwist.Count);
		results.RodBendTwistConstraintRemap.Resize(tempRodBendTwist.Count, ~(uint)0);

		List<DihedralBend> tempDihedralBend = new();
		(tempDihedralBend, DihedralBendConstraints) = (DihedralBendConstraints, tempDihedralBend);
		DihedralBendConstraints.EnsureCapacity(tempDihedralBend.Count);
		results.DihedralBendRemap.Resize(tempDihedralBend.Count, ~(uint)0);

		List<Volume> tempVolume = new();
		(tempVolume, VolumeConstraints) = (VolumeConstraints, tempVolume);
		VolumeConstraints.EnsureCapacity(tempVolume.Count);
		results.VolumeRemap.Resize(tempVolume.Count, ~(uint)0);

		List<Skinned> tempSkinned = new();
		(tempSkinned, SkinnedConstraints) = (SkinnedConstraints, tempSkinned);
		SkinnedConstraints.EnsureCapacity(tempSkinned.Count);
		results.SkinnedRemap.Resize(tempSkinned.Count, ~(uint)0);

		// Finalize update groups
		foreach (Optimize_Group group in groups)
		{
			// Reorder edge constraints for this group
			foreach (uint idx in group.EdgeConstraints)
			{
				results.EdgeRemap[(int)idx] = (uint)EdgeConstraints.Count;
				EdgeConstraints.Add(tempEdges[(int)idx]);
			}

			// Reorder LRA constraints for this group
			foreach (uint idx in group.LRAConstraints)
			{
				results.LRARemap[(int)idx] = (uint)LRAConstraints.Count;
				LRAConstraints.Add(tempLra[(int)idx]);
			}

			// Reorder rod stretch shear constraints for this group
			foreach (uint idx in group.RodStretchShearConstraints)
			{
				results.RodStretchShearConstraintRemap[(int)idx] = (uint)RodStretchShearConstraints.Count;
				RodStretchShearConstraints.Add(tempRodStretchShear[(int)idx]);
			}

			// Reorder rod bend twist constraints for this group
			foreach (uint idx in group.RodBendTwistConstraints)
			{
				results.RodBendTwistConstraintRemap[(int)idx] = (uint)RodBendTwistConstraints.Count;
				RodBendTwistConstraints.Add(tempRodBendTwist[(int)idx]);
			}

			// Reorder dihedral bend constraints for this group
			foreach (uint idx in group.DihedralBendConstraints)
			{
				results.DihedralBendRemap[(int)idx] = (uint)DihedralBendConstraints.Count;
				DihedralBendConstraints.Add(tempDihedralBend[(int)idx]);
			}

			// Reorder volume constraints for this group
			foreach (uint idx in group.VolumeConstraints)
			{
				results.VolumeRemap[(int)idx] = (uint)VolumeConstraints.Count;
				VolumeConstraints.Add(tempVolume[(int)idx]);
			}

			// Reorder skinned constraints for this group
			foreach (uint idx in group.SkinnedConstraints)
			{
				results.SkinnedRemap[(int)idx] = (uint)SkinnedConstraints.Count;
				SkinnedConstraints.Add(tempSkinned[(int)idx]);
			}

			// Store end indices
			_updateGroups.Add(new UpdateGroup { EdgeEndIndex = (uint)EdgeConstraints.Count, LRAEndIndex = (uint)LRAConstraints.Count, RodStretchShearEndIndex = (uint)RodStretchShearConstraints.Count, RodBendTwistEndIndex = (uint)RodBendTwistConstraints.Count, DihedralBendEndIndex = (uint)DihedralBendConstraints.Count, VolumeEndIndex = (uint)VolumeConstraints.Count, SkinnedEndIndex = (uint)SkinnedConstraints.Count });
		}

		// Remap bend twist indices because mRodStretchShearConstraints has been reordered
		foreach (ref RodBendTwist r in CollectionsMarshal.AsSpan(RodBendTwistConstraints))
			for (int i = 0; i < 2; ++i)
				r.Rod[i] = results.RodStretchShearConstraintRemap[(int)r.Rod[i]];

		// Free closest kinematic buffer
		_closestKinematic.Clear();
		_closestKinematic.TrimExcess();
	}

	/// <summary>
	/// Optimize the soft body settings without results
	/// </summary>
	public void Optimize() { OptimizationResults results = new(); Optimize(results); }

	/// <summary>
	/// Clone this object
	/// </summary>
	public SoftBodySharedSettings Clone()
	{
		SoftBodySharedSettings clone = new();
		clone.Vertices = new List<Vertex>(Vertices);
		clone.Faces = new List<Face>(Faces);
		clone.EdgeConstraints = new List<Edge>(EdgeConstraints);
		clone.DihedralBendConstraints = new List<DihedralBend>(DihedralBendConstraints);
		clone.VolumeConstraints = new List<Volume>(VolumeConstraints);
		clone.SkinnedConstraints = new List<Skinned>(SkinnedConstraints);
		clone._skinnedConstraintNormals = new List<uint>(_skinnedConstraintNormals);
		clone.InvBindMatrices = new List<InvBind>(InvBindMatrices);
		clone.LRAConstraints = new List<LRA>(LRAConstraints);
		clone.RodStretchShearConstraints = new List<RodStretchShear>(RodStretchShearConstraints);
		clone.RodBendTwistConstraints = new List<RodBendTwist>(RodBendTwistConstraints);
		clone.Materials = new PhysicsMaterialList(Materials);
		clone._updateGroups = new List<UpdateGroup>(_updateGroups);
		return clone;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Doesn't store the material list.
	/// </summary>
	public void SaveBinaryState(StreamOut stream)
	{
		stream.Write(Vertices);
		stream.Write(Faces);
		stream.Write(EdgeConstraints);
		stream.Write(DihedralBendConstraints);
		stream.Write(VolumeConstraints);
		stream.Write(SkinnedConstraints);
		stream.Write(_skinnedConstraintNormals);
		stream.Write(LRAConstraints);
		stream.Write(_updateGroups);

		// Can't write mRodStretchShearConstraints directly because the class contains padding
		stream.Write(RodStretchShearConstraints, (in RodStretchShear element, StreamOut s) => {
			s.Write(element.mVertex);
			s.Write(element.Length);
			s.Write(element.InvMass);
			s.Write(element.Compliance);
			s.Write(element.Bishop);
		});

		// Can't write mRodBendTwistConstraints directly because the class contains padding
		stream.Write(RodBendTwistConstraints, (in RodBendTwist element, StreamOut s) => {
			s.Write(element.Rod);
			s.Write(element.Compliance);
			s.Write(element.Omega0);
		});

		// Can't write mInvBindMatrices directly because the class contains padding
		stream.Write(InvBindMatrices, (in InvBind element, StreamOut s) => {
			s.Write(element.JointIndex);
			s.Write(element.mInvBind);
		});
	}

	/// <summary>
	/// Restore the state of this object from inStream. Doesn't restore the material list.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref Vertices);
		stream.Read(ref Faces);
		stream.Read(ref EdgeConstraints);
		stream.Read(ref DihedralBendConstraints);
		stream.Read(ref VolumeConstraints);
		stream.Read(ref SkinnedConstraints);
		stream.Read(ref _skinnedConstraintNormals);
		stream.Read(ref LRAConstraints);
		stream.Read(ref _updateGroups);

		stream.Read(RodStretchShearConstraints, (StreamIn s, ref RodStretchShear element) => {
			s.Read(ref element.mVertex);
			s.Read(ref element.Length);
			s.Read(ref element.InvMass);
			s.Read(ref element.Compliance);
			s.Read(ref element.Bishop);
		});

		stream.Read(RodBendTwistConstraints, (StreamIn s, ref RodBendTwist element) => {
			s.Read(ref element.Rod);
			s.Read(ref element.Compliance);
			s.Read(ref element.Omega0);
		});

		stream.Read(InvBindMatrices, (StreamIn s, ref InvBind element) => {
			s.Read(ref element.JointIndex);
			s.Read(ref element.mInvBind);
		});
	}

	// using SharedSettingsToIDMap = StreamUtils::ObjectToIDMap<SoftBodySharedSettings>;
	// using IDToSharedSettingsMap = StreamUtils::IDToObjectMap<SoftBodySharedSettings>;
	// using MaterialToIDMap = StreamUtils::ObjectToIDMap<PhysicsMaterial>;
	// using IDToMaterialMap = StreamUtils::IDToObjectMap<PhysicsMaterial>;

	/// <summary>
	/// Save this shared settings and its materials. Pass in an empty map ioSettingsMap / ioMaterialMap or reuse the same map while saving multiple settings objects to the same stream in order to avoid writing duplicates.
	/// </summary>
	public void SaveWithMaterials(StreamOut stream, Dictionary<SoftBodySharedSettings, uint> settingsMap, Dictionary<PhysicsMaterial, uint> materialMap)
	{
		if (!settingsMap.TryGetValue(this, out uint settingsIter))
		{
			// Write settings ID
			uint settingsId = (uint)settingsMap.Count;
			settingsMap[this] = settingsId;
			stream.Write(settingsId);

			// Write the settings
			SaveBinaryState(stream);

			// Write materials
			StreamUtils.SaveObjectArray(stream, Materials, materialMap);
		}
		else
		{
			// Known settings, just write the ID
			stream.Write(settingsIter);
		}
	}

	// using SettingsResult = Result<Ref<SoftBodySharedSettings>>;

	/// <summary>
	/// Restore a shape and materials. Pass in an empty map in ioSettingsMap / ioMaterialMap or reuse the same map while reading multiple settings objects from the same stream in order to restore duplicates.
	/// </summary>
	public static Result<SoftBodySharedSettings> RestoreWithMaterials(StreamIn stream, List<SoftBodySharedSettings> settingsMap, List<PhysicsMaterial> materialMap)
	{
		Result<SoftBodySharedSettings> result = new();

		// Read settings id
		uint settingsId = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
		stream.Read(ref settingsId);
		if (stream.IsEOF() || stream.IsFailed())
		{
			result.SetError("Failed to read settings id");
			return result;
		}

		// Check nullptr settings
		if (settingsId == ~(uint)0)
		{
			result.Set(null);
			return result;
		}

		// Check if we already read this settings
		if (settingsId < settingsMap.Count)
		{
			result.Set(settingsMap[(int)settingsId]);
			return result;
		}

		// Create new object
		SoftBodySharedSettings settings = new();

		// Read state
		settings.RestoreBinaryState(stream);

		// Read materials
		var mlresult = StreamUtils.RestoreObjectArray(stream, ref materialMap);
		if (mlresult.HasError())
		{
			result.SetError(mlresult.GetError());
			return result;
		}
		settings.Materials = mlresult.Get();

		// Add the settings to the map
		settingsMap.Add(settings);

		result.Set(settings);
		return result;
	}

	/// <summary>
	/// Create a cube. This can be used to create a simple soft body for testing purposes.
	/// It will contain edge constraints, volume constraints and faces.
	/// @param inGridSize Number of points along each axis
	/// @param inGridSpacing Distance between points
	/// </summary>
	public static SoftBodySharedSettings CreateCube(uint gridSize, float gridSpacing)
	{
		Vec3 offset = Vec3.Replicate(-0.5f * gridSpacing * (gridSize - 1));

		// Create settings
		SoftBodySharedSettings settings = new();
		for (uint z = 0; z < gridSize; ++z)
			for (uint y = 0; y < gridSize; ++y)
				for (uint x = 0; x < gridSize; ++x)
				{
					SoftBodySharedSettings.Vertex v = new();
					(offset + Vec3.Replicate(gridSpacing) * new Vec3((float)x, (float)y, (float)z)).StoreFloat3(out v.Position);
					settings.Vertices.Add(v);
				}

		// Function to get the vertex index of a point on the cube
		Func<uint, uint, uint, uint> vertexIndex = (uint inX, uint inY, uint inZ) => inX + inY * gridSize + inZ * gridSize * gridSize;

		// Create edges
		for (uint z = 0; z < gridSize; ++z)
			for (uint y = 0; y < gridSize; ++y)
				for (uint x = 0; x < gridSize; ++x)
				{
					SoftBodySharedSettings.Edge e = new();
					e.mVertex[0] = vertexIndex(x, y, z);
					if (x < gridSize - 1)
					{
						e.mVertex[1] = vertexIndex(x + 1, y, z);
						settings.EdgeConstraints.Add(e);
					}
					if (y < gridSize - 1)
					{
						e.mVertex[1] = vertexIndex(x, y + 1, z);
						settings.EdgeConstraints.Add(e);
					}
					if (z < gridSize - 1)
					{
						e.mVertex[1] = vertexIndex(x, y, z + 1);
						settings.EdgeConstraints.Add(e);
					}
				}
		settings.CalculateEdgeLengths();

		// Tetrahedrons to fill a cube
		// (the C array int[6][4][3] is one flat span indexed [(t * 4 + i) * 3 + k])
		Span<int> tetraIndices = [
			0, 0, 0,  0, 1, 1,  0, 0, 1,  1, 1, 1,
			0, 0, 0,  0, 1, 0,  0, 1, 1,  1, 1, 1,
			0, 0, 0,  0, 0, 1,  1, 0, 1,  1, 1, 1,
			0, 0, 0,  1, 0, 1,  1, 0, 0,  1, 1, 1,
			0, 0, 0,  1, 1, 0,  0, 1, 0,  1, 1, 1,
			0, 0, 0,  1, 0, 0,  1, 1, 0,  1, 1, 1
		];

		// Create volume constraints
		for (uint z = 0; z < gridSize - 1; ++z)
			for (uint y = 0; y < gridSize - 1; ++y)
				for (uint x = 0; x < gridSize - 1; ++x)
					for (uint t = 0; t < 6; ++t)
					{
						SoftBodySharedSettings.Volume v = new();
						for (uint i = 0; i < 4; ++i)
							v.mVertex[(int)i] = vertexIndex(x + (uint)tetraIndices[(int)((t * 4 + i) * 3 + 0)], y + (uint)tetraIndices[(int)((t * 4 + i) * 3 + 1)], z + (uint)tetraIndices[(int)((t * 4 + i) * 3 + 2)]);
						settings.VolumeConstraints.Add(v);
					}

		settings.CalculateVolumeConstraintVolumes();

		// Create faces
		for (uint y = 0; y < gridSize - 1; ++y)
			for (uint x = 0; x < gridSize - 1; ++x)
			{
				SoftBodySharedSettings.Face f = new();

				// Face 1
				f.mVertex[0] = vertexIndex(x, y, 0);
				f.mVertex[1] = vertexIndex(x, y + 1, 0);
				f.mVertex[2] = vertexIndex(x + 1, y + 1, 0);
				settings.AddFace(f);

				f.mVertex[1] = vertexIndex(x + 1, y + 1, 0);
				f.mVertex[2] = vertexIndex(x + 1, y, 0);
				settings.AddFace(f);

				// Face 2
				f.mVertex[0] = vertexIndex(x, y, gridSize - 1);
				f.mVertex[1] = vertexIndex(x + 1, y + 1, gridSize - 1);
				f.mVertex[2] = vertexIndex(x, y + 1, gridSize - 1);
				settings.AddFace(f);

				f.mVertex[1] = vertexIndex(x + 1, y, gridSize - 1);
				f.mVertex[2] = vertexIndex(x + 1, y + 1, gridSize - 1);
				settings.AddFace(f);

				// Face 3
				f.mVertex[0] = vertexIndex(x, 0, y);
				f.mVertex[1] = vertexIndex(x + 1, 0, y + 1);
				f.mVertex[2] = vertexIndex(x, 0, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertexIndex(x + 1, 0, y);
				f.mVertex[2] = vertexIndex(x + 1, 0, y + 1);
				settings.AddFace(f);

				// Face 4
				f.mVertex[0] = vertexIndex(x, gridSize - 1, y);
				f.mVertex[1] = vertexIndex(x, gridSize - 1, y + 1);
				f.mVertex[2] = vertexIndex(x + 1, gridSize - 1, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertexIndex(x + 1, gridSize - 1, y + 1);
				f.mVertex[2] = vertexIndex(x + 1, gridSize - 1, y);
				settings.AddFace(f);

				// Face 5
				f.mVertex[0] = vertexIndex(0, x, y);
				f.mVertex[1] = vertexIndex(0, x, y + 1);
				f.mVertex[2] = vertexIndex(0, x + 1, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertexIndex(0, x + 1, y + 1);
				f.mVertex[2] = vertexIndex(0, x + 1, y);
				settings.AddFace(f);

				// Face 6
				f.mVertex[0] = vertexIndex(gridSize - 1, x, y);
				f.mVertex[1] = vertexIndex(gridSize - 1, x + 1, y + 1);
				f.mVertex[2] = vertexIndex(gridSize - 1, x, y + 1);
				settings.AddFace(f);

				f.mVertex[1] = vertexIndex(gridSize - 1, x + 1, y);
				f.mVertex[2] = vertexIndex(gridSize - 1, x + 1, y + 1);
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
		public Vertex(in Float3 position, in Float3 velocity = default, float invMass = 1.0f)
		{
			Position = position;
			Velocity = velocity;
			InvMass = invMass;
		}

		/// <summary>
		/// Initial position of the vertex
		/// </summary>
		[Serialize(0, "mPosition")]
		public Float3 Position = new(0, 0, 0);
		/// <summary>
		/// Initial velocity of the vertex
		/// </summary>
		[Serialize(1, "mVelocity")]
		public Float3 Velocity = new(0, 0, 0);
		/// <summary>
		/// Initial inverse of the mass of the vertex
		/// </summary>
		[Serialize(2, "mInvMass")]
		public float InvMass = 1.0f;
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

		public Face(uint vertex1, uint vertex2, uint vertex3, uint materialIndex = 0)
		{
			mVertex[0] = vertex1;
			mVertex[1] = vertex2;
			mVertex[2] = vertex3;
			MaterialIndex = materialIndex;
		}

		/// <summary>
		/// Check if this is a degenerate face (a face which points to the same vertex twice)
		/// </summary>
		public readonly bool IsDegenerate() => mVertex[0] == mVertex[1] || mVertex[0] == mVertex[2] || mVertex[1] == mVertex[2];

		/// <summary>
		/// Indices of the vertices that form the face
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(3)]
		public struct mVertex_Array
		{
			private uint _element0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Index of the material of the face in SoftBodySharedSettings::mMaterials
		/// </summary>
		[Serialize(1, "mMaterialIndex")]
		public uint MaterialIndex = 0;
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

		public Edge(uint vertex1, uint vertex2, float compliance = 0.0f)
		{
			mVertex[0] = vertex1;
			mVertex[1] = vertex2;
			Compliance = compliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint GetMinVertexIndex() => min(mVertex[0], mVertex[1]);

		/// <summary>
		/// Indices of the vertices that form the edge
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint _element0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Rest length of the spring, calculated by CalculateEdgeLengths
		/// </summary>
		[Serialize(1, "mRestLength")]
		public float RestLength = 1.0f;
		/// <summary>
		/// Inverse of the stiffness of the spring
		/// </summary>
		[Serialize(2, "mCompliance")]
		public float Compliance = 0.0f;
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

		public DihedralBend(uint vertex1, uint vertex2, uint vertex3, uint vertex4, float compliance = 0.0f)
		{
			mVertex[0] = vertex1;
			mVertex[1] = vertex2;
			mVertex[2] = vertex3;
			mVertex[3] = vertex4;
			Compliance = compliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint GetMinVertexIndex() => min(min(mVertex[0], mVertex[1]), min(mVertex[2], mVertex[3]));

		/// <summary>
		/// Indices of the vertices of the 2 triangles that share an edge (the first 2 vertices are the shared edge)
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mVertex_Array
		{
			private uint _element0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Inverse of the stiffness of the constraint
		/// </summary>
		[Serialize(1, "mCompliance")]
		public float Compliance = 0.0f;
		/// <summary>
		/// Initial angle between the normals of the triangles (pi - dihedral angle), calculated by CalculateBendConstraintConstants
		/// </summary>
		[Serialize(2, "mInitialAngle")]
		public float InitialAngle = 0.0f;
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

		public Volume(uint vertex1, uint vertex2, uint vertex3, uint vertex4, float compliance = 0.0f)
		{
			mVertex[0] = vertex1;
			mVertex[1] = vertex2;
			mVertex[2] = vertex3;
			mVertex[3] = vertex4;
			Compliance = compliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint GetMinVertexIndex() => min(min(mVertex[0], mVertex[1]), min(mVertex[2], mVertex[3]));

		/// <summary>
		/// Indices of the vertices that form the tetrahedron
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mVertex_Array
		{
			private uint _element0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// 6 times the rest volume of the tetrahedron, calculated by CalculateVolumeConstraintVolumes
		/// </summary>
		[Serialize(1, "mSixRestVolume")]
		public float SixRestVolume = 1.0f;
		/// <summary>
		/// Inverse of the stiffness of the constraint
		/// </summary>
		[Serialize(2, "mCompliance")]
		public float Compliance = 0.0f;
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

		public InvBind(uint jointIndex, Mat44 invBind)
		{
			JointIndex = jointIndex;
			mInvBind = invBind;
		}

		/// <summary>
		/// Joint index to which this is attached
		/// </summary>
		[Serialize(0, "mJointIndex")]
		public uint JointIndex = 0;
		/// <summary>
		/// The inverse bind matrix, this takes a vertex in its bind pose (Vertex::mPosition) to joint local space
		/// </summary>
		[Serialize(1)]
		public Mat44 mInvBind = Mat44.Identity();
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

		public SkinWeight(uint invBindIndex, float weight)
		{
			InvBindIndex = invBindIndex;
			Weight = weight;
		}

		/// <summary>
		/// Index in mInvBindMatrices
		/// </summary>
		[Serialize(0, "mInvBindIndex")]
		public uint InvBindIndex = 0;
		/// <summary>
		/// Weight with which it is skinned
		/// </summary>
		[Serialize(1, "mWeight")]
		public float Weight = 0.0f;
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

		public Skinned(uint vertex, float maxDistance, float backStopDistance, float backStopRadius)
		{
			mVertex = vertex;
			MaxDistance = maxDistance;
			BackStopDistance = backStopDistance;
			BackStopRadius = backStopRadius;
		}

		/// <summary>
		/// Normalize the weights so that they add up to 1
		/// </summary>
		public void NormalizeWeights()
		{
			// Get the total weight
			float total = 0.0f;
			foreach (SkinWeight w in Weights)
				total += w.Weight;

			// Normalize
			if (total > 0.0f)
			{
				Span<SkinWeight> weights = Weights;
				foreach (ref SkinWeight w in weights)
					w.Weight /= total;
			}
		}

		/// <summary>
		/// Maximum number of skin weights
		/// </summary>
		public const uint MaxSkinWeights = 4;

		/// <summary>
		/// Index in mVertices which indicates which vertex is being skinned
		/// </summary>
		[Serialize(0)]
		public uint mVertex = 0;
		/// <summary>
		/// Skin weights, the bind pose of the vertex is assumed to be stored in Vertex::mPosition. The first weight that is zero indicates the end of the list. Weights should add up to 1.
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray((int)MaxSkinWeights)]
		public struct mWeights_Array
		{
			private SkinWeight _element0;
		}

		[Serialize(1, "mWeights")]
		public mWeights_Array Weights;
		/// <summary>
		/// Maximum distance that this vertex can reach from the skinned vertex, disabled when FLT_MAX. 0 when you want to hard skin the vertex to the skinned vertex.
		/// </summary>
		[Serialize(2, "mMaxDistance")]
		public float MaxDistance = FLT_MAX;
		/// <summary>
		/// Disabled if mBackStopDistance >= mMaxDistance. The faces surrounding mVertex determine an average normal. mBackStopDistance behind the vertex in the opposite direction of this normal, the back stop sphere starts. The simulated vertex will be pushed out of this sphere and it can be used to approximate the volume of the skinned mesh behind the skinned vertex.
		/// </summary>
		[Serialize(3, "mBackStopDistance")]
		public float BackStopDistance = FLT_MAX;
		/// <summary>
		/// Radius of the backstop sphere. By default this is a fairly large radius so the sphere approximates a plane.
		/// </summary>
		[Serialize(4, "mBackStopRadius")]
		public float BackStopRadius = 40.0f;
		/// <summary>
		/// Information needed to calculate the normal of this vertex, lowest 24 bit is start index in mSkinnedConstraintNormals, highest 8 bit is number of faces (generated by CalculateSkinnedConstraintNormals)
		/// </summary>
		public uint NormalInfo = 0;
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

		public LRA(uint vertex1, uint vertex2, float maxDistance)
		{
			mVertex[0] = vertex1;
			mVertex[1] = vertex2;
			MaxDistance = maxDistance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint GetMinVertexIndex() => min(mVertex[0], mVertex[1]);

		/// <summary>
		/// The vertices that are connected. The first vertex should be kinematic, the 2nd dynamic.
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint _element0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// The maximum distance between the vertices, calculated by CalculateLRALengths
		/// </summary>
		[Serialize(1, "mMaxDistance")]
		public float MaxDistance = 0.0f;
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

		public RodStretchShear(uint vertex1, uint vertex2, float compliance = 0.0f)
		{
			mVertex[0] = vertex1;
			mVertex[1] = vertex2;
			Compliance = compliance;
		}

		/// <summary>
		/// Return the lowest vertex index of this constraint
		/// </summary>
		public readonly uint GetMinVertexIndex() => min(mVertex[0], mVertex[1]);

		/// <summary>
		/// Indices of the vertices that form the rod
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mVertex_Array
		{
			private uint _element0;
		}

		[Serialize(0)]
		public mVertex_Array mVertex;
		/// <summary>
		/// Fixed length of the rod, calculated by CalculateRodProperties
		/// </summary>
		[Serialize(1, "mLength")]
		public float Length = 1.0f;
		/// <summary>
		/// Inverse of the mass of the rod (0 for static rods), calculated by CalculateRodProperties but can be overridden afterwards
		/// </summary>
		[Serialize(2, "mInvMass")]
		public float InvMass = 1.0f;
		/// <summary>
		/// Inverse of the stiffness of the rod
		/// </summary>
		[Serialize(3, "mCompliance")]
		public float Compliance = 0.0f;
		/// <summary>
		/// The Bishop frame of the rod (the rotation of the rod in its rest pose so that it has zero twist towards adjacent rods), calculated by CalculateRodProperties
		/// </summary>
		[Serialize(4, "mBishop")]
		public Quat Bishop = Quat.Zero();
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

		public RodBendTwist(uint rod1, uint rod2, float compliance = 0.0f)
		{
			Rod[0] = rod1;
			Rod[1] = rod2;
			Compliance = compliance;
		}

		/// <summary>
		/// Indices of rods that are constrained (index in mRodStretchShearConstraints)
		/// </summary>
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mRod_Array
		{
			private uint _element0;
		}

		[Serialize(0, "mRod")]
		public mRod_Array Rod;
		/// <summary>
		/// Inverse of the stiffness of the rod
		/// </summary>
		[Serialize(1, "mCompliance")]
		public float Compliance = 0.0f;
		/// <summary>
		/// The initial rotation between the rods: rod1.mBishop.Conjugated() * rod2.mBishop, calculated by CalculateRodProperties
		/// </summary>
		[Serialize(2, "mOmega0")]
		public Quat Omega0 = Quat.Zero();
	}

	/// <summary>
	/// Add a face to this soft body
	/// </summary>
	public void AddFace(in Face face) { JPH.Assert(!face.IsDegenerate()); Faces.Add(face); }

	/// <summary>
	/// The list of vertices or particles of the body
	/// </summary>
	[Serialize(0, "mVertices")]
	public List<Vertex> Vertices = new();
	/// <summary>
	/// The list of faces of the body
	/// </summary>
	[Serialize(1, "mFaces")]
	public List<Face> Faces = new();
	/// <summary>
	/// The list of edges or springs of the body
	/// </summary>
	[Serialize(2, "mEdgeConstraints")]
	public List<Edge> EdgeConstraints = new();
	/// <summary>
	/// The list of dihedral bend constraints of the body
	/// </summary>
	[Serialize(3, "mDihedralBendConstraints")]
	public List<DihedralBend> DihedralBendConstraints = new();
	/// <summary>
	/// The list of volume constraints of the body that keep the volume of tetrahedra in the soft body constant
	/// </summary>
	[Serialize(4, "mVolumeConstraints")]
	public List<Volume> VolumeConstraints = new();
	/// <summary>
	/// The list of vertices that are constrained to a skinned vertex
	/// </summary>
	[Serialize(5, "mSkinnedConstraints")]
	public List<Skinned> SkinnedConstraints = new();
	/// <summary>
	/// The list of inverse bind matrices for skinning vertices
	/// </summary>
	[Serialize(6, "mInvBindMatrices")]
	public List<InvBind> InvBindMatrices = new();
	/// <summary>
	/// The list of long range attachment constraints
	/// </summary>
	[Serialize(7, "mLRAConstraints")]
	public List<LRA> LRAConstraints = new();
	/// <summary>
	/// The list of Cosserat rod constraints that connect two vertices and that limit stretch and shear
	/// </summary>
	[Serialize(8, "mRodStretchShearConstraints")]
	public List<RodStretchShear> RodStretchShearConstraints = new();
	/// <summary>
	/// The list of Cosserat rod constraints that connect two rods and limit the bend and twist
	/// </summary>
	[Serialize(9, "mRodBendTwistConstraints")]
	public List<RodBendTwist> RodBendTwistConstraints = new();
	/// <summary>
	/// The materials of the faces of the body, referenced by Face::mMaterialIndex
	/// </summary>
	[Serialize(10, "mMaterials")]
	public PhysicsMaterialList Materials = [PhysicsMaterial.Default];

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
		public uint mVertex = 0xffffffff;
		/// <summary>
		/// Number of hops to the closest kinematic vertex
		/// </summary>
		public uint Hops = 0xffffffff;
		/// <summary>
		/// Distance to the closest kinematic vertex
		/// </summary>
		public float Distance = FLT_MAX;
	}

	/// <summary>
	/// Tracks the end indices of the various constraint groups
	/// </summary>
	internal struct UpdateGroup
	{
		/// <summary>
		/// The end index of the edge constraints in this group
		/// </summary>
		public uint EdgeEndIndex;
		/// <summary>
		/// The end index of the LRA constraints in this group
		/// </summary>
		public uint LRAEndIndex;
		/// <summary>
		/// The end index of the rod stretch shear constraints in this group
		/// </summary>
		public uint RodStretchShearEndIndex;
		/// <summary>
		/// The end index of the rod bend twist constraints in this group
		/// </summary>
		public uint RodBendTwistEndIndex;
		/// <summary>
		/// The end index of the dihedral bend constraints in this group
		/// </summary>
		public uint DihedralBendEndIndex;
		/// <summary>
		/// The end index of the volume constraints in this group
		/// </summary>
		public uint VolumeEndIndex;
		/// <summary>
		/// The end index of the skinned constraints in this group
		/// </summary>
		public uint SkinnedEndIndex;
	}

	/// <summary>
	/// The closest kinematic vertex to each vertex in mVertices
	/// </summary>
	internal List<ClosestKinematic> _closestKinematic = new();
	/// <summary>
	/// The end indices for each group of constraints that can be updated in parallel
	/// </summary>
	internal List<UpdateGroup> _updateGroups = new();
	/// <summary>
	/// A list of indices in the mFaces array used by mSkinnedConstraints, calculated by CalculateSkinnedConstraintNormals
	/// </summary>
	internal List<uint> _skinnedConstraintNormals = new();

	private struct CalculateClosestKinematic_Open
	{
		// Order so that we get the shortest distance first
		public static bool operator <(in CalculateClosestKinematic_Open lhs, in CalculateClosestKinematic_Open rhs) => lhs.Distance > rhs.Distance;

		// Required by C#: not in the source
		public static bool operator >(in CalculateClosestKinematic_Open lhs, in CalculateClosestKinematic_Open rhs) => rhs < lhs;

		public uint mVertex;
		public float Distance;
	}

	/// <summary>
	/// Calculate the closest kinematic vertex array
	/// </summary>
	internal void CalculateClosestKinematic()
	{
		// Check if we already calculated this
		if (_closestKinematic.Count != 0)
			return;

		// Reserve output size
		_closestKinematic.Resize(Vertices.Count, new ClosestKinematic());
		Span<ClosestKinematic> closestKinematic = CollectionsMarshal.AsSpan(_closestKinematic);

		// Create a list of connected vertices
		List<List<uint>> connectivity = new();
		for (int ci = 0; ci < Vertices.Count; ++ci)
			connectivity.Add(new List<uint>());
		foreach (Edge e in EdgeConstraints)
		{
			connectivity[(int)e.mVertex[0]].Add(e.mVertex[1]);
			connectivity[(int)e.mVertex[1]].Add(e.mVertex[0]);
		}
		foreach (RodStretchShear r in RodStretchShearConstraints)
		{
			connectivity[(int)r.mVertex[0]].Add(r.mVertex[1]);
			connectivity[(int)r.mVertex[1]].Add(r.mVertex[0]);
		}

		// Use Dijkstra's algorithm to find the closest kinematic vertex for each vertex
		// See: https://en.wikipedia.org/wiki/Dijkstra's_algorithm
		//
		// An element in the open list (see CalculateClosestKinematic_Open)

		// Start with all kinematic elements
		List<CalculateClosestKinematic_Open> toVisit = new();
		for (uint v = 0; v < Vertices.Count; ++v)
			if (Vertices[(int)v].InvMass == 0.0f)
			{
				closestKinematic[(int)v].mVertex = v;
				closestKinematic[(int)v].Hops = 0;
				closestKinematic[(int)v].Distance = 0.0f;
				toVisit.Add(new CalculateClosestKinematic_Open { mVertex = v, Distance = 0.0f });
				BinaryHeapPush(CollectionsMarshal.AsSpan(toVisit), 0, toVisit.Count, (CalculateClosestKinematic_Open lhs, CalculateClosestKinematic_Open rhs) => lhs < rhs);
			}

		// Visit all vertices remembering the closest kinematic vertex and its distance
#if JPH_ENABLE_ASSERTS
		float lastClosest = 0.0f;
#endif
		while (toVisit.Count != 0)
		{
			// Pop element from the open list
			BinaryHeapPop(CollectionsMarshal.AsSpan(toVisit), 0, toVisit.Count, (CalculateClosestKinematic_Open lhs, CalculateClosestKinematic_Open rhs) => lhs < rhs);
			CalculateClosestKinematic_Open current = toVisit[^1];
			toVisit.RemoveAt(toVisit.Count - 1);
#if JPH_ENABLE_ASSERTS
			JPH.Assert(current.Distance >= lastClosest);
			lastClosest = current.Distance;
#endif

			// Loop through all of its connected vertices
			foreach (uint v in connectivity[(int)current.mVertex])
			{
				// Calculate distance from the current vertex to this target vertex and check if it is smaller
				float newDistance = current.Distance + (new Vec3(Vertices[(int)v].Position) - new Vec3(Vertices[(int)current.mVertex].Position)).Length();
				if (newDistance < closestKinematic[(int)v].Distance)
				{
					// Remember new closest vertex
					closestKinematic[(int)v].mVertex = closestKinematic[(int)current.mVertex].mVertex;
					closestKinematic[(int)v].Hops = closestKinematic[(int)current.mVertex].Hops + 1;
					closestKinematic[(int)v].Distance = newDistance;
					toVisit.Add(new CalculateClosestKinematic_Open { mVertex = v, Distance = newDistance });
					BinaryHeapPush(CollectionsMarshal.AsSpan(toVisit), 0, toVisit.Count, (CalculateClosestKinematic_Open lhs, CalculateClosestKinematic_Open rhs) => lhs < rhs);
				}
			}
		}
	}
}

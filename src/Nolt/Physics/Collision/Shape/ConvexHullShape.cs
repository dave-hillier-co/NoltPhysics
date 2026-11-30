// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>Class that constructs a ConvexHullShape</summary>
public sealed class ConvexHullShapeSettings : ConvexShapeSettings
{
	/// <summary>Default constructor for deserialization</summary>
	public ConvexHullShapeSettings()
	{
	}

	/// <summary>Create a convex hull from inPoints and maximum convex radius inMaxConvexRadius, the radius is automatically lowered if the hull requires it.
	/// (internally this will be subtracted so the total size will not grow with the convex radius).</summary>
	public ConvexHullShapeSettings(ReadOnlySpan<Vec3> inPoints, float inMaxConvexRadius = cDefaultConvexRadius, PhysicsMaterial? inMaterial = null) : base(inMaterial)
	{
		mPoints.AddRange(inPoints);
		mMaxConvexRadius = inMaxConvexRadius;
	}

	public ConvexHullShapeSettings(List<Vec3> inPoints, float inConvexRadius = cDefaultConvexRadius, PhysicsMaterial? inMaterial = null) : base(inMaterial)
	{
		mPoints = new List<Vec3>(inPoints);
		mMaxConvexRadius = inConvexRadius;
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new ConvexHullShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>Points to create the hull from. Note that these points don't need to be the vertices of the convex hull, they can contain interior points or points on faces/edges.</summary>
	[Serialize(0)]
	public List<Vec3> mPoints = [];

	/// <summary>Convex radius as supplied by the constructor. Note that during hull creation the convex radius can be made smaller if the value is too big for the hull.</summary>
	[Serialize(1)]
	public float mMaxConvexRadius = 0.0f;

	/// <summary>Maximum distance between the shrunk hull + convex radius and the actual hull.</summary>
	[Serialize(2)]
	public float mMaxErrorConvexRadius = 0.05f;

	/// <summary>Points are allowed this far outside of the hull (increasing this yields a hull with less vertices). Note that the actual used value can be larger if the points of the hull are far apart.</summary>
	[Serialize(3)]
	public float mHullTolerance = 1.0e-3f;
}

/// <summary>A convex hull</summary>
public sealed class ConvexHullShape : ConvexShape
{
	// The source's min(a, b) and max(a, b), written as the exact expressions (b < a ? b : a) and (a < b ? b : a)
	private static T min<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> { return (b < a ? b : a); }
	private static T max<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> { return (a < b ? b : a); }

	/// <summary>Maximum amount of points supported in a convex hull. Note that while constructing a hull, interior points are discarded so you can provide more points.
	/// The ConvexHullShapeSettings::Create function will return an error when too many points are provided.</summary>
	public const int cMaxPointsInHull = 256;

	/// <summary>Constructor</summary>
	public ConvexHullShape() : base(EShapeSubType.ConvexHull)
	{
	}

	public ConvexHullShape(ConvexHullShapeSettings inSettings, ref Result<Shape> outResult) : base(EShapeSubType.ConvexHull, inSettings, out outResult)
	{
		mConvexRadius = inSettings.mMaxConvexRadius;

		// using BuilderFace = ConvexHullBuilder::Face;
		// using Edge = ConvexHullBuilder::Edge;
		// using Faces = Array<BuilderFace *>;

		// Check convex radius
		if (mConvexRadius < 0.0f)
		{
			outResult.SetError("Invalid convex radius");
			return;
		}

		// Build convex hull
		string? error = null;
		ConvexHullBuilder builder = new ConvexHullBuilder(inSettings.mPoints);
		ConvexHullBuilder.EResult result = builder.Initialize(cMaxPointsInHull, inSettings.mHullTolerance, out error);
		if (result != ConvexHullBuilder.EResult.Success && result != ConvexHullBuilder.EResult.MaxVerticesReached)
		{
			outResult.SetError(error);
			return;
		}
		List<ConvexHullBuilder.Face> builder_faces = builder.GetFaces();

		// Check the consistency of the resulting hull if we fully built it
		if (result == ConvexHullBuilder.EResult.Success)
		{
			ConvexHullBuilder.Face max_error_face;
			float max_error_distance, coplanar_distance;
			int max_error_idx;
			builder.DetermineMaxError(out max_error_face, out max_error_distance, out max_error_idx, out coplanar_distance);
			if (max_error_distance > 4.0f * max(coplanar_distance, inSettings.mHullTolerance)) // Coplanar distance could be bigger than the allowed tolerance if the points are far apart
			{
				outResult.SetError($"Hull building failed, point {max_error_idx} had an error of {FormatG((double)max_error_distance, 6)} (relative to tolerance: {FormatG((double)(max_error_distance / inSettings.mHullTolerance), 6)})");
				return;
			}
		}

		// Calculate center of mass and volume
		builder.GetCenterOfMassAndVolume(out mCenterOfMass, out mVolume);

		// Calculate covariance matrix
		// See:
		// - Why the inertia tensor is the inertia tensor - Jonathan Blow (http://number-none.com/blow/inertia/deriving_i.html)
		// - How to find the inertia tensor (or other mass properties) of a 3D solid body represented by a triangle mesh (Draft) - Jonathan Blow, Atman J Binstock (http://number-none.com/blow/inertia/bb_inertia.doc)
		Mat44 covariance_canonical = new Mat44(new Vec4(1.0f / 60.0f, 1.0f / 120.0f, 1.0f / 120.0f, 0), new Vec4(1.0f / 120.0f, 1.0f / 60.0f, 1.0f / 120.0f, 0), new Vec4(1.0f / 120.0f, 1.0f / 120.0f, 1.0f / 60.0f, 0), new Vec4(0, 0, 0, 1));
		Mat44 covariance_matrix = Mat44.sZero();
		foreach (ConvexHullBuilder.Face f in builder_faces)
		{
			// Fourth point of the tetrahedron is at the center of mass, we subtract it from the other points so we get a tetrahedron with one vertex at zero
			// The first point on the face will be used to form a triangle fan
			ConvexHullBuilder.Edge e = f.mFirstEdge;
			Vec3 v1 = inSettings.mPoints[e.mStartIdx] - mCenterOfMass;

			// Get the 2nd point
			e = e.mNextEdge;
			Vec3 v2 = inSettings.mPoints[e.mStartIdx] - mCenterOfMass;

			// Loop over the triangle fan
			for (e = e.mNextEdge; e != f.mFirstEdge; e = e.mNextEdge)
			{
				Vec3 v3 = inSettings.mPoints[e.mStartIdx] - mCenterOfMass;

				// Affine transform that transforms a unit tetrahedron (with vertices (0, 0, 0), (1, 0, 0), (0, 1, 0) and (0, 0, 1) to this tetrahedron
				Mat44 a = new Mat44(new Vec4(v1, 0), new Vec4(v2, 0), new Vec4(v3, 0), new Vec4(0, 0, 0, 1));

				// Calculate covariance matrix for this tetrahedron
				float det_a = a.GetDeterminant3x3();
				Mat44 c = det_a * (a * covariance_canonical * a.Transposed());

				// Add it
				covariance_matrix += c;

				// Prepare for next triangle
				v2 = v3;
			}
		}

		// Calculate inertia matrix assuming density is 1, note that element (3, 3) is garbage
		mInertia = Mat44.sIdentity() * (covariance_matrix[0, 0] + covariance_matrix[1, 1] + covariance_matrix[2, 2]) - covariance_matrix;

		// Convert polygons from the builder to our internal representation
		// using VtxMap = UnorderedMap<int, uint8>;
		UnorderedMap<int, uint8> vertex_map = new UnorderedMap<int, uint8>();
		vertex_map.reserve((uint32)inSettings.mPoints.Count);
		foreach (ConvexHullBuilder.Face builder_face in builder_faces)
		{
			// Determine where the vertices go
			JPH.Assert(mVertexIdx.Count <= 0xFFFF);
			uint16 first_vertex = (uint16)mVertexIdx.Count;
			uint16 num_vertices = 0;

			// Loop over vertices in face
			ConvexHullBuilder.Edge edge = builder_face.mFirstEdge;
			do
			{
				// Remap to new index, not all points in the original input set are required to form the hull
				uint8 new_idx;
				int original_idx = edge.mStartIdx;
				UnorderedMap<int, uint8>.iterator m = vertex_map.find(original_idx);
				if (m != vertex_map.end())
				{
					// Found, reuse
					new_idx = m.GetValue().Item2;
				}
				else
				{
					// This is a new point
					// Make relative to center of mass
					Vec3 p = inSettings.mPoints[original_idx] - mCenterOfMass;

					// Update local bounds
					mLocalBounds.Encapsulate(p);

					// Add to point list
					JPH.Assert(mPoints.Count <= 0xff);
					new_idx = (uint8)mPoints.Count;
					mPoints.Add(new Point { mPosition = p });
					vertex_map[original_idx] = new_idx;
				}

				// Append to vertex list
				JPH.Assert(mVertexIdx.Count < 0xffff);
				mVertexIdx.Add(new_idx);
				num_vertices++;

				edge = edge.mNextEdge;
			} while (edge != builder_face.mFirstEdge);

			// We're storing face indices as uint16 and are using 0xffff as marker for an invalid face index.
			// Note that due to Euler's characteristic (V - E + F = 2), we can never reach this as V (cMaxHullPoints) is 256,
			// every face has at least 3 edges and every edge is shared by 2 faces (2E >= 3F) so F <= 2V - 4 = 508.
			JPH.Assert(mFaces.Count < 0xffff);

			// Add face
			mFaces.Add(new Face { mFirstVertex = first_vertex, mNumVertices = num_vertices });

			// Add plane
			Plane plane = Plane.sFromPointAndNormal(builder_face.mCentroid - mCenterOfMass, builder_face.mNormal.Normalized());
			mPlanes.Add(plane);
		}

		// Test if GetSupportFunction can support this many points
		if (mPoints.Count > cMaxPointsInHull)
		{
			outResult.SetError($"Internal error: Too many points in hull ({(uint)mPoints.Count}), max allowed {cMaxPointsInHull}");
			return;
		}

		for (int p = 0; p < (int)mPoints.Count; ++p)
		{
			// For each point, find faces that use the point
			List<uint16> faces = new List<uint16>();
			for (uint16 f = 0; f < (uint16)mFaces.Count; ++f)
			{
				ref readonly Face face = ref CollectionsMarshal.AsSpan(mFaces)[f];
				for (int v = 0; v < face.mNumVertices; ++v)
					if (mVertexIdx[face.mFirstVertex + v] == p)
					{
						faces.Add(f);
						break;
					}
			}

			if (faces.Count < 2)
			{
				outResult.SetError("A point must be connected to 2 or more faces!");
				return;
			}

			// Find the 3 normals that form the largest tetrahedron
			// The largest tetrahedron we can get is ((1, 0, 0) x (0, 1, 0)) . (0, 0, 1) = 1, if the volume is only 5% of that,
			// the three vectors are too coplanar and we fall back to using only 2 plane normals
			float biggest_volume = 0.05f;
			Span<uint16> best3 = [0xffff, 0xffff, 0xffff];

			// When using 2 normals, we get the two with the biggest angle between them with a minimal difference of 1 degree
			// otherwise we fall back to just using 1 plane normal
			float smallest_dot = Cos(DegreesToRadians(1.0f));
			Span<uint16> best2 = [0xffff, 0xffff];

			for (int face1 = 0; face1 < (int)faces.Count; ++face1)
			{
				Vec3 normal1 = mPlanes[faces[face1]].GetNormal();
				for (int face2 = face1 + 1; face2 < (int)faces.Count; ++face2)
				{
					Vec3 normal2 = mPlanes[faces[face2]].GetNormal();
					Vec3 cross = normal1.Cross(normal2);

					// Determine the 2 face normals that are most apart
					float dot = normal1.Dot(normal2);
					if (dot < smallest_dot)
					{
						smallest_dot = dot;
						best2[0] = faces[face1];
						best2[1] = faces[face2];
					}

					// Determine the 3 face normals that form the largest tetrahedron
					for (int face3 = face2 + 1; face3 < (int)faces.Count; ++face3)
					{
						Vec3 normal3 = mPlanes[faces[face3]].GetNormal();
						float volume = MathF.Abs(cross.Dot(normal3));
						if (volume > biggest_volume)
						{
							biggest_volume = volume;
							best3[0] = faces[face1];
							best3[1] = faces[face2];
							best3[2] = faces[face3];
						}
					}
				}
			}

			// Move the best faces to the front of the list so we can use them for shrinking the hull by convex radius
			void move_to_front(ReadOnlySpan<uint16> inBegin)
			{
				// Remove this face from the list of faces and reinsert it at the front
				for (int ptr = 0; ptr != inBegin.Length; ++ptr)
					faces.RemoveAt(faces.IndexOf(inBegin[ptr]));
				faces.InsertRange(0, inBegin);
			}

			// If we didn't find 3 planes, use 2, if we didn't find 2 use 1
			int num_faces_for_shrinking;
			if (best3[0] != 0xffff)
			{
				move_to_front(best3);
				num_faces_for_shrinking = 3;
			}
			else if (best2[0] != 0xffff)
			{
				move_to_front(best2);
				num_faces_for_shrinking = 2;
			}
			else
			{
				num_faces_for_shrinking = 1;
			}

			// Copy the faces to the points buffer
			ref Point point = ref CollectionsMarshal.AsSpan(mPoints)[p];
			point.mFirstFace = (int)mFaceIdx.Count;
			point.mNumFaces = (int)faces.Count;
			point.mNumFacesForShrinking = num_faces_for_shrinking;
			mFaceIdx.InsertRange(mFaceIdx.Count, faces);
		}

		// If the convex radius is already zero, there's no point in further reducing it
		if (mConvexRadius > 0.0f)
		{
			// Find out how thin the hull is by walking over all planes and checking the thickness of the hull in that direction
			float min_size = FLT_MAX;
			foreach (Plane plane in mPlanes)
			{
				// Take the point that is furthest away from the plane as thickness of this hull
				float max_dist = 0.0f;
				foreach (Point point in mPoints)
				{
					float dist = -plane.SignedDistance(point.mPosition); // Point is always behind plane, so we need to negate
					if (dist > max_dist)
						max_dist = dist;
				}
				min_size = min(min_size, max_dist);
			}

			// We need to fit in 2x the convex radius in min_size, so reduce the convex radius if it's bigger than that
			mConvexRadius = min(mConvexRadius, 0.5f * min_size);
		}

		// Now walk over all points and see if we have to further reduce the convex radius because of sharp edges
		if (mConvexRadius > 0.0f)
		{
			foreach (Point point in mPoints)
				if (point.mNumFacesForShrinking != 1) // If we have a single face, shifting back is easy and we don't need to reduce the convex radius
				{
					// Get first two planes
					ReadOnlySpan<uint16> first_face = CollectionsMarshal.AsSpan(mFaceIdx).Slice(point.mFirstFace);
					Plane p1 = mPlanes[first_face[0]];
					Plane p2 = mPlanes[first_face[1]];
					Plane p3;
					Vec3 offset_mask;

					if (point.mNumFacesForShrinking == 3)
					{
						// Get third plane
						p3 = mPlanes[first_face[2]];

						// All 3 planes will be offset by the convex radius
						offset_mask = Vec3.sReplicate(1);
					}
					else
					{
						// Third plane has normal perpendicular to the other two planes and goes through the vertex position
						JPH.Assert(point.mNumFacesForShrinking == 2);
						p3 = Plane.sFromPointAndNormal(point.mPosition, p1.GetNormal().Cross(p2.GetNormal()));

						// Only the first and 2nd plane will be offset, the 3rd plane is only there to guide the intersection point
						offset_mask = new Vec3(1, 1, 0);
					}

					// Plane equation: point . normal + constant = 0
					// Offsetting the plane backwards with convex radius r: point . normal + constant + r = 0
					// To find the intersection 'point' of 3 planes we solve:
					// |n1x n1y n1z| |x|     | r + c1 |
					// |n2x n2y n2z| |y| = - | r + c2 | <=> n point = -r (1, 1, 1) - (c1, c2, c3)
					// |n3x n3y n3z| |z|     | r + c3 |
					// Where point = (x, y, z), n1x is the x component of the first plane, c1 = plane constant of plane 1, etc.
					// The relation between how much the intersection point shifts as a function of r is: -r * n^-1 (1, 1, 1) = r * offset
					// Where offset = -n^-1 (1, 1, 1) or -n^-1 (1, 1, 0) in case only the first 2 planes are offset
					// The error that is introduced by a convex radius r is: error = r * |offset| - r
					// So the max convex radius given error is: r = error / (|offset| - 1)
					Mat44 n = new Mat44(new Vec4(p1.GetNormal(), 0), new Vec4(p2.GetNormal(), 0), new Vec4(p3.GetNormal(), 0), new Vec4(0, 0, 0, 1)).Transposed();
					float det_n = n.GetDeterminant3x3();
					if (det_n == 0.0f)
					{
						// If the determinant is zero, the matrix is not invertible so no solution exists to move the point backwards and we have to choose a convex radius of zero
						mConvexRadius = 0.0f;
						break;
					}
					Mat44 adj_n = n.Adjointed3x3();
					float offset = ((adj_n * offset_mask) / det_n).Length();
					JPH.Assert(offset > 1.0f);
					float max_convex_radius = inSettings.mMaxErrorConvexRadius / (offset - 1.0f);
					mConvexRadius = min(mConvexRadius, max_convex_radius);
				}
			}

		// Calculate the inner radius by getting the minimum distance from the origin to the planes of the hull
		mInnerRadius = FLT_MAX;
		foreach (Plane p in mPlanes)
			mInnerRadius = min(mInnerRadius, -p.GetConstant());
		mInnerRadius = max(0.0f, mInnerRadius); // Clamp against zero, this should do nothing as the shape is centered around the center of mass but for flat convex hulls there may be numerical round off issues

		outResult.Set(this);
	}

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() { return mCenterOfMass; }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() { return mLocalBounds; }

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() { return mInnerRadius; }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new MassProperties();

		float density = GetDensity();

		// Calculate mass
		p.mMass = density * mVolume;

		// Calculate inertia matrix
		p.mInertia = density * mInertia;
		p.mInertia[3, 3] = 1.0f;

		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		ref readonly Plane first_plane = ref CollectionsMarshal.AsSpan(mPlanes)[0];
		Vec3 best_normal = first_plane.GetNormal();
		float best_dist = MathF.Abs(first_plane.SignedDistance(inLocalSurfacePosition));

		// Find the face that has the shortest distance to the surface point
		for (size_t i = 1; i < (size_t)mFaces.Count; ++i)
		{
			ref readonly Plane plane = ref CollectionsMarshal.AsSpan(mPlanes)[(int)i];
			Vec3 plane_normal = plane.GetNormal();
			float dist = MathF.Abs(plane.SignedDistance(inLocalSurfacePosition));
			if (dist < best_dist)
			{
				best_dist = dist;
				best_normal = plane_normal;
			}
		}

		return best_normal;
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		JPH.Assert(inSubShapeID.IsEmpty(), "Invalid subshape ID");

		// Find the vertex that is closest, the face must contain that vertex
		// Port: the source indexes raw pointers; these are refs to the first element of each list's backing array (ListData<T>.DataRef: unchecked, no List<T> concurrency checks, no span bounds checks)
		ref Point points = ref ListData<Point>.DataRef(mPoints);
		ref Plane planes = ref ListData<Plane>.DataRef(mPlanes);
		ref uint16 face_idx = ref ListData<uint16>.DataRef(mFaceIdx);
		ref uint8 vertex_idx = ref ListData<uint8>.DataRef(mVertexIdx);
		ref Face faces = ref ListData<Face>.DataRef(mFaces);
		int num_points = mPoints.Count;

		Vec3 neg_support_direction = inScale * inDirection;
		// Port: the "if (dist < support_dist) { support_dist = dist; support_point = point; }" is a compare mask and two bitwise selects (the index is selected, the
		// point is read once afterwards). RyuJIT does not if-convert inside loops, so the plain if compiles to a data-dependent branch that mispredicts; the C++
		// compiler emits fcsel/csel. Same result, ties keep the first point.
		Vector128<float> support_dist = Vector128.Create(points.mPosition.Dot(neg_support_direction));
		Vector128<int> support_idx = Vector128<int>.Zero;
		Vector128<int> cur_idx = Vector128<int>.Zero;
		for (int p = 1; p < num_points; ++p)
		{
			cur_idx += Vector128<int>.One;
			Vector128<float> dist = Vector128.Create(Unsafe.Add(ref points, p).mPosition.Dot(neg_support_direction));
			Vector128<float> better = Vector128.LessThan(dist, support_dist);
			support_dist = Vector128.ConditionalSelect(better, dist, support_dist);
			support_idx = Vector128.ConditionalSelect(better.AsInt32(), cur_idx, support_idx);
		}
		ref Point support_point = ref Unsafe.Add(ref points, support_idx.ToScalar());

		// Select the most aligned face that contains the deepest vertex
		Vec3 inv_scale = inScale.Reciprocal();
		// Port: branch-free compare mask and selects, see above
		Vector128<float> best_dot = Vector128.Create(FLT_MAX);
		Vector128<int> best_face_idx_v = Vector128<int>.Zero;
		for (int f = support_point.mFirstFace, f_end = f + support_point.mNumFaces; f < f_end; ++f)
		{
			uint16 face = Unsafe.Add(ref face_idx, f);
			Vec3 plane_normal = inv_scale * Unsafe.Add(ref planes, face).GetNormal();
			Vector128<float> dot = Vector128.Create(plane_normal.Dot(inDirection) / plane_normal.Length());
			Vector128<float> better = Vector128.LessThan(dot, best_dot);
			best_dot = Vector128.ConditionalSelect(better, dot, best_dot);
			best_face_idx_v = Vector128.ConditionalSelect(better.AsInt32(), Vector128.Create((int)face), best_face_idx_v);
		}
		uint16 best_face_idx = (uint16)best_face_idx_v.ToScalar();

		// Get vertices
		ref Face best_face = ref Unsafe.Add(ref faces, best_face_idx);
		int first_vtx = best_face.mFirstVertex;
		int end_vtx = first_vtx + best_face.mNumVertices;

		// If we have more than 1/2 the capacity of outVertices worth of vertices, we start skipping vertices (note we can't fill the buffer completely since extra edges will be generated by clipping).
		// TODO: This really needs a better algorithm to determine which vertices are important!
		int max_vertices_to_return = (int)(outVertices.capacity() / 2);
		int delta_vtx = ((int)best_face.mNumVertices + max_vertices_to_return) / max_vertices_to_return;

		// Calculate transform with scale
		Mat44 transform = inCenterOfMassTransform.PreScaled(inScale);

		// Port: the vertices go straight into outVertices' storage; the count is written back once (push_back checks the capacity only in assert builds, and the span it indexes checks bounds)
		ref Vec3 out_first = ref outVertices.GetStorageReference();
		int out_count = (int)outVertices.size();
		if (ScaleHelpers.IsInsideOut(inScale))
		{
			// Flip winding of supporting face
			for (int v = end_vtx - 1; v >= first_vtx; v -= delta_vtx)
				Unsafe.Add(ref out_first, out_count++) = transform * Unsafe.Add(ref points, Unsafe.Add(ref vertex_idx, v)).mPosition;
		}
		else
		{
			// Normal winding of supporting face
			for (int v = first_vtx; v < end_vtx; v += delta_vtx)
				Unsafe.Add(ref out_first, out_count++) = transform * Unsafe.Add(ref points, Unsafe.Add(ref vertex_idx, v)).mPosition;
		}
		JPH.Assert((uint)out_count <= StaticArray<Vec3, Storage_32<Vec3>>.Capacity);
		outVertices.mSize = (uint)out_count;
	}

	// See ConvexShape::GetSupportFunction
	public override Support? GetSupportFunction(ESupportMode inMode, ref SupportBuffer inBuffer, Vec3Arg inScale)
	{
		// If there's no convex radius, we don't need to shrink the hull
		if (mConvexRadius == 0.0f)
		{
			if (ScaleHelpers.IsNotScaled(inScale))
				return inBuffer.Construct<HullWithConvex>().Init(this);
			else
				return inBuffer.Construct<HullWithConvexScaled>().Init(this, inScale);
		}

		switch (inMode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			if (ScaleHelpers.IsNotScaled(inScale))
				return inBuffer.Construct<HullWithConvex>().Init(this);
			else
				return inBuffer.Construct<HullWithConvexScaled>().Init(this, inScale);

		case ESupportMode.ExcludeConvexRadius:
			if (ScaleHelpers.IsNotScaled(inScale))
			{
				// Create support function
				HullNoConvex hull = inBuffer.Construct<HullNoConvex>().Init(mConvexRadius);
				ref StaticArray<Vec3, Storage_256<Vec3>> transformed_points = ref hull.GetPoints();
				JPH.Assert(mPoints.Count <= cMaxPointsInHull, "Not enough space, this should have been caught during shape creation!");

				// Port: spans over the lists, no List<T> indexer checks in the loop
				ReadOnlySpan<Plane> planes = CollectionsMarshal.AsSpan(mPlanes);
				ReadOnlySpan<uint16> face_idx = CollectionsMarshal.AsSpan(mFaceIdx);

				foreach (Point point in CollectionsMarshal.AsSpan(mPoints))
				{
					Vec3 new_point;

					ReadOnlySpan<uint16> first_face = face_idx.Slice(point.mFirstFace);
					if (point.mNumFacesForShrinking == 1)
					{
						// Simply shift back by the convex radius using our 1 plane
						new_point = point.mPosition - planes[first_face[0]].GetNormal() * mConvexRadius;
					}
					else
					{
						// Get first two planes and offset inwards by convex radius
						Plane p1 = planes[first_face[0]].Offset(-mConvexRadius);
						Plane p2 = planes[first_face[1]].Offset(-mConvexRadius);
						Plane p3;

						if (point.mNumFacesForShrinking == 3)
						{
							// Get third plane and offset inwards by convex radius
							p3 = planes[first_face[2]].Offset(-mConvexRadius);
						}
						else
						{
							// Third plane has normal perpendicular to the other two planes and goes through the vertex position
							JPH.Assert(point.mNumFacesForShrinking == 2);
							p3 = Plane.sFromPointAndNormal(point.mPosition, p1.GetNormal().Cross(p2.GetNormal()));
						}

						// Find intersection point between the three planes
						if (!Plane.sIntersectPlanes(p1, p2, p3, out new_point))
						{
							// Fallback: Just push point back using the first plane
							new_point = point.mPosition - p1.GetNormal() * mConvexRadius;
						}
					}

					// Add point
					transformed_points.push_back(new_point);
				}

				return hull;
			}
			else
			{
				// Calculate scaled convex radius
				float convex_radius = ScaleHelpers.ScaleConvexRadius(mConvexRadius, inScale);

				// Create new support function
				HullNoConvex hull = inBuffer.Construct<HullNoConvex>().Init(convex_radius);
				ref StaticArray<Vec3, Storage_256<Vec3>> transformed_points = ref hull.GetPoints();
				JPH.Assert(mPoints.Count <= cMaxPointsInHull, "Not enough space, this should have been caught during shape creation!");

				// Precalculate inverse scale
				Vec3 inv_scale = inScale.Reciprocal();

				foreach (Point point in CollectionsMarshal.AsSpan(mPoints))
				{
					// Calculate scaled position
					Vec3 pos = inScale * point.mPosition;

					// Transform normals for plane 1 with scale
					ReadOnlySpan<uint16> first_face = CollectionsMarshal.AsSpan(mFaceIdx).Slice(point.mFirstFace);
					Vec3 n1 = (inv_scale * mPlanes[first_face[0]].GetNormal()).Normalized();

					Vec3 new_point;

					if (point.mNumFacesForShrinking == 1)
					{
						// Simply shift back by the convex radius using our 1 plane
						new_point = pos - n1 * convex_radius;
					}
					else
					{
						// Transform normals for plane 2 with scale
						Vec3 n2 = (inv_scale * mPlanes[first_face[1]].GetNormal()).Normalized();

						// Get first two planes and offset inwards by convex radius
						Plane p1 = Plane.sFromPointAndNormal(pos, n1).Offset(-convex_radius);
						Plane p2 = Plane.sFromPointAndNormal(pos, n2).Offset(-convex_radius);
						Plane p3;

						if (point.mNumFacesForShrinking == 3)
						{
							// Transform last normal with scale
							Vec3 n3 = (inv_scale * mPlanes[first_face[2]].GetNormal()).Normalized();

							// Get third plane and offset inwards by convex radius
							p3 = Plane.sFromPointAndNormal(pos, n3).Offset(-convex_radius);
						}
						else
						{
							// Third plane has normal perpendicular to the other two planes and goes through the vertex position
							JPH.Assert(point.mNumFacesForShrinking == 2);
							p3 = Plane.sFromPointAndNormal(pos, n1.Cross(n2));
						}

						// Find intersection point between the three planes
						if (!Plane.sIntersectPlanes(p1, p2, p3, out new_point))
						{
							// Fallback: Just push point back using the first plane
							new_point = pos - n1 * convex_radius;
						}
					}

					// Add point
					transformed_points.push_back(new_point);
				}

				return hull;
			}
		}

		JPH.Assert(false);
		return null;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
		)
	{
		// Trivially calculate total volume
		Vec3 abs_scale = inScale.Abs();
		outTotalVolume = mVolume * abs_scale.GetX() * abs_scale.GetY() * abs_scale.GetZ();

		// Check if shape has been scaled inside out
		bool is_inside_out = ScaleHelpers.IsInsideOut(inScale);

		// Convert the points to world space and determine the distance to the surface
		int num_points = (int)mPoints.Count;
		PolyhedronSubmergedVolumeCalculator.Point[] buffer = new PolyhedronSubmergedVolumeCalculator.Point[num_points];
		// The calculator reads its points with a byte stride, so the positions are copied out of mPoints as a Vec3 array
		Vec3[] positions = new Vec3[num_points];
		for (int p = 0; p < num_points; ++p)
			positions[p] = mPoints[p].mPosition;
		PolyhedronSubmergedVolumeCalculator submerged_vol_calc = new PolyhedronSubmergedVolumeCalculator(inCenterOfMassTransform * Mat44.sScale(inScale), positions, Unsafe.SizeOf<Vec3>(), inSurface, buffer
#if JPH_DEBUG_RENDERER
			, inBaseOffset
#endif
			);

		if (submerged_vol_calc.AreAllAbove())
		{
			// We're above the water
			outSubmergedVolume = 0.0f;
			outCenterOfBuoyancy = Vec3.sZero();
		}
		else if (submerged_vol_calc.AreAllBelow())
		{
			// We're fully submerged
			outSubmergedVolume = outTotalVolume;
			outCenterOfBuoyancy = inCenterOfMassTransform.GetTranslation();
		}
		else
		{
			// Calculate submerged volume
			int reference_point_idx = submerged_vol_calc.GetReferencePointIdx();
			foreach (Face f in mFaces)
			{
				int first_vtx = f.mFirstVertex;
				int end_vtx = first_vtx + f.mNumVertices;

				// If any of the vertices of this face are the reference point, the volume will be zero so we can skip this face
				bool degenerate = false;
				for (int v = first_vtx; v < end_vtx; ++v)
					if (mVertexIdx[v] == reference_point_idx)
					{
						degenerate = true;
						break;
					}
				if (degenerate)
					continue;

				// Triangulate the face
				int i1 = mVertexIdx[first_vtx];
				if (is_inside_out)
				{
					// Reverse winding
					for (int v = first_vtx + 2; v < end_vtx; ++v)
					{
						int i2 = mVertexIdx[v - 1];
						int i3 = mVertexIdx[v];
						submerged_vol_calc.AddFace(i1, i3, i2);
					}
				}
				else
				{
					// Normal winding
					for (int v = first_vtx + 2; v < end_vtx; ++v)
					{
						int i2 = mVertexIdx[v - 1];
						int i3 = mVertexIdx[v];
						submerged_vol_calc.AddFace(i1, i2, i3);
					}
				}
			}

			// Get the results
			submerged_vol_calc.GetResult(out outSubmergedVolume, out outCenterOfBuoyancy);
		}

#if JPH_DEBUG_RENDERER
		// Draw center of buoyancy
		if (sDrawSubmergedVolumes)
			DebugRenderer.sInstance.DrawWireSphere(inBaseOffset + outCenterOfBuoyancy, 0.05f, Color.sRed, 1);
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		if (mGeometry == null)
		{
			List<DebugRenderer.Triangle> triangles = new List<DebugRenderer.Triangle>();
			foreach (Face f in mFaces)
			{
				int first_vtx = f.mFirstVertex;
				int end_vtx = first_vtx + f.mNumVertices;

				// Draw first triangle of polygon
				Vec3 v0 = mPoints[mVertexIdx[first_vtx]].mPosition;
				Vec3 v1 = mPoints[mVertexIdx[first_vtx + 1]].mPosition;
				Vec3 v2 = mPoints[mVertexIdx[first_vtx + 2]].mPosition;
				Vec3 uv_direction = (v1 - v0).Normalized();
				triangles.Add(new DebugRenderer.Triangle(v0, v1, v2, Color.sWhite, v0, uv_direction));

				// Draw any other triangles in this polygon
				for (int v = first_vtx + 3; v < end_vtx; ++v)
					triangles.Add(new DebugRenderer.Triangle(v0, mPoints[mVertexIdx[v - 1]].mPosition, mPoints[mVertexIdx[v]].mPosition, Color.sWhite, v0, uv_direction));
			}
			mGeometry = new DebugRenderer.Geometry(inRenderer.CreateTriangleBatch(triangles), GetLocalBounds());
		}

		// Test if the shape is scaled inside out
		DebugRenderer.ECullMode cull_mode = ScaleHelpers.IsInsideOut(inScale) ? DebugRenderer.ECullMode.CullFrontFace : DebugRenderer.ECullMode.CullBackFace;

		// Determine the draw mode
		DebugRenderer.EDrawMode draw_mode = inDrawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;

		// Draw the geometry
		Color color = inUseMaterialColors ? GetMaterial().GetDebugColor() : inColor;
		RMat44 transform = inCenterOfMassTransform.PreScaled(inScale);
		inRenderer.DrawGeometry(transform, color, mGeometry, cull_mode, DebugRenderer.ECastShadow.On, draw_mode);

		// Draw the outline if requested
		if (sDrawFaceOutlines)
			foreach (Face f in mFaces)
			{
				int first_vtx = f.mFirstVertex;
				int end_vtx = first_vtx + f.mNumVertices;

				// Draw edges of face
				inRenderer.DrawLine(transform * mPoints[mVertexIdx[end_vtx - 1]].mPosition, transform * mPoints[mVertexIdx[first_vtx]].mPosition, Color.sGrey);
				for (int v = first_vtx + 1; v < end_vtx; ++v)
					inRenderer.DrawLine(transform * mPoints[mVertexIdx[v - 1]].mPosition, transform * mPoints[mVertexIdx[v]].mPosition, Color.sGrey);
			}
	}

	/// <summary>Debugging helper draw function that draws how all points are moved when a shape is shrunk by the convex radius</summary>
	public void DrawShrunkShape(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale)
	{
		// Get the shrunk points
		SupportBuffer buffer = new SupportBuffer();
		HullNoConvex? support = mConvexRadius > 0.0f ? (HullNoConvex)GetSupportFunction(ESupportMode.ExcludeConvexRadius, ref buffer, inScale) : null;

		RMat44 transform = inCenterOfMassTransform * Mat44.sScale(inScale);

		for (int p = 0; p < (int)mPoints.Count; ++p)
		{
			ref readonly Point point = ref CollectionsMarshal.AsSpan(mPoints)[p];
			RVec3 position = transform * point.mPosition;
			RVec3 shrunk_point = support != null ? transform * support.GetPoints()[p] : position;

			// Draw difference between shrunk position and position
			inRenderer.DrawLine(position, shrunk_point, Color.sGreen);

			// Draw face normals that are contributing
			ReadOnlySpan<uint16> first_face = CollectionsMarshal.AsSpan(mFaceIdx).Slice(point.mFirstFace);
			for (int i = 0; i < point.mNumFacesForShrinking; ++i)
				inRenderer.DrawLine(position, position + 0.1f * mPlanes[first_face[i]].GetNormal(), Color.sYellow);

			// Draw point index
			inRenderer.DrawText3D(position, ConvertToString(p), Color.sWhite, 0.1f);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		// Determine if ray hits the shape
		float min_fraction, max_fraction;
		if (CastRayHelper(inRay, out min_fraction, out max_fraction)
			&& min_fraction < ioHit.mFraction) // Check if this is a closer hit
		{
			// Better hit than the current hit
			ioHit.mFraction = min_fraction;
			ioHit.mSubShapeID2 = inSubShapeIDCreator.GetID();
			return true;
		}
		return false;
	}

	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		inShapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Determine if ray hits the shape
		float min_fraction, max_fraction;
		if (CastRayHelper(inRay, out min_fraction, out max_fraction)
			&& min_fraction < ioCollector.GetEarlyOutFraction()) // Check if this is closer than the early out fraction
		{
			// Better hit than the current hit
			RayCastResult hit = new RayCastResult();
			hit.mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext());
			hit.mSubShapeID2 = inSubShapeIDCreator.GetID();

			// Check front side hit
			if (inRayCastSettings.mTreatConvexAsSolid || min_fraction > 0.0f)
			{
				hit.mFraction = min_fraction;
				ioCollector.AddHit(hit);
			}

			// Check back side hit
			if (inRayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
				&& max_fraction < ioCollector.GetEarlyOutFraction())
			{
				hit.mFraction = max_fraction;
				ioCollector.AddHit(hit);
			}
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		inShapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		// Check if point is behind all planes
		foreach (Plane p in mPlanes)
			if (p.SignedDistance(inPoint) > 0.0f)
				return;

		// Point is inside
		ioCollector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(ioCollector.GetContext()), mSubShapeID2 = inSubShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		Mat44 inverse_transform = inCenterOfMassTransform.InversedRotationTranslation();

		Vec3 inv_scale = inScale.Reciprocal();
		bool is_not_scaled = ScaleHelpers.IsNotScaled(inScale);
		float scale_flip = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + (int)inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 local_pos = inverse_transform * v.GetPosition();

				// Find most facing plane
				float max_distance = -FLT_MAX;
				Vec3 max_plane_normal = Vec3.sZero();
				uint max_plane_idx = 0;
				if (is_not_scaled)
				{
					// Without scale, it is trivial to calculate the distance to the hull
					Span<Plane> planes = CollectionsMarshal.AsSpan(mPlanes);
					foreach (ref Plane p in planes)
					{
						float distance = p.SignedDistance(local_pos);
						if (distance > max_distance)
						{
							max_distance = distance;
							max_plane_normal = p.GetNormal();
							max_plane_idx = (uint)(Unsafe.ByteOffset(ref planes[0], ref p) / Unsafe.SizeOf<Plane>());
						}
					}
				}
				else
				{
					// When there's scale we need to calculate the planes first
					for (uint i = 0; i < (uint)mPlanes.Count; ++i)
					{
						// Calculate plane normal and point by scaling the original plane
						Vec3 plane_normal = (inv_scale * mPlanes[(int)i].GetNormal()).Normalized();
						Vec3 plane_point = inScale * mPoints[mVertexIdx[mFaces[(int)i].mFirstVertex]].mPosition;

						float distance = plane_normal.Dot(local_pos - plane_point);
						if (distance > max_distance)
						{
							max_distance = distance;
							max_plane_normal = plane_normal;
							max_plane_idx = i;
						}
					}
				}

				// Project point onto that plane, in local space to the vertex
				Vec3 closest_point = -max_distance * max_plane_normal;

				// Check edges if we're outside the hull (when inside we know the closest face is also the closest point to the surface)
				bool is_outside = max_distance > 0.0f;
				if (is_outside)
				{
					// Loop over edges
					float closest_point_dist_sq = FLT_MAX;
					ref readonly Face face = ref CollectionsMarshal.AsSpan(mFaces)[(int)max_plane_idx];
					for (int v_start = face.mFirstVertex, v1 = v_start, v_end = v_start + face.mNumVertices; v1 < v_end; ++v1)
					{
						// Find second point
						int v2 = v1 + 1;
						if (v2 == v_end)
							v2 = v_start;

						// Get edge points
						Vec3 p1 = inScale * mPoints[mVertexIdx[v1]].mPosition;
						Vec3 p2 = inScale * mPoints[mVertexIdx[v2]].mPosition;

						// Check if the position is outside the edge (if not, the face will be closer)
						Vec3 edge_normal = (p2 - p1).Cross(max_plane_normal);
						if (scale_flip * edge_normal.Dot(local_pos - p1) > 0.0f)
						{
							// Get closest point on edge
							uint32 set;
							Vec3 closest = ClosestPoint.GetClosestPointOnLine(p1 - local_pos, p2 - local_pos, out set);
							float distance_sq = closest.LengthSq();
							if (distance_sq < closest_point_dist_sq)
							{
								closest_point_dist_sq = distance_sq;
								closest_point = closest;
							}
						}
					}
				}

				// Check if this is the largest penetration
				Vec3 normal = -closest_point;
				float normal_length = normal.Length();
				float penetration = normal_length;
				if (is_outside)
					penetration = -penetration;
				else
					normal = -normal;
				if (v.UpdatePenetration(penetration))
				{
					// Calculate contact plane
					normal = normal_length > 1.0e-12f ? normal / normal_length : max_plane_normal;
					Plane plane = Plane.sFromPointAndNormal(local_pos + closest_point, normal);

					// Store collision
					v.SetCollision(plane.GetTransformed(inCenterOfMassTransform), inCollidingShapeIndex);
				}
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// static_assert(sizeof(CHSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH_ASSERT(IsAligned(&ioContext, alignof(CHSGetTrianglesContext)));

		ioContext.mData = new CHSGetTrianglesContext(Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(inScale), ScaleHelpers.IsInsideOut(inScale));
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 12, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		ref CHSGetTrianglesContext context = ref Unsafe.Unbox<CHSGetTrianglesContext>(ioContext.mData);

		int outTriangleVerticesIdx = 0;
		int total_num_triangles = 0;
		for (; context.mCurrentFace < (size_t)mFaces.Count && inMaxTrianglesRequested > 0; ++context.mCurrentFace)
		{
			ref readonly Face f = ref CollectionsMarshal.AsSpan(mFaces)[(int)context.mCurrentFace];

			// Determine how many triangles there are left in this face
			int num_triangles_in_face = (int)((size_t)(f.mNumVertices - 2) - context.mCurrentTriangle);

			// Determine how many we're going to write
			int num_triangles = min(num_triangles_in_face, inMaxTrianglesRequested);
			JPH.Assert(num_triangles > 0);
			total_num_triangles += num_triangles;

			// Get first vertex of polygon, this vertex will be shared by all triangles
			int first_vtx = f.mFirstVertex;
			Vec3 v0 = context.mTransform * mPoints[mVertexIdx[first_vtx]].mPosition;

			// Go to the first vertex of the triangle that we need to write next
			first_vtx += 1 + (int)context.mCurrentTriangle;
			int end_vtx = first_vtx + num_triangles;

			if (context.mIsInsideOut)
			{
				// Store triangles in this polygon flipped
				for (int v = first_vtx; v < end_vtx; ++v)
				{
					v0.StoreFloat3(out outTriangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * mPoints[mVertexIdx[v + 1]].mPosition).StoreFloat3(out outTriangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * mPoints[mVertexIdx[v]].mPosition).StoreFloat3(out outTriangleVertices[outTriangleVerticesIdx++]);
				}
			}
			else
			{
				// Store triangles in this polygon
				for (int v = first_vtx; v < end_vtx; ++v)
				{
					v0.StoreFloat3(out outTriangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * mPoints[mVertexIdx[v]].mPosition).StoreFloat3(out outTriangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * mPoints[mVertexIdx[v + 1]].mPosition).StoreFloat3(out outTriangleVertices[outTriangleVerticesIdx++]);
				}
			}

			// Check if we could write less than we needed, if so we need to remember where to start next time and return the buffer
			if (num_triangles < num_triangles_in_face)
			{
				context.mCurrentTriangle += (size_t)num_triangles;
				break;
			}

			// Next face is going to start at the first triangle again
			context.mCurrentTriangle = 0;

			// Update the remaining budget, and if we ran out then abort
			inMaxTrianglesRequested -= num_triangles;
			JPH.Assert(inMaxTrianglesRequested >= 0);
		}

		// Store materials
		if (!outMaterials.IsEmpty)
		{
			PhysicsMaterial material = GetMaterial();
			for (int m = 0, m_end = total_num_triangles; m < m_end; ++m)
				outMaterials[m] = material;
		}

		return total_num_triangles;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		inStream.Write(mCenterOfMass);
		inStream.Write(mInertia);
		inStream.Write(mLocalBounds.mMin);
		inStream.Write(mLocalBounds.mMax);
		inStream.Write(mPoints);
		inStream.Write(mFaces);
		inStream.Write(mPlanes);
		inStream.Write(mVertexIdx);
		inStream.Write(mFaceIdx);
		inStream.Write(mConvexRadius);
		inStream.Write(mVolume);
		inStream.Write(mInnerRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats()
	{
		// Count number of triangles
		uint triangle_count = 0;
		foreach (Face f in mFaces)
			triangle_count += (uint)(f.mNumVertices - 2);

		return new Stats(
			(size_t)Unsafe.SizeOf<ConvexHullShape>()
				+ (size_t)mPoints.Count * (size_t)Unsafe.SizeOf<Point>()
				+ (size_t)mFaces.Count * (size_t)Unsafe.SizeOf<Face>()
				+ (size_t)mPlanes.Count * (size_t)Unsafe.SizeOf<Plane>()
				+ (size_t)mVertexIdx.Count * 1
				+ (size_t)mFaceIdx.Count * 2,
			triangle_count);
	}

	// See Shape::GetVolume
	public override float GetVolume() { return mVolume; }

	/// <summary>Get the convex radius of this convex hull</summary>
	public float GetConvexRadius() { return mConvexRadius; }

	/// <summary>Get the planes of this convex hull</summary>
	public List<Plane> GetPlanes() { return mPlanes; }

	/// <summary>Get the number of vertices in this convex hull</summary>
	public uint GetNumPoints() { return (uint)mPoints.Count; }

	/// <summary>Get a vertex of this convex hull relative to the center of mass</summary>
	public Vec3 GetPoint(uint inIndex) { return mPoints[(int)inIndex].mPosition; }

	/// <summary>Get the number of faces in this convex hull</summary>
	public uint GetNumFaces() { return (uint)mFaces.Count; }

	/// <summary>Get the number of vertices in a face</summary>
	public uint GetNumVerticesInFace(uint inFaceIndex) { return mFaces[(int)inFaceIndex].mNumVertices; }

	/// <summary>Get the vertices indices of a face
	/// @param inFaceIndex Index of the face.
	/// @param inMaxVertices Maximum number of vertices to return.
	/// @param outVertices Array of vertices indices, must be at least inMaxVertices in size, the vertices are returned in counter clockwise order and the positions can be obtained using GetPoint(index).
	/// @return Number of vertices in face, if this is bigger than inMaxVertices, not all vertices were retrieved.</summary>
	public uint GetFaceVertices(uint inFaceIndex, uint inMaxVertices, Span<uint> outVertices)
	{
		ref readonly Face face = ref CollectionsMarshal.AsSpan(mFaces)[(int)inFaceIndex];
		ReadOnlySpan<uint8> first_vertex = CollectionsMarshal.AsSpan(mVertexIdx).Slice(face.mFirstVertex);
		uint num_vertices = min<uint>(face.mNumVertices, inMaxVertices);
		for (uint i = 0; i < num_vertices; ++i)
			outVertices[(int)i] = first_vertex[(int)i];
		return face.mNumVertices;
	}

	// Register shape functions with the registry
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.ConvexHull);
		f.mConstruct = () => new ConvexHullShape();
		f.mColor = Color.sGreen;
	}

#if JPH_DEBUG_RENDERER
	/// <summary>Draw the outlines of the faces of the convex hull when drawing the shape</summary>
	public static bool sDrawFaceOutlines = false;
#endif // JPH_DEBUG_RENDERER

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		inStream.Read(ref mCenterOfMass);
		inStream.Read(ref mInertia);
		inStream.Read(ref mLocalBounds.mMin);
		inStream.Read(ref mLocalBounds.mMax);
		inStream.Read(ref mPoints);
		inStream.Read(ref mFaces);
		inStream.Read(ref mPlanes);
		inStream.Read(ref mVertexIdx);
		inStream.Read(ref mFaceIdx);
		inStream.Read(ref mConvexRadius);
		inStream.Read(ref mVolume);
		inStream.Read(ref mInnerRadius);
	}

	/// <summary>Helper function that returns the min and max fraction along the ray that hits the convex hull. Returns false if there is no hit.</summary>
	private bool CastRayHelper(in RayCast inRay, out float outMinFraction, out float outMaxFraction)
	{
		outMinFraction = default;
		outMaxFraction = default;

		if (mFaces.Count == 2)
		{
			// If we have only 2 faces, we're a flat convex hull and we need to test edges instead of planes

			// Check if plane is parallel to ray
			ref readonly Plane p = ref CollectionsMarshal.AsSpan(mPlanes)[0];
			Vec3 plane_normal = p.GetNormal();
			float direction_projection = inRay.mDirection.Dot(plane_normal);
			if (MathF.Abs(direction_projection) >= 1.0e-12f)
			{
				// Calculate intersection point
				float distance_to_plane = inRay.mOrigin.Dot(plane_normal) + p.GetConstant();
				float fraction = -distance_to_plane / direction_projection;
				if (fraction < 0.0f || fraction > 1.0f)
				{
					// Does not hit plane, no hit
					outMinFraction = 0.0f;
					outMaxFraction = 1.0f + FLT_EPSILON;
					return false;
				}
				Vec3 intersection_point = inRay.mOrigin + fraction * inRay.mDirection;

				// Test all edges to see if point is inside polygon
				ref readonly Face f = ref CollectionsMarshal.AsSpan(mFaces)[0];
				int first_vtx = f.mFirstVertex;
				int end_vtx = first_vtx + f.mNumVertices;
				Vec3 p1 = mPoints[mVertexIdx[end_vtx]].mPosition;
				for (int v = first_vtx; v < end_vtx; ++v)
				{
					Vec3 p2 = mPoints[mVertexIdx[v]].mPosition;
					if ((p2 - p1).Cross(intersection_point - p1).Dot(plane_normal) < 0.0f)
					{
						// Outside polygon, no hit
						outMinFraction = 0.0f;
						outMaxFraction = 1.0f + FLT_EPSILON;
						return false;
					}
					p1 = p2;
				}

				// Inside polygon, a hit
				outMinFraction = fraction;
				outMaxFraction = fraction;
				return true;
			}
			else
			{
				// Parallel ray doesn't hit
				outMinFraction = 0.0f;
				outMaxFraction = 1.0f + FLT_EPSILON;
				return false;
			}
		}
		else
		{
			// Clip ray against all planes
			int fractions_set = 0;
			bool all_inside = true;
			float min_fraction = 0.0f, max_fraction = 1.0f + FLT_EPSILON;
			foreach (Plane p in mPlanes)
			{
				// Check if the ray origin is behind this plane
				Vec3 plane_normal = p.GetNormal();
				float distance_to_plane = inRay.mOrigin.Dot(plane_normal) + p.GetConstant();
				bool is_outside = distance_to_plane > 0.0f;
				all_inside &= !is_outside;

				// Check if plane is parallel to ray
				float direction_projection = inRay.mDirection.Dot(plane_normal);
				if (MathF.Abs(direction_projection) >= 1.0e-12f)
				{
					// Get intersection fraction between ray and plane
					float fraction = -distance_to_plane / direction_projection;

					// Update interval of ray that is inside the hull
					if (direction_projection < 0.0f)
					{
						min_fraction = max(fraction, min_fraction);
						fractions_set |= 1;
					}
					else
					{
						max_fraction = min(fraction, max_fraction);
						fractions_set |= 2;
					}
				}
				else if (is_outside)
					return false; // Outside the plane and parallel, no hit!
			}

			// Test if both min and max have been set
			if (fractions_set == 3)
			{
				// Output fractions
				outMinFraction = min_fraction;
				outMaxFraction = max_fraction;

				// Test if the infinite ray intersects with the hull (the length will be checked later)
				return min_fraction <= max_fraction && max_fraction >= 0.0f;
			}
			else
			{
				// Degenerate case, either the ray is parallel to all planes or the ray has zero length
				outMinFraction = 0.0f;
				outMaxFraction = 1.0f + FLT_EPSILON;

				// Return if the origin is inside the hull
				return all_inside;
			}
		}
	}

	/// <summary>Class for GetTrianglesStart/Next</summary>
	private struct CHSGetTrianglesContext
	{
		public CHSGetTrianglesContext()
		{
		}

		public CHSGetTrianglesContext(Mat44Arg inTransform, bool inIsInsideOut)
		{
			mTransform = inTransform;
			mIsInsideOut = inIsInsideOut;
		}

		public Mat44 mTransform;
		public bool mIsInsideOut;
		public size_t mCurrentFace = 0;
		public size_t mCurrentTriangle = 0;
	}

	/// <summary>Classes for GetSupportFunction</summary>
	private sealed class HullNoConvex : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public HullNoConvex Init(float inConvexRadius)
		{
			// The C++ constructor default-constructs mPoints (empty); the reused object is reset to that state
			mPoints.clear();
			mConvexRadius = inConvexRadius;
			// static_assert(sizeof(HullNoConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH_ASSERT(IsAligned(this, alignof(HullNoConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			// Find the point with the highest projection on inDirection
			// Port: the "if (dot > best_dot) { best_dot = dot; best_point = point; }" is a compare mask and two bitwise selects. RyuJIT does not
			// if-convert inside loops, so the plain if compiles to a data-dependent branch (the C++ compiler emits fcsel). Same result, ties keep the first point.
			Vector128<float> best_dot = Vector128.Create(-FLT_MAX);
			Vector128<float> best_point = Vector128<float>.Zero;

			foreach (Vec3 point in mPoints.AsSpan())
			{
				// Check if its support is bigger than the current max
				Vector128<float> dot = Vector128.Create(point.Dot(inDirection));
				Vector128<float> better = Vector128.GreaterThan(dot, best_dot);
				best_dot = Vector128.ConditionalSelect(better, dot, best_dot);
				best_point = Vector128.ConditionalSelect(better, point.mValue, best_point);
			}

			return best_point;
		}

		public override float GetConvexRadius()
		{
			return mConvexRadius;
		}

		// using PointsArray = StaticArray<Vec3, cMaxPointsInHull>;

		public ref StaticArray<Vec3, Storage_256<Vec3>> GetPoints()
		{
			return ref mPoints;
		}

		// const PointsArray &		GetPoints() const
		// {
		// 	return mPoints;
		// }

		private float mConvexRadius;
		// Perf: no initializer. The memory of a new object is zero, which is the empty state (size 0) the C++ default constructor gives;
		// `= new StaticArray<Vec3, Storage_256<Vec3>>()` would build a 4 KB temporary and copy it into the field.
		private StaticArray<Vec3, Storage_256<Vec3>> mPoints;
	}

	private sealed class HullWithConvex : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public HullWithConvex Init(ConvexHullShape inShape)
		{
			mShape = inShape;
			// static_assert(sizeof(HullWithConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH_ASSERT(IsAligned(this, alignof(HullWithConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			// Find the point with the highest projection on inDirection
			// Port: branch-free compare mask and selects, see HullNoConvex
			Vector128<float> best_dot = Vector128.Create(-FLT_MAX);
			Vector128<float> best_point = Vector128<float>.Zero;

			foreach (Point point in CollectionsMarshal.AsSpan(mShape.mPoints))
			{
				// Check if its support is bigger than the current max
				Vector128<float> dot = Vector128.Create(point.mPosition.Dot(inDirection));
				Vector128<float> better = Vector128.GreaterThan(dot, best_dot);
				best_dot = Vector128.ConditionalSelect(better, dot, best_dot);
				best_point = Vector128.ConditionalSelect(better, point.mPosition.mValue, best_point);
			}

			return best_point;
		}

		public override float GetConvexRadius()
		{
			return 0.0f;
		}

		private ConvexHullShape mShape;
	}

	private sealed class HullWithConvexScaled : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public HullWithConvexScaled Init(ConvexHullShape inShape, Vec3Arg inScale)
		{
			mShape = inShape;
			mScale = inScale;
			// static_assert(sizeof(HullWithConvexScaled) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH_ASSERT(IsAligned(this, alignof(HullWithConvexScaled)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg inDirection)
		{
			// Find the point with the highest projection on inDirection
			// Port: branch-free compare mask and selects, see HullNoConvex
			Vector128<float> best_dot = Vector128.Create(-FLT_MAX);
			Vector128<float> best_point = Vector128<float>.Zero;

			foreach (Point point in CollectionsMarshal.AsSpan(mShape.mPoints))
			{
				// Calculate scaled position
				Vec3 pos = mScale * point.mPosition;

				// Check if its support is bigger than the current max
				Vector128<float> dot = Vector128.Create(pos.Dot(inDirection));
				Vector128<float> better = Vector128.GreaterThan(dot, best_dot);
				best_dot = Vector128.ConditionalSelect(better, dot, best_dot);
				best_point = Vector128.ConditionalSelect(better, pos.mValue, best_point);
			}

			return best_point;
		}

		public override float GetConvexRadius()
		{
			return 0.0f;
		}

		private ConvexHullShape mShape;
		private Vec3 mScale;
	}

	private struct Face
	{
		public Face()
		{
		}

		/// <summary>First index in mVertexIdx to use</summary>
		public uint16 mFirstVertex;

		/// <summary>Number of vertices in the mVertexIdx to use</summary>
		public uint16 mNumVertices = 0;
	}

	// static_assert(sizeof(Face) == 4, "Unexpected size");
	// static_assert(alignof(Face) == 2, "Unexpected alignment");

	private struct Point
	{
		public Point()
		{
		}

		/// <summary>Position of vertex</summary>
		public Vec3 mPosition;

		/// <summary>First face in mFaceIdx to use</summary>
		public int mFirstFace = 0;

		/// <summary>Number of faces in mFaceIdx to use for shrinking the hull by convex radius</summary>
		public int mNumFacesForShrinking = 0;

		/// <summary>Number of faces in mFaceIdx that connect to this vertex</summary>
		public int mNumFaces = 0;

		/// <summary>Unused, set to zero so SaveBinaryState doesn't write uninitialized memory</summary>
		public int mUnused = 0;
	}

	// static_assert(sizeof(Point) == 32, "Unexpected size");
	// static_assert(alignof(Point) == JPH_VECTOR_ALIGNMENT, "Unexpected alignment");

	/// <summary>Center of mass of this convex hull</summary>
	private Vec3 mCenterOfMass;

	/// <summary>Inertia matrix assuming density is 1 (needs to be multiplied by density)</summary>
	private Mat44 mInertia;

	/// <summary>Local bounding box for the convex hull</summary>
	private AABox mLocalBounds = new AABox();

	/// <summary>Points on the convex hull surface</summary>
	private List<Point> mPoints = [];

	/// <summary>Faces of the convex hull surface</summary>
	private List<Face> mFaces = [];

	/// <summary>Planes for the faces (1-on-1 with mFaces array, separate because they need to be 16 byte aligned)</summary>
	private List<Plane> mPlanes = [];

	/// <summary>A list of vertex indices (indexing in mPoints) for each of the faces</summary>
	private List<uint8> mVertexIdx = [];

	/// <summary>A list of face indices (indexing in mFaces) for each of the points</summary>
	private List<uint16> mFaceIdx = [];

	/// <summary>Convex radius</summary>
	private float mConvexRadius = 0.0f;

	/// <summary>Total volume of the convex hull</summary>
	private float mVolume;

	/// <summary>Radius of the biggest sphere that fits entirely in the convex hull</summary>
	private float mInnerRadius = FLT_MAX;

#if JPH_DEBUG_RENDERER
	private DebugRenderer.Geometry? mGeometry;
#endif // JPH_DEBUG_RENDERER
}

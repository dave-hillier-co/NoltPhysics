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
	public ConvexHullShapeSettings(ReadOnlySpan<Vec3> points, float maxConvexRadius = cDefaultConvexRadius, PhysicsMaterial? material = null) : base(material)
	{
		mPoints.AddRange(points);
		mMaxConvexRadius = maxConvexRadius;
	}

	public ConvexHullShapeSettings(List<Vec3> points, float convexRadius = cDefaultConvexRadius, PhysicsMaterial? material = null) : base(material)
	{
		mPoints = new List<Vec3>(points);
		mMaxConvexRadius = convexRadius;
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
	private static T min<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> => (b < a ? b : a);
	private static T max<T>(T a, T b) where T : System.Numerics.IComparisonOperators<T, T, bool> => (a < b ? b : a);

	/// <summary>Maximum amount of points supported in a convex hull. Note that while constructing a hull, interior points are discarded so you can provide more points.
	/// The ConvexHullShapeSettings::Create function will return an error when too many points are provided.</summary>
	public const int cMaxPointsInHull = 256;

	/// <summary>Constructor</summary>
	public ConvexHullShape() : base(EShapeSubType.ConvexHull)
	{
	}

	public ConvexHullShape(ConvexHullShapeSettings settings, ref Result<Shape> outResult) : base(EShapeSubType.ConvexHull, settings, out outResult)
	{
		_convexRadius = settings.mMaxConvexRadius;

		// using BuilderFace = ConvexHullBuilder::Face;
		// using Edge = ConvexHullBuilder::Edge;
		// using Faces = Array<BuilderFace *>;

		// Check convex radius
		if (_convexRadius < 0.0f)
		{
			outResult.SetError("Invalid convex radius");
			return;
		}

		// Build convex hull
		string? error = null;
		ConvexHullBuilder builder = new(settings.mPoints);
		ConvexHullBuilder.EResult result = builder.Initialize(cMaxPointsInHull, settings.mHullTolerance, out error);
		if (result != ConvexHullBuilder.EResult.Success && result != ConvexHullBuilder.EResult.MaxVerticesReached)
		{
			outResult.SetError(error);
			return;
		}
		List<ConvexHullBuilder.Face> builderFaces = builder.GetFaces();

		// Check the consistency of the resulting hull if we fully built it
		if (result == ConvexHullBuilder.EResult.Success)
		{
			ConvexHullBuilder.Face maxErrorFace;
			float maxErrorDistance, coplanarDistance;
			int maxErrorIdx;
			builder.DetermineMaxError(out maxErrorFace, out maxErrorDistance, out maxErrorIdx, out coplanarDistance);
			if (maxErrorDistance > 4.0f * max(coplanarDistance, settings.mHullTolerance)) // Coplanar distance could be bigger than the allowed tolerance if the points are far apart
			{
				outResult.SetError($"Hull building failed, point {maxErrorIdx} had an error of {FormatG((double)maxErrorDistance, 6)} (relative to tolerance: {FormatG((double)(maxErrorDistance / settings.mHullTolerance), 6)})");
				return;
			}
		}

		// Calculate center of mass and volume
		builder.GetCenterOfMassAndVolume(out _centerOfMass, out _volume);

		// Calculate covariance matrix
		// See:
		// - Why the inertia tensor is the inertia tensor - Jonathan Blow (http://number-none.com/blow/inertia/deriving_i.html)
		// - How to find the inertia tensor (or other mass properties) of a 3D solid body represented by a triangle mesh (Draft) - Jonathan Blow, Atman J Binstock (http://number-none.com/blow/inertia/bb_inertia.doc)
		Mat44 covarianceCanonical = new(new Vec4(1.0f / 60.0f, 1.0f / 120.0f, 1.0f / 120.0f, 0), new Vec4(1.0f / 120.0f, 1.0f / 60.0f, 1.0f / 120.0f, 0), new Vec4(1.0f / 120.0f, 1.0f / 120.0f, 1.0f / 60.0f, 0), new Vec4(0, 0, 0, 1));
		Mat44 covarianceMatrix = Mat44.sZero();
		foreach (ConvexHullBuilder.Face f in builderFaces)
		{
			// Fourth point of the tetrahedron is at the center of mass, we subtract it from the other points so we get a tetrahedron with one vertex at zero
			// The first point on the face will be used to form a triangle fan
			ConvexHullBuilder.Edge e = f.mFirstEdge;
			Vec3 v1 = settings.mPoints[e.mStartIdx] - _centerOfMass;

			// Get the 2nd point
			e = e.mNextEdge;
			Vec3 v2 = settings.mPoints[e.mStartIdx] - _centerOfMass;

			// Loop over the triangle fan
			for (e = e.mNextEdge; e != f.mFirstEdge; e = e.mNextEdge)
			{
				Vec3 v3 = settings.mPoints[e.mStartIdx] - _centerOfMass;

				// Affine transform that transforms a unit tetrahedron (with vertices (0, 0, 0), (1, 0, 0), (0, 1, 0) and (0, 0, 1) to this tetrahedron
				Mat44 a = new(new Vec4(v1, 0), new Vec4(v2, 0), new Vec4(v3, 0), new Vec4(0, 0, 0, 1));

				// Calculate covariance matrix for this tetrahedron
				float detA = a.GetDeterminant3x3();
				Mat44 c = detA * (a * covarianceCanonical * a.Transposed());

				// Add it
				covarianceMatrix += c;

				// Prepare for next triangle
				v2 = v3;
			}
		}

		// Calculate inertia matrix assuming density is 1, note that element (3, 3) is garbage
		_inertia = Mat44.sIdentity() * (covarianceMatrix[0, 0] + covarianceMatrix[1, 1] + covarianceMatrix[2, 2]) - covarianceMatrix;

		// Convert polygons from the builder to our internal representation
		// using VtxMap = UnorderedMap<int, uint8>;
		UnorderedMap<int, uint8> vertexMap = new();
		vertexMap.reserve((uint32)settings.mPoints.Count);
		foreach (ConvexHullBuilder.Face builderFace in builderFaces)
		{
			// Determine where the vertices go
			JPH.Assert(_vertexIdx.Count <= 0xFFFF);
			uint16 firstVertex = (uint16)_vertexIdx.Count;
			uint16 numVertices = 0;

			// Loop over vertices in face
			ConvexHullBuilder.Edge edge = builderFace.mFirstEdge;
			do
			{
				// Remap to new index, not all points in the original input set are required to form the hull
				uint8 newIdx;
				int originalIdx = edge.mStartIdx;
				UnorderedMap<int, uint8>.iterator m = vertexMap.find(originalIdx);
				if (m != vertexMap.end())
				{
					// Found, reuse
					newIdx = m.GetValue().Item2;
				}
				else
				{
					// This is a new point
					// Make relative to center of mass
					Vec3 p = settings.mPoints[originalIdx] - _centerOfMass;

					// Update local bounds
					_localBounds.Encapsulate(p);

					// Add to point list
					JPH.Assert(_points.Count <= 0xff);
					newIdx = (uint8)_points.Count;
					_points.Add(new Point { mPosition = p });
					vertexMap[originalIdx] = newIdx;
				}

				// Append to vertex list
				JPH.Assert(_vertexIdx.Count < 0xffff);
				_vertexIdx.Add(newIdx);
				numVertices++;

				edge = edge.mNextEdge;
			} while (edge != builderFace.mFirstEdge);

			// We're storing face indices as uint16 and are using 0xffff as marker for an invalid face index.
			// Note that due to Euler's characteristic (V - E + F = 2), we can never reach this as V (cMaxHullPoints) is 256,
			// every face has at least 3 edges and every edge is shared by 2 faces (2E >= 3F) so F <= 2V - 4 = 508.
			JPH.Assert(_faces.Count < 0xffff);

			// Add face
			_faces.Add(new Face { mFirstVertex = firstVertex, mNumVertices = numVertices });

			// Add plane
			Plane plane = Plane.sFromPointAndNormal(builderFace.mCentroid - _centerOfMass, builderFace.mNormal.Normalized());
			_planes.Add(plane);
		}

		// Test if GetSupportFunction can support this many points
		if (_points.Count > cMaxPointsInHull)
		{
			outResult.SetError($"Internal error: Too many points in hull ({(uint)_points.Count}), max allowed {cMaxPointsInHull}");
			return;
		}

		for (int p = 0; p < (int)_points.Count; ++p)
		{
			// For each point, find faces that use the point
			List<uint16> faces = new();
			for (uint16 f = 0; f < (uint16)_faces.Count; ++f)
			{
				ref readonly Face face = ref CollectionsMarshal.AsSpan(_faces)[f];
				for (int v = 0; v < face.mNumVertices; ++v)
					if (_vertexIdx[face.mFirstVertex + v] == p)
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
			float biggestVolume = 0.05f;
			Span<uint16> best3 = [0xffff, 0xffff, 0xffff];

			// When using 2 normals, we get the two with the biggest angle between them with a minimal difference of 1 degree
			// otherwise we fall back to just using 1 plane normal
			float smallestDot = Cos(DegreesToRadians(1.0f));
			Span<uint16> best2 = [0xffff, 0xffff];

			for (int face1 = 0; face1 < (int)faces.Count; ++face1)
			{
				Vec3 normal1 = _planes[faces[face1]].GetNormal();
				for (int face2 = face1 + 1; face2 < (int)faces.Count; ++face2)
				{
					Vec3 normal2 = _planes[faces[face2]].GetNormal();
					Vec3 cross = normal1.Cross(normal2);

					// Determine the 2 face normals that are most apart
					float dot = normal1.Dot(normal2);
					if (dot < smallestDot)
					{
						smallestDot = dot;
						best2[0] = faces[face1];
						best2[1] = faces[face2];
					}

					// Determine the 3 face normals that form the largest tetrahedron
					for (int face3 = face2 + 1; face3 < (int)faces.Count; ++face3)
					{
						Vec3 normal3 = _planes[faces[face3]].GetNormal();
						float volume = MathF.Abs(cross.Dot(normal3));
						if (volume > biggestVolume)
						{
							biggestVolume = volume;
							best3[0] = faces[face1];
							best3[1] = faces[face2];
							best3[2] = faces[face3];
						}
					}
				}
			}

			// Move the best faces to the front of the list so we can use them for shrinking the hull by convex radius
			void MoveToFront(ReadOnlySpan<uint16> begin)
			{
				// Remove this face from the list of faces and reinsert it at the front
				for (int ptr = 0; ptr != begin.Length; ++ptr)
					faces.RemoveAt(faces.IndexOf(begin[ptr]));
				faces.InsertRange(0, begin);
			}

			// If we didn't find 3 planes, use 2, if we didn't find 2 use 1
			int numFacesForShrinking;
			if (best3[0] != 0xffff)
			{
				MoveToFront(best3);
				numFacesForShrinking = 3;
			}
			else if (best2[0] != 0xffff)
			{
				MoveToFront(best2);
				numFacesForShrinking = 2;
			}
			else
			{
				numFacesForShrinking = 1;
			}

			// Copy the faces to the points buffer
			ref Point point = ref CollectionsMarshal.AsSpan(_points)[p];
			point.mFirstFace = (int)_faceIdx.Count;
			point.mNumFaces = (int)faces.Count;
			point.mNumFacesForShrinking = numFacesForShrinking;
			_faceIdx.InsertRange(_faceIdx.Count, faces);
		}

		// If the convex radius is already zero, there's no point in further reducing it
		if (_convexRadius > 0.0f)
		{
			// Find out how thin the hull is by walking over all planes and checking the thickness of the hull in that direction
			float minSize = FLT_MAX;
			foreach (Plane plane in _planes)
			{
				// Take the point that is furthest away from the plane as thickness of this hull
				float maxDist = 0.0f;
				foreach (Point point in _points)
				{
					float dist = -plane.SignedDistance(point.mPosition); // Point is always behind plane, so we need to negate
					if (dist > maxDist)
						maxDist = dist;
				}
				minSize = min(minSize, maxDist);
			}

			// We need to fit in 2x the convex radius in min_size, so reduce the convex radius if it's bigger than that
			_convexRadius = min(_convexRadius, 0.5f * minSize);
		}

		// Now walk over all points and see if we have to further reduce the convex radius because of sharp edges
		if (_convexRadius > 0.0f)
		{
			foreach (Point point in _points)
				if (point.mNumFacesForShrinking != 1) // If we have a single face, shifting back is easy and we don't need to reduce the convex radius
				{
					// Get first two planes
					ReadOnlySpan<uint16> firstFace = CollectionsMarshal.AsSpan(_faceIdx).Slice(point.mFirstFace);
					Plane p1 = _planes[firstFace[0]];
					Plane p2 = _planes[firstFace[1]];
					Plane p3;
					Vec3 offsetMask;

					if (point.mNumFacesForShrinking == 3)
					{
						// Get third plane
						p3 = _planes[firstFace[2]];

						// All 3 planes will be offset by the convex radius
						offsetMask = Vec3.sReplicate(1);
					}
					else
					{
						// Third plane has normal perpendicular to the other two planes and goes through the vertex position
						JPH.Assert(point.mNumFacesForShrinking == 2);
						p3 = Plane.sFromPointAndNormal(point.mPosition, p1.GetNormal().Cross(p2.GetNormal()));

						// Only the first and 2nd plane will be offset, the 3rd plane is only there to guide the intersection point
						offsetMask = new Vec3(1, 1, 0);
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
					float detN = n.GetDeterminant3x3();
					if (detN == 0.0f)
					{
						// If the determinant is zero, the matrix is not invertible so no solution exists to move the point backwards and we have to choose a convex radius of zero
						_convexRadius = 0.0f;
						break;
					}
					Mat44 adjN = n.Adjointed3x3();
					float offset = ((adjN * offsetMask) / detN).Length();
					JPH.Assert(offset > 1.0f);
					float maxConvexRadius = settings.mMaxErrorConvexRadius / (offset - 1.0f);
					_convexRadius = min(_convexRadius, maxConvexRadius);
				}
			}

		// Calculate the inner radius by getting the minimum distance from the origin to the planes of the hull
		_innerRadius = FLT_MAX;
		foreach (Plane p in _planes)
			_innerRadius = min(_innerRadius, -p.GetConstant());
		_innerRadius = max(0.0f, _innerRadius); // Clamp against zero, this should do nothing as the shape is centered around the center of mass but for flat convex hulls there may be numerical round off issues

		outResult.Set(this);
	}

	// See Shape::GetCenterOfMass
	public override Vec3 GetCenterOfMass() => _centerOfMass;

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds() => _localBounds;

	// See Shape::GetInnerRadius
	public override float GetInnerRadius() => _innerRadius;

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		MassProperties p = new();

		float density = GetDensity();

		// Calculate mass
		p.mMass = density * _volume;

		// Calculate inertia matrix
		p.mInertia = density * _inertia;
		p.mInertia[3, 3] = 1.0f;

		return p;
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID subShapeID, Vec3Arg localSurfacePosition)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		ref readonly Plane firstPlane = ref CollectionsMarshal.AsSpan(_planes)[0];
		Vec3 bestNormal = firstPlane.GetNormal();
		float bestDist = MathF.Abs(firstPlane.SignedDistance(localSurfacePosition));

		// Find the face that has the shortest distance to the surface point
		for (size_t i = 1; i < (size_t)_faces.Count; ++i)
		{
			ref readonly Plane plane = ref CollectionsMarshal.AsSpan(_planes)[(int)i];
			Vec3 planeNormal = plane.GetNormal();
			float dist = MathF.Abs(plane.SignedDistance(localSurfacePosition));
			if (dist < bestDist)
			{
				bestDist = dist;
				bestNormal = planeNormal;
			}
		}

		return bestNormal;
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID subShapeID, Vec3Arg direction, Vec3Arg scale, Mat44Arg centerOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> vertices)
	{
		JPH.Assert(subShapeID.IsEmpty(), "Invalid subshape ID");

		// Find the vertex that is closest, the face must contain that vertex
		// Port: the source indexes raw pointers; these are refs to the first element of each list's backing array (ListData<T>.DataRef: unchecked, no List<T> concurrency checks, no span bounds checks)
		ref Point points = ref ListData<Point>.DataRef(_points);
		ref Plane planes = ref ListData<Plane>.DataRef(_planes);
		ref uint16 faceIdx = ref ListData<uint16>.DataRef(_faceIdx);
		ref uint8 vertexIdx = ref ListData<uint8>.DataRef(_vertexIdx);
		ref Face faces = ref ListData<Face>.DataRef(_faces);
		int numPoints = _points.Count;

		Vec3 negSupportDirection = scale * direction;
		// Port: the "if (dist < support_dist) { support_dist = dist; support_point = point; }" is a compare mask and two bitwise selects (the index is selected, the
		// point is read once afterwards). RyuJIT does not if-convert inside loops, so the plain if compiles to a data-dependent branch that mispredicts; the C++
		// compiler emits fcsel/csel. Same result, ties keep the first point.
		Vector128<float> supportDist = Vector128.Create(points.mPosition.Dot(negSupportDirection));
		Vector128<int> supportIdx = Vector128<int>.Zero;
		Vector128<int> curIdx = Vector128<int>.Zero;
		for (int p = 1; p < numPoints; ++p)
		{
			curIdx += Vector128<int>.One;
			Vector128<float> dist = Vector128.Create(Unsafe.Add(ref points, p).mPosition.Dot(negSupportDirection));
			Vector128<float> better = Vector128.LessThan(dist, supportDist);
			supportDist = Vector128.ConditionalSelect(better, dist, supportDist);
			supportIdx = Vector128.ConditionalSelect(better.AsInt32(), curIdx, supportIdx);
		}
		ref Point supportPoint = ref Unsafe.Add(ref points, supportIdx.ToScalar());

		// Select the most aligned face that contains the deepest vertex
		Vec3 invScale = scale.Reciprocal();
		// Port: branch-free compare mask and selects, see above
		Vector128<float> bestDot = Vector128.Create(FLT_MAX);
		Vector128<int> bestFaceIdxV = Vector128<int>.Zero;
		for (int f = supportPoint.mFirstFace, fEnd = f + supportPoint.mNumFaces; f < fEnd; ++f)
		{
			uint16 face = Unsafe.Add(ref faceIdx, f);
			Vec3 planeNormal = invScale * Unsafe.Add(ref planes, face).GetNormal();
			Vector128<float> dot = Vector128.Create(planeNormal.Dot(direction) / planeNormal.Length());
			Vector128<float> better = Vector128.LessThan(dot, bestDot);
			bestDot = Vector128.ConditionalSelect(better, dot, bestDot);
			bestFaceIdxV = Vector128.ConditionalSelect(better.AsInt32(), Vector128.Create((int)face), bestFaceIdxV);
		}
		uint16 bestFaceIdx = (uint16)bestFaceIdxV.ToScalar();

		// Get vertices
		ref Face bestFace = ref Unsafe.Add(ref faces, bestFaceIdx);
		int firstVtx = bestFace.mFirstVertex;
		int endVtx = firstVtx + bestFace.mNumVertices;

		// If we have more than 1/2 the capacity of outVertices worth of vertices, we start skipping vertices (note we can't fill the buffer completely since extra edges will be generated by clipping).
		// TODO: This really needs a better algorithm to determine which vertices are important!
		int maxVerticesToReturn = (int)(vertices.capacity() / 2);
		int deltaVtx = ((int)bestFace.mNumVertices + maxVerticesToReturn) / maxVerticesToReturn;

		// Calculate transform with scale
		Mat44 transform = centerOfMassTransform.PreScaled(scale);

		// Port: the vertices go straight into outVertices' storage; the count is written back once (push_back checks the capacity only in assert builds, and the span it indexes checks bounds)
		ref Vec3 outFirst = ref vertices.GetStorageReference();
		int outCount = (int)vertices.size();
		if (ScaleHelpers.IsInsideOut(scale))
		{
			// Flip winding of supporting face
			for (int v = endVtx - 1; v >= firstVtx; v -= deltaVtx)
				Unsafe.Add(ref outFirst, outCount++) = transform * Unsafe.Add(ref points, Unsafe.Add(ref vertexIdx, v)).mPosition;
		}
		else
		{
			// Normal winding of supporting face
			for (int v = firstVtx; v < endVtx; v += deltaVtx)
				Unsafe.Add(ref outFirst, outCount++) = transform * Unsafe.Add(ref points, Unsafe.Add(ref vertexIdx, v)).mPosition;
		}
		JPH.Assert((uint)outCount <= StaticArray<Vec3, Storage_32<Vec3>>.Capacity);
		vertices._size = (uint)outCount;
	}

	// See ConvexShape::GetSupportFunction
	public override Support? GetSupportFunction(ESupportMode mode, ref SupportBuffer buffer, Vec3Arg scale)
	{
		// If there's no convex radius, we don't need to shrink the hull
		if (_convexRadius == 0.0f)
		{
			if (ScaleHelpers.IsNotScaled(scale))
				return buffer.Construct<HullWithConvex>().Init(this);
			else
				return buffer.Construct<HullWithConvexScaled>().Init(this, scale);
		}

		switch (mode)
		{
		case ESupportMode.IncludeConvexRadius:
		case ESupportMode.Default:
			if (ScaleHelpers.IsNotScaled(scale))
				return buffer.Construct<HullWithConvex>().Init(this);
			else
				return buffer.Construct<HullWithConvexScaled>().Init(this, scale);

		case ESupportMode.ExcludeConvexRadius:
			if (ScaleHelpers.IsNotScaled(scale))
			{
				// Create support function
				HullNoConvex hull = buffer.Construct<HullNoConvex>().Init(_convexRadius);
				ref StaticArray<Vec3, Storage_256<Vec3>> transformedPoints = ref hull.GetPoints();
				JPH.Assert(_points.Count <= cMaxPointsInHull, "Not enough space, this should have been caught during shape creation!");

				// Port: spans over the lists, no List<T> indexer checks in the loop
				ReadOnlySpan<Plane> planes = CollectionsMarshal.AsSpan(_planes);
				ReadOnlySpan<uint16> faceIdx = CollectionsMarshal.AsSpan(_faceIdx);

				foreach (Point point in CollectionsMarshal.AsSpan(_points))
				{
					Vec3 newPoint;

					ReadOnlySpan<uint16> firstFace = faceIdx.Slice(point.mFirstFace);
					if (point.mNumFacesForShrinking == 1)
					{
						// Simply shift back by the convex radius using our 1 plane
						newPoint = point.mPosition - planes[firstFace[0]].GetNormal() * _convexRadius;
					}
					else
					{
						// Get first two planes and offset inwards by convex radius
						Plane p1 = planes[firstFace[0]].Offset(-_convexRadius);
						Plane p2 = planes[firstFace[1]].Offset(-_convexRadius);
						Plane p3;

						if (point.mNumFacesForShrinking == 3)
						{
							// Get third plane and offset inwards by convex radius
							p3 = planes[firstFace[2]].Offset(-_convexRadius);
						}
						else
						{
							// Third plane has normal perpendicular to the other two planes and goes through the vertex position
							JPH.Assert(point.mNumFacesForShrinking == 2);
							p3 = Plane.sFromPointAndNormal(point.mPosition, p1.GetNormal().Cross(p2.GetNormal()));
						}

						// Find intersection point between the three planes
						if (!Plane.sIntersectPlanes(p1, p2, p3, out newPoint))
						{
							// Fallback: Just push point back using the first plane
							newPoint = point.mPosition - p1.GetNormal() * _convexRadius;
						}
					}

					// Add point
					transformedPoints.push_back(newPoint);
				}

				return hull;
			}
			else
			{
				// Calculate scaled convex radius
				float convexRadius = ScaleHelpers.ScaleConvexRadius(_convexRadius, scale);

				// Create new support function
				HullNoConvex hull = buffer.Construct<HullNoConvex>().Init(convexRadius);
				ref StaticArray<Vec3, Storage_256<Vec3>> transformedPoints = ref hull.GetPoints();
				JPH.Assert(_points.Count <= cMaxPointsInHull, "Not enough space, this should have been caught during shape creation!");

				// Precalculate inverse scale
				Vec3 invScale = scale.Reciprocal();

				foreach (Point point in CollectionsMarshal.AsSpan(_points))
				{
					// Calculate scaled position
					Vec3 pos = scale * point.mPosition;

					// Transform normals for plane 1 with scale
					ReadOnlySpan<uint16> firstFace = CollectionsMarshal.AsSpan(_faceIdx).Slice(point.mFirstFace);
					Vec3 n1 = (invScale * _planes[firstFace[0]].GetNormal()).Normalized();

					Vec3 newPoint;

					if (point.mNumFacesForShrinking == 1)
					{
						// Simply shift back by the convex radius using our 1 plane
						newPoint = pos - n1 * convexRadius;
					}
					else
					{
						// Transform normals for plane 2 with scale
						Vec3 n2 = (invScale * _planes[firstFace[1]].GetNormal()).Normalized();

						// Get first two planes and offset inwards by convex radius
						Plane p1 = Plane.sFromPointAndNormal(pos, n1).Offset(-convexRadius);
						Plane p2 = Plane.sFromPointAndNormal(pos, n2).Offset(-convexRadius);
						Plane p3;

						if (point.mNumFacesForShrinking == 3)
						{
							// Transform last normal with scale
							Vec3 n3 = (invScale * _planes[firstFace[2]].GetNormal()).Normalized();

							// Get third plane and offset inwards by convex radius
							p3 = Plane.sFromPointAndNormal(pos, n3).Offset(-convexRadius);
						}
						else
						{
							// Third plane has normal perpendicular to the other two planes and goes through the vertex position
							JPH.Assert(point.mNumFacesForShrinking == 2);
							p3 = Plane.sFromPointAndNormal(pos, n1.Cross(n2));
						}

						// Find intersection point between the three planes
						if (!Plane.sIntersectPlanes(p1, p2, p3, out newPoint))
						{
							// Fallback: Just push point back using the first plane
							newPoint = pos - n1 * convexRadius;
						}
					}

					// Add point
					transformedPoints.push_back(newPoint);
				}

				return hull;
			}
		}

		JPH.Assert(false);
		return null;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg centerOfMassTransform, Vec3Arg scale, in Plane surface, out float totalVolume, out float submergedVolume, out Vec3 centerOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg baseOffset
#endif
		)
	{
		// Trivially calculate total volume
		Vec3 absScale = scale.Abs();
		totalVolume = _volume * absScale.GetX() * absScale.GetY() * absScale.GetZ();

		// Check if shape has been scaled inside out
		bool isInsideOut = ScaleHelpers.IsInsideOut(scale);

		// Convert the points to world space and determine the distance to the surface
		int numPoints = (int)_points.Count;
		PolyhedronSubmergedVolumeCalculator.Point[] buffer = new PolyhedronSubmergedVolumeCalculator.Point[numPoints];
		// The calculator reads its points with a byte stride, so the positions are copied out of mPoints as a Vec3 array
		Vec3[] positions = new Vec3[numPoints];
		for (int p = 0; p < numPoints; ++p)
			positions[p] = _points[p].mPosition;
		PolyhedronSubmergedVolumeCalculator submergedVolCalc = new(centerOfMassTransform * Mat44.sScale(scale), positions, Unsafe.SizeOf<Vec3>(), surface, buffer
#if JPH_DEBUG_RENDERER
			, baseOffset
#endif
			);

		if (submergedVolCalc.AreAllAbove())
		{
			// We're above the water
			submergedVolume = 0.0f;
			centerOfBuoyancy = Vec3.sZero();
		}
		else if (submergedVolCalc.AreAllBelow())
		{
			// We're fully submerged
			submergedVolume = totalVolume;
			centerOfBuoyancy = centerOfMassTransform.GetTranslation();
		}
		else
		{
			// Calculate submerged volume
			int referencePointIdx = submergedVolCalc.GetReferencePointIdx();
			foreach (Face f in _faces)
			{
				int firstVtx = f.mFirstVertex;
				int endVtx = firstVtx + f.mNumVertices;

				// If any of the vertices of this face are the reference point, the volume will be zero so we can skip this face
				bool degenerate = false;
				for (int v = firstVtx; v < endVtx; ++v)
					if (_vertexIdx[v] == referencePointIdx)
					{
						degenerate = true;
						break;
					}
				if (degenerate)
					continue;

				// Triangulate the face
				int i1 = _vertexIdx[firstVtx];
				if (isInsideOut)
				{
					// Reverse winding
					for (int v = firstVtx + 2; v < endVtx; ++v)
					{
						int i2 = _vertexIdx[v - 1];
						int i3 = _vertexIdx[v];
						submergedVolCalc.AddFace(i1, i3, i2);
					}
				}
				else
				{
					// Normal winding
					for (int v = firstVtx + 2; v < endVtx; ++v)
					{
						int i2 = _vertexIdx[v - 1];
						int i3 = _vertexIdx[v];
						submergedVolCalc.AddFace(i1, i2, i3);
					}
				}
			}

			// Get the results
			submergedVolCalc.GetResult(out submergedVolume, out centerOfBuoyancy);
		}

#if JPH_DEBUG_RENDERER
		// Draw center of buoyancy
		if (sDrawSubmergedVolumes)
			DebugRenderer.sInstance.DrawWireSphere(baseOffset + centerOfBuoyancy, 0.05f, Color.sRed, 1);
#endif // JPH_DEBUG_RENDERER
	}

#if JPH_DEBUG_RENDERER
	// See Shape::Draw
	public override void Draw(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale, ColorArg inColor, bool useMaterialColors, bool drawWireframe)
	{
		if (_geometry == null)
		{
			List<DebugRenderer.Triangle> triangles = new List<DebugRenderer.Triangle>();
			foreach (Face f in _faces)
			{
				int firstVtx = f.mFirstVertex;
				int endVtx = firstVtx + f.mNumVertices;

				// Draw first triangle of polygon
				Vec3 v0 = _points[_vertexIdx[firstVtx]].mPosition;
				Vec3 v1 = _points[_vertexIdx[firstVtx + 1]].mPosition;
				Vec3 v2 = _points[_vertexIdx[firstVtx + 2]].mPosition;
				Vec3 uvDirection = (v1 - v0).Normalized();
				triangles.Add(new DebugRenderer.Triangle(v0, v1, v2, Color.sWhite, v0, uvDirection));

				// Draw any other triangles in this polygon
				for (int v = firstVtx + 3; v < endVtx; ++v)
					triangles.Add(new DebugRenderer.Triangle(v0, _points[_vertexIdx[v - 1]].mPosition, _points[_vertexIdx[v]].mPosition, Color.sWhite, v0, uvDirection));
			}
			_geometry = new DebugRenderer.Geometry(renderer.CreateTriangleBatch(triangles), GetLocalBounds());
		}

		// Test if the shape is scaled inside out
		DebugRenderer.ECullMode cullMode = ScaleHelpers.IsInsideOut(scale) ? DebugRenderer.ECullMode.CullFrontFace : DebugRenderer.ECullMode.CullBackFace;

		// Determine the draw mode
		DebugRenderer.EDrawMode drawMode = drawWireframe ? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;

		// Draw the geometry
		Color color = useMaterialColors ? GetMaterial().GetDebugColor() : inColor;
		RMat44 transform = centerOfMassTransform.PreScaled(scale);
		renderer.DrawGeometry(transform, color, _geometry, cullMode, DebugRenderer.ECastShadow.On, drawMode);

		// Draw the outline if requested
		if (sDrawFaceOutlines)
			foreach (Face f in _faces)
			{
				int firstVtx = f.mFirstVertex;
				int endVtx = firstVtx + f.mNumVertices;

				// Draw edges of face
				renderer.DrawLine(transform * _points[_vertexIdx[endVtx - 1]].mPosition, transform * _points[_vertexIdx[firstVtx]].mPosition, Color.sGrey);
				for (int v = firstVtx + 1; v < endVtx; ++v)
					renderer.DrawLine(transform * _points[_vertexIdx[v - 1]].mPosition, transform * _points[_vertexIdx[v]].mPosition, Color.sGrey);
			}
	}

	/// <summary>Debugging helper draw function that draws how all points are moved when a shape is shrunk by the convex radius</summary>
	public void DrawShrunkShape(DebugRenderer renderer, RMat44Arg centerOfMassTransform, Vec3Arg scale)
	{
		// Get the shrunk points
		SupportBuffer buffer = new SupportBuffer();
		HullNoConvex? support = _convexRadius > 0.0f ? (HullNoConvex)GetSupportFunction(ESupportMode.ExcludeConvexRadius, ref buffer, scale) : null;

		RMat44 transform = centerOfMassTransform * Mat44.sScale(scale);

		for (int p = 0; p < (int)_points.Count; ++p)
		{
			ref readonly Point point = ref CollectionsMarshal.AsSpan(_points)[p];
			RVec3 position = transform * point.mPosition;
			RVec3 shrunkPoint = support != null ? transform * support.GetPoints()[p] : position;

			// Draw difference between shrunk position and position
			renderer.DrawLine(position, shrunkPoint, Color.sGreen);

			// Draw face normals that are contributing
			ReadOnlySpan<uint16> firstFace = CollectionsMarshal.AsSpan(_faceIdx).Slice(point.mFirstFace);
			for (int i = 0; i < point.mNumFacesForShrinking; ++i)
				renderer.DrawLine(position, position + 0.1f * _planes[firstFace[i]].GetNormal(), Color.sYellow);

			// Draw point index
			renderer.DrawText3D(position, ConvertToString(p), Color.sWhite, 0.1f);
		}
	}
#endif // JPH_DEBUG_RENDERER

	// See Shape::CastRay
	public override bool CastRay(in RayCast ray, in SubShapeIDCreator subShapeIDCreator, ref RayCastResult hit)
	{
		// Determine if ray hits the shape
		float minFraction, maxFraction;
		if (CastRayHelper(ray, out minFraction, out maxFraction)
			&& minFraction < hit.mFraction) // Check if this is a closer hit
		{
			// Better hit than the current hit
			hit.mFraction = minFraction;
			hit.mSubShapeID2 = subShapeIDCreator.GetID();
			return true;
		}
		return false;
	}

	public override void CastRay(in RayCast ray, in RayCastSettings rayCastSettings, in SubShapeIDCreator subShapeIDCreator, CastRayCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Determine if ray hits the shape
		float minFraction, maxFraction;
		if (CastRayHelper(ray, out minFraction, out maxFraction)
			&& minFraction < collector.GetEarlyOutFraction()) // Check if this is closer than the early out fraction
		{
			// Better hit than the current hit
			RayCastResult hit = new();
			hit.mBodyID = TransformedShape.sGetBodyID(collector.GetContext());
			hit.mSubShapeID2 = subShapeIDCreator.GetID();

			// Check front side hit
			if (rayCastSettings.mTreatConvexAsSolid || minFraction > 0.0f)
			{
				hit.mFraction = minFraction;
				collector.AddHit(hit);
			}

			// Check back side hit
			if (rayCastSettings.mBackFaceModeConvex == EBackFaceMode.CollideWithBackFaces
				&& maxFraction < collector.GetEarlyOutFraction())
			{
				hit.mFraction = maxFraction;
				collector.AddHit(hit);
			}
		}
	}

	// See: Shape::CollidePoint
	public override void CollidePoint(Vec3Arg point, in SubShapeIDCreator subShapeIDCreator, CollidePointCollector collector, ShapeFilter shapeFilter = null)
	{
		shapeFilter ??= new ShapeFilter();

		// Test shape filter
		if (!shapeFilter.ShouldCollide(this, subShapeIDCreator.GetID()))
			return;

		// Check if point is behind all planes
		foreach (Plane p in _planes)
			if (p.SignedDistance(point) > 0.0f)
				return;

		// Point is inside
		collector.AddHit(new CollidePointResult { mBodyID = TransformedShape.sGetBodyID(collector.GetContext()), mSubShapeID2 = subShapeIDCreator.GetID() });
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg centerOfMassTransform, Vec3Arg scale, in CollideSoftBodyVertexIterator vertices, uint numVertices, int collidingShapeIndex)
	{
		Mat44 inverseTransform = centerOfMassTransform.InversedRotationTranslation();

		Vec3 invScale = scale.Reciprocal();
		bool isNotScaled = ScaleHelpers.IsNotScaled(scale);
		float scaleFlip = ScaleHelpers.IsInsideOut(scale) ? -1.0f : 1.0f;

		for (CollideSoftBodyVertexIterator v = vertices, sbvEnd = vertices + (int)numVertices; v != sbvEnd; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				Vec3 localPos = inverseTransform * v.GetPosition();

				// Find most facing plane
				float maxDistance = -FLT_MAX;
				Vec3 maxPlaneNormal = Vec3.sZero();
				uint maxPlaneIdx = 0;
				if (isNotScaled)
				{
					// Without scale, it is trivial to calculate the distance to the hull
					Span<Plane> planes = CollectionsMarshal.AsSpan(_planes);
					foreach (ref Plane p in planes)
					{
						float distance = p.SignedDistance(localPos);
						if (distance > maxDistance)
						{
							maxDistance = distance;
							maxPlaneNormal = p.GetNormal();
							maxPlaneIdx = (uint)(Unsafe.ByteOffset(ref planes[0], ref p) / Unsafe.SizeOf<Plane>());
						}
					}
				}
				else
				{
					// When there's scale we need to calculate the planes first
					for (uint i = 0; i < (uint)_planes.Count; ++i)
					{
						// Calculate plane normal and point by scaling the original plane
						Vec3 planeNormal = (invScale * _planes[(int)i].GetNormal()).Normalized();
						Vec3 planePoint = scale * _points[_vertexIdx[_faces[(int)i].mFirstVertex]].mPosition;

						float distance = planeNormal.Dot(localPos - planePoint);
						if (distance > maxDistance)
						{
							maxDistance = distance;
							maxPlaneNormal = planeNormal;
							maxPlaneIdx = i;
						}
					}
				}

				// Project point onto that plane, in local space to the vertex
				Vec3 closestPoint = -maxDistance * maxPlaneNormal;

				// Check edges if we're outside the hull (when inside we know the closest face is also the closest point to the surface)
				bool isOutside = maxDistance > 0.0f;
				if (isOutside)
				{
					// Loop over edges
					float closestPointDistSq = FLT_MAX;
					ref readonly Face face = ref CollectionsMarshal.AsSpan(_faces)[(int)maxPlaneIdx];
					for (int vStart = face.mFirstVertex, v1 = vStart, vEnd = vStart + face.mNumVertices; v1 < vEnd; ++v1)
					{
						// Find second point
						int v2 = v1 + 1;
						if (v2 == vEnd)
							v2 = vStart;

						// Get edge points
						Vec3 p1 = scale * _points[_vertexIdx[v1]].mPosition;
						Vec3 p2 = scale * _points[_vertexIdx[v2]].mPosition;

						// Check if the position is outside the edge (if not, the face will be closer)
						Vec3 edgeNormal = (p2 - p1).Cross(maxPlaneNormal);
						if (scaleFlip * edgeNormal.Dot(localPos - p1) > 0.0f)
						{
							// Get closest point on edge
							uint32 set;
							Vec3 closest = ClosestPoint.GetClosestPointOnLine(p1 - localPos, p2 - localPos, out set);
							float distanceSq = closest.LengthSq();
							if (distanceSq < closestPointDistSq)
							{
								closestPointDistSq = distanceSq;
								closestPoint = closest;
							}
						}
					}
				}

				// Check if this is the largest penetration
				Vec3 normal = -closestPoint;
				float normalLength = normal.Length();
				float penetration = normalLength;
				if (isOutside)
					penetration = -penetration;
				else
					normal = -normal;
				if (v.UpdatePenetration(penetration))
				{
					// Calculate contact plane
					normal = normalLength > 1.0e-12f ? normal / normalLength : maxPlaneNormal;
					Plane plane = Plane.sFromPointAndNormal(localPos + closestPoint, normal);

					// Store collision
					v.SetCollision(plane.GetTransformed(centerOfMassTransform), collidingShapeIndex);
				}
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext context, in AABox box, Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale) =>
		// static_assert(sizeof(CHSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH_ASSERT(IsAligned(&ioContext, alignof(CHSGetTrianglesContext)));

		context.mData = new CHSGetTrianglesContext(Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale), ScaleHelpers.IsInsideOut(scale));

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= 12, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(maxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		ref CHSGetTrianglesContext context = ref Unsafe.Unbox<CHSGetTrianglesContext>(ioContext.mData);

		int outTriangleVerticesIdx = 0;
		int totalNumTriangles = 0;
		for (; context.mCurrentFace < (size_t)_faces.Count && maxTrianglesRequested > 0; ++context.mCurrentFace)
		{
			ref readonly Face f = ref CollectionsMarshal.AsSpan(_faces)[(int)context.mCurrentFace];

			// Determine how many triangles there are left in this face
			int numTrianglesInFace = (int)((size_t)(f.mNumVertices - 2) - context.mCurrentTriangle);

			// Determine how many we're going to write
			int numTriangles = min(numTrianglesInFace, maxTrianglesRequested);
			JPH.Assert(numTriangles > 0);
			totalNumTriangles += numTriangles;

			// Get first vertex of polygon, this vertex will be shared by all triangles
			int firstVtx = f.mFirstVertex;
			Vec3 v0 = context.mTransform * _points[_vertexIdx[firstVtx]].mPosition;

			// Go to the first vertex of the triangle that we need to write next
			firstVtx += 1 + (int)context.mCurrentTriangle;
			int endVtx = firstVtx + numTriangles;

			if (context.mIsInsideOut)
			{
				// Store triangles in this polygon flipped
				for (int v = firstVtx; v < endVtx; ++v)
				{
					v0.StoreFloat3(out triangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * _points[_vertexIdx[v + 1]].mPosition).StoreFloat3(out triangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * _points[_vertexIdx[v]].mPosition).StoreFloat3(out triangleVertices[outTriangleVerticesIdx++]);
				}
			}
			else
			{
				// Store triangles in this polygon
				for (int v = firstVtx; v < endVtx; ++v)
				{
					v0.StoreFloat3(out triangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * _points[_vertexIdx[v]].mPosition).StoreFloat3(out triangleVertices[outTriangleVerticesIdx++]);
					(context.mTransform * _points[_vertexIdx[v + 1]].mPosition).StoreFloat3(out triangleVertices[outTriangleVerticesIdx++]);
				}
			}

			// Check if we could write less than we needed, if so we need to remember where to start next time and return the buffer
			if (numTriangles < numTrianglesInFace)
			{
				context.mCurrentTriangle += (size_t)numTriangles;
				break;
			}

			// Next face is going to start at the first triangle again
			context.mCurrentTriangle = 0;

			// Update the remaining budget, and if we ran out then abort
			maxTrianglesRequested -= numTriangles;
			JPH.Assert(maxTrianglesRequested >= 0);
		}

		// Store materials
		if (!materials.IsEmpty)
		{
			PhysicsMaterial material = GetMaterial();
			for (int m = 0, mEnd = totalNumTriangles; m < mEnd; ++m)
				materials[m] = material;
		}

		return totalNumTriangles;
	}

	// See Shape
	public override void SaveBinaryState(StreamOut stream)
	{
		base.SaveBinaryState(stream);

		stream.Write(_centerOfMass);
		stream.Write(_inertia);
		stream.Write(_localBounds.mMin);
		stream.Write(_localBounds.mMax);
		stream.Write(_points);
		stream.Write(_faces);
		stream.Write(_planes);
		stream.Write(_vertexIdx);
		stream.Write(_faceIdx);
		stream.Write(_convexRadius);
		stream.Write(_volume);
		stream.Write(_innerRadius);
	}

	// See Shape::GetStats
	public override Stats GetStats()
	{
		// Count number of triangles
		uint triangleCount = 0;
		foreach (Face f in _faces)
			triangleCount += (uint)(f.mNumVertices - 2);

		return new Stats(
			(size_t)Unsafe.SizeOf<ConvexHullShape>()
				+ (size_t)_points.Count * (size_t)Unsafe.SizeOf<Point>()
				+ (size_t)_faces.Count * (size_t)Unsafe.SizeOf<Face>()
				+ (size_t)_planes.Count * (size_t)Unsafe.SizeOf<Plane>()
				+ (size_t)_vertexIdx.Count * 1
				+ (size_t)_faceIdx.Count * 2,
			triangleCount);
	}

	// See Shape::GetVolume
	public override float GetVolume() => _volume;

	/// <summary>Get the convex radius of this convex hull</summary>
	public float GetConvexRadius() => _convexRadius;

	/// <summary>Get the planes of this convex hull</summary>
	public List<Plane> GetPlanes() => _planes;

	/// <summary>Get the number of vertices in this convex hull</summary>
	public uint GetNumPoints() => (uint)_points.Count;

	/// <summary>Get a vertex of this convex hull relative to the center of mass</summary>
	public Vec3 GetPoint(uint index) => _points[(int)index].mPosition;

	/// <summary>Get the number of faces in this convex hull</summary>
	public uint GetNumFaces() => (uint)_faces.Count;

	/// <summary>Get the number of vertices in a face</summary>
	public uint GetNumVerticesInFace(uint faceIndex) => _faces[(int)faceIndex].mNumVertices;

	/// <summary>Get the vertices indices of a face
	/// @param inFaceIndex Index of the face.
	/// @param inMaxVertices Maximum number of vertices to return.
	/// @param outVertices Array of vertices indices, must be at least inMaxVertices in size, the vertices are returned in counter clockwise order and the positions can be obtained using GetPoint(index).
	/// @return Number of vertices in face, if this is bigger than inMaxVertices, not all vertices were retrieved.</summary>
	public uint GetFaceVertices(uint faceIndex, uint maxVertices, Span<uint> vertices)
	{
		ref readonly Face face = ref CollectionsMarshal.AsSpan(_faces)[(int)faceIndex];
		ReadOnlySpan<uint8> firstVertex = CollectionsMarshal.AsSpan(_vertexIdx).Slice(face.mFirstVertex);
		uint numVertices = min<uint>(face.mNumVertices, maxVertices);
		for (uint i = 0; i < numVertices; ++i)
			vertices[(int)i] = firstVertex[(int)i];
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
	protected override void RestoreBinaryState(StreamIn stream)
	{
		base.RestoreBinaryState(stream);

		stream.Read(ref _centerOfMass);
		stream.Read(ref _inertia);
		stream.Read(ref _localBounds.mMin);
		stream.Read(ref _localBounds.mMax);
		stream.Read(ref _points);
		stream.Read(ref _faces);
		stream.Read(ref _planes);
		stream.Read(ref _vertexIdx);
		stream.Read(ref _faceIdx);
		stream.Read(ref _convexRadius);
		stream.Read(ref _volume);
		stream.Read(ref _innerRadius);
	}

	/// <summary>Helper function that returns the min and max fraction along the ray that hits the convex hull. Returns false if there is no hit.</summary>
	private bool CastRayHelper(in RayCast ray, out float minFraction, out float maxFraction)
	{
		minFraction = default;
		maxFraction = default;

		if (_faces.Count == 2)
		{
			// If we have only 2 faces, we're a flat convex hull and we need to test edges instead of planes

			// Check if plane is parallel to ray
			ref readonly Plane p = ref CollectionsMarshal.AsSpan(_planes)[0];
			Vec3 planeNormal = p.GetNormal();
			float directionProjection = ray.mDirection.Dot(planeNormal);
			if (MathF.Abs(directionProjection) >= 1.0e-12f)
			{
				// Calculate intersection point
				float distanceToPlane = ray.mOrigin.Dot(planeNormal) + p.GetConstant();
				float fraction = -distanceToPlane / directionProjection;
				if (fraction < 0.0f || fraction > 1.0f)
				{
					// Does not hit plane, no hit
					minFraction = 0.0f;
					maxFraction = 1.0f + FLT_EPSILON;
					return false;
				}
				Vec3 intersectionPoint = ray.mOrigin + fraction * ray.mDirection;

				// Test all edges to see if point is inside polygon
				ref readonly Face f = ref CollectionsMarshal.AsSpan(_faces)[0];
				int firstVtx = f.mFirstVertex;
				int endVtx = firstVtx + f.mNumVertices;
				Vec3 p1 = _points[_vertexIdx[endVtx]].mPosition;
				for (int v = firstVtx; v < endVtx; ++v)
				{
					Vec3 p2 = _points[_vertexIdx[v]].mPosition;
					if ((p2 - p1).Cross(intersectionPoint - p1).Dot(planeNormal) < 0.0f)
					{
						// Outside polygon, no hit
						minFraction = 0.0f;
						maxFraction = 1.0f + FLT_EPSILON;
						return false;
					}
					p1 = p2;
				}

				// Inside polygon, a hit
				minFraction = fraction;
				maxFraction = fraction;
				return true;
			}
			else
			{
				// Parallel ray doesn't hit
				minFraction = 0.0f;
				maxFraction = 1.0f + FLT_EPSILON;
				return false;
			}
		}
		else
		{
			// Clip ray against all planes
			int fractionsSet = 0;
			bool allInside = true;
			float min_fraction = 0.0f, max_fraction = 1.0f + FLT_EPSILON;
			foreach (Plane p in _planes)
			{
				// Check if the ray origin is behind this plane
				Vec3 planeNormal = p.GetNormal();
				float distanceToPlane = ray.mOrigin.Dot(planeNormal) + p.GetConstant();
				bool isOutside = distanceToPlane > 0.0f;
				allInside &= !isOutside;

				// Check if plane is parallel to ray
				float directionProjection = ray.mDirection.Dot(planeNormal);
				if (MathF.Abs(directionProjection) >= 1.0e-12f)
				{
					// Get intersection fraction between ray and plane
					float fraction = -distanceToPlane / directionProjection;

					// Update interval of ray that is inside the hull
					if (directionProjection < 0.0f)
					{
						min_fraction = max(fraction, min_fraction);
						fractionsSet |= 1;
					}
					else
					{
						max_fraction = min(fraction, max_fraction);
						fractionsSet |= 2;
					}
				}
				else if (isOutside)
					return false; // Outside the plane and parallel, no hit!
			}

			// Test if both min and max have been set
			if (fractionsSet == 3)
			{
				// Output fractions
				minFraction = min_fraction;
				maxFraction = max_fraction;

				// Test if the infinite ray intersects with the hull (the length will be checked later)
				return min_fraction <= max_fraction && max_fraction >= 0.0f;
			}
			else
			{
				// Degenerate case, either the ray is parallel to all planes or the ray has zero length
				minFraction = 0.0f;
				maxFraction = 1.0f + FLT_EPSILON;

				// Return if the origin is inside the hull
				return allInside;
			}
		}
	}

	/// <summary>Class for GetTrianglesStart/Next</summary>
	private struct CHSGetTrianglesContext
	{
		public CHSGetTrianglesContext()
		{
		}

		public CHSGetTrianglesContext(Mat44Arg transform, bool isInsideOut)
		{
			mTransform = transform;
			mIsInsideOut = isInsideOut;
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
		public HullNoConvex Init(float convexRadius)
		{
			// The C++ constructor default-constructs mPoints (empty); the reused object is reset to that state
			_points.clear();
			_convexRadius = convexRadius;
			// static_assert(sizeof(HullNoConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH_ASSERT(IsAligned(this, alignof(HullNoConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			// Find the point with the highest projection on inDirection
			// Port: the "if (dot > best_dot) { best_dot = dot; best_point = point; }" is a compare mask and two bitwise selects. RyuJIT does not
			// if-convert inside loops, so the plain if compiles to a data-dependent branch (the C++ compiler emits fcsel). Same result, ties keep the first point.
			Vector128<float> bestDot = Vector128.Create(-FLT_MAX);
			Vector128<float> bestPoint = Vector128<float>.Zero;

			foreach (Vec3 point in _points.AsSpan())
			{
				// Check if its support is bigger than the current max
				Vector128<float> dot = Vector128.Create(point.Dot(direction));
				Vector128<float> better = Vector128.GreaterThan(dot, bestDot);
				bestDot = Vector128.ConditionalSelect(better, dot, bestDot);
				bestPoint = Vector128.ConditionalSelect(better, point.mValue, bestPoint);
			}

			return bestPoint;
		}

		public override float GetConvexRadius() => _convexRadius;

		// using PointsArray = StaticArray<Vec3, cMaxPointsInHull>;

		public ref StaticArray<Vec3, Storage_256<Vec3>> GetPoints() => ref _points;

		// const PointsArray &		GetPoints() const
		// {
		// 	return mPoints;
		// }

		private float _convexRadius;
		// Perf: no initializer. The memory of a new object is zero, which is the empty state (size 0) the C++ default constructor gives;
		// `= new StaticArray<Vec3, Storage_256<Vec3>>()` would build a 4 KB temporary and copy it into the field.
		private StaticArray<Vec3, Storage_256<Vec3>> _points;
	}

	private sealed class HullWithConvex : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public HullWithConvex Init(ConvexHullShape shape)
		{
			_shape = shape;
			// static_assert(sizeof(HullWithConvex) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH_ASSERT(IsAligned(this, alignof(HullWithConvex)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			// Find the point with the highest projection on inDirection
			// Port: branch-free compare mask and selects, see HullNoConvex
			Vector128<float> bestDot = Vector128.Create(-FLT_MAX);
			Vector128<float> bestPoint = Vector128<float>.Zero;

			foreach (Point point in CollectionsMarshal.AsSpan(_shape._points))
			{
				// Check if its support is bigger than the current max
				Vector128<float> dot = Vector128.Create(point.mPosition.Dot(direction));
				Vector128<float> better = Vector128.GreaterThan(dot, bestDot);
				bestDot = Vector128.ConditionalSelect(better, dot, bestDot);
				bestPoint = Vector128.ConditionalSelect(better, point.mPosition.mValue, bestPoint);
			}

			return bestPoint;
		}

		public override float GetConvexRadius() => 0.0f;

		private ConvexHullShape _shape;
	}

	private sealed class HullWithConvexScaled : Support
	{
		// Port: the C++ constructor, run by GetSupportFunction on the object its SupportBuffer holds (the placement new)
		public HullWithConvexScaled Init(ConvexHullShape shape, Vec3Arg scale)
		{
			_shape = shape;
			_scale = scale;
			// static_assert(sizeof(HullWithConvexScaled) <= sizeof(SupportBuffer), "Buffer size too small");
			// JPH_ASSERT(IsAligned(this, alignof(HullWithConvexScaled)));
			return this;
		}

		public override Vec3 GetSupport(Vec3Arg direction)
		{
			// Find the point with the highest projection on inDirection
			// Port: branch-free compare mask and selects, see HullNoConvex
			Vector128<float> bestDot = Vector128.Create(-FLT_MAX);
			Vector128<float> bestPoint = Vector128<float>.Zero;

			foreach (Point point in CollectionsMarshal.AsSpan(_shape._points))
			{
				// Calculate scaled position
				Vec3 pos = _scale * point.mPosition;

				// Check if its support is bigger than the current max
				Vector128<float> dot = Vector128.Create(pos.Dot(direction));
				Vector128<float> better = Vector128.GreaterThan(dot, bestDot);
				bestDot = Vector128.ConditionalSelect(better, dot, bestDot);
				bestPoint = Vector128.ConditionalSelect(better, pos.mValue, bestPoint);
			}

			return bestPoint;
		}

		public override float GetConvexRadius() => 0.0f;

		private ConvexHullShape _shape;
		private Vec3 _scale;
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
	private Vec3 _centerOfMass;

	/// <summary>Inertia matrix assuming density is 1 (needs to be multiplied by density)</summary>
	private Mat44 _inertia;

	/// <summary>Local bounding box for the convex hull</summary>
	private AABox _localBounds = new();

	/// <summary>Points on the convex hull surface</summary>
	private List<Point> _points = [];

	/// <summary>Faces of the convex hull surface</summary>
	private List<Face> _faces = [];

	/// <summary>Planes for the faces (1-on-1 with mFaces array, separate because they need to be 16 byte aligned)</summary>
	private List<Plane> _planes = [];

	/// <summary>A list of vertex indices (indexing in mPoints) for each of the faces</summary>
	private List<uint8> _vertexIdx = [];

	/// <summary>A list of face indices (indexing in mFaces) for each of the points</summary>
	private List<uint16> _faceIdx = [];

	/// <summary>Convex radius</summary>
	private float _convexRadius = 0.0f;

	/// <summary>Total volume of the convex hull</summary>
	private float _volume;

	/// <summary>Radius of the biggest sphere that fits entirely in the convex hull</summary>
	private float _innerRadius = FLT_MAX;

#if JPH_DEBUG_RENDERER
	private DebugRenderer.Geometry? _geometry;
#endif // JPH_DEBUG_RENDERER
}

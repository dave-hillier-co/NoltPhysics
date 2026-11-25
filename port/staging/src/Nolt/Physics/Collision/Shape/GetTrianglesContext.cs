// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class PhysicsMaterial;

/// <summary>
/// Implementation of GetTrianglesStart/Next that uses a fixed list of vertices for the triangles. These are transformed into world space when getting the triangles.
/// </summary>
public struct GetTrianglesContextVertexList
{
	public GetTrianglesContextVertexList()
	{
	}

	/// <summary>
	/// Constructor, to be called in GetTrianglesStart
	/// </summary>
	public GetTrianglesContextVertexList(Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale, Mat44Arg inLocalTransform, ReadOnlySpan<Vec3> inTriangleVertices, PhysicsMaterial inMaterial)
	{
		mLocalToWorld = Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(inScale) * inLocalTransform;
		// PORT-TODO(type): mTriangleVertices is a pointer to caller-owned vertices that is stored; a span cannot be a struct field and no rule gives the owning array
		mTriangleVertices = inTriangleVertices;
		mNumTriangleVertices = (size_t)inTriangleVertices.Length;
		mMaterial = inMaterial;
		mIsInsideOut = ScaleHelpers.IsInsideOut(inScale);
		// static_assert(sizeof(GetTrianglesContextVertexList) <= sizeof(Shape::GetTrianglesContext), "GetTrianglesContext too small");
		// PORT-TODO(other): IsAligned takes an address and alignof has no C# counterpart; this is the this reference of a struct
		JPH.Assert(IsAligned(this, alignof(GetTrianglesContextVertexList)));
		JPH.Assert(inTriangleVertices.Length % 3 == 0);
	}

	/// <summary>
	/// @see Shape::GetTrianglesNext
	/// </summary>
	public int GetTrianglesNext(int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials)
	{
		JPH.Assert(inMaxTrianglesRequested >= Shape.cGetTrianglesMinTrianglesRequested);

		int out_index = 0;
		int total_num_vertices = ((int)(mNumTriangleVertices - mCurrentVertex) < inMaxTrianglesRequested * 3) ? (int)(mNumTriangleVertices - mCurrentVertex) : inMaxTrianglesRequested * 3;

		if (mIsInsideOut)
		{
			// Store triangles flipped
			for (int v = (int)mCurrentVertex, v_end = v + total_num_vertices; v < v_end; v += 3)
			{
				(mLocalToWorld * mTriangleVertices[v]).StoreFloat3(outTriangleVertices[out_index++]);
				(mLocalToWorld * mTriangleVertices[v + 2]).StoreFloat3(outTriangleVertices[out_index++]);
				(mLocalToWorld * mTriangleVertices[v + 1]).StoreFloat3(outTriangleVertices[out_index++]);
			}
		}
		else
		{
			// Store triangles
			for (int v = (int)mCurrentVertex, v_end = v + total_num_vertices; v < v_end; v += 3)
			{
				(mLocalToWorld * mTriangleVertices[v]).StoreFloat3(outTriangleVertices[out_index++]);
				(mLocalToWorld * mTriangleVertices[v + 1]).StoreFloat3(outTriangleVertices[out_index++]);
				(mLocalToWorld * mTriangleVertices[v + 2]).StoreFloat3(outTriangleVertices[out_index++]);
			}
		}

		// Update the current vertex to point to the next vertex to get
		mCurrentVertex += (size_t)total_num_vertices;
		int total_num_triangles = total_num_vertices / 3;

		// Store materials
		// PORT-TODO(type): outMaterials may be null and a span cannot be compared with null; no rule covers a nullable span parameter
		if (outMaterials != null)
			for (int m = 0, m_end = total_num_triangles; m < m_end; ++m)
				outMaterials[m] = mMaterial;

		return total_num_triangles;
	}

	/// <summary>
	/// Helper function that creates a vertex list of a half unit sphere (top part)
	/// </summary>
	public static void sCreateHalfUnitSphereTop<A>(ref A ioVertices, int inDetailLevel)
		where A : IList<Vec3>, allows ref struct
	{
		sCreateUnitSphereHelper(ref ioVertices, Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), inDetailLevel);
		sCreateUnitSphereHelper(ref ioVertices, Vec3.sAxisY(), -Vec3.sAxisX(), Vec3.sAxisZ(), inDetailLevel);
		sCreateUnitSphereHelper(ref ioVertices, Vec3.sAxisY(), Vec3.sAxisX(), -Vec3.sAxisZ(), inDetailLevel);
		sCreateUnitSphereHelper(ref ioVertices, -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), inDetailLevel);
	}

	/// <summary>
	/// Helper function that creates a vertex list of a half unit sphere (bottom part)
	/// </summary>
	public static void sCreateHalfUnitSphereBottom<A>(ref A ioVertices, int inDetailLevel)
		where A : IList<Vec3>, allows ref struct
	{
		sCreateUnitSphereHelper(ref ioVertices, -Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), inDetailLevel);
		sCreateUnitSphereHelper(ref ioVertices, -Vec3.sAxisY(), Vec3.sAxisX(), Vec3.sAxisZ(), inDetailLevel);
		sCreateUnitSphereHelper(ref ioVertices, Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), inDetailLevel);
		sCreateUnitSphereHelper(ref ioVertices, -Vec3.sAxisY(), -Vec3.sAxisX(), -Vec3.sAxisZ(), inDetailLevel);
	}

	/// <summary>
	/// Helper function that creates an open cylinder of half height 1 and radius 1
	/// </summary>
	public static void sCreateUnitOpenCylinder<A>(ref A ioVertices, int inDetailLevel)
		where A : IList<Vec3>, allows ref struct
	{
		Vec3 bottom_offset = new Vec3(0.0f, -2.0f, 0.0f);
		int num_verts = 4 * (1 << inDetailLevel);
		for (int i = 0; i < num_verts; ++i)
		{
			float angle1 = 2.0f * JPH_PI * ((float)i / num_verts);
			float angle2 = 2.0f * JPH_PI * ((float)(i + 1) / num_verts);

			Vec3 t1 = new Vec3(Sin(angle1), 1.0f, Cos(angle1));
			Vec3 t2 = new Vec3(Sin(angle2), 1.0f, Cos(angle2));
			Vec3 b1 = t1 + bottom_offset;
			Vec3 b2 = t2 + bottom_offset;

			ioVertices.Add(t1);
			ioVertices.Add(b1);
			ioVertices.Add(t2);

			ioVertices.Add(t2);
			ioVertices.Add(b1);
			ioVertices.Add(b2);
		}
	}

	/// <summary>
	/// Recursive helper function for creating a sphere
	/// </summary>
	private static void sCreateUnitSphereHelper<A>(ref A ioVertices, Vec3Arg inV1, Vec3Arg inV2, Vec3Arg inV3, int inLevel)
		where A : IList<Vec3>, allows ref struct
	{
		Vec3 center1 = (inV1 + inV2).Normalized();
		Vec3 center2 = (inV2 + inV3).Normalized();
		Vec3 center3 = (inV3 + inV1).Normalized();

		if (inLevel > 0)
		{
			int new_level = inLevel - 1;
			sCreateUnitSphereHelper(ref ioVertices, inV1, center1, center3, new_level);
			sCreateUnitSphereHelper(ref ioVertices, center1, center2, center3, new_level);
			sCreateUnitSphereHelper(ref ioVertices, center1, inV2, center2, new_level);
			sCreateUnitSphereHelper(ref ioVertices, center3, center2, inV3, new_level);
		}
		else
		{
			ioVertices.Add(inV1);
			ioVertices.Add(inV2);
			ioVertices.Add(inV3);
		}
	}

	private Mat44 mLocalToWorld;
	// PORT-TODO(type): pointer to caller-owned vertices, see the constructor
	private Vec3[] mTriangleVertices;
	private size_t mNumTriangleVertices;
	private size_t mCurrentVertex = 0;
	private PhysicsMaterial mMaterial;
	private bool mIsInsideOut;
}

/// <summary>
/// Implementation of GetTrianglesStart/Next that uses a multiple fixed lists of vertices for the triangles. These are transformed into world space when getting the triangles.
/// </summary>
public struct GetTrianglesContextMultiVertexList
{
	public GetTrianglesContextMultiVertexList()
	{
	}

	/// <summary>
	/// Constructor, to be called in GetTrianglesStart
	/// </summary>
	public GetTrianglesContextMultiVertexList(bool inIsInsideOut, PhysicsMaterial inMaterial)
	{
		mMaterial = inMaterial;
		mIsInsideOut = inIsInsideOut;
		// static_assert(sizeof(GetTrianglesContextMultiVertexList) <= sizeof(Shape::GetTrianglesContext), "GetTrianglesContext too small");
		// PORT-TODO(other): IsAligned takes an address and alignof has no C# counterpart; this is the this reference of a struct
		JPH.Assert(IsAligned(this, alignof(GetTrianglesContextMultiVertexList)));
	}

	/// <summary>
	/// Add a mesh part and its transform
	/// </summary>
	public void AddPart(Mat44Arg inLocalToWorld, ReadOnlySpan<Vec3> inTriangleVertices)
	{
		JPH.Assert(inTriangleVertices.Length % 3 == 0);

		// PORT-TODO(type): Part holds the caller's vertex pointer as Vec3[], and a span cannot be stored in a struct
		// PORT-TODO(other): brace initialisation of a struct with no constructor has no rule
		mParts.push_back({ inLocalToWorld, inTriangleVertices, (size_t)inTriangleVertices.Length });
	}

	/// <summary>
	/// @see Shape::GetTrianglesNext
	/// </summary>
	public int GetTrianglesNext(int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials)
	{
		JPH.Assert(inMaxTrianglesRequested >= Shape.cGetTrianglesMinTrianglesRequested);

		int out_index = 0;
		int total_num_vertices = 0;
		int max_vertices_requested = inMaxTrianglesRequested * 3;

		// Loop over parts
		for (; mCurrentPart < mParts.size(); ++mCurrentPart)
		{
			ref readonly Part part = ref mParts[(int)mCurrentPart];

			// Calculate how many vertices to take from this part
			int part_num_vertices = ((int)(part.mNumTriangleVertices - mCurrentVertex) < max_vertices_requested) ? (int)(part.mNumTriangleVertices - mCurrentVertex) : max_vertices_requested;
			if (part_num_vertices == 0)
				break;

			max_vertices_requested -= part_num_vertices;
			total_num_vertices += part_num_vertices;

			if (mIsInsideOut)
			{
				// Store triangles flipped
				for (int v = (int)mCurrentVertex, v_end = v + part_num_vertices; v < v_end; v += 3)
				{
					(part.mLocalToWorld * part.mTriangleVertices[v]).StoreFloat3(outTriangleVertices[out_index++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 2]).StoreFloat3(outTriangleVertices[out_index++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 1]).StoreFloat3(outTriangleVertices[out_index++]);
				}
			}
			else
			{
				// Store triangles
				for (int v = (int)mCurrentVertex, v_end = v + part_num_vertices; v < v_end; v += 3)
				{
					(part.mLocalToWorld * part.mTriangleVertices[v]).StoreFloat3(outTriangleVertices[out_index++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 1]).StoreFloat3(outTriangleVertices[out_index++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 2]).StoreFloat3(outTriangleVertices[out_index++]);
				}
			}

			// Update the current vertex to point to the next vertex to get
			mCurrentVertex += (size_t)part_num_vertices;

			// Check if we completed this part
			if (mCurrentVertex < part.mNumTriangleVertices)
				break;

			// Reset current vertex for the next part
			mCurrentVertex = 0;
		}

		int total_num_triangles = total_num_vertices / 3;

		// Store materials
		// PORT-TODO(type): outMaterials may be null and a span cannot be compared with null; no rule covers a nullable span parameter
		if (outMaterials != null)
			for (int m = 0, m_end = total_num_triangles; m < m_end; ++m)
				outMaterials[m] = mMaterial;

		return total_num_triangles;
	}

	private struct Part
	{
		public Mat44 mLocalToWorld;
		// PORT-TODO(type): pointer to caller-owned vertices, see GetTrianglesContextVertexList
		public Vec3[] mTriangleVertices;
		public size_t mNumTriangleVertices;
	}

	private StaticArray_3<Part> mParts;
	private uint mCurrentPart = 0;
	private size_t mCurrentVertex = 0;
	private PhysicsMaterial mMaterial;
	private bool mIsInsideOut;
}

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
	public GetTrianglesContextVertexList(Vec3Arg positionCOM, QuatArg rotation, Vec3Arg scale, Mat44Arg localTransform, ReadOnlySpan<Vec3> triangleVertices, PhysicsMaterial material)
	{
		mLocalToWorld = Mat44.sRotationTranslation(rotation, positionCOM) * Mat44.sScale(scale) * localTransform;
		mTriangleVertices = triangleVertices.ToArray();
		mNumTriangleVertices = (size_t)triangleVertices.Length;
		mMaterial = material;
		mIsInsideOut = ScaleHelpers.IsInsideOut(scale);
		// static_assert(sizeof(GetTrianglesContextVertexList) <= sizeof(Shape::GetTrianglesContext), "GetTrianglesContext too small");
		// JPH.Assert(IsAligned(this, alignof(GetTrianglesContextVertexList)));
		JPH.Assert(triangleVertices.Length % 3 == 0);
	}

	/// <summary>
	/// @see Shape::GetTrianglesNext
	/// </summary>
	public int GetTrianglesNext(int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials)
	{
		JPH.Assert(maxTrianglesRequested >= Shape.cGetTrianglesMinTrianglesRequested);

		int outIndex = 0;
		int totalNumVertices = ((int)(mNumTriangleVertices - mCurrentVertex) < maxTrianglesRequested * 3) ? (int)(mNumTriangleVertices - mCurrentVertex) : maxTrianglesRequested * 3;

		if (mIsInsideOut)
		{
			// Store triangles flipped
			for (int v = (int)mCurrentVertex, vEnd = v + totalNumVertices; v < vEnd; v += 3)
			{
				(mLocalToWorld * mTriangleVertices[v]).StoreFloat3(out triangleVertices[outIndex++]);
				(mLocalToWorld * mTriangleVertices[v + 2]).StoreFloat3(out triangleVertices[outIndex++]);
				(mLocalToWorld * mTriangleVertices[v + 1]).StoreFloat3(out triangleVertices[outIndex++]);
			}
		}
		else
		{
			// Store triangles
			for (int v = (int)mCurrentVertex, vEnd = v + totalNumVertices; v < vEnd; v += 3)
			{
				(mLocalToWorld * mTriangleVertices[v]).StoreFloat3(out triangleVertices[outIndex++]);
				(mLocalToWorld * mTriangleVertices[v + 1]).StoreFloat3(out triangleVertices[outIndex++]);
				(mLocalToWorld * mTriangleVertices[v + 2]).StoreFloat3(out triangleVertices[outIndex++]);
			}
		}

		// Update the current vertex to point to the next vertex to get
		mCurrentVertex += (size_t)totalNumVertices;
		int totalNumTriangles = totalNumVertices / 3;

		// Store materials
		if (!materials.IsEmpty)
			for (int m = 0, mEnd = totalNumTriangles; m < mEnd; ++m)
				materials[m] = mMaterial;

		return totalNumTriangles;
	}

	/// <summary>
	/// Helper function that creates a vertex list of a half unit sphere (top part)
	/// </summary>
	public static void sCreateHalfUnitSphereTop<A>(ref A vertices, int detailLevel)
		where A : IList<Vec3>, allows ref struct
	{
		sCreateUnitSphereHelper(ref vertices, Vec3.sAxisX(), Vec3.sAxisY(), Vec3.sAxisZ(), detailLevel);
		sCreateUnitSphereHelper(ref vertices, Vec3.sAxisY(), -Vec3.sAxisX(), Vec3.sAxisZ(), detailLevel);
		sCreateUnitSphereHelper(ref vertices, Vec3.sAxisY(), Vec3.sAxisX(), -Vec3.sAxisZ(), detailLevel);
		sCreateUnitSphereHelper(ref vertices, -Vec3.sAxisX(), Vec3.sAxisY(), -Vec3.sAxisZ(), detailLevel);
	}

	/// <summary>
	/// Helper function that creates a vertex list of a half unit sphere (bottom part)
	/// </summary>
	public static void sCreateHalfUnitSphereBottom<A>(ref A vertices, int detailLevel)
		where A : IList<Vec3>, allows ref struct
	{
		sCreateUnitSphereHelper(ref vertices, -Vec3.sAxisX(), -Vec3.sAxisY(), Vec3.sAxisZ(), detailLevel);
		sCreateUnitSphereHelper(ref vertices, -Vec3.sAxisY(), Vec3.sAxisX(), Vec3.sAxisZ(), detailLevel);
		sCreateUnitSphereHelper(ref vertices, Vec3.sAxisX(), -Vec3.sAxisY(), -Vec3.sAxisZ(), detailLevel);
		sCreateUnitSphereHelper(ref vertices, -Vec3.sAxisY(), -Vec3.sAxisX(), -Vec3.sAxisZ(), detailLevel);
	}

	/// <summary>
	/// Helper function that creates an open cylinder of half height 1 and radius 1
	/// </summary>
	public static void sCreateUnitOpenCylinder<A>(ref A vertices, int detailLevel)
		where A : IList<Vec3>, allows ref struct
	{
		Vec3 bottomOffset = new(0.0f, -2.0f, 0.0f);
		int numVerts = 4 * (1 << detailLevel);
		for (int i = 0; i < numVerts; ++i)
		{
			float angle1 = 2.0f * JPH_PI * ((float)i / numVerts);
			float angle2 = 2.0f * JPH_PI * ((float)(i + 1) / numVerts);

			Vec3 t1 = new(Sin(angle1), 1.0f, Cos(angle1));
			Vec3 t2 = new(Sin(angle2), 1.0f, Cos(angle2));
			Vec3 b1 = t1 + bottomOffset;
			Vec3 b2 = t2 + bottomOffset;

			vertices.Add(t1);
			vertices.Add(b1);
			vertices.Add(t2);

			vertices.Add(t2);
			vertices.Add(b1);
			vertices.Add(b2);
		}
	}

	/// <summary>
	/// Recursive helper function for creating a sphere
	/// </summary>
	private static void sCreateUnitSphereHelper<A>(ref A vertices, Vec3Arg v1, Vec3Arg v2, Vec3Arg v3, int level)
		where A : IList<Vec3>, allows ref struct
	{
		Vec3 center1 = (v1 + v2).Normalized();
		Vec3 center2 = (v2 + v3).Normalized();
		Vec3 center3 = (v3 + v1).Normalized();

		if (level > 0)
		{
			int newLevel = level - 1;
			sCreateUnitSphereHelper(ref vertices, v1, center1, center3, newLevel);
			sCreateUnitSphereHelper(ref vertices, center1, center2, center3, newLevel);
			sCreateUnitSphereHelper(ref vertices, center1, v2, center2, newLevel);
			sCreateUnitSphereHelper(ref vertices, center3, center2, v3, newLevel);
		}
		else
		{
			vertices.Add(v1);
			vertices.Add(v2);
			vertices.Add(v3);
		}
	}

	private Mat44 mLocalToWorld;
	private readonly Vec3[] mTriangleVertices;
	private readonly size_t mNumTriangleVertices;
	private size_t mCurrentVertex = 0;
	private readonly PhysicsMaterial mMaterial;
	private readonly bool mIsInsideOut;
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
	public GetTrianglesContextMultiVertexList(bool isInsideOut, PhysicsMaterial material)
	{
		mMaterial = material;
		mIsInsideOut = isInsideOut;
		// static_assert(sizeof(GetTrianglesContextMultiVertexList) <= sizeof(Shape::GetTrianglesContext), "GetTrianglesContext too small");
		// JPH.Assert(IsAligned(this, alignof(GetTrianglesContextMultiVertexList)));
	}

	/// <summary>
	/// Add a mesh part and its transform
	/// </summary>
	public void AddPart(Mat44Arg localToWorld, ReadOnlySpan<Vec3> triangleVertices)
	{
		JPH.Assert(triangleVertices.Length % 3 == 0);

		mParts.push_back(new Part { mLocalToWorld = localToWorld, mTriangleVertices = triangleVertices.ToArray(), mNumTriangleVertices = (size_t)triangleVertices.Length });
	}

	/// <summary>
	/// @see Shape::GetTrianglesNext
	/// </summary>
	public int GetTrianglesNext(int maxTrianglesRequested, Span<Float3> triangleVertices, Span<PhysicsMaterial> materials)
	{
		JPH.Assert(maxTrianglesRequested >= Shape.cGetTrianglesMinTrianglesRequested);

		int outIndex = 0;
		int totalNumVertices = 0;
		int maxVerticesRequested = maxTrianglesRequested * 3;

		// Loop over parts
		for (; mCurrentPart < mParts.size(); ++mCurrentPart)
		{
			ref readonly Part part = ref mParts[(int)mCurrentPart];

			// Calculate how many vertices to take from this part
			int partNumVertices = ((int)(part.mNumTriangleVertices - mCurrentVertex) < maxVerticesRequested) ? (int)(part.mNumTriangleVertices - mCurrentVertex) : maxVerticesRequested;
			if (partNumVertices == 0)
				break;

			maxVerticesRequested -= partNumVertices;
			totalNumVertices += partNumVertices;

			if (mIsInsideOut)
			{
				// Store triangles flipped
				for (int v = (int)mCurrentVertex, vEnd = v + partNumVertices; v < vEnd; v += 3)
				{
					(part.mLocalToWorld * part.mTriangleVertices[v]).StoreFloat3(out triangleVertices[outIndex++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 2]).StoreFloat3(out triangleVertices[outIndex++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 1]).StoreFloat3(out triangleVertices[outIndex++]);
				}
			}
			else
			{
				// Store triangles
				for (int v = (int)mCurrentVertex, vEnd = v + partNumVertices; v < vEnd; v += 3)
				{
					(part.mLocalToWorld * part.mTriangleVertices[v]).StoreFloat3(out triangleVertices[outIndex++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 1]).StoreFloat3(out triangleVertices[outIndex++]);
					(part.mLocalToWorld * part.mTriangleVertices[v + 2]).StoreFloat3(out triangleVertices[outIndex++]);
				}
			}

			// Update the current vertex to point to the next vertex to get
			mCurrentVertex += (size_t)partNumVertices;

			// Check if we completed this part
			if (mCurrentVertex < part.mNumTriangleVertices)
				break;

			// Reset current vertex for the next part
			mCurrentVertex = 0;
		}

		int totalNumTriangles = totalNumVertices / 3;

		// Store materials
		if (!materials.IsEmpty)
			for (int m = 0, mEnd = totalNumTriangles; m < mEnd; ++m)
				materials[m] = mMaterial;

		return totalNumTriangles;
	}

	private struct Part
	{
		public Mat44 mLocalToWorld;
		public Vec3[] mTriangleVertices;
		public size_t mNumTriangleVertices;
	}

	private StaticArray<Part, Storage_3<Part>> mParts;
	private uint mCurrentPart = 0;
	private size_t mCurrentVertex = 0;
	private readonly PhysicsMaterial mMaterial;
	private readonly bool mIsInsideOut;
}

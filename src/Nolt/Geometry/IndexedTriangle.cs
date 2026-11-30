// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Triangle with 32-bit indices
/// </summary>
public struct IndexedTriangleNoMaterial : IHashable
{
	/// <summary>
	/// Constructor
	/// </summary>
	public IndexedTriangleNoMaterial(uint32 inI1, uint32 inI2, uint32 inI3)
	{
		mIdx[0] = inI1;
		mIdx[1] = inI2;
		mIdx[2] = inI3;
	}

	/// <summary>
	/// Check if two triangles are identical
	/// </summary>
	public static bool operator ==(in IndexedTriangleNoMaterial inLHS, in IndexedTriangleNoMaterial inRHS)
	{
		return inLHS.mIdx[0] == inRHS.mIdx[0] && inLHS.mIdx[1] == inRHS.mIdx[1] && inLHS.mIdx[2] == inRHS.mIdx[2];
	}

	// Required by C#: not in the source
	public static bool operator !=(in IndexedTriangleNoMaterial inLHS, in IndexedTriangleNoMaterial inRHS)
	{
		return !(inLHS == inRHS);
	}

	// Required by C#: not in the source
	public override readonly bool Equals(object inObj)
	{
		return inObj is IndexedTriangleNoMaterial other && this == other;
	}

	// Required by C#: not in the source
	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>
	/// Check if two triangles are equivalent (using the same vertices)
	/// </summary>
	public readonly bool IsEquivalent(in IndexedTriangleNoMaterial inRHS)
	{
		return (mIdx[0] == inRHS.mIdx[0] && mIdx[1] == inRHS.mIdx[1] && mIdx[2] == inRHS.mIdx[2])
			|| (mIdx[0] == inRHS.mIdx[1] && mIdx[1] == inRHS.mIdx[2] && mIdx[2] == inRHS.mIdx[0])
			|| (mIdx[0] == inRHS.mIdx[2] && mIdx[1] == inRHS.mIdx[0] && mIdx[2] == inRHS.mIdx[1]);
	}

	/// <summary>
	/// Check if two triangles are opposite (using the same vertices but in opposing order)
	/// </summary>
	public readonly bool IsOpposite(in IndexedTriangleNoMaterial inRHS)
	{
		return (mIdx[0] == inRHS.mIdx[0] && mIdx[1] == inRHS.mIdx[2] && mIdx[2] == inRHS.mIdx[1])
			|| (mIdx[0] == inRHS.mIdx[1] && mIdx[1] == inRHS.mIdx[0] && mIdx[2] == inRHS.mIdx[2])
			|| (mIdx[0] == inRHS.mIdx[2] && mIdx[1] == inRHS.mIdx[1] && mIdx[2] == inRHS.mIdx[0]);
	}

	/// <summary>
	/// Check if triangle is degenerate
	/// </summary>
	public readonly bool IsDegenerate(VertexList inVertices)
	{
		Vec3 v0 = new Vec3(inVertices[(int)mIdx[0]]);
		Vec3 v1 = new Vec3(inVertices[(int)mIdx[1]]);
		Vec3 v2 = new Vec3(inVertices[(int)mIdx[2]]);

		return (v1 - v0).Cross(v2 - v0).IsNearZero();
	}

	/// <summary>
	/// Rotate the vertices so that the second vertex becomes first etc. This does not change the represented triangle.
	/// </summary>
	public void Rotate()
	{
		uint32 tmp = mIdx[0];
		mIdx[0] = mIdx[1];
		mIdx[1] = mIdx[2];
		mIdx[2] = tmp;
	}

	/// <summary>
	/// Get center of triangle
	/// </summary>
	public readonly Vec3 GetCentroid(VertexList inVertices)
	{
		return (new Vec3(inVertices[(int)mIdx[0]]) + new Vec3(inVertices[(int)mIdx[1]]) + new Vec3(inVertices[(int)mIdx[2]])) / 3.0f;
	}

	/// <summary>
	/// Get the hash value of this structure
	/// </summary>
	public readonly uint64 GetHash()
	{
		// static_assert(sizeof(IndexedTriangleNoMaterial) == 3 * sizeof(uint32), "Class should have no padding");
		return HashBytes(in this);
	}

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mIdx_Array
	{
		private uint32 mElement0;
	}

	public mIdx_Array mIdx;
}

/// <summary>
/// Triangle with 32-bit indices and material index
/// </summary>
public struct IndexedTriangle : IHashable, IEquatable<IndexedTriangle>
{
	// Members of IndexedTriangleNoMaterial

	/// <summary>
	/// Check if two triangles are equivalent (using the same vertices)
	/// </summary>
	public readonly bool IsEquivalent(in IndexedTriangleNoMaterial inRHS)
	{
		return (mIdx[0] == inRHS.mIdx[0] && mIdx[1] == inRHS.mIdx[1] && mIdx[2] == inRHS.mIdx[2])
			|| (mIdx[0] == inRHS.mIdx[1] && mIdx[1] == inRHS.mIdx[2] && mIdx[2] == inRHS.mIdx[0])
			|| (mIdx[0] == inRHS.mIdx[2] && mIdx[1] == inRHS.mIdx[0] && mIdx[2] == inRHS.mIdx[1]);
	}

	/// <summary>
	/// Check if two triangles are opposite (using the same vertices but in opposing order)
	/// </summary>
	public readonly bool IsOpposite(in IndexedTriangleNoMaterial inRHS)
	{
		return (mIdx[0] == inRHS.mIdx[0] && mIdx[1] == inRHS.mIdx[2] && mIdx[2] == inRHS.mIdx[1])
			|| (mIdx[0] == inRHS.mIdx[1] && mIdx[1] == inRHS.mIdx[0] && mIdx[2] == inRHS.mIdx[2])
			|| (mIdx[0] == inRHS.mIdx[2] && mIdx[1] == inRHS.mIdx[1] && mIdx[2] == inRHS.mIdx[0]);
	}

	/// <summary>
	/// Check if triangle is degenerate
	/// </summary>
	public readonly bool IsDegenerate(VertexList inVertices)
	{
		Vec3 v0 = new Vec3(inVertices[(int)mIdx[0]]);
		Vec3 v1 = new Vec3(inVertices[(int)mIdx[1]]);
		Vec3 v2 = new Vec3(inVertices[(int)mIdx[2]]);

		return (v1 - v0).Cross(v2 - v0).IsNearZero();
	}

	/// <summary>
	/// Rotate the vertices so that the second vertex becomes first etc. This does not change the represented triangle.
	/// </summary>
	public void Rotate()
	{
		uint32 tmp = mIdx[0];
		mIdx[0] = mIdx[1];
		mIdx[1] = mIdx[2];
		mIdx[2] = tmp;
	}

	/// <summary>
	/// Get center of triangle
	/// </summary>
	public readonly Vec3 GetCentroid(VertexList inVertices)
	{
		return (new Vec3(inVertices[(int)mIdx[0]]) + new Vec3(inVertices[(int)mIdx[1]]) + new Vec3(inVertices[(int)mIdx[2]])) / 3.0f;
	}

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mIdx_Array
	{
		private uint32 mElement0;
	}

	public mIdx_Array mIdx;

	public static implicit operator IndexedTriangleNoMaterial(in IndexedTriangle inValue)
	{
		return new IndexedTriangleNoMaterial(inValue.mIdx[0], inValue.mIdx[1], inValue.mIdx[2]);
	}

	// Members of IndexedTriangle

	public IndexedTriangle()
	{
	}

	/// <summary>
	/// Constructor (inherited from IndexedTriangleNoMaterial by using-declaration)
	/// </summary>
	public IndexedTriangle(uint32 inI1, uint32 inI2, uint32 inI3)
	{
		mIdx[0] = inI1;
		mIdx[1] = inI2;
		mIdx[2] = inI3;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public IndexedTriangle(uint32 inI1, uint32 inI2, uint32 inI3, uint32 inMaterialIndex, uint inUserData = 0)
	{
		mIdx[0] = inI1;
		mIdx[1] = inI2;
		mIdx[2] = inI3;
		mMaterialIndex = inMaterialIndex;
		mUserData = inUserData;
	}

	/// <summary>
	/// Check if two triangles are identical
	/// </summary>
	public static bool operator ==(in IndexedTriangle inLHS, in IndexedTriangle inRHS)
	{
		return inLHS.mMaterialIndex == inRHS.mMaterialIndex && inLHS.mUserData == inRHS.mUserData && (IndexedTriangleNoMaterial)inLHS == (IndexedTriangleNoMaterial)inRHS;
	}

	// Required by C#: not in the source
	public static bool operator !=(in IndexedTriangle inLHS, in IndexedTriangle inRHS)
	{
		return !(inLHS == inRHS);
	}

	// Required by C#: not in the source
	public override readonly bool Equals(object inObj)
	{
		return inObj is IndexedTriangle other && this == other;
	}

	// Port: so that the hash table's default KeyEqual compares without boxing
	public readonly bool Equals(IndexedTriangle inRHS)
	{
		return this == inRHS;
	}

	// Required by C#: not in the source
	public override readonly int GetHashCode()
	{
		return (int)GetHash();
	}

	/// <summary>
	/// Rotate the vertices so that the lowest vertex becomes the first. This does not change the represented triangle.
	/// </summary>
	public readonly IndexedTriangle GetLowestIndexFirst()
	{
		if (mIdx[0] < mIdx[1])
		{
			if (mIdx[0] < mIdx[2])
				return new IndexedTriangle(mIdx[0], mIdx[1], mIdx[2], mMaterialIndex, mUserData); // 0 is smallest
			else
				return new IndexedTriangle(mIdx[2], mIdx[0], mIdx[1], mMaterialIndex, mUserData); // 2 is smallest
		}
		else
		{
			if (mIdx[1] < mIdx[2])
				return new IndexedTriangle(mIdx[1], mIdx[2], mIdx[0], mMaterialIndex, mUserData); // 1 is smallest
			else
				return new IndexedTriangle(mIdx[2], mIdx[0], mIdx[1], mMaterialIndex, mUserData); // 2 is smallest
		}
	}

	/// <summary>
	/// Get the hash value of this structure
	/// </summary>
	public readonly uint64 GetHash()
	{
		// static_assert(sizeof(IndexedTriangle) == 5 * sizeof(uint32), "Class should have no padding");
		return HashBytes(in this);
	}

	public uint32 mMaterialIndex = 0;

	/// <summary>
	/// User data that can be used for anything by the application, e.g. for tracking the original index of the triangle
	/// </summary>
	public uint32 mUserData = 0;
}

// using IndexedTriangleNoMaterialList = Array<IndexedTriangleNoMaterial>;
// using IndexedTriangleList = Array<IndexedTriangle>;

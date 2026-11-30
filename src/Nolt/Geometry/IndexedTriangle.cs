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
	public IndexedTriangleNoMaterial(uint i1, uint i2, uint i3)
	{
		Idx[0] = i1;
		Idx[1] = i2;
		Idx[2] = i3;
	}

	/// <summary>
	/// Check if two triangles are identical
	/// </summary>
	public static bool operator ==(in IndexedTriangleNoMaterial lhs, in IndexedTriangleNoMaterial rhs) => lhs.Idx[0] == rhs.Idx[0] && lhs.Idx[1] == rhs.Idx[1] && lhs.Idx[2] == rhs.Idx[2];

	// Required by C#: not in the source
	public static bool operator !=(in IndexedTriangleNoMaterial lhs, in IndexedTriangleNoMaterial rhs) => !(lhs == rhs);

	// Required by C#: not in the source
	public override readonly bool Equals(object obj) => obj is IndexedTriangleNoMaterial other && this == other;

	// Required by C#: not in the source
	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Check if two triangles are equivalent (using the same vertices)
	/// </summary>
	public readonly bool IsEquivalent(in IndexedTriangleNoMaterial rhs)
	{
		return (Idx[0] == rhs.Idx[0] && Idx[1] == rhs.Idx[1] && Idx[2] == rhs.Idx[2])
			|| (Idx[0] == rhs.Idx[1] && Idx[1] == rhs.Idx[2] && Idx[2] == rhs.Idx[0])
			|| (Idx[0] == rhs.Idx[2] && Idx[1] == rhs.Idx[0] && Idx[2] == rhs.Idx[1]);
	}

	/// <summary>
	/// Check if two triangles are opposite (using the same vertices but in opposing order)
	/// </summary>
	public readonly bool IsOpposite(in IndexedTriangleNoMaterial rhs)
	{
		return (Idx[0] == rhs.Idx[0] && Idx[1] == rhs.Idx[2] && Idx[2] == rhs.Idx[1])
			|| (Idx[0] == rhs.Idx[1] && Idx[1] == rhs.Idx[0] && Idx[2] == rhs.Idx[2])
			|| (Idx[0] == rhs.Idx[2] && Idx[1] == rhs.Idx[1] && Idx[2] == rhs.Idx[0]);
	}

	/// <summary>
	/// Check if triangle is degenerate
	/// </summary>
	public readonly bool IsDegenerate(VertexList vertices)
	{
		Vec3 v0 = new(vertices[(int)Idx[0]]);
		Vec3 v1 = new(vertices[(int)Idx[1]]);
		Vec3 v2 = new(vertices[(int)Idx[2]]);

		return (v1 - v0).Cross(v2 - v0).IsNearZero();
	}

	/// <summary>
	/// Rotate the vertices so that the second vertex becomes first etc. This does not change the represented triangle.
	/// </summary>
	public void Rotate()
	{
		uint tmp = Idx[0];
		Idx[0] = Idx[1];
		Idx[1] = Idx[2];
		Idx[2] = tmp;
	}

	/// <summary>
	/// Get center of triangle
	/// </summary>
	public readonly Vec3 GetCentroid(VertexList vertices) => (new Vec3(vertices[(int)Idx[0]]) + new Vec3(vertices[(int)Idx[1]]) + new Vec3(vertices[(int)Idx[2]])) / 3.0f;

	/// <summary>
	/// Get the hash value of this structure
	/// </summary>
	public readonly ulong GetHash() =>
		// static_assert(sizeof(IndexedTriangleNoMaterial) == 3 * sizeof(uint32), "Class should have no padding");
		HashBytes(in this);

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mIdx_Array
	{
		private uint _element0;
	}

	public mIdx_Array Idx;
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
	public readonly bool IsEquivalent(in IndexedTriangleNoMaterial rhs)
	{
		return (Idx[0] == rhs.Idx[0] && Idx[1] == rhs.Idx[1] && Idx[2] == rhs.Idx[2])
			|| (Idx[0] == rhs.Idx[1] && Idx[1] == rhs.Idx[2] && Idx[2] == rhs.Idx[0])
			|| (Idx[0] == rhs.Idx[2] && Idx[1] == rhs.Idx[0] && Idx[2] == rhs.Idx[1]);
	}

	/// <summary>
	/// Check if two triangles are opposite (using the same vertices but in opposing order)
	/// </summary>
	public readonly bool IsOpposite(in IndexedTriangleNoMaterial rhs)
	{
		return (Idx[0] == rhs.Idx[0] && Idx[1] == rhs.Idx[2] && Idx[2] == rhs.Idx[1])
			|| (Idx[0] == rhs.Idx[1] && Idx[1] == rhs.Idx[0] && Idx[2] == rhs.Idx[2])
			|| (Idx[0] == rhs.Idx[2] && Idx[1] == rhs.Idx[1] && Idx[2] == rhs.Idx[0]);
	}

	/// <summary>
	/// Check if triangle is degenerate
	/// </summary>
	public readonly bool IsDegenerate(VertexList vertices)
	{
		Vec3 v0 = new(vertices[(int)Idx[0]]);
		Vec3 v1 = new(vertices[(int)Idx[1]]);
		Vec3 v2 = new(vertices[(int)Idx[2]]);

		return (v1 - v0).Cross(v2 - v0).IsNearZero();
	}

	/// <summary>
	/// Rotate the vertices so that the second vertex becomes first etc. This does not change the represented triangle.
	/// </summary>
	public void Rotate()
	{
		uint tmp = Idx[0];
		Idx[0] = Idx[1];
		Idx[1] = Idx[2];
		Idx[2] = tmp;
	}

	/// <summary>
	/// Get center of triangle
	/// </summary>
	public readonly Vec3 GetCentroid(VertexList vertices) => (new Vec3(vertices[(int)Idx[0]]) + new Vec3(vertices[(int)Idx[1]]) + new Vec3(vertices[(int)Idx[2]])) / 3.0f;

	[System.Runtime.CompilerServices.InlineArray(3)]
	public struct mIdx_Array
	{
		private uint _element0;
	}

	public mIdx_Array Idx;

	public static implicit operator IndexedTriangleNoMaterial(in IndexedTriangle value) => new IndexedTriangleNoMaterial(value.Idx[0], value.Idx[1], value.Idx[2]);

	// Members of IndexedTriangle

	public IndexedTriangle()
	{
	}

	/// <summary>
	/// Constructor (inherited from IndexedTriangleNoMaterial by using-declaration)
	/// </summary>
	public IndexedTriangle(uint i1, uint i2, uint i3)
	{
		Idx[0] = i1;
		Idx[1] = i2;
		Idx[2] = i3;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public IndexedTriangle(uint i1, uint i2, uint i3, uint materialIndex, uint userData = 0)
	{
		Idx[0] = i1;
		Idx[1] = i2;
		Idx[2] = i3;
		MaterialIndex = materialIndex;
		UserData = userData;
	}

	/// <summary>
	/// Check if two triangles are identical
	/// </summary>
	public static bool operator ==(in IndexedTriangle lhs, in IndexedTriangle rhs) => lhs.MaterialIndex == rhs.MaterialIndex && lhs.UserData == rhs.UserData && (IndexedTriangleNoMaterial)lhs == (IndexedTriangleNoMaterial)rhs;

	// Required by C#: not in the source
	public static bool operator !=(in IndexedTriangle lhs, in IndexedTriangle rhs) => !(lhs == rhs);

	// Required by C#: not in the source
	public override readonly bool Equals(object obj) => obj is IndexedTriangle other && this == other;

	// Port: so that the hash table's default KeyEqual compares without boxing
	public readonly bool Equals(IndexedTriangle rhs) => this == rhs;

	// Required by C#: not in the source
	public override readonly int GetHashCode() => (int)GetHash();

	/// <summary>
	/// Rotate the vertices so that the lowest vertex becomes the first. This does not change the represented triangle.
	/// </summary>
	public readonly IndexedTriangle GetLowestIndexFirst()
	{
		if (Idx[0] < Idx[1])
		{
			if (Idx[0] < Idx[2])
				return new IndexedTriangle(Idx[0], Idx[1], Idx[2], MaterialIndex, UserData); // 0 is smallest
			else
				return new IndexedTriangle(Idx[2], Idx[0], Idx[1], MaterialIndex, UserData); // 2 is smallest
		}
		else
		{
			if (Idx[1] < Idx[2])
				return new IndexedTriangle(Idx[1], Idx[2], Idx[0], MaterialIndex, UserData); // 1 is smallest
			else
				return new IndexedTriangle(Idx[2], Idx[0], Idx[1], MaterialIndex, UserData); // 2 is smallest
		}
	}

	/// <summary>
	/// Get the hash value of this structure
	/// </summary>
	public readonly ulong GetHash() =>
		// static_assert(sizeof(IndexedTriangle) == 5 * sizeof(uint32), "Class should have no padding");
		HashBytes(in this);

	public uint MaterialIndex = 0;

	/// <summary>
	/// User data that can be used for anything by the application, e.g. for tracking the original index of the triangle
	/// </summary>
	public uint UserData = 0;
}

// using IndexedTriangleNoMaterialList = Array<IndexedTriangleNoMaterial>;
// using IndexedTriangleList = Array<IndexedTriangle>;

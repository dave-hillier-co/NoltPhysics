// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Float3 sIndexifyGetFloat3(TriangleList inTriangles, uint32 inVertexIndex)
	{
		return inTriangles[(int)(inVertexIndex / 3)].mV[(int)(inVertexIndex % 3)];
	}

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec3 sIndexifyGetVec3(TriangleList inTriangles, uint32 inVertexIndex)
	{
		return Vec3.sLoadFloat3Unsafe(sIndexifyGetFloat3(inTriangles, inVertexIndex));
	}

	private static void sIndexifyVerticesBruteForce(TriangleList inTriangles, ReadOnlySpan<uint32> inVertexIndices, ref List<uint32> ioWeldedVertices, float inVertexWeldDistance)
	{
		float weld_dist_sq = Square(inVertexWeldDistance);

		// Compare every vertex
		for (int v1_idx = 0; v1_idx < inVertexIndices.Length; ++v1_idx)
		{
			Vec3 v1 = sIndexifyGetVec3(inTriangles, inVertexIndices[v1_idx]);

			// with every other vertex...
			for (int v2_idx = v1_idx + 1; v2_idx < inVertexIndices.Length; ++v2_idx)
			{
				Vec3 v2 = sIndexifyGetVec3(inTriangles, inVertexIndices[v2_idx]);

				// If they're weldable
				if ((v2 - v1).LengthSq() <= weld_dist_sq)
				{
					// Find the lowest indices both indices link to
					uint32 idx1 = inVertexIndices[v1_idx];
					for (;;)
					{
						uint32 new_idx1 = ioWeldedVertices[(int)idx1];
						if (new_idx1 >= idx1)
							break;
						idx1 = new_idx1;
					}
					uint32 idx2 = inVertexIndices[v2_idx];
					for (;;)
					{
						uint32 new_idx2 = ioWeldedVertices[(int)idx2];
						if (new_idx2 >= idx2)
							break;
						idx2 = new_idx2;
					}

					// Order the vertices
					uint32 lowest = (idx2 < idx1 ? idx2 : idx1);
					uint32 highest = (idx1 < idx2 ? idx2 : idx1);

					// Link highest to lowest
					ioWeldedVertices[(int)highest] = lowest;

					// Also update the vertices we started from to avoid creating long chains
					ioWeldedVertices[(int)inVertexIndices[v1_idx]] = lowest;
					ioWeldedVertices[(int)inVertexIndices[v2_idx]] = lowest;
					break;
				}
			}
		}
	}

	private static void sIndexifyVerticesRecursively(TriangleList inTriangles, Span<uint32> ioVertexIndices, Span<uint32> ioScratch, ref List<uint32> ioWeldedVertices, float inVertexWeldDistance, uint inMaxRecursion)
	{
		// Check if we have few enough vertices to do a brute force search
		// Or if we've recursed too deep (this means we chipped off a few vertices each iteration because all points are very close)
		if (ioVertexIndices.Length <= 8 || inMaxRecursion == 0)
		{
			sIndexifyVerticesBruteForce(inTriangles, ioVertexIndices, ref ioWeldedVertices, inVertexWeldDistance);
			return;
		}

		// Calculate bounds
		AABox bounds = new AABox();
		for (int v = 0; v < ioVertexIndices.Length; ++v)
			bounds.Encapsulate(sIndexifyGetVec3(inTriangles, ioVertexIndices[v]));

		// Determine split plane
		int split_axis = bounds.GetExtent().GetHighestComponentIndex();
		float split_value = bounds.GetCenter()[(uint)split_axis];

		// Partition vertices
		int v_read = 0, v_write = 0, v_end = ioVertexIndices.Length;
		int scratch = 0;
		while (v_read < v_end)
		{
			// Calculate distance to plane
			float distance_to_split_plane = sIndexifyGetFloat3(inTriangles, ioVertexIndices[v_read])[split_axis] - split_value;
			if (distance_to_split_plane < -inVertexWeldDistance)
			{
				// Vertex is on the right side
				ioVertexIndices[v_write] = ioVertexIndices[v_read];
				++v_read;
				++v_write;
			}
			else if (distance_to_split_plane > inVertexWeldDistance)
			{
				// Vertex is on the wrong side, swap with the last vertex
				--v_end;
				(ioVertexIndices[v_read], ioVertexIndices[v_end]) = (ioVertexIndices[v_end], ioVertexIndices[v_read]);
			}
			else
			{
				// Vertex is too close to the split plane, it goes on both sides
				ioScratch[scratch++] = ioVertexIndices[v_read++];
			}
		}

		// Check if we made any progress
		uint num_vertices_on_both_sides = (uint)scratch;
		if (num_vertices_on_both_sides == (uint)ioVertexIndices.Length)
		{
			sIndexifyVerticesBruteForce(inTriangles, ioVertexIndices, ref ioWeldedVertices, inVertexWeldDistance);
			return;
		}

		// Calculate how we classified the vertices
		uint num_vertices_left = (uint)v_write;
		uint num_vertices_right = (uint)(ioVertexIndices.Length - v_end);
		JPH.Assert(num_vertices_left + num_vertices_right + num_vertices_on_both_sides == (uint)ioVertexIndices.Length);
		ioScratch.Slice(0, (int)num_vertices_on_both_sides).CopyTo(ioVertexIndices.Slice(v_write));

		// Recurse
		uint max_recursion = inMaxRecursion - 1;
		sIndexifyVerticesRecursively(inTriangles, ioVertexIndices.Slice(0, (int)(num_vertices_left + num_vertices_on_both_sides)), ioScratch, ref ioWeldedVertices, inVertexWeldDistance, max_recursion);
		sIndexifyVerticesRecursively(inTriangles, ioVertexIndices.Slice((int)num_vertices_left, (int)(num_vertices_right + num_vertices_on_both_sides)), ioScratch, ref ioWeldedVertices, inVertexWeldDistance, max_recursion);
	}

	/// <summary>
	/// Take a list of triangles and get the unique set of vertices and use them to create indexed triangles.
	/// Vertices that are less than inVertexWeldDistance apart will be combined to a single vertex.
	/// </summary>
	public static void Indexify(TriangleList inTriangles, ref VertexList outVertices, ref IndexedTriangleList outTriangles, float inVertexWeldDistance = 1.0e-4f)
	{
		uint num_triangles = (uint)inTriangles.Count;
		uint num_vertices = num_triangles * 3;

		// Create a list of all vertex indices
		List<uint32> vertex_indices = new List<uint32>();
		vertex_indices.Resize((int)num_vertices);
		for (uint i = 0; i < num_vertices; ++i)
			vertex_indices[(int)i] = i;

		// Link each vertex to itself
		List<uint32> welded_vertices = new List<uint32>();
		welded_vertices.Resize((int)num_vertices);
		for (uint i = 0; i < num_vertices; ++i)
			welded_vertices[(int)i] = i;

		// A scope to free memory used by the scratch array
		{
			// Some scratch memory, used for the vertices that fall in both partitions
			List<uint32> scratch = new List<uint32>();
			scratch.Resize((int)num_vertices);

			// Recursively split the vertices
			sIndexifyVerticesRecursively(inTriangles, CollectionsMarshal.AsSpan(vertex_indices), CollectionsMarshal.AsSpan(scratch), ref welded_vertices, inVertexWeldDistance, 32);
		}

		// Do a pass to complete the welding, linking each vertex to the vertex it is welded to
		// (and since we're going from 0 to N we can be sure that the vertex we're linking to is already linked to the lowest vertex)
		uint num_resulting_vertices = 0;
		for (uint i = 0; i < num_vertices; ++i)
		{
			JPH.Assert(welded_vertices[(int)welded_vertices[(int)i]] <= welded_vertices[(int)i]);
			welded_vertices[(int)i] = welded_vertices[(int)welded_vertices[(int)i]];
			if (welded_vertices[(int)i] == i)
				++num_resulting_vertices;
		}

		// Collect the vertices
		outVertices.Clear();
		outVertices.EnsureCapacity((int)num_resulting_vertices);
		for (uint i = 0; i < num_vertices; ++i)
			if (welded_vertices[(int)i] == i)
			{
				// New vertex
				welded_vertices[(int)i] = (uint32)outVertices.Count;
				outVertices.Add(sIndexifyGetFloat3(inTriangles, i));
			}
			else
			{
				// Reused vertex, remap index
				welded_vertices[(int)i] = welded_vertices[(int)welded_vertices[(int)i]];
			}

		// Create indexed triangles
		outTriangles.Clear();
		outTriangles.EnsureCapacity((int)num_triangles);
		for (uint t = 0; t < num_triangles; ++t)
		{
			IndexedTriangle it = new IndexedTriangle();
			it.mMaterialIndex = inTriangles[(int)t].mMaterialIndex;
			it.mUserData = inTriangles[(int)t].mUserData;
			for (int v = 0; v < 3; ++v)
				it.mIdx[v] = welded_vertices[(int)(t * 3 + (uint)v)];
			if (!it.IsDegenerate(outVertices))
				outTriangles.Add(it);
		}
	}

	/// <summary>
	/// Take a list of indexed triangles and unpack them
	/// </summary>
	public static void Deindexify(VertexList inVertices, IndexedTriangleList inTriangles, ref TriangleList outTriangles)
	{
		outTriangles.Resize(inTriangles.Count);
		for (size_t t = 0; t < (size_t)inTriangles.Count; ++t)
		{
			ref readonly IndexedTriangle @in = ref CollectionsMarshal.AsSpan(inTriangles)[(int)t];
			ref Triangle @out = ref CollectionsMarshal.AsSpan(outTriangles)[(int)t];
			@out.mMaterialIndex = @in.mMaterialIndex;
			@out.mUserData = @in.mUserData;
			for (int v = 0; v < 3; ++v)
				@out.mV[v] = inVertices[(int)@in.mIdx[v]];
		}
	}
}

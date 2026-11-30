// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class JPH
{
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Float3 sIndexifyGetFloat3(TriangleList triangles, uint32 vertexIndex) => triangles[(int)(vertexIndex / 3)].mV[(int)(vertexIndex % 3)];

	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static Vec3 sIndexifyGetVec3(TriangleList triangles, uint32 vertexIndex) => Vec3.sLoadFloat3Unsafe(sIndexifyGetFloat3(triangles, vertexIndex));

	private static void sIndexifyVerticesBruteForce(TriangleList triangles, ReadOnlySpan<uint32> vertexIndices, ref List<uint32> weldedVertices, float vertexWeldDistance)
	{
		float weldDistSq = Square(vertexWeldDistance);

		// Compare every vertex
		for (int v1Idx = 0; v1Idx < vertexIndices.Length; ++v1Idx)
		{
			Vec3 v1 = sIndexifyGetVec3(triangles, vertexIndices[v1Idx]);

			// with every other vertex...
			for (int v2Idx = v1Idx + 1; v2Idx < vertexIndices.Length; ++v2Idx)
			{
				Vec3 v2 = sIndexifyGetVec3(triangles, vertexIndices[v2Idx]);

				// If they're weldable
				if ((v2 - v1).LengthSq() <= weldDistSq)
				{
					// Find the lowest indices both indices link to
					uint32 idx1 = vertexIndices[v1Idx];
					for (;;)
					{
						uint32 newIdx1 = weldedVertices[(int)idx1];
						if (newIdx1 >= idx1)
							break;
						idx1 = newIdx1;
					}
					uint32 idx2 = vertexIndices[v2Idx];
					for (;;)
					{
						uint32 newIdx2 = weldedVertices[(int)idx2];
						if (newIdx2 >= idx2)
							break;
						idx2 = newIdx2;
					}

					// Order the vertices
					uint32 lowest = (idx2 < idx1 ? idx2 : idx1);
					uint32 highest = (idx1 < idx2 ? idx2 : idx1);

					// Link highest to lowest
					weldedVertices[(int)highest] = lowest;

					// Also update the vertices we started from to avoid creating long chains
					weldedVertices[(int)vertexIndices[v1Idx]] = lowest;
					weldedVertices[(int)vertexIndices[v2Idx]] = lowest;
					break;
				}
			}
		}
	}

	private static void sIndexifyVerticesRecursively(TriangleList triangles, Span<uint32> vertexIndices, Span<uint32> ioScratch, ref List<uint32> weldedVertices, float vertexWeldDistance, uint maxRecursion)
	{
		// Check if we have few enough vertices to do a brute force search
		// Or if we've recursed too deep (this means we chipped off a few vertices each iteration because all points are very close)
		if (vertexIndices.Length <= 8 || maxRecursion == 0)
		{
			sIndexifyVerticesBruteForce(triangles, vertexIndices, ref weldedVertices, vertexWeldDistance);
			return;
		}

		// Calculate bounds
		AABox bounds = new();
		for (int v = 0; v < vertexIndices.Length; ++v)
			bounds.Encapsulate(sIndexifyGetVec3(triangles, vertexIndices[v]));

		// Determine split plane
		int splitAxis = bounds.GetExtent().GetHighestComponentIndex();
		float splitValue = bounds.GetCenter()[(uint)splitAxis];

		// Partition vertices
		int vRead = 0, vWrite = 0, vEnd = vertexIndices.Length;
		int scratch = 0;
		while (vRead < vEnd)
		{
			// Calculate distance to plane
			float distanceToSplitPlane = sIndexifyGetFloat3(triangles, vertexIndices[vRead])[splitAxis] - splitValue;
			if (distanceToSplitPlane < -vertexWeldDistance)
			{
				// Vertex is on the right side
				vertexIndices[vWrite] = vertexIndices[vRead];
				++vRead;
				++vWrite;
			}
			else if (distanceToSplitPlane > vertexWeldDistance)
			{
				// Vertex is on the wrong side, swap with the last vertex
				--vEnd;
				(vertexIndices[vRead], vertexIndices[vEnd]) = (vertexIndices[vEnd], vertexIndices[vRead]);
			}
			else
			{
				// Vertex is too close to the split plane, it goes on both sides
				ioScratch[scratch++] = vertexIndices[vRead++];
			}
		}

		// Check if we made any progress
		uint numVerticesOnBothSides = (uint)scratch;
		if (numVerticesOnBothSides == (uint)vertexIndices.Length)
		{
			sIndexifyVerticesBruteForce(triangles, vertexIndices, ref weldedVertices, vertexWeldDistance);
			return;
		}

		// Calculate how we classified the vertices
		uint numVerticesLeft = (uint)vWrite;
		uint numVerticesRight = (uint)(vertexIndices.Length - vEnd);
		JPH.Assert(numVerticesLeft + numVerticesRight + numVerticesOnBothSides == (uint)vertexIndices.Length);
		ioScratch.Slice(0, (int)numVerticesOnBothSides).CopyTo(vertexIndices.Slice(vWrite));

		// Recurse
		uint max_recursion = maxRecursion - 1;
		sIndexifyVerticesRecursively(triangles, vertexIndices.Slice(0, (int)(numVerticesLeft + numVerticesOnBothSides)), ioScratch, ref weldedVertices, vertexWeldDistance, max_recursion);
		sIndexifyVerticesRecursively(triangles, vertexIndices.Slice((int)numVerticesLeft, (int)(numVerticesRight + numVerticesOnBothSides)), ioScratch, ref weldedVertices, vertexWeldDistance, max_recursion);
	}

	/// <summary>
	/// Take a list of triangles and get the unique set of vertices and use them to create indexed triangles.
	/// Vertices that are less than inVertexWeldDistance apart will be combined to a single vertex.
	/// </summary>
	public static void Indexify(TriangleList inTriangles, ref VertexList vertices, ref IndexedTriangleList outTriangles, float vertexWeldDistance = 1.0e-4f)
	{
		uint numTriangles = (uint)inTriangles.Count;
		uint numVertices = numTriangles * 3;

		// Create a list of all vertex indices
		List<uint32> vertexIndices = new();
		vertexIndices.Resize((int)numVertices);
		for (uint i = 0; i < numVertices; ++i)
			vertexIndices[(int)i] = i;

		// Link each vertex to itself
		List<uint32> weldedVertices = new();
		weldedVertices.Resize((int)numVertices);
		for (uint i = 0; i < numVertices; ++i)
			weldedVertices[(int)i] = i;

		// A scope to free memory used by the scratch array
		{
			// Some scratch memory, used for the vertices that fall in both partitions
			List<uint32> scratch = new();
			scratch.Resize((int)numVertices);

			// Recursively split the vertices
			sIndexifyVerticesRecursively(inTriangles, CollectionsMarshal.AsSpan(vertexIndices), CollectionsMarshal.AsSpan(scratch), ref weldedVertices, vertexWeldDistance, 32);
		}

		// Do a pass to complete the welding, linking each vertex to the vertex it is welded to
		// (and since we're going from 0 to N we can be sure that the vertex we're linking to is already linked to the lowest vertex)
		uint numResultingVertices = 0;
		for (uint i = 0; i < numVertices; ++i)
		{
			JPH.Assert(weldedVertices[(int)weldedVertices[(int)i]] <= weldedVertices[(int)i]);
			weldedVertices[(int)i] = weldedVertices[(int)weldedVertices[(int)i]];
			if (weldedVertices[(int)i] == i)
				++numResultingVertices;
		}

		// Collect the vertices
		vertices.Clear();
		vertices.EnsureCapacity((int)numResultingVertices);
		for (uint i = 0; i < numVertices; ++i)
			if (weldedVertices[(int)i] == i)
			{
				// New vertex
				weldedVertices[(int)i] = (uint32)vertices.Count;
				vertices.Add(sIndexifyGetFloat3(inTriangles, i));
			}
			else
			{
				// Reused vertex, remap index
				weldedVertices[(int)i] = weldedVertices[(int)weldedVertices[(int)i]];
			}

		// Create indexed triangles
		outTriangles.Clear();
		outTriangles.EnsureCapacity((int)numTriangles);
		for (uint t = 0; t < numTriangles; ++t)
		{
			IndexedTriangle it = new();
			it.mMaterialIndex = inTriangles[(int)t].mMaterialIndex;
			it.mUserData = inTriangles[(int)t].mUserData;
			for (int v = 0; v < 3; ++v)
				it.mIdx[v] = weldedVertices[(int)(t * 3 + (uint)v)];
			if (!it.IsDegenerate(vertices))
				outTriangles.Add(it);
		}
	}

	/// <summary>
	/// Take a list of indexed triangles and unpack them
	/// </summary>
	public static void Deindexify(VertexList vertices, IndexedTriangleList inTriangles, ref TriangleList outTriangles)
	{
		outTriangles.Resize(inTriangles.Count);
		for (size_t t = 0; t < (size_t)inTriangles.Count; ++t)
		{
			ref readonly IndexedTriangle @in = ref CollectionsMarshal.AsSpan(inTriangles)[(int)t];
			ref Triangle @out = ref CollectionsMarshal.AsSpan(outTriangles)[(int)t];
			@out.mMaterialIndex = @in.mMaterialIndex;
			@out.mUserData = @in.mUserData;
			for (int v = 0; v < 3; ++v)
				@out.mV[v] = vertices[(int)@in.mIdx[v]];
		}
	}
}

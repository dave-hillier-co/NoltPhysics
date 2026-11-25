// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Store vertices in 64 bits and indices in 8 bits + 8 bit of flags per triangle like this:
///
/// TriangleBlockHeader,
/// TriangleBlock (4 triangles and their flags in 16 bytes),
/// TriangleBlock...
/// [Optional] UserData (4 bytes per triangle)
///
/// Vertices are stored:
///
/// VertexData (1 vertex in 64 bits),
/// VertexData...
///
/// They're compressed relative to the bounding box as provided by the node codec.
/// </summary>
public unsafe class TriangleCodecIndexed8BitPackSOA4Flags
{
	public struct TriangleHeader
	{
		public Float3 mOffset;				// Offset of all vertices
		public Float3 mScale;				// Scale of all vertices, vertex_position = mOffset + mScale * compressed_vertex_position
	}

	/// <summary>Size of the header (an empty struct is always &gt; 0 bytes so this needs a separate variable)</summary>
	public static readonly int TriangleHeaderSize = Unsafe.SizeOf<TriangleHeader>();

	/// <summary>If this codec could return a different offset than the current buffer size when calling Pack()</summary>
	public const bool ChangesOffsetOnPack = false;

	/// <summary>Amount of bits per component</summary>
	public enum EComponentData : uint32
	{
		COMPONENT_BITS = 21,
		COMPONENT_MASK = (1 << (int)COMPONENT_BITS) - 1,
	}

	public const int COMPONENT_BITS = (int)EComponentData.COMPONENT_BITS;
	public const int COMPONENT_MASK = (int)EComponentData.COMPONENT_MASK;

	/// <summary>Packed X and Y coordinate</summary>
	public enum EVertexXY : uint32
	{
		COMPONENT_X = 0,
		COMPONENT_Y1 = COMPONENT_BITS,
		COMPONENT_Y1_BITS = 32 - COMPONENT_BITS,
	}

	public const int COMPONENT_X = (int)EVertexXY.COMPONENT_X;
	public const int COMPONENT_Y1 = (int)EVertexXY.COMPONENT_Y1;
	public const int COMPONENT_Y1_BITS = (int)EVertexXY.COMPONENT_Y1_BITS;

	/// <summary>Packed Z and Y coordinate</summary>
	public enum EVertexZY : uint32
	{
		COMPONENT_Z = 0,
		COMPONENT_Y2 = COMPONENT_BITS,
		COMPONENT_Y2_BITS = 31 - COMPONENT_BITS,
	}

	public const int COMPONENT_Z = (int)EVertexZY.COMPONENT_Z;
	public const int COMPONENT_Y2 = (int)EVertexZY.COMPONENT_Y2;
	public const int COMPONENT_Y2_BITS = (int)EVertexZY.COMPONENT_Y2_BITS;

	/// <summary>A single packed vertex</summary>
	public struct VertexData
	{
		public uint32 mVertexXY;
		public uint32 mVertexZY;
	}

	// static_assert(sizeof(VertexData) == 8, "Compiler added padding");

	/// <summary>A block of 4 triangles</summary>
	public struct TriangleBlock
	{
		/// <summary>8 bit indices to triangle vertices for 4 triangles in the form mIndices[vertex][triangle] where vertex in [0, 2] and triangle in [0, 3]</summary>
		[System.Runtime.CompilerServices.InlineArray(12)]
		public struct mIndices_Array
		{
			private uint8 mElement0;
		}
		public mIndices_Array mIndices;

		/// <summary>Triangle flags (could contain material and active edges)</summary>
		[System.Runtime.CompilerServices.InlineArray(4)]
		public struct mFlags_Array
		{
			private uint8 mElement0;
		}
		public mFlags_Array mFlags;
	}

	// static_assert(sizeof(TriangleBlock) == 16, "Compiler added padding");

	public enum ETriangleBlockHeaderFlags : uint32
	{
		/// <summary>Offset from current block to start of vertices in bytes</summary>
		OFFSET_TO_VERTICES_BITS = 29,
		OFFSET_TO_VERTICES_MASK = (1 << (int)OFFSET_TO_VERTICES_BITS) - 1,
		/// <summary>The offset from the current block to the start of the vertices must be a multiple of 4 bytes</summary>
		OFFSET_NON_SIGNIFICANT_BITS = 2,
		OFFSET_NON_SIGNIFICANT_MASK = (1 << (int)OFFSET_NON_SIGNIFICANT_BITS) - 1,
		/// <summary>When user data is stored, this is the number of blocks to skip to get to the user data (0 = no user data)</summary>
		OFFSET_TO_USERDATA_BITS = 3,
		OFFSET_TO_USERDATA_MASK = (1 << (int)OFFSET_TO_USERDATA_BITS) - 1,
	}

	public const int OFFSET_TO_VERTICES_BITS = (int)ETriangleBlockHeaderFlags.OFFSET_TO_VERTICES_BITS;
	public const int OFFSET_TO_VERTICES_MASK = (int)ETriangleBlockHeaderFlags.OFFSET_TO_VERTICES_MASK;
	public const int OFFSET_NON_SIGNIFICANT_BITS = (int)ETriangleBlockHeaderFlags.OFFSET_NON_SIGNIFICANT_BITS;
	public const int OFFSET_NON_SIGNIFICANT_MASK = (int)ETriangleBlockHeaderFlags.OFFSET_NON_SIGNIFICANT_MASK;
	public const int OFFSET_TO_USERDATA_BITS = (int)ETriangleBlockHeaderFlags.OFFSET_TO_USERDATA_BITS;
	public const int OFFSET_TO_USERDATA_MASK = (int)ETriangleBlockHeaderFlags.OFFSET_TO_USERDATA_MASK;

	/// <summary>A triangle header, will be followed by one or more TriangleBlocks</summary>
	public struct TriangleBlockHeader
	{
		// PORT-TODO(cast): reinterpret_cast between pointer types; the address of this header is taken as bytes and offset
		public readonly VertexData* GetVertexData() { return (VertexData*)((uint8*)Unsafe.AsPointer(ref Unsafe.AsRef(in this)) + ((mFlags & OFFSET_TO_VERTICES_MASK) << OFFSET_NON_SIGNIFICANT_BITS)); }
		// PORT-TODO(cast): reinterpret_cast between pointer types; the address of this header is taken as bytes and offset
		public readonly TriangleBlock* GetTriangleBlock() { return (TriangleBlock*)((uint8*)Unsafe.AsPointer(ref Unsafe.AsRef(in this)) + Unsafe.SizeOf<TriangleBlockHeader>()); }
		// PORT-TODO(cast): reinterpret_cast between pointer types; user data follows the triangle blocks in memory
		public readonly uint32* GetUserData() { uint32 offset = mFlags >> OFFSET_TO_VERTICES_BITS; return offset == 0? null : (uint32*)(GetTriangleBlock() + offset); }

		public uint32 mFlags;
	}

	// static_assert(sizeof(TriangleBlockHeader) == 4, "Compiler added padding");

	/// <summary>This class is used to validate that the triangle data will not be degenerate after compression</summary>
	public struct ValidationContext
	{
		/// <summary>Constructor</summary>
		public ValidationContext(IndexedTriangleList inTriangles, VertexList inVertices)
		{
			mVertices = inVertices;

			// Only used the referenced triangles, just like EncodingContext::Finalize does
			foreach (IndexedTriangle i in inTriangles)
				foreach (uint32 idx in i.mIdx)
					mBounds.Encapsulate((Vec3)inVertices[(int)idx]);
		}

		/// <summary>Test if a triangle will be degenerate after quantization</summary>
		public readonly bool IsDegenerate(in IndexedTriangle inTriangle)
		{
			// Quantize the triangle in the same way as EncodingContext::Finalize does
			Span<UVec4> quantized_vertex = stackalloc UVec4[3];
			Vec3 compress_scale = Vec3.sReplicate(COMPONENT_MASK) / Vec3.sMax(mBounds.GetSize(), Vec3.sReplicate(1.0e-20f));
			for (int i = 0; i < 3; ++i)
				quantized_vertex[i] = (((Vec3)mVertices[(int)inTriangle.mIdx[i]] - mBounds.mMin) * compress_scale + Vec3.sReplicate(0.5f)).ToInt();
			return quantized_vertex[0] == quantized_vertex[1] || quantized_vertex[1] == quantized_vertex[2] || quantized_vertex[0] == quantized_vertex[2];
		}

		private VertexList mVertices;
		private AABox mBounds;
	}

	/// <summary>This class is used to encode and compress triangle data into a byte buffer</summary>
	public class EncodingContext
	{
		/// <summary>Indicates a vertex hasn't been seen yet in the triangle list</summary>
		public const uint32 cNotFound = 0xffffffff;

		/// <summary>Construct the encoding context</summary>
		public EncodingContext(VertexList inVertices)
		{
			// PORT-TODO(type): Array<T>(count, value) constructor is not in the type map; written as a Resize on an empty list
			mVertexMap = new List<uint32>();
			mVertexMap.Resize(inVertices.Count, cNotFound);
		}

		/// <summary>Mimics the size a call to Pack() would add to the buffer</summary>
		public void PreparePack(ReadOnlySpan<IndexedTriangle> inTriangles, bool inStoreUserData, ref uint64 ioBufferSize)
		{
			// Add triangle block header
			ioBufferSize += (uint64)Unsafe.SizeOf<TriangleBlockHeader>();

			// Compute first vertex that this batch will use (ensuring there's enough room if none of the vertices are shared)
			uint start_vertex = (uint)Clamp((int)mVertexCount - 256 + (int)inTriangles.Length * 3, 0, (int)mVertexCount);

			// Pack vertices
			uint padded_triangle_count = AlignUp((uint)inTriangles.Length, 4);
			for (uint t = 0; t < padded_triangle_count; t += 4)
			{
				// Add triangle block header
				ioBufferSize += (uint64)Unsafe.SizeOf<TriangleBlock>();

				for (uint vertex_nr = 0; vertex_nr < 3; ++vertex_nr)
					for (uint block_tri_idx = 0; block_tri_idx < 4; ++block_tri_idx)
					{
						// Fetch vertex index. Create degenerate triangles for padding triangles.
						bool triangle_available = t + block_tri_idx < (uint)inTriangles.Length;
						uint32 src_vertex_index = triangle_available? inTriangles[(int)(t + block_tri_idx)].mIdx[(int)vertex_nr] : inTriangles[inTriangles.Length - 1].mIdx[0];

						// Check if we've seen this vertex before and if it is in the range that we can encode
						ref uint32 vertex_index = ref CollectionsMarshal.AsSpan(mVertexMap)[(int)src_vertex_index];
						if (vertex_index == cNotFound || vertex_index < start_vertex)
						{
							// Add vertex
							vertex_index = mVertexCount;
							mVertexCount++;
						}
					}
			}

			// Add user data
			if (inStoreUserData)
				ioBufferSize += (uint64)inTriangles.Length * 4;
		}

		/// <summary>Mimics the size the Finalize() call would add to ioBufferSize</summary>
		public void FinalizePreparePack(ref uint64 ioBufferSize)
		{
			// Remember where the vertices are going to start in the output buffer
			JPH.Assert(IsAligned(ioBufferSize, 4));
			mVerticesStartIdx = (size_t)ioBufferSize;

			// Add vertices to buffer
			ioBufferSize += (uint64)mVertexCount * (uint64)Unsafe.SizeOf<VertexData>();

			// Reserve the amount of memory we need for the vertices
			mVertices.EnsureCapacity((int)mVertexCount);

			// Set vertex map back to 'not found'
			foreach (ref uint32 v in CollectionsMarshal.AsSpan(mVertexMap))
				v = cNotFound;
		}

		/// <summary>Pack the triangles in inContainer to ioBuffer. This stores the mMaterialIndex of a triangle in the 8 bit flags.
		/// Returns size_t(-1) on error.</summary>
		public size_t Pack(ReadOnlySpan<IndexedTriangle> inTriangles, bool inStoreUserData, ref ByteBuffer ioBuffer, out string outError)
		{
			outError = default;
			JPH.Assert(inTriangles.Length > 0);

			// Determine position of triangles start
			size_t triangle_block_start = (size_t)ioBuffer.Count;

			// Allocate triangle block header
			ref TriangleBlockHeader header = ref ioBuffer.Allocate<TriangleBlockHeader>();

			// Compute first vertex that this batch will use (ensuring there's enough room if none of the vertices are shared)
			uint start_vertex = (uint)Clamp((int)mVertices.Count - 256 + (int)inTriangles.Length * 3, 0, (int)mVertices.Count);

			// Store the start vertex offset relative to TriangleBlockHeader
			size_t offset_to_vertices = mVerticesStartIdx - triangle_block_start + (size_t)start_vertex * (size_t)Unsafe.SizeOf<VertexData>();
			if (offset_to_vertices & OFFSET_NON_SIGNIFICANT_MASK)
			{
				outError = "TriangleCodecIndexed8BitPackSOA4Flags: Internal Error: Offset has non-significant bits set";
				return unchecked((size_t)(-1));
			}
			offset_to_vertices >>= OFFSET_NON_SIGNIFICANT_BITS;
			if (offset_to_vertices > OFFSET_TO_VERTICES_MASK)
			{
				outError = "TriangleCodecIndexed8BitPackSOA4Flags: Offset to vertices doesn't fit. Too much data.";
				return unchecked((size_t)(-1));
			}
			header.mFlags = (uint32)offset_to_vertices;

			// When we store user data we need to store the offset to the user data in TriangleBlocks
			uint padded_triangle_count = AlignUp((uint)inTriangles.Length, 4);
			if (inStoreUserData)
			{
				uint32 num_blocks = padded_triangle_count >> 2;
				JPH.Assert(num_blocks <= OFFSET_TO_USERDATA_MASK);
				header.mFlags |= num_blocks << OFFSET_TO_VERTICES_BITS;
			}

			// Pack vertices
			for (uint t = 0; t < padded_triangle_count; t += 4)
			{
				ref TriangleBlock block = ref ioBuffer.Allocate<TriangleBlock>();
				for (uint vertex_nr = 0; vertex_nr < 3; ++vertex_nr)
					for (uint block_tri_idx = 0; block_tri_idx < 4; ++block_tri_idx)
					{
						// Fetch vertex index. Create degenerate triangles for padding triangles.
						bool triangle_available = t + block_tri_idx < (uint)inTriangles.Length;
						uint32 src_vertex_index = triangle_available? inTriangles[(int)(t + block_tri_idx)].mIdx[(int)vertex_nr] : inTriangles[inTriangles.Length - 1].mIdx[0];

						// Check if we've seen this vertex before and if it is in the range that we can encode
						ref uint32 vertex_index = ref CollectionsMarshal.AsSpan(mVertexMap)[(int)src_vertex_index];
						if (vertex_index == cNotFound || vertex_index < start_vertex)
						{
							// Add vertex
							vertex_index = (uint32)mVertices.Count;
							mVertices.Add(src_vertex_index);
						}

						// Store vertex index
						uint32 vertex_offset = vertex_index - start_vertex;
						if (vertex_offset > 0xff)
						{
							outError = "TriangleCodecIndexed8BitPackSOA4Flags: Offset doesn't fit in 8 bit";
							return unchecked((size_t)(-1));
						}
						block.mIndices[(int)(vertex_nr * 4 + block_tri_idx)] = (uint8)vertex_offset;

						// Store flags
						uint32 flags = triangle_available? inTriangles[(int)(t + block_tri_idx)].mMaterialIndex : 0;
						if (flags > 0xff)
						{
							outError = "TriangleCodecIndexed8BitPackSOA4Flags: Material index doesn't fit in 8 bit";
							return unchecked((size_t)(-1));
						}
						block.mFlags[(int)block_tri_idx] = (uint8)flags;
					}
			}

			// Store user data
			if (inStoreUserData)
			{
				Span<uint32> user_data = ioBuffer.Allocate<uint32>(inTriangles.Length);
				for (uint t = 0; t < (uint)inTriangles.Length; ++t)
					user_data[(int)t] = inTriangles[(int)t].mUserData;
			}

			return triangle_block_start;
		}

		/// <summary>After all triangles have been packed, this finalizes the header and triangle buffer</summary>
		public void Finalize(VertexList inVertices, ref TriangleHeader ioHeader, ref ByteBuffer ioBuffer)
		{
			// Assert that our reservations were correct
			JPH.Assert((uint)mVertices.Count == mVertexCount);
			JPH.Assert((size_t)ioBuffer.Count == mVerticesStartIdx);

			// Check if anything to do
			if (mVertices.Count == 0)
				return;

			// Calculate bounding box
			AABox bounds = new AABox();
			foreach (uint32 v in mVertices)
				bounds.Encapsulate((Vec3)inVertices[(int)v]);

			// Compress vertices
			Span<VertexData> vertices = ioBuffer.Allocate<VertexData>(mVertices.Count);
			int vertex_idx = 0;
			Vec3 compress_scale = Vec3.sReplicate(COMPONENT_MASK) / Vec3.sMax(bounds.GetSize(), Vec3.sReplicate(1.0e-20f));
			foreach (uint32 v in mVertices)
			{
				UVec4 c = (((Vec3)inVertices[(int)v] - bounds.mMin) * compress_scale + Vec3.sReplicate(0.5f)).ToInt();
				JPH.Assert(c.GetX() <= COMPONENT_MASK);
				JPH.Assert(c.GetY() <= COMPONENT_MASK);
				JPH.Assert(c.GetZ() <= COMPONENT_MASK);
				vertices[vertex_idx].mVertexXY = c.GetX() + (c.GetY() << COMPONENT_Y1);
				vertices[vertex_idx].mVertexZY = c.GetZ() + ((c.GetY() >> COMPONENT_Y1_BITS) << COMPONENT_Y2);
				++vertex_idx;
			}

			// Store decompression information
			bounds.mMin.StoreFloat3(ioHeader.mOffset);
			(bounds.GetSize() / Vec3.sReplicate(COMPONENT_MASK)).StoreFloat3(ioHeader.mScale);
		}

		// using VertexMap = Array<uint32>;

		/// <summary>Number of vertices calculated during PreparePack</summary>
		private uint32 mVertexCount = 0;

		/// <summary>Start of the vertices in the output buffer, calculated during PreparePack</summary>
		private size_t mVerticesStartIdx = 0;

		/// <summary>Output vertices as an index into the original vertex list (inVertices), sorted according to occurrence</summary>
		private List<uint32> mVertices = new List<uint32>();

		/// <summary>Maps from the original mesh vertex index (inVertices) to the index in our output vertices (mVertices)</summary>
		private List<uint32> mVertexMap;
	}

	/// <summary>This class is used to decode and decompress triangle data packed by the EncodingContext</summary>
	public struct DecodingContext
	{
		// PORT-TODO(type): pointer to packed vertices with no count; the gather reads at a stride from the address of a field
		/// <summary>Private helper function to unpack the 1 vertex of 4 triangles (outX contains the x coordinate of triangle 0 .. 3 etc.)</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		private readonly void Unpack(VertexData* inVertices, UVec4Arg inIndex, out Vec4 outX, out Vec4 outY, out Vec4 outZ)
		{
			// Get compressed data
			UVec4 c1 = UVec4.sGatherInt4(&inVertices->mVertexXY, inIndex, 8);
			UVec4 c2 = UVec4.sGatherInt4(&inVertices->mVertexZY, inIndex, 8);

			// Unpack the x y and z component
			UVec4 xc = UVec4.sAnd(c1, UVec4.sReplicate(COMPONENT_MASK));
			UVec4 yc = UVec4.sOr(c1.LogicalShiftRight(COMPONENT_Y1), c2.LogicalShiftRight(COMPONENT_Y2).LogicalShiftLeft(COMPONENT_Y1_BITS));
			UVec4 zc = UVec4.sAnd(c2, UVec4.sReplicate(COMPONENT_MASK));

			// Convert to float
			outX = Vec4.sFusedMultiplyAdd(xc.ToFloat(), mScaleX, mOffsetX);
			outY = Vec4.sFusedMultiplyAdd(yc.ToFloat(), mScaleY, mOffsetY);
			outZ = Vec4.sFusedMultiplyAdd(zc.ToFloat(), mScaleZ, mOffsetZ);
		}

		/// <summary>Private helper function to unpack 4 triangles from a triangle block</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		private readonly void Unpack(TriangleBlock* inBlock, VertexData* inVertices, out Vec4 outX1, out Vec4 outY1, out Vec4 outZ1, out Vec4 outX2, out Vec4 outY2, out Vec4 outZ2, out Vec4 outX3, out Vec4 outY3, out Vec4 outZ3)
		{
			// Get the indices for the three vertices (reads 4 bytes extra, but these are the flags so that's ok)
			// PORT-TODO(cast): reinterpret_cast from uint8 pointer to uint32 pointer over an inline array element
			UVec4 indices = UVec4.sLoadInt4((uint32*)&inBlock->mIndices[0]);
			UVec4 iv1 = indices.Expand4Byte0();
			UVec4 iv2 = indices.Expand4Byte4();
			UVec4 iv3 = indices.Expand4Byte8();


			// Decompress the triangle data
			Unpack(inVertices, iv1, out outX1, out outY1, out outZ1);
			Unpack(inVertices, iv2, out outX2, out outY2, out outZ2);
			Unpack(inVertices, iv3, out outX3, out outY3, out outZ3);
		}

		/// <summary>Constructor</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public DecodingContext(in TriangleHeader inHeader)
		{
			mOffsetX = Vec4.sReplicate(inHeader.mOffset.x);
			mOffsetY = Vec4.sReplicate(inHeader.mOffset.y);
			mOffsetZ = Vec4.sReplicate(inHeader.mOffset.z);
			mScaleX = Vec4.sReplicate(inHeader.mScale.x);
			mScaleY = Vec4.sReplicate(inHeader.mScale.y);
			mScaleZ = Vec4.sReplicate(inHeader.mScale.z);
		}

		/// <summary>Unpacks triangles in the format t1v1,t1v2,t1v3, t2v1,t2v2,t2v3, ...</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		// PORT-TODO(type): outTriangles is a pointer advanced by the loop with no count of its elements; the span rule does not carry the 3 vertices per triangle
		public readonly void Unpack(void* inTriangleStart, uint32 inNumTriangles, Vec3* outTriangles)
		{
			JPH.Assert(inNumTriangles > 0);
			// PORT-TODO(cast): reinterpret_cast from void pointer to header pointer
			TriangleBlockHeader* header = (TriangleBlockHeader*)inTriangleStart;
			VertexData* vertices = header->GetVertexData();
			TriangleBlock* t = header->GetTriangleBlock();
			TriangleBlock* end = t + ((inNumTriangles + 3) >> 2);

			int triangles_left = (int)inNumTriangles;

			do
			{
				// Unpack the vertices for 4 triangles
				Vec4 v1x, v1y, v1z, v2x, v2y, v2z, v3x, v3y, v3z;
				Unpack(t, vertices, out v1x, out v1y, out v1z, out v2x, out v2y, out v2z, out v3x, out v3y, out v3z);

				// Transpose it so we get normal vectors
				Mat44 v1 = new Mat44(v1x, v1y, v1z, Vec4.sZero()).Transposed();
				Mat44 v2 = new Mat44(v2x, v2y, v2z, Vec4.sZero()).Transposed();
				Mat44 v3 = new Mat44(v3x, v3y, v3z, Vec4.sZero()).Transposed();

				// Store triangle data
				for (int i = 0; i < 4 && triangles_left > 0; ++i, --triangles_left)
				{
					*outTriangles++ = v1.GetColumn3(i);
					*outTriangles++ = v2.GetColumn3(i);
					*outTriangles++ = v3.GetColumn3(i);
				}

				++t;
			}
			while (t < end);
		}

		/// <summary>Tests a ray against the packed triangles</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public readonly float TestRay(Vec3Arg inRayOrigin, Vec3Arg inRayDirection, void* inTriangleStart, uint32 inNumTriangles, float inClosest, out uint32 outClosestTriangleIndex)
		{
			JPH.Assert(inNumTriangles > 0);
			// PORT-TODO(cast): reinterpret_cast from void pointer to header pointer
			TriangleBlockHeader* header = (TriangleBlockHeader*)inTriangleStart;
			VertexData* vertices = header->GetVertexData();
			TriangleBlock* t = header->GetTriangleBlock();
			TriangleBlock* end = t + ((inNumTriangles + 3) >> 2);

			Vec4 closest = Vec4.sReplicate(inClosest);
			UVec4 closest_triangle_idx = UVec4.sZero();

			UVec4 start_triangle_idx = UVec4.sZero();
			do
			{
				// Unpack the vertices for 4 triangles
				Vec4 v1x, v1y, v1z, v2x, v2y, v2z, v3x, v3y, v3z;
				Unpack(t, vertices, out v1x, out v1y, out v1z, out v2x, out v2y, out v2z, out v3x, out v3y, out v3z);

				// Perform ray vs triangle test
				Vec4 distance = RayTriangle4(inRayOrigin, inRayDirection, v1x, v1y, v1z, v2x, v2y, v2z, v3x, v3y, v3z);

				// Update closest with the smaller values
				UVec4 smaller = Vec4.sLess(distance, closest);
				closest = Vec4.sSelect(closest, distance, smaller);

				// Update triangle index with the smallest values
				UVec4 triangle_idx = start_triangle_idx + new UVec4(0, 1, 2, 3);
				closest_triangle_idx = UVec4.sSelect(closest_triangle_idx, triangle_idx, smaller);

				// Next block
				++t;
				start_triangle_idx += UVec4.sReplicate(4);
			}
			while (t < end);

			// Get the smallest component
			Vec4.sSort4(closest, closest_triangle_idx);
			outClosestTriangleIndex = closest_triangle_idx.GetX();
			return closest.GetX();
		}

		/// <summary>Decode a single triangle</summary>
		public readonly void GetTriangle(void* inTriangleStart, uint32 inTriangleIdx, out Vec3 outV1, out Vec3 outV2, out Vec3 outV3)
		{
			// PORT-TODO(cast): reinterpret_cast from void pointer to header pointer
			TriangleBlockHeader* header = (TriangleBlockHeader*)inTriangleStart;
			VertexData* vertices = header->GetVertexData();
			TriangleBlock* block = header->GetTriangleBlock() + (inTriangleIdx >> 2);
			uint32 block_triangle_idx = inTriangleIdx & 0b11;

			// Get the 3 vertices
			VertexData v1 = vertices[block->mIndices[0 * 4 + (int)block_triangle_idx]];
			VertexData v2 = vertices[block->mIndices[1 * 4 + (int)block_triangle_idx]];
			VertexData v3 = vertices[block->mIndices[2 * 4 + (int)block_triangle_idx]];

			// Pack the vertices
			UVec4 c1 = new UVec4(v1.mVertexXY, v2.mVertexXY, v3.mVertexXY, 0);
			UVec4 c2 = new UVec4(v1.mVertexZY, v2.mVertexZY, v3.mVertexZY, 0);

			// Unpack the x y and z component
			UVec4 xc = UVec4.sAnd(c1, UVec4.sReplicate(COMPONENT_MASK));
			UVec4 yc = UVec4.sOr(c1.LogicalShiftRight(COMPONENT_Y1), c2.LogicalShiftRight(COMPONENT_Y2).LogicalShiftLeft(COMPONENT_Y1_BITS));
			UVec4 zc = UVec4.sAnd(c2, UVec4.sReplicate(COMPONENT_MASK));

			// Convert to float
			Vec4 vx = Vec4.sFusedMultiplyAdd(xc.ToFloat(), mScaleX, mOffsetX);
			Vec4 vy = Vec4.sFusedMultiplyAdd(yc.ToFloat(), mScaleY, mOffsetY);
			Vec4 vz = Vec4.sFusedMultiplyAdd(zc.ToFloat(), mScaleZ, mOffsetZ);

			// Transpose it so we get normal vectors
			Mat44 trans = new Mat44(vx, vy, vz, Vec4.sZero()).Transposed();
			outV1 = trans.GetAxisX();
			outV2 = trans.GetAxisY();
			outV3 = trans.GetAxisZ();
		}

		/// <summary>Get user data for a triangle</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public readonly uint32 GetUserData(void* inTriangleStart, uint32 inTriangleIdx)
		{
			// PORT-TODO(cast): reinterpret_cast from void pointer to header pointer
			TriangleBlockHeader* header = (TriangleBlockHeader*)inTriangleStart;
			uint32* user_data = header->GetUserData();
			return user_data != null? user_data[inTriangleIdx] : 0;
		}

		/// <summary>Get flags for entire triangle block</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public static void sGetFlags(void* inTriangleStart, uint32 inNumTriangles, uint8* outTriangleFlags)
		{
			JPH.Assert(inNumTriangles > 0);
			// PORT-TODO(cast): reinterpret_cast from void pointer to header pointer
			TriangleBlockHeader* header = (TriangleBlockHeader*)inTriangleStart;
			TriangleBlock* t = header->GetTriangleBlock();
			TriangleBlock* end = t + ((inNumTriangles + 3) >> 2);

			int triangles_left = (int)inNumTriangles;
			do
			{
				for (int i = 0; i < 4 && triangles_left > 0; ++i, --triangles_left)
					*outTriangleFlags++ = t->mFlags[i];

				++t;
			}
			while (t < end);
		}

		/// <summary>Get flags for a particular triangle</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public static uint8 sGetFlags(void* inTriangleStart, int inTriangleIndex)
		{
			// PORT-TODO(cast): reinterpret_cast from void pointer to header pointer
			TriangleBlockHeader* header = (TriangleBlockHeader*)inTriangleStart;
			TriangleBlock* first_block = header->GetTriangleBlock();
			return first_block[inTriangleIndex >> 2].mFlags[inTriangleIndex & 0b11];
		}

		/// <summary>Unpacks triangles and flags, convenience function</summary>
		[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
		public readonly void Unpack(void* inTriangleStart, uint32 inNumTriangles, Vec3* outTriangles, uint8* outTriangleFlags)
		{
			Unpack(inTriangleStart, inNumTriangles, outTriangles);
			sGetFlags(inTriangleStart, inNumTriangles, outTriangleFlags);
		}

		private Vec4 mOffsetX;
		private Vec4 mOffsetY;
		private Vec4 mOffsetZ;
		private Vec4 mScaleX;
		private Vec4 mScaleY;
		private Vec4 mScaleZ;
	}
}

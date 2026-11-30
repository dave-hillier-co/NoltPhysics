// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class ConvexShape;
// class CollideShapeSettings;

/// <summary>
/// Class that constructs a MeshShape
/// </summary>
public sealed class MeshShapeSettings : ShapeSettings
{
	/// <summary>
	/// Default constructor for deserialization
	/// </summary>
	public MeshShapeSettings() { }

	/// <summary>
	/// Create a mesh shape.
	/// </summary>
	public MeshShapeSettings(TriangleList inTriangles, PhysicsMaterialList inMaterials = null)
	{
		mMaterials = inMaterials ?? new PhysicsMaterialList();

		Indexify(inTriangles, ref mTriangleVertices, ref mIndexedTriangles);

		Sanitize();
	}

	public MeshShapeSettings(VertexList inVertices, IndexedTriangleList inTriangles, PhysicsMaterialList inMaterials = null)
	{
		mTriangleVertices = inVertices;
		mIndexedTriangles = inTriangles;
		mMaterials = inMaterials ?? new PhysicsMaterialList();

		Sanitize();
	}

	/// <summary>
	/// Sanitize the mesh data. Remove duplicate and degenerate triangles. This is called automatically when constructing the MeshShapeSettings with a list of (indexed-) triangles.
	/// </summary>
	public void Sanitize()
	{
		// Remove degenerate and duplicate triangles
		UnorderedSet<IndexedTriangle> triangles = new UnorderedSet<IndexedTriangle>();
		triangles.reserve((uint32)mIndexedTriangles.Count);
		TriangleCodec.ValidationContext validation_ctx = new TriangleCodec.ValidationContext(mIndexedTriangles, mTriangleVertices);
		for (int t = (int)mIndexedTriangles.Count - 1; t >= 0; --t)
		{
			IndexedTriangle tri = mIndexedTriangles[t];

			if (tri.IsDegenerate(mTriangleVertices)						// Degenerate triangle
				|| validation_ctx.IsDegenerate(tri)						// Triangle is degenerate in the quantized space
				|| !triangles.insert(tri.GetLowestIndexFirst()).Item2) // Duplicate triangle
			{
				// The order of triangles doesn't matter (gets reordered while building the tree), so we can just swap the last triangle into this slot
				mIndexedTriangles[t] = mIndexedTriangles[^1];
				mIndexedTriangles.RemoveAt(mIndexedTriangles.Count - 1);
			}
		}
	}

	// See: ShapeSettings
	public override Result<Shape> Create()
	{
		if (mCachedResult.IsEmpty())
		{
			Shape shape = new MeshShape(this, ref mCachedResult);
		}
		return mCachedResult;
	}

	/// <summary>
	/// Vertices belonging to mIndexedTriangles
	/// </summary>
	[Serialize(0)]
	public VertexList mTriangleVertices = new VertexList();

	/// <summary>
	/// Original list of indexed triangles (triangles will be reordered internally in the mesh shape).
	/// Triangles must be provided in counter clockwise order.
	/// Degenerate triangles will automatically be removed during mesh creation but no other mesh simplifications are performed, use an external library if this is desired.
	/// For simulation, the triangles are considered to be single sided.
	/// For ray casts you can choose to make triangles double sided by setting RayCastSettings::mBackFaceMode to EBackFaceMode::CollideWithBackFaces.
	/// For collide shape tests you can use CollideShapeSettings::mBackFaceMode and for shape casts you can use ShapeCastSettings::mBackFaceModeTriangles.
	/// </summary>
	[Serialize(1)]
	public IndexedTriangleList mIndexedTriangles = new IndexedTriangleList();

	/// <summary>
	/// Materials assigned to the triangles. Each triangle specifies which material it uses through its mMaterialIndex
	/// </summary>
	[Serialize(2)]
	public PhysicsMaterialList mMaterials = new PhysicsMaterialList();

	/// <summary>
	/// Maximum number of triangles in each leaf of the axis aligned box tree. This is a balance between memory and performance. Can be in the range [1, MeshShape::MaxTrianglesPerLeaf].
	/// Sensible values are between 4 (for better performance) and 8 (for less memory usage).
	/// </summary>
	[Serialize(3)]
	public uint mMaxTrianglesPerLeaf = 8;

	/// <summary>
	/// Cosine of the threshold angle (if the angle between the two triangles is bigger than this, the edge is active, note that a concave edge is always inactive).
	/// Setting this value too small can cause ghost collisions with edges, setting it too big can cause depenetration artifacts (objects not depenetrating quickly).
	/// Valid ranges are between cos(0 degrees) and cos(90 degrees). The default value is cos(5 degrees).
	/// Negative values will make all edges active and causes EActiveEdgeMode::CollideOnlyWithActive to behave as EActiveEdgeMode::CollideWithAll.
	/// This speeds up the build process but will require all bodies that can interact with the mesh to use BodyCreationSettings::mEnhancedInternalEdgeRemoval = true.
	/// </summary>
	[Serialize(4)]
	public float mActiveEdgeCosThresholdAngle = 0.996195f;					// cos(5 degrees)

	/// <summary>
	/// When true, we store the user data coming from Triangle::mUserData or IndexedTriangle::mUserData in the mesh shape.
	/// This can be used to store additional data like the original index of the triangle in the mesh.
	/// Can be retrieved using MeshShape::GetTriangleUserData.
	/// Turning this on increases the memory used by the MeshShape by roughly 25%.
	/// </summary>
	[Serialize(5)]
	public bool mPerTriangleUserData = false;

	public enum EBuildQuality
	{
		FavorRuntimePerformance,																// Favor runtime performance, takes more time to build the MeshShape but performs better
		FavorBuildSpeed,																		// Favor build speed, build the tree faster but the MeshShape will be slower
	}

	/// <summary>
	/// Determines the quality of the tree building process.
	/// </summary>
	[Serialize(6)]
	public EBuildQuality mBuildQuality = EBuildQuality.FavorRuntimePerformance;
}

/// <summary>
/// A mesh shape, consisting of triangles. Mesh shapes are mostly used for static geometry.
/// They can be used by dynamic or kinematic objects but only if they don't collide with other mesh or heightfield shapes as those collisions are currently not supported.
/// Note that if you make a mesh shape a dynamic or kinematic object, you need to provide a mass yourself as mesh shapes don't need to form a closed hull so don't have a well defined volume from which the mass can be calculated.
/// </summary>
public sealed class MeshShape : Shape
{
	// Codecs this mesh shape is using
	// using TriangleCodec = TriangleCodecIndexed8BitPackSOA4Flags;
	// using NodeCodec = NodeCodecQuadTreeHalfFloat;

	// Get header for tree
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static ref readonly NodeCodec.Header sGetNodeHeader(ByteBuffer inTree)
	{
		return ref inTree.Get<NodeCodec.Header>(0);
	}

	// Get header for triangles
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private static ref readonly TriangleCodec.TriangleHeader sGetTriangleHeader(ByteBuffer inTree)
	{
		return ref inTree.Get<TriangleCodec.TriangleHeader>((size_t)NodeCodec.HeaderSize);
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public MeshShape() : base(EShapeType.Mesh, EShapeSubType.Mesh) { }

	// A union to hold the triangle splitter in
	private struct MeshShape_Storage
	{
		public MeshShape_Storage() { }

		public TriangleSplitterBinning mBinning;
		public TriangleSplitterMean mMean;
	}

	public MeshShape(MeshShapeSettings inSettings, ref Result<Shape> outResult) :
		base(EShapeType.Mesh, EShapeSubType.Mesh, inSettings, out outResult)
	{
		// Check if there are any triangles
		if (inSettings.mIndexedTriangles.Count == 0)
		{
			outResult.SetError("Need triangles to create a mesh shape!");
			return;
		}

		// Check triangles
		TriangleCodec.ValidationContext validation_ctx = new TriangleCodec.ValidationContext(inSettings.mIndexedTriangles, inSettings.mTriangleVertices);
		for (int t = (int)inSettings.mIndexedTriangles.Count - 1; t >= 0; --t)
		{
			IndexedTriangle triangle = inSettings.mIndexedTriangles[t];
			if (triangle.IsDegenerate(inSettings.mTriangleVertices)
				|| validation_ctx.IsDegenerate(triangle))
			{
				outResult.SetError($"Triangle {t} is degenerate!");
				return;
			}
			else
			{
				// Check vertex indices
				foreach (uint32 idx in triangle.mIdx)
					if (idx >= inSettings.mTriangleVertices.Count)
					{
						outResult.SetError($"Vertex index {idx} is beyond vertex list (size: {(uint)inSettings.mTriangleVertices.Count})");
						return;
					}
			}
		}

		// Copy materials
		mMaterials = new PhysicsMaterialList(inSettings.mMaterials);
		if (mMaterials.Count != 0)
		{
			// Validate materials
			if (mMaterials.Count > (1 << FLAGS_MATERIAL_BITS))
			{
				outResult.SetError($"Supporting max {1 << FLAGS_MATERIAL_BITS} materials per mesh");
				return;
			}
			foreach (IndexedTriangle t in inSettings.mIndexedTriangles)
				if (t.mMaterialIndex >= mMaterials.Count)
				{
					outResult.SetError($"Triangle material {t.mMaterialIndex} is beyond material list (size: {(uint)mMaterials.Count})");
					return;
				}
		}
		else
		{
			// No materials assigned, validate that all triangles use material index 0
			foreach (IndexedTriangle t in inSettings.mIndexedTriangles)
				if (t.mMaterialIndex != 0)
				{
					outResult.SetError("No materials present, all triangles should have material index 0");
					return;
				}
		}

		// Check max triangles
		if (inSettings.mMaxTrianglesPerLeaf < 1 || inSettings.mMaxTrianglesPerLeaf > MaxTrianglesPerLeaf)
		{
			outResult.SetError("Invalid max triangles per leaf");
			return;
		}

		// Fill in active edge bits
		IndexedTriangleList indexed_triangles = new IndexedTriangleList(inSettings.mIndexedTriangles); // Copy indices since we're adding the 'active edge' flag
		sFindActiveEdges(inSettings, indexed_triangles);

		// Create triangle splitter
		MeshShape_Storage storage = new MeshShape_Storage();
		TriangleSplitter splitter = null;
		switch (inSettings.mBuildQuality)
		{
		case MeshShapeSettings.EBuildQuality.FavorRuntimePerformance:
			storage.mBinning = new TriangleSplitterBinning(inSettings.mTriangleVertices, indexed_triangles);
			splitter = storage.mBinning;
			break;

		case MeshShapeSettings.EBuildQuality.FavorBuildSpeed:
			storage.mMean = new TriangleSplitterMean(inSettings.mTriangleVertices, indexed_triangles);
			splitter = storage.mMean;
			break;

		default:
			JPH.Assert(false);
			break;
		}

		// Build tree
		AABBTreeBuilder builder = new AABBTreeBuilder(splitter, inSettings.mMaxTrianglesPerLeaf);
		AABBTreeBuilderStats builder_stats = new AABBTreeBuilderStats();
		uint root_index = builder.Build(ref builder_stats);
		// splitter->~TriangleSplitter();

		// Convert to buffer
		AABBTreeToBuffer buffer = new AABBTreeToBuffer();
		string error = null;
		if (!buffer.Convert(builder.GetTriangles(), builder.GetNodes(), inSettings.mTriangleVertices, root_index, inSettings.mPerTriangleUserData, out error))
		{
			outResult.SetError(error);
			return;
		}

		// Move data to this class
		mTree.Swap(buffer.GetBuffer());

		// Check if we're not exceeding the amount of sub shape id bits
		if (GetSubShapeIDBitsRecursive() > SubShapeID.MaxBits)
		{
			outResult.SetError("Mesh is too big and exceeds the amount of available sub shape ID bits");
			return;
		}

		outResult.Set(this);
	}

	// See Shape::MustBeStatic
	public override bool MustBeStatic()								{ return true; }

	// See Shape::GetLocalBounds
	public override AABox GetLocalBounds()
	{
		ref readonly NodeCodec.Header header = ref sGetNodeHeader(mTree);
		return new AABox(Vec3.sLoadFloat3Unsafe(header.mRootBoundsMin), Vec3.sLoadFloat3Unsafe(header.mRootBoundsMax));
	}

	// See Shape::GetSubShapeIDBitsRecursive
	public override uint GetSubShapeIDBitsRecursive()
	{
		return NodeCodec.DecodingContext.sTriangleBlockIDBits(sGetNodeHeader(mTree)) + NumTriangleBits;
	}

	// See Shape::GetInnerRadius
	public override float GetInnerRadius()								{ return 0.0f; }

	// See Shape::GetMassProperties
	public override MassProperties GetMassProperties()
	{
		// We cannot calculate the volume for an arbitrary mesh, so we return invalid mass properties.
		// If you want your mesh to be dynamic, then you should provide the mass properties yourself when
		// creating a Body:
		//
		// BodyCreationSettings::mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
		// BodyCreationSettings::mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(Vec3::sOne(), 1000.0f);
		//
		// Note that for a mesh shape to simulate properly, it is best if the mesh is manifold
		// (i.e. closed, all edges shared by only two triangles, consistent winding order).
		return new MassProperties();
	}

	// See Shape::GetMaterial
	public override PhysicsMaterial GetMaterial(in SubShapeID inSubShapeID)
	{
		// Return the default material if there are no materials on this shape
		if (mMaterials.Count == 0)
			return PhysicsMaterial.sDefault;

		return mMaterials[(int)GetMaterialIndex(inSubShapeID)];
	}

	/// <summary>
	/// Get the list of all materials
	/// </summary>
	public PhysicsMaterialList GetMaterialList()										{ return mMaterials; }

	/// <summary>
	/// Determine which material index a particular sub shape uses (note that if there are no materials this function will return 0 so check the array size)
	/// Note: This could for example be used to create a decorator shape around a mesh shape that overrides the GetMaterial call to replace a material with another material.
	/// </summary>
	public uint GetMaterialIndex(in SubShapeID inSubShapeID)
	{
		// Decode ID
		ReadOnlySpan<byte> block_start;
		uint32 triangle_idx;
		DecodeSubShapeID(inSubShapeID, out block_start, out triangle_idx);

		// Fetch the flags
		uint8 flags = TriangleCodec.DecodingContext.sGetFlags(block_start, (int)triangle_idx);
		return (uint)(flags & FLAGS_MATERIAL_MASK);
	}

	// See Shape::GetSurfaceNormal
	public override Vec3 GetSurfaceNormal(in SubShapeID inSubShapeID, Vec3Arg inLocalSurfacePosition)
	{
		// Decode ID
		ReadOnlySpan<byte> block_start;
		uint32 triangle_idx;
		DecodeSubShapeID(inSubShapeID, out block_start, out triangle_idx);

		// Decode triangle
		Vec3 v1, v2, v3;
		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		triangle_ctx.GetTriangle(block_start, triangle_idx, out v1, out v2, out v3);

		// Calculate normal
		return (v3 - v2).Cross(v1 - v2).Normalized();
	}

	// See Shape::GetSupportingFace
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref StaticArray<Vec3, Storage_32<Vec3>> outVertices)
	{
		// Decode ID
		ReadOnlySpan<byte> block_start;
		uint32 triangle_idx;
		DecodeSubShapeID(inSubShapeID, out block_start, out triangle_idx);

		// Decode triangle
		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		outVertices.resize(3);
		triangle_ctx.GetTriangle(block_start, triangle_idx, out outVertices[0], out outVertices[1], out outVertices[2]);

		// Flip triangle if scaled inside out
		if (ScaleHelpers.IsInsideOut(inScale))
			(outVertices[1], outVertices[2]) = (outVertices[2], outVertices[1]);

		// Calculate transform with scale
		Mat44 transform = inCenterOfMassTransform.PreScaled(inScale);

		// Transform to world space
		foreach (ref Vec3 v in outVertices.AsSpan())
			v = transform * v;
	}

#if JPH_DEBUG_RENDERER
	private struct Draw_Visitor : INodeCodecVisitor<TriangleCodec.DecodingContext>
	{
		public Draw_Visitor(List<DebugRenderer.Triangle> inTriangles, PhysicsMaterialList inMaterials, bool inUseMaterialColors, bool inDrawTriangleGroups)
		{
			mTriangles = inTriangles;
			mMaterials = inMaterials;
			mUseMaterialColors = inUseMaterialColors;
			mDrawTriangleGroups = inDrawTriangleGroups;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			UVec4 valid = UVec4.sOr(UVec4.sOr(Vec4.sLess(inBoundsMinX, inBoundsMaxX), Vec4.sLess(inBoundsMinY, inBoundsMaxY)), Vec4.sLess(inBoundsMinZ, inBoundsMaxZ));
			return CountAndSortTrues(valid, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			JPH.Assert(inNumTriangles <= MaxTrianglesPerLeaf);
			Span<Vec3> vertices = stackalloc Vec3[MaxTrianglesPerLeaf * 3];
			ioContext.Unpack(inTriangles, (uint32)inNumTriangles, vertices);

			if (mDrawTriangleGroups || !mUseMaterialColors || mMaterials.Count == 0)
			{
				// Single color for mesh
				Color color = mDrawTriangleGroups? Color.sGetDistinctColor(mColorIdx++) : (mUseMaterialColors? PhysicsMaterial.sDefault.GetDebugColor() : Color.sWhite);
				for (int v = 0, v_end = inNumTriangles * 3; v < v_end; v += 3)
					mTriangles.Add(new DebugRenderer.Triangle(vertices[v], vertices[v + 1], vertices[v + 2], color));
			}
			else
			{
				// Per triangle color
				Span<uint8> flags = stackalloc uint8[MaxTrianglesPerLeaf];
				TriangleCodec.DecodingContext.sGetFlags(inTriangles, (uint32)inNumTriangles, flags);

				int f = 0;
				for (int v = 0, v_end = inNumTriangles * 3; v < v_end; v += 3, f++)
					mTriangles.Add(new DebugRenderer.Triangle(vertices[v], vertices[v + 1], vertices[v + 2], mMaterials[flags[f] & FLAGS_MATERIAL_MASK].GetDebugColor()));
			}
		}

		public List<DebugRenderer.Triangle>		mTriangles;
		public PhysicsMaterialList				mMaterials;
		public bool								mUseMaterialColors;
		public bool								mDrawTriangleGroups;
		public int								mColorIdx = 0;
	}

	private struct Draw_Visitor_2 : INodeCodecVisitor<TriangleCodec.DecodingContext>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public Draw_Visitor_2(DebugRenderer inRenderer, RMat44Arg inTransform)
		{
			mRenderer = inRenderer;
			mTransform = inTransform;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			UVec4 valid = UVec4.sOr(UVec4.sOr(Vec4.sLess(inBoundsMinX, inBoundsMaxX), Vec4.sLess(inBoundsMinY, inBoundsMaxY)), Vec4.sLess(inBoundsMinZ, inBoundsMaxZ));
			return CountAndSortTrues(valid, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			// Decode vertices and flags
			JPH.Assert(inNumTriangles <= MaxTrianglesPerLeaf);
			Span<Vec3> vertices = stackalloc Vec3[MaxTrianglesPerLeaf * 3];
			Span<uint8> flags = stackalloc uint8[MaxTrianglesPerLeaf];
			ioContext.Unpack(inTriangles, (uint32)inNumTriangles, vertices, flags);

			// Loop through triangles
			int f = 0;
			for (int v = 0, v_end = inNumTriangles * 3; v < v_end; v += 3, ++f)
			{
				// Loop through edges
				for (uint edge_idx = 0; edge_idx < 3; ++edge_idx)
				{
					RVec3 v1 = mTransform * vertices[v + (int)edge_idx];
					RVec3 v2 = mTransform * vertices[v + (int)((edge_idx + 1) % 3)];

					// Draw active edge as a green arrow, other edges as grey
					if ((flags[f] & (1 << (int)(edge_idx + FLAGS_ACTIVE_EGDE_SHIFT))) != 0)
						mRenderer.DrawArrow(v1, v2, Color.sGreen, 0.01f);
					else
						mRenderer.DrawLine(v1, v2, Color.sGrey);
				}
			}
		}

		public DebugRenderer	mRenderer;
		public RMat44			mTransform;
	}

	// See Shape::Draw
	public override void Draw(DebugRenderer inRenderer, RMat44Arg inCenterOfMassTransform, Vec3Arg inScale, ColorArg inColor, bool inUseMaterialColors, bool inDrawWireframe)
	{
		// Reset the batch if we switch coloring mode
		if (mCachedTrianglesColoredPerGroup != sDrawTriangleGroups || mCachedUseMaterialColors != inUseMaterialColors)
		{
			mGeometry = null;
			mCachedTrianglesColoredPerGroup = sDrawTriangleGroups;
			mCachedUseMaterialColors = inUseMaterialColors;
		}

		if (mGeometry == null)
		{
			List<DebugRenderer.Triangle> triangles = new List<DebugRenderer.Triangle>();
			Draw_Visitor visitor = new Draw_Visitor(triangles, mMaterials, mCachedUseMaterialColors, mCachedTrianglesColoredPerGroup);
			WalkTree(ref visitor);
			mGeometry = new DebugRenderer.Geometry(inRenderer.CreateTriangleBatch(triangles), GetLocalBounds());
		}

		// Test if the shape is scaled inside out
		DebugRenderer.ECullMode cull_mode = ScaleHelpers.IsInsideOut(inScale)? DebugRenderer.ECullMode.CullFrontFace : DebugRenderer.ECullMode.CullBackFace;

		// Determine the draw mode
		DebugRenderer.EDrawMode draw_mode = inDrawWireframe? DebugRenderer.EDrawMode.Wireframe : DebugRenderer.EDrawMode.Solid;

		// Draw the geometry
		inRenderer.DrawGeometry(inCenterOfMassTransform * Mat44.sScale(inScale), inColor, mGeometry, cull_mode, DebugRenderer.ECastShadow.On, draw_mode);

		if (sDrawTriangleOutlines)
		{
			Draw_Visitor_2 visitor = new Draw_Visitor_2(inRenderer, inCenterOfMassTransform.PreScaled(inScale));
			WalkTree(ref visitor);
		}
	}
#endif // JPH_DEBUG_RENDERER

	private ref struct CastRay_Visitor : INodeCodecVisitor<TriangleCodec.DecodingContext>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor(ref RayCastResult ioHit)
		{
			mHit = ref ioHit;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mHit.mFraction <= 0.0f;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mHit.mFraction;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mRayOrigin, mRayInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mHit.mFraction, ref ioProperties, mDistanceStack[inStackTop..]);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			// Test against triangles
			uint32 triangle_idx;
			float fraction = ioContext.TestRay(mRayOrigin, mRayDirection, inTriangles, (uint32)inNumTriangles, mHit.mFraction, out triangle_idx);
			if (fraction < mHit.mFraction)
			{
				mHit.mFraction = fraction;
				mHit.mSubShapeID2 = mSubShapeIDCreator.PushID(inTriangleBlockID, mTriangleBlockIDBits).PushID(triangle_idx, NumTriangleBits).GetID();
				mReturnValue = true;
			}
		}

		public ref RayCastResult		mHit;
		public Vec3						mRayOrigin;
		public Vec3						mRayDirection;
		public RayInvDirection			mRayInvDirection;
		public uint						mTriangleBlockIDBits;
		public SubShapeIDCreator		mSubShapeIDCreator;
		public bool						mReturnValue = false;
		[System.Runtime.CompilerServices.InlineArray(NodeCodec.StackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array		mDistanceStack;
	}

	// See Shape::CastRay
	public override bool CastRay(in RayCast inRay, in SubShapeIDCreator inSubShapeIDCreator, ref RayCastResult ioHit)
	{
		CastRay_Visitor visitor = new CastRay_Visitor(ref ioHit);
		visitor.mRayOrigin = inRay.mOrigin;
		visitor.mRayDirection = inRay.mDirection;
		visitor.mRayInvDirection.Set(inRay.mDirection);
		visitor.mTriangleBlockIDBits = NodeCodec.DecodingContext.sTriangleBlockIDBits(sGetNodeHeader(mTree));
		visitor.mSubShapeIDCreator = inSubShapeIDCreator;
		WalkTree(ref visitor);

		return visitor.mReturnValue;
	}

	private struct CastRay_Visitor_2 : IMeshTriangleVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public CastRay_Visitor_2(CastRayCollector ioCollector)
		{
			mCollector = ioCollector;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mCollector.GetEarlyOutFraction();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mRayOrigin, mRayInvDirection, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetEarlyOutFraction(), ref ioProperties, mDistanceStack[inStackTop..]);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			// Back facing check
			if (mBackFaceMode == EBackFaceMode.IgnoreBackFaces && (inV2 - inV0).Cross(inV1 - inV0).Dot(mRayDirection) < 0)
				return;

			// Check the triangle
			float fraction = RayTriangle(mRayOrigin, mRayDirection, inV0, inV1, inV2);
			if (fraction < mCollector.GetEarlyOutFraction())
			{
				RayCastResult hit = new RayCastResult();
				hit.mBodyID = TransformedShape.sGetBodyID(mCollector.GetContext());
				hit.mFraction = fraction;
				hit.mSubShapeID2 = inSubShapeID2;
				mCollector.AddHit(hit);
			}
		}

		public CastRayCollector			mCollector;
		public Vec3						mRayOrigin;
		public Vec3						mRayDirection;
		public RayInvDirection			mRayInvDirection;
		public EBackFaceMode			mBackFaceMode;
		[System.Runtime.CompilerServices.InlineArray(NodeCodec.StackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array		mDistanceStack;
	}

	// See Shape::CastRay
	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		// Test shape filter
		inShapeFilter ??= new ShapeFilter();
		if (!inShapeFilter.ShouldCollide(this, inSubShapeIDCreator.GetID()))
			return;

		CastRay_Visitor_2 visitor = new CastRay_Visitor_2(ioCollector);
		visitor.mBackFaceMode = inRayCastSettings.mBackFaceModeTriangles;
		visitor.mRayOrigin = inRay.mOrigin;
		visitor.mRayDirection = inRay.mDirection;
		visitor.mRayInvDirection.Set(inRay.mDirection);
		WalkTreePerTriangle(inSubShapeIDCreator, ref visitor);
	}

	/// <summary>
	/// See: Shape::CollidePoint
	/// Note that for CollidePoint to work for a mesh shape, the mesh needs to be closed (a manifold) or multiple non-intersecting manifolds. Triangles may be facing the interior of the manifold.
	/// Insideness is tested by counting the amount of triangles encountered when casting an infinite ray from inPoint. If the number of hits is odd we're inside, if it's even we're outside.
	/// </summary>
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		inShapeFilter ??= new ShapeFilter();
		sCollidePointUsingRayCast(this, inPoint, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}

	private struct CollideSoftBodyVertices_Visitor : IMeshTriangleVisitor
	{
		// Members of CollideSoftBodyVerticesVsTriangles
		public CollideSoftBodyVertices_Visitor(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale)
		{
			mTransform = inCenterOfMassTransform;
			mInvTransform = mTransform.InversedRotationTranslation();
			mScale = inScale;
			mNormalSign = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void StartVertex(in CollideSoftBodyVertexIterator inVertex)
		{
			mLocalPosition = mInvTransform * inVertex.GetPosition();
			mClosestDistanceSq = FLT_MAX;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void ProcessTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2)
		{
			// Apply the scale to the triangle
			Vec3 v0 = mScale * inV0;
			Vec3 v1 = mScale * inV1;
			Vec3 v2 = mScale * inV2;

			// Get the closest point from the vertex to the triangle
			uint32 set;
			Vec3 closest_point = ClosestPoint.GetClosestPointOnTriangle(v0 - mLocalPosition, v1 - mLocalPosition, v2 - mLocalPosition, out set);
			float dist_sq = closest_point.LengthSq();
			if (dist_sq < mClosestDistanceSq)
			{
				mV0 = v0;
				mV1 = v1;
				mV2 = v2;
				mClosestPoint = closest_point;
				mClosestDistanceSq = dist_sq;
				mSet = set;
			}
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly void FinishVertex(in CollideSoftBodyVertexIterator ioVertex, int inCollidingShapeIndex)
		{
			if (mClosestDistanceSq < FLT_MAX)
			{
				// Convert triangle to world space
				Vec3 v0 = mTransform * mV0;
				Vec3 v1 = mTransform * mV1;
				Vec3 v2 = mTransform * mV2;
				Vec3 triangle_normal = mNormalSign * (v1 - v0).Cross(v2 - v0).NormalizedOr(Vec3.sAxisY());

				if (mSet == 0b111)
				{
					// Closest is interior to the triangle, use plane as collision plane but don't allow more than sTriangleThickness penetration
					// because otherwise a triangle half a level a way will have a huge penetration if it is back facing
					float penetration = triangle_normal.Dot(v0 - ioVertex.GetPosition());
					if (penetration < sTriangleThickness && ioVertex.UpdatePenetration(penetration))
						ioVertex.SetCollision(Plane.sFromPointAndNormal(v0, triangle_normal), inCollidingShapeIndex);
				}
				else
				{
					// Closest point is on an edge or vertex, use closest point as collision plane
					Vec3 closest_point = mTransform * (mLocalPosition + mClosestPoint);
					Vec3 normal = ioVertex.GetPosition() - closest_point;
					if (normal.Dot(triangle_normal) > 0.0f) // Ignore back facing edges
					{
						float normal_length = normal.Length();
						float penetration = -normal_length;
						if (ioVertex.UpdatePenetration(penetration))
							ioVertex.SetCollision(Plane.sFromPointAndNormal(closest_point, normal_length > 0.0f ? normal / normal_length : triangle_normal), inCollidingShapeIndex);
					}
				}
			}
		}

		/// <summary>
		/// Triangles are considered to have some thickness. This thickness extends backwards along the negative triangle normal.
		/// Make this value smaller than the smallest 'wall thickness' so that the back side of the triangle doesn't protrude through the other side.
		/// Make this value too small and tunneling is more likely to occur.
		/// </summary>
		public static float sTriangleThickness = 0.1f;

		public Mat44 mTransform;
		public Mat44 mInvTransform;
		public Vec3 mScale;
		public Vec3 mLocalPosition;
		public Vec3 mV0, mV1, mV2;
		public Vec3 mClosestPoint;
		public float mNormalSign;
		public float mClosestDistanceSq;
		public uint32 mSet;

		public static implicit operator CollideSoftBodyVerticesVsTriangles(in CollideSoftBodyVertices_Visitor inValue)
		{
			CollideSoftBodyVerticesVsTriangles result = new CollideSoftBodyVerticesVsTriangles();
			result.mTransform = inValue.mTransform;
			result.mInvTransform = inValue.mInvTransform;
			result.mScale = inValue.mScale;
			result.mLocalPosition = inValue.mLocalPosition;
			result.mV0 = inValue.mV0;
			result.mV1 = inValue.mV1;
			result.mV2 = inValue.mV2;
			result.mClosestPoint = inValue.mClosestPoint;
			result.mNormalSign = inValue.mNormalSign;
			result.mClosestDistanceSq = inValue.mClosestDistanceSq;
			result.mSet = inValue.mSet;
			return result;
		}

		// Members of CollideSoftBodyVertices_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mClosestDistanceSq;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Get distance to vertex
			Vec4 dist_sq = AABox4DistanceSqToPoint(mLocalPosition, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(dist_sq, mClosestDistanceSq, ref ioProperties, mDistanceStack[inStackTop..]);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			ProcessTriangle(inV0, inV1, inV2);
		}

		[System.Runtime.CompilerServices.InlineArray(NodeCodec.StackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array		mDistanceStack;
	}

	// See: Shape::CollideSoftBodyVertices
	public override void CollideSoftBodyVertices(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in CollideSoftBodyVertexIterator inVertices, uint inNumVertices, int inCollidingShapeIndex)
	{
		CollideSoftBodyVertices_Visitor visitor = new CollideSoftBodyVertices_Visitor(inCenterOfMassTransform, inScale);

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + (int)inNumVertices; v != sbv_end; ++v)
			if (v.GetInvMass() > 0.0f)
			{
				visitor.StartVertex(v);
				WalkTreePerTriangle(new SubShapeIDCreator(), ref visitor);
				visitor.FinishVertex(v, inCollidingShapeIndex);
			}
	}

	// See Shape::GetTrianglesStart
	public override void GetTrianglesStart(ref GetTrianglesContext ioContext, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
	{
		// static_assert(sizeof(MSGetTrianglesContext) <= sizeof(GetTrianglesContext), "GetTrianglesContext too small");
		// JPH_ASSERT(IsAligned(&ioContext, alignof(MSGetTrianglesContext)));

		ioContext.mData = new MSGetTrianglesContext(this, inBox, inPositionCOM, inRotation, inScale);
	}

	// See Shape::GetTrianglesNext
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= MaxTrianglesPerLeaf, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// Check if we're done
		ref MSGetTrianglesContext context = ref Unsafe.Unbox<MSGetTrianglesContext>(ioContext.mData);
		if (context.mDecodeCtx.IsDoneWalking())
			return 0;

		// Store parameters on context
		// The context is a boxed struct, which cannot hold the output spans: it writes into scratch arrays that are copied to the output spans below
		context.mMaxTrianglesRequested = inMaxTrianglesRequested;
		if (context.mTriangleVertices == null || context.mTriangleVertices.Length < 3 * inMaxTrianglesRequested)
			context.mTriangleVertices = new Float3[3 * inMaxTrianglesRequested];
		context.mTriangleVerticesIndex = 0;
		if (!outMaterials.IsEmpty)
		{
			if (context.mMaterials == null || context.mMaterials.Length < inMaxTrianglesRequested)
				context.mMaterials = new PhysicsMaterial[inMaxTrianglesRequested];
		}
		else
			context.mMaterials = null;
		context.mMaterialsIndex = 0;
		context.mShouldAbort = false; // Reset the abort flag
		context.mNumTrianglesFound = 0;

		// Continue (or start) walking the tree
		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		ReadOnlySpan<byte> buffer_start = mTree.Get(0);
		context.mDecodeCtx.WalkTree(buffer_start, triangle_ctx, ref context);

		// Copy the scratch output to the output spans
		context.mTriangleVertices.AsSpan(0, context.mTriangleVerticesIndex).CopyTo(outTriangleVertices);
		if (context.mMaterials != null)
			context.mMaterials.AsSpan(0, context.mMaterialsIndex).CopyTo(outMaterials);
		return context.mNumTrianglesFound;
	}

	// See Shape::GetSubmergedVolume
	public override void GetSubmergedVolume(Mat44Arg inCenterOfMassTransform, Vec3Arg inScale, in Plane inSurface, out float outTotalVolume, out float outSubmergedVolume, out Vec3 outCenterOfBuoyancy
#if JPH_DEBUG_RENDERER
		, RVec3Arg inBaseOffset
#endif
		)
	{
		outTotalVolume = default;
		outSubmergedVolume = default;
		outCenterOfBuoyancy = default;
		JPH.Assert(false, "Not supported");
	}

	// See Shape
	public override void SaveBinaryState(StreamOut inStream)
	{
		base.SaveBinaryState(inStream);

		uint32 len = (uint32)mTree.Count;
		inStream.Write(len);
		if (!inStream.IsFailed())
			inStream.WriteBytes(mTree.AsSpan());
	}

	public override void SaveMaterialState(PhysicsMaterialList outMaterials)
	{
		outMaterials.Assign(mMaterials);
	}

	public override void RestoreMaterialState(ReadOnlySpan<PhysicsMaterialRefC> inMaterials)
	{
		mMaterials.Assign(inMaterials);
	}

	private ref struct GetStats_Visitor : INodeCodecVisitor<TriangleCodec.DecodingContext>
	{
		public GetStats_Visitor() { }

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return false;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Visit all valid children
			UVec4 valid = UVec4.sOr(UVec4.sOr(Vec4.sLess(inBoundsMinX, inBoundsMaxX), Vec4.sLess(inBoundsMinY, inBoundsMaxY)), Vec4.sLess(inBoundsMinZ, inBoundsMaxZ));
			return CountAndSortTrues(valid, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			mNumTriangles += (uint)inNumTriangles;
		}

		public uint				mNumTriangles = 0;
	}

	// See Shape::GetStats
	public override Stats GetStats()
	{
		// Walk the tree to count the triangles
		GetStats_Visitor visitor = new GetStats_Visitor();
		WalkTree(ref visitor);

		return new Stats((size_t)(Unsafe.SizeOf<MeshShape>() + mMaterials.Count * Unsafe.SizeOf<PhysicsMaterial>() + mTree.Count * 1), visitor.mNumTriangles);
	}

	// See Shape::GetVolume
	public override float GetVolume()									{ return 0; }

	// When MeshShape::mPerTriangleUserData is true, this function can be used to retrieve the user data that was stored in the mesh shape.
	public uint32 GetTriangleUserData(in SubShapeID inSubShapeID)
	{
		// Decode ID
		ReadOnlySpan<byte> block_start;
		uint32 triangle_idx;
		DecodeSubShapeID(inSubShapeID, out block_start, out triangle_idx);

		// Decode triangle
		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		return triangle_ctx.GetUserData(block_start, triangle_idx);
	}

#if JPH_DEBUG_RENDERER
	// Settings
	public static bool sDrawTriangleGroups = false;
	public static bool sDrawTriangleOutlines = false;
#endif // JPH_DEBUG_RENDERER

	// Register shape functions with the registry
	public static unsafe void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Mesh);
		f.mConstruct = () => { return new MeshShape(); };
		f.mColor = Color.sRed;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Mesh, &sCollideConvexVsMesh);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Mesh, &sCastConvexVsMesh);

			CollisionDispatch.sRegisterCastShape(EShapeSubType.Mesh, s, &CollisionDispatch.sReversedCastShape);
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Mesh, s, &CollisionDispatch.sReversedCollideShape);
		}

		// Specialized collision functions
		CollisionDispatch.sRegisterCollideShape(EShapeSubType.Sphere, EShapeSubType.Mesh, &sCollideSphereVsMesh);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.Sphere, EShapeSubType.Mesh, &sCastSphereVsMesh);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		uint32 len = (uint32)mTree.Count; // Initialize to previous size, this is used for validation in the StateRecorder class
		inStream.Read(ref len);
		if (!inStream.IsEOF() && !inStream.IsFailed())
		{
			mTree.Resize((int)len);
			inStream.ReadBytes(mTree.AsSpan());
		}
	}

	// Context class for GetTrianglesStart/Next
	private struct MSGetTrianglesContext : INodeCodecVisitor<TriangleCodec.DecodingContext>
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public MSGetTrianglesContext(MeshShape inShape, in AABox inBox, Vec3Arg inPositionCOM, QuatArg inRotation, Vec3Arg inScale)
		{
			mDecodeCtx = new NodeCodec.DecodingContext(sGetNodeHeader(inShape.mTree));
			mShape = inShape;
			mLocalBox = new OrientedBox(Mat44.sInverseRotationTranslation(inRotation, inPositionCOM), inBox);
			mMeshScale = inScale;
			mLocalToWorld = Mat44.sRotationTranslation(inRotation, inPositionCOM) * Mat44.sScale(inScale);
			mIsInsideOut = ScaleHelpers.IsInsideOut(inScale);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mShouldAbort;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mMeshScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
			return CountAndSortTrues(collides, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		[SkipLocalsInit] // Perf: the decode buffers are uninitialised locals in the source; Unpack writes every element that is read
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			// When the buffer is full and we cannot process the triangles, abort the tree walk. The next time GetTrianglesNext is called we will continue here.
			if (mNumTrianglesFound + inNumTriangles > mMaxTrianglesRequested)
			{
				mShouldAbort = true;
				return;
			}

			// Decode vertices
			JPH.Assert(inNumTriangles <= MaxTrianglesPerLeaf);
			Span<Vec3> vertices = stackalloc Vec3[MaxTrianglesPerLeaf * 3];
			ioContext.Unpack(inTriangles, (uint32)inNumTriangles, vertices);

			// Store vertices as Float3
			if (mIsInsideOut)
			{
				// Scaled inside out, flip the triangles
				for (int v = 0, v_end = 3 * inNumTriangles; v < v_end; v += 3)
				{
					(mLocalToWorld * vertices[v]).StoreFloat3(out mTriangleVertices[mTriangleVerticesIndex++]);
					(mLocalToWorld * vertices[v + 2]).StoreFloat3(out mTriangleVertices[mTriangleVerticesIndex++]);
					(mLocalToWorld * vertices[v + 1]).StoreFloat3(out mTriangleVertices[mTriangleVerticesIndex++]);
				}
			}
			else
			{
				// Normal scale
				for (int v = 0, v_end = 3 * inNumTriangles; v < v_end; ++v)
				{
					(mLocalToWorld * vertices[v]).StoreFloat3(out mTriangleVertices[mTriangleVerticesIndex++]);
				}
			}

			if (mMaterials != null)
			{
				if (mShape.mMaterials.Count == 0)
				{
					// No materials, output default
					PhysicsMaterial default_material = PhysicsMaterial.sDefault;
					for (int m = 0; m < inNumTriangles; ++m)
					{
						mMaterials[mMaterialsIndex++] = default_material;
					}
				}
				else
				{
					// Decode triangle flags
					Span<uint8> flags = stackalloc uint8[MaxTrianglesPerLeaf];
					TriangleCodec.DecodingContext.sGetFlags(inTriangles, (uint32)inNumTriangles, flags);

					// Store materials
					for (int f = 0, f_end = inNumTriangles; f < f_end; ++f)
					{
						mMaterials[mMaterialsIndex++] = mShape.mMaterials[flags[f] & FLAGS_MATERIAL_MASK];
					}
				}
			}

			// Accumulate triangles found
			mNumTrianglesFound += inNumTriangles;
		}

		public NodeCodec.DecodingContext	mDecodeCtx;
		public MeshShape					mShape;
		public OrientedBox					mLocalBox;
		public Vec3							mMeshScale;
		public Mat44						mLocalToWorld;
		public int							mMaxTrianglesRequested;
		public Float3[]						mTriangleVertices;
		public int							mTriangleVerticesIndex;
		public int							mNumTrianglesFound;
		public PhysicsMaterial[]			mMaterials;
		public int							mMaterialsIndex;
		public bool							mShouldAbort;
		public bool							mIsInsideOut;
	}

	private const int NumTriangleBits = 3;										// How many bits to reserve to encode the triangle index
	private const int MaxTrianglesPerLeaf = 1 << NumTriangleBits;					// Number of triangles that are stored max per leaf aabb node

	// A struct to hold the two vertex indices of an edge
	private struct sFindActiveEdges_Edge : IHashable, IEquatable<sFindActiveEdges_Edge>
	{
		public sFindActiveEdges_Edge(int inIdx1, int inIdx2)
		{
			mIdx1 = (inIdx2 < inIdx1 ? inIdx2 : inIdx1);
			mIdx2 = (inIdx1 < inIdx2 ? inIdx2 : inIdx1);
		}

		public readonly uint GetIndexInTriangle(in IndexedTriangle inTriangle)
		{
			for (uint edge_idx = 0; edge_idx < 3; ++edge_idx)
			{
				sFindActiveEdges_Edge edge = new sFindActiveEdges_Edge((int)inTriangle.mIdx[(int)edge_idx], (int)inTriangle.mIdx[(int)((edge_idx + 1) % 3)]);
				if (this == edge)
					return edge_idx;
			}

			JPH.Assert(false);
			return ~(uint)0;
		}

		public static bool operator == (in sFindActiveEdges_Edge inLHS, in sFindActiveEdges_Edge inRHS)
		{
			return inLHS.mIdx1 == inRHS.mIdx1 && inLHS.mIdx2 == inRHS.mIdx2;
		}

		public static bool operator != (in sFindActiveEdges_Edge inLHS, in sFindActiveEdges_Edge inRHS)
		{
			return !(inLHS == inRHS);
		}

		public override readonly bool Equals(object obj)
		{
			return obj is sFindActiveEdges_Edge other && this == other;
		}

		// Port: so that the hash table's default KeyEqual compares without boxing
		public readonly bool Equals(sFindActiveEdges_Edge inRHS)
		{
			return this == inRHS;
		}

		public override readonly int GetHashCode()
		{
			return (int)GetHash();
		}

		public readonly uint64 GetHash()
		{
			// static_assert(sizeof(*this) == 2 * sizeof(int), "No padding expected");
			return HashBytes(in this);
		}

		public int		mIdx1;
		public int		mIdx2;
	}

	// A struct to hold the triangles that are connected to an edge
	private struct sFindActiveEdges_TriangleIndices
	{
		public sFindActiveEdges_TriangleIndices() { }

		public uint	mNumTriangles = 0;
		[System.Runtime.CompilerServices.InlineArray(2)]
		public struct mTriangleIndices_Array { private uint mElement0; }
		public mTriangleIndices_Array	mTriangleIndices;
	}

	/// <summary>
	/// Find and flag active edges
	/// </summary>
	private static void sFindActiveEdges(MeshShapeSettings inSettings, IndexedTriangleList ioIndices)
	{
		// Check if we're requested to make all edges active
		if (inSettings.mActiveEdgeCosThresholdAngle < 0.0f)
		{
			foreach (ref IndexedTriangle triangle in CollectionsMarshal.AsSpan(ioIndices))
				triangle.mMaterialIndex |= 0b111 << FLAGS_ACTIVE_EGDE_SHIFT;
			return;
		}

		// Build a list of edge to triangles
		// using EdgeToTriangle = UnorderedMap<Edge, TriangleIndices>;
		UnorderedMap<sFindActiveEdges_Edge, sFindActiveEdges_TriangleIndices> edge_to_triangle = new UnorderedMap<sFindActiveEdges_Edge, sFindActiveEdges_TriangleIndices>();
		edge_to_triangle.reserve((uint32)(ioIndices.Count * 3));
		for (uint triangle_idx = 0; triangle_idx < ioIndices.Count; ++triangle_idx)
		{
			ref IndexedTriangle triangle = ref CollectionsMarshal.AsSpan(ioIndices)[(int)triangle_idx];
			for (uint edge_idx = 0; edge_idx < 3; ++edge_idx)
			{
				sFindActiveEdges_Edge edge = new sFindActiveEdges_Edge((int)triangle.mIdx[(int)edge_idx], (int)triangle.mIdx[(int)((edge_idx + 1) % 3)]);
				UnorderedMap<sFindActiveEdges_Edge, sFindActiveEdges_TriangleIndices>.iterator edge_to_triangle_it = edge_to_triangle.try_emplace(edge, new sFindActiveEdges_TriangleIndices()).Item1;
				ref sFindActiveEdges_TriangleIndices indices = ref edge_to_triangle_it.GetValue().Item2;
				if (indices.mNumTriangles < 2)
				{
					// Store index of triangle that connects to this edge
					indices.mTriangleIndices[(int)indices.mNumTriangles] = triangle_idx;
					indices.mNumTriangles++;
				}
				else
				{
					// 3 or more triangles share an edge, mark this edge as active
					uint32 mask = (uint32)(1 << (int)(edge_idx + FLAGS_ACTIVE_EGDE_SHIFT));
					JPH.Assert((triangle.mMaterialIndex & mask) == 0);
					triangle.mMaterialIndex |= mask;
					indices.mNumTriangles = 3; // Indicate that we have 3 or more triangles
				}
			}
		}

		// Walk over all edges and determine which ones are active
		foreach ((sFindActiveEdges_Edge Key, sFindActiveEdges_TriangleIndices Value) edge in edge_to_triangle)
		{
			uint num_active = 0;
			if (edge.Value.mNumTriangles == 1)
			{
				// Edge is not shared, it is an active edge
				num_active = 1;
			}
			else if (edge.Value.mNumTriangles == 2)
			{
				// Simple shared edge, determine if edge is active based on the two adjacent triangles
				IndexedTriangle triangle1 = ioIndices[(int)edge.Value.mTriangleIndices[0]];
				IndexedTriangle triangle2 = ioIndices[(int)edge.Value.mTriangleIndices[1]];

				// Find which edge this is for both triangles
				uint edge_idx1 = edge.Key.GetIndexInTriangle(triangle1);
				uint edge_idx2 = edge.Key.GetIndexInTriangle(triangle2);

				// Construct a plane for triangle 1 (e1 = edge vertex 1, e2 = edge vertex 2, op = opposing vertex)
				Vec3 triangle1_e1 = new Vec3(inSettings.mTriangleVertices[(int)triangle1.mIdx[(int)edge_idx1]]);
				Vec3 triangle1_e2 = new Vec3(inSettings.mTriangleVertices[(int)triangle1.mIdx[(int)((edge_idx1 + 1) % 3)]]);
				Vec3 triangle1_op = new Vec3(inSettings.mTriangleVertices[(int)triangle1.mIdx[(int)((edge_idx1 + 2) % 3)]]);
				Plane triangle1_plane = Plane.sFromPointsCCW(triangle1_e1, triangle1_e2, triangle1_op);

				// Construct a plane for triangle 2
				Vec3 triangle2_e1 = new Vec3(inSettings.mTriangleVertices[(int)triangle2.mIdx[(int)edge_idx2]]);
				Vec3 triangle2_e2 = new Vec3(inSettings.mTriangleVertices[(int)triangle2.mIdx[(int)((edge_idx2 + 1) % 3)]]);
				Vec3 triangle2_op = new Vec3(inSettings.mTriangleVertices[(int)triangle2.mIdx[(int)((edge_idx2 + 2) % 3)]]);
				Plane triangle2_plane = Plane.sFromPointsCCW(triangle2_e1, triangle2_e2, triangle2_op);

				// Determine if the edge is active
				num_active = (uint)(ActiveEdges.IsEdgeActive(triangle1_plane.GetNormal(), triangle2_plane.GetNormal(), triangle1_e2 - triangle1_e1, inSettings.mActiveEdgeCosThresholdAngle)? 2 : 0);
			}
			else
			{
				// More edges incoming, we've already marked all edges beyond the 2nd as active
				num_active = 2;
			}

			// Mark edges of all original triangles active
			for (uint i = 0; i < num_active; ++i)
			{
				uint triangle_idx = edge.Value.mTriangleIndices[(int)i];
				ref IndexedTriangle triangle = ref CollectionsMarshal.AsSpan(ioIndices)[(int)triangle_idx];
				uint edge_idx = edge.Key.GetIndexInTriangle(triangle);
				uint32 mask = (uint32)(1 << (int)(edge_idx + FLAGS_ACTIVE_EGDE_SHIFT));
				JPH.Assert((triangle.mMaterialIndex & mask) == 0);
				triangle.mMaterialIndex |= mask;
			}
		}
	}

	/// <summary>
	/// Visit the entire tree using a visitor pattern
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	[SkipLocalsInit]
	private void WalkTree<Visitor>(ref Visitor ioVisitor) where Visitor : INodeCodecVisitor<TriangleCodec.DecodingContext>, allows ref struct
	{
		ref readonly NodeCodec.Header header = ref sGetNodeHeader(mTree);
		NodeCodec.DecodingContext node_ctx = new NodeCodec.DecodingContext(header);

		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		ReadOnlySpan<byte> buffer_start = mTree.Get(0);
		node_ctx.WalkTree(buffer_start, triangle_ctx, ref ioVisitor);
	}

	private ref struct WalkTreePerTriangle_ChainedVisitor<Visitor> : INodeCodecVisitor<TriangleCodec.DecodingContext> where Visitor : IMeshTriangleVisitor
	{
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public WalkTreePerTriangle_ChainedVisitor(ref Visitor ioVisitor, in SubShapeIDCreator inSubShapeIDCreator2, uint inTriangleBlockIDBits)
		{
			mVisitor = ref ioVisitor;
			mSubShapeIDCreator2 = inSubShapeIDCreator2;
			mTriangleBlockIDBits = inTriangleBlockIDBits;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mVisitor.ShouldAbort();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mVisitor.ShouldVisitNode(inStackTop);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			return mVisitor.VisitNodes(inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, ref ioProperties, inStackTop);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		[SkipLocalsInit] // Perf: the decode buffers are uninitialised locals in the source; Unpack writes every element that is read
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			// Create ID for triangle block
			SubShapeIDCreator block_sub_shape_id = mSubShapeIDCreator2.PushID(inTriangleBlockID, mTriangleBlockIDBits);

			// Decode vertices and flags
			JPH.Assert(inNumTriangles <= MaxTrianglesPerLeaf);
			Span<Vec3> vertices = stackalloc Vec3[MaxTrianglesPerLeaf * 3];
			Span<uint8> flags = stackalloc uint8[MaxTrianglesPerLeaf];
			ioContext.Unpack(inTriangles, (uint32)inNumTriangles, vertices, flags);

			int triangle_idx = 0;
			for (int v = 0, v_end = inNumTriangles * 3; v < v_end; v += 3, triangle_idx++)
			{
				// Determine active edges
				uint8 active_edges = (uint8)((flags[triangle_idx] >> FLAGS_ACTIVE_EGDE_SHIFT) & FLAGS_ACTIVE_EDGE_MASK);

				// Create ID for triangle
				SubShapeIDCreator triangle_sub_shape_id = block_sub_shape_id.PushID((uint)triangle_idx, NumTriangleBits);

				mVisitor.VisitTriangle(vertices[v], vertices[v + 1], vertices[v + 2], active_edges, triangle_sub_shape_id.GetID());

				// Check if we should early out now
				if (mVisitor.ShouldAbort())
					break;
			}
		}

		public ref Visitor			mVisitor;
		public SubShapeIDCreator	mSubShapeIDCreator2;
		public uint					mTriangleBlockIDBits;
	}

	/// <summary>
	/// Same as above but with a callback per triangle instead of per block of triangles
	/// </summary>
	[MethodImpl(MethodImplOptions.AggressiveInlining)]
	private void WalkTreePerTriangle<Visitor>(in SubShapeIDCreator inSubShapeIDCreator2, ref Visitor ioVisitor) where Visitor : IMeshTriangleVisitor
	{
		WalkTreePerTriangle_ChainedVisitor<Visitor> visitor = new WalkTreePerTriangle_ChainedVisitor<Visitor>(ref ioVisitor, inSubShapeIDCreator2, NodeCodec.DecodingContext.sTriangleBlockIDBits(sGetNodeHeader(mTree)));
		WalkTree(ref visitor);
	}

	/// <summary>
	/// Decode a sub shape ID
	/// </summary>
	private void DecodeSubShapeID(scoped in SubShapeID inSubShapeID, out ReadOnlySpan<byte> outTriangleBlock, out uint32 outTriangleIndex)
	{
		// Get block
		SubShapeID triangle_idx_subshape_id = new SubShapeID();
		uint32 block_id = inSubShapeID.PopID(NodeCodec.DecodingContext.sTriangleBlockIDBits(sGetNodeHeader(mTree)), out triangle_idx_subshape_id);
		outTriangleBlock = NodeCodec.DecodingContext.sGetTriangleBlockStart(mTree.Get(0), block_id);

		// Fetch the triangle index
		SubShapeID remainder = new SubShapeID();
		outTriangleIndex = triangle_idx_subshape_id.PopID(NumTriangleBits, out remainder);
		JPH.Assert(remainder.IsEmpty(), "Invalid subshape ID");
	}

	// Helper functions called by CollisionDispatch
	private struct sCollideConvexVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members of CollideConvexVsTriangles
		/// <summary>
		/// Constructor
		/// @param inShape1 The convex shape to collide against triangles
		/// @param inScale1 Local space scale for the convex object (scales relative to its center of mass)
		/// @param inScale2 Local space scale for the triangles
		/// @param inCenterOfMassTransform1 Transform that takes the center of mass of 1 into world space
		/// @param inCenterOfMassTransform2 Transform that takes the center of mass of 2 into world space
		/// @param inSubShapeID1 Sub shape ID of the convex object
		/// @param inCollideShapeSettings Settings for the collide shape query
		/// @param ioCollector The collector that will receive the results
		/// </summary>
		// Perf: Init instead of a constructor, so the visitor local is filled in place instead of in a temporary that is copied; struct parameters by value, not `in`
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(ConvexShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, SubShapeID inSubShapeID1, CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
		{
			mCollideShapeSettings = inCollideShapeSettings;
			mCollector = ioCollector;
			mShape1 = inShape1;
			mScale1 = inScale1;
			mScale2 = inScale2;
			mTransform1 = inCenterOfMassTransform1;
			mSubShapeID1 = inSubShapeID1;
			mBufferExCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: field initialisers do not run for default
			mBufferIncCvxRadius = ConvexShape.SupportBuffer.sFromThreadPool();

			// Get transforms
			Mat44 inverse_transform2 = inCenterOfMassTransform2.InversedRotationTranslation();
			Mat44 transform1_to_2 = inverse_transform2 * inCenterOfMassTransform1;
			mTransform2To1 = transform1_to_2.InversedRotationTranslation();

			// Calculate bounds
			mBoundsOf1 = inShape1.GetLocalBounds().Scaled(inScale1);
			mBoundsOf1.ExpandBy(Vec3.sReplicate(inCollideShapeSettings.mMaxSeparationDistance));
			mBoundsOf1InSpaceOf2 = mBoundsOf1.Transformed(transform1_to_2);	// Convert bounding box of 1 into space of 2

			// Determine if shape 2 is inside out or not
			mScaleSign2 = ScaleHelpers.IsInsideOut(inScale2) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Collide convex object with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
		[System.Runtime.CompilerServices.SkipLocalsInit]
		[MethodImpl(MethodImplOptions.AggressiveInlining)] // Port: only the early outs (transform, back face, bounds) are inlined into the caller's triangle loop, the narrow phase is CollideTriangle
		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle and transform it to the space of 1
			Vec3 v0 = mTransform2To1 * (mScale2 * inV0);
			Vec3 v1 = mTransform2To1 * (mScale2 * inV1);
			Vec3 v2 = mTransform2To1 * (mScale2 * inV2);

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool back_facing = triangle_normal.Dot(v0) > 0.0f;
			if (mCollideShapeSettings.mBackFaceMode == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Get bounding box for triangle
			AABox triangle_bbox = AABox.sFromTwoPoints(v0, v1);
			triangle_bbox.Encapsulate(v2);

			// Get intersection between triangle and shape box, if there is none, we're done
			if (!triangle_bbox.Overlaps(mBoundsOf1))
				return;

			CollideTriangle(v0, v1, v2, triangle_normal, back_facing, inActiveEdges, inSubShapeID2);
		}

		/// <summary>Port: the part of Collide after the early outs, split out so that the early outs are inlined into the triangle loop and this part is called only for triangles that pass them</summary>
		[MethodImpl(MethodImplOptions.NoInlining)]
		[System.Runtime.CompilerServices.SkipLocalsInit]
		private void CollideTriangle(Vec3Arg v0, Vec3Arg v1, Vec3Arg v2, Vec3Arg triangle_normal, bool back_facing, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Create triangle support function
			TriangleConvexSupport triangle = new TriangleConvexSupport(v0, v1, v2);

			// Perform collision detection
			// Note: As we don't remember the penetration axis from the last iteration, and it is likely that the shape (A) we're colliding the triangle (B) against is in front of the triangle,
			// and the penetration axis is the shortest distance along to push B out of collision, we use the inverse of the triangle normal as an initial penetration axis. This has been seen
			// to improve performance by approx. 5% over using a fixed axis like (1, 0, 0).
			bool triangle_degenerate = triangle_normal.IsNearZero();
			Vec3 penetration_axis = triangle_degenerate ? Vec3.sAxisY() : -triangle_normal;
			Vec3 point1, point2;
			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth pen_depth); pen_depth.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			EPAPenetrationDepth.EStatus status;

			// Get the support function
			if (mShape1ExCvxRadius == null)
				mShape1ExCvxRadius = mShape1.GetSupportFunction(ConvexShape.ESupportMode.ExcludeConvexRadius, ref mBufferExCvxRadius, mScale1);

			// Perform GJK step
			float max_separation_distance = mCollideShapeSettings.mMaxSeparationDistance;
			status = pen_depth.GetPenetrationDepthStepGJK(ref mShape1ExCvxRadius, mShape1ExCvxRadius.GetConvexRadius() + max_separation_distance, ref triangle, 0.0f, mCollideShapeSettings.mCollisionTolerance, ref penetration_axis, out point1, out point2);

			// Check result of collision detection
			if (status == EPAPenetrationDepth.EStatus.NotColliding)
				return;
			else if (status == EPAPenetrationDepth.EStatus.Indeterminate)
			{
				// Need to run expensive EPA algorithm

				// We know we're overlapping at this point, so we can set the max separation distance to 0.
				// Numerically it is possible that GJK finds that the shapes are overlapping but EPA finds that they're separated.
				// In order to avoid this, we clamp the max separation distance to 1 so that we don't excessively inflate the shape,
				// but we still inflate it enough to avoid the case where EPA misses the collision.
				max_separation_distance = (1.0f < max_separation_distance ? 1.0f : max_separation_distance);

				// Get the support function
				if (mShape1IncCvxRadius == null)
					mShape1IncCvxRadius = mShape1.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref mBufferIncCvxRadius, mScale1);

				// Add convex radius
				AddConvexRadius<ConvexShape.Support> shape1_add_max_separation_distance = new AddConvexRadius<ConvexShape.Support>(mShape1IncCvxRadius, max_separation_distance);

				// Perform EPA step
				if (!pen_depth.GetPenetrationDepthStepEPA(ref shape1_add_max_separation_distance, ref triangle, mCollideShapeSettings.mPenetrationTolerance, out penetration_axis, out point1, out point2))
					return;
			}

			// Check if the penetration is bigger than the early out fraction
			float penetration_depth = (point2 - point1).Length() - max_separation_distance;
			if (-penetration_depth >= mCollector.GetEarlyOutFraction())
				return;

			// Correct point1 for the added separation distance
			float penetration_axis_len = penetration_axis.Length();
			if (penetration_axis_len > 0.0f)
				point1 -= penetration_axis * (max_separation_distance / penetration_axis_len);

			// Check if we have enabled active edge detection
			if (mCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& inActiveEdges != 0b111
				&& !triangle_degenerate) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 active_edge_movement_direction = mTransform1.Multiply3x3Transposed(mCollideShapeSettings.mActiveEdgeMovementDirection);

				// Update the penetration axis to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				penetration_axis = ActiveEdges.FixNormal(v0, v1, v2, back_facing ? triangle_normal : -triangle_normal, inActiveEdges, point2, penetration_axis, active_edge_movement_direction);
			}

			// Convert to world space
			point1 = mTransform1 * point1;
			point2 = mTransform1 * point2;
			Vec3 penetration_axis_world = mTransform1.Multiply3x3(penetration_axis);

			// Create collision result
			CollideShapeResult result = new CollideShapeResult(point1, point2, penetration_axis_world, penetration_depth, mSubShapeID1, inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Gather faces
			if (mCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// Get supporting face of shape 1
				mShape1.GetSupportingFace(new SubShapeID(), -penetration_axis, mScale1, mTransform1, ref result.mShape1Face);

				// Get face of the triangle
				result.mShape2Face.resize(3);
				result.mShape2Face[0] = mTransform1 * v0;
				result.mShape2Face[1] = mTransform1 * v1;
				result.mShape2Face[2] = mTransform1 * v2;

				// When inside out, we need to swap the triangle winding
				if (mScaleSign2 < 0.0f)
					(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
			}

			// Notify the collector
			mCollector.AddHit(result);
		}

		internal CollideShapeSettings mCollideShapeSettings;

		internal CollideShapeCollector mCollector;

		/// <summary>
		/// The shape that we're colliding with
		/// </summary>
		internal ConvexShape mShape1;

		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding with
		/// </summary>
		internal Vec3 mScale1;

		/// <summary>
		/// The scale of the shape (in shape local space) of the shape we're colliding against
		/// </summary>
		internal Vec3 mScale2;

		/// <summary>
		/// Transform of the shape we're colliding with
		/// </summary>
		internal Mat44 mTransform1;

		/// <summary>
		/// Transform that takes a point in space of the colliding shape to the shape we're colliding with
		/// </summary>
		internal Mat44 mTransform2To1;

		/// <summary>
		/// Bounds of the colliding shape in local space
		/// </summary>
		internal AABox mBoundsOf1;

		/// <summary>
		/// Bounds of the colliding shape in space of shape we're colliding with
		/// </summary>
		internal AABox mBoundsOf1InSpaceOf2;

		/// <summary>
		/// Sub shape ID of colliding shape
		/// </summary>
		internal SubShapeID mSubShapeID1;

		/// <summary>
		/// Sign of the scale of object 2, -1 if object is inside out, 1 if not
		/// </summary>
		internal float mScaleSign2;

		/// <summary>
		/// Buffer that holds the support function data excluding convex radius
		/// </summary>
		internal ConvexShape.SupportBuffer mBufferExCvxRadius; // Port: storage from this thread's pool (set in Init), released in Dispose

		/// <summary>
		/// Buffer that holds the support function data including convex radius
		/// </summary>
		internal ConvexShape.SupportBuffer mBufferIncCvxRadius; // Port: storage from this thread's pool (set in Init), released in Dispose

		/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
		public void Dispose()
		{
			mBufferIncCvxRadius.Release();
			mBufferExCvxRadius.Release();
		}

		/// <summary>
		/// Actual support function object excluding convex radius
		/// </summary>
		internal ConvexShape.Support? mShape1ExCvxRadius;

		/// <summary>
		/// Actual support function object including convex radius
		/// </summary>
		internal ConvexShape.Support? mShape1IncCvxRadius;

		public static implicit operator CollideConvexVsTriangles(in sCollideConvexVsMesh_Visitor inValue)
		{
			CollideConvexVsTriangles result = new CollideConvexVsTriangles();
			result.mCollideShapeSettings = inValue.mCollideShapeSettings;
			result.mCollector = inValue.mCollector;
			result.mShape1 = inValue.mShape1;
			result.mScale1 = inValue.mScale1;
			result.mScale2 = inValue.mScale2;
			result.mTransform1 = inValue.mTransform1;
			result.mTransform2To1 = inValue.mTransform2To1;
			result.mBoundsOf1 = inValue.mBoundsOf1;
			result.mBoundsOf1InSpaceOf2 = inValue.mBoundsOf1InSpaceOf2;
			result.mSubShapeID1 = inValue.mSubShapeID1;
			result.mScaleSign2 = inValue.mScaleSign2;
			result.mBufferExCvxRadius = inValue.mBufferExCvxRadius;
			result.mBufferIncCvxRadius = inValue.mBufferIncCvxRadius;
			result.mShape1ExCvxRadius = inValue.mShape1ExCvxRadius;
			result.mShape1IncCvxRadius = inValue.mShape1IncCvxRadius;
			return result;
		}

		// Members of sCollideConvexVsMesh_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
			return CountAndSortTrues(collides, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			Collide(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}
	}

	[SkipLocalsInit]
	private static void sCollideConvexVsMesh(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.Mesh);
		ConvexShape shape1 = JPH.sStaticCast<ConvexShape>(inShape1);
		MeshShape shape2 = JPH.sStaticCast<MeshShape>(inShape2);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller
		sCollideConvexVsMesh_Visitor visitor = default;
		visitor.Init(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		try
		{
			shape2.WalkTreePerTriangle(inSubShapeIDCreator2, ref visitor);
		}
		finally
		{
			visitor.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	private struct sCollideSphereVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members from CollideSphereVsTriangles.cpp
		private static readonly uint8[] sClosestFeatureToActiveEdgesMask = {
			0b000,		// 0b000: Invalid, guarded by an assert
			0b101,		// 0b001: Vertex 1 -> edge 1 or 3
			0b011,		// 0b010: Vertex 2 -> edge 1 or 2
			0b001,		// 0b011: Vertex 1 & 2 -> edge 1
			0b110,		// 0b100: Vertex 3 -> edge 2 or 3
			0b100,		// 0b101: Vertex 1 & 3 -> edge 3
			0b010,		// 0b110: Vertex 2 & 3 -> edge 2
			// 0b111: Vertex 1, 2 & 3 -> interior, guarded by an if
		};

		// Members of CollideSphereVsTriangles
		/// <summary>
		/// Constructor
		/// @param inShape1 The sphere to collide against triangles
		/// @param inScale1 Local space scale for the sphere (scales relative to its center of mass)
		/// @param inScale2 Local space scale for the triangles
		/// @param inCenterOfMassTransform1 Transform that takes the center of mass of 1 into world space
		/// @param inCenterOfMassTransform2 Transform that takes the center of mass of 2 into world space
		/// @param inSubShapeID1 Sub shape ID of the convex object
		/// @param inCollideShapeSettings Settings for the collide shape query
		/// @param ioCollector The collector that will receive the results
		/// </summary>
		// Perf: struct parameters by value, not `in`, so the visitor local is constructed in place instead of in a temporary that is copied
		public sCollideSphereVsMesh_Visitor(SphereShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, SubShapeID inSubShapeID1, CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
		{
			mCollideShapeSettings = inCollideShapeSettings;
			mCollector = ioCollector;
			mShape1 = inShape1;
			mScale2 = inScale2;
			mTransform2 = inCenterOfMassTransform2;
			mSubShapeID1 = inSubShapeID1;

			// Calculate the center of the sphere in the space of 2
			mSphereCenterIn2 = inCenterOfMassTransform2.Multiply3x3Transposed(inCenterOfMassTransform1.GetTranslation() - inCenterOfMassTransform2.GetTranslation());

			// Determine if shape 2 is inside out or not
			mScaleSign2 = ScaleHelpers.IsInsideOut(inScale2) ? -1.0f : 1.0f;

			// Check that the sphere is uniformly scaled
			JPH.Assert(ScaleHelpers.IsUniformScale(inScale1.Abs()));
			mRadius = MathF.Abs(inScale1.GetX()) * inShape1.GetRadius();
			mRadiusPlusMaxSeparationSq = Square(mRadius + inCollideShapeSettings.mMaxSeparationDistance);
		}

		/// <summary>
		/// Collide sphere with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		// Perf: locals are not zeroed on entry (the source leaves them uninitialised); every local is written before it is read, and the method has no stackalloc
		[System.Runtime.CompilerServices.SkipLocalsInit]
		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle and make it relative to the center of the sphere
			Vec3 v0 = mScale2 * inV0 - mSphereCenterIn2;
			Vec3 v1 = mScale2 * inV1 - mSphereCenterIn2;
			Vec3 v2 = mScale2 * inV2 - mSphereCenterIn2;

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign2 * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool back_facing = triangle_normal.Dot(v0) > 0.0f;
			if (mCollideShapeSettings.mBackFaceMode == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Check if we collide with the sphere
			uint32 closest_feature;
			Vec3 point2 = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closest_feature);
			float point2_len_sq = point2.LengthSq();
			if (point2_len_sq > mRadiusPlusMaxSeparationSq)
				return;

			// Calculate penetration depth
			float penetration_depth = mRadius - Sqrt(point2_len_sq);
			if (-penetration_depth >= mCollector.GetEarlyOutFraction())
				return;

			// Calculate penetration axis, direction along which to push 2 to move it out of collision (this is always away from the sphere center)
			Vec3 penetration_axis = point2.NormalizedOr(Vec3.sAxisY());

			// Calculate the point on the sphere
			Vec3 point1 = mRadius * penetration_axis;

			// Check if we have enabled active edge detection
			JPH.Assert(closest_feature != 0);
			if (mCollideShapeSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& closest_feature != 0b111 // For an interior hit we should already have the right normal
				&& (inActiveEdges & sClosestFeatureToActiveEdgesMask[closest_feature]) == 0 // If we didn't hit an active edge we should take the triangle normal
				&& !triangle_normal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 active_edge_movement_direction = mTransform2.Multiply3x3Transposed(mCollideShapeSettings.mActiveEdgeMovementDirection);

				// See ActiveEdges::FixNormal. If penetration_axis affects the movement less than the triangle normal we keep penetration_axis.
				Vec3 new_penetration_axis = back_facing ? triangle_normal : -triangle_normal;
				if (active_edge_movement_direction.Dot(penetration_axis) * new_penetration_axis.Length() >= active_edge_movement_direction.Dot(new_penetration_axis))
					penetration_axis = new_penetration_axis;
			}

			// Convert to world space
			point1 = mTransform2 * (mSphereCenterIn2 + point1);
			point2 = mTransform2 * (mSphereCenterIn2 + point2);
			Vec3 penetration_axis_world = mTransform2.Multiply3x3(penetration_axis);

			// Create collision result
			CollideShapeResult result = new CollideShapeResult(point1, point2, penetration_axis_world, penetration_depth, mSubShapeID1, inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Gather faces
			if (mCollideShapeSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
			{
				// The sphere doesn't have a supporting face

				// Get face of triangle 2
				result.mShape2Face.resize(3);
				result.mShape2Face[0] = mTransform2 * (mSphereCenterIn2 + v0);
				result.mShape2Face[1] = mTransform2 * (mSphereCenterIn2 + v1);
				result.mShape2Face[2] = mTransform2 * (mSphereCenterIn2 + v2);

				// When inside out, we need to swap the triangle winding
				if (mScaleSign2 < 0.0f)
					(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
			}

			// Notify the collector
			mCollector.AddHit(result);
		}

		/// <summary>Settings for this collision operation</summary>
		internal CollideShapeSettings mCollideShapeSettings;
		/// <summary>The collector that will receive the results</summary>
		internal CollideShapeCollector mCollector;
		/// <summary>The shape that we're colliding with</summary>
		internal SphereShape mShape1;
		/// <summary>The scale of the shape (in shape local space) of the shape we're colliding against</summary>
		internal Vec3 mScale2;
		/// <summary>Transform of the shape we're colliding against</summary>
		internal Mat44 mTransform2;
		/// <summary>The center of the sphere in the space of 2</summary>
		internal Vec3 mSphereCenterIn2;
		/// <summary>Sub shape ID of colliding shape</summary>
		internal SubShapeID mSubShapeID1;
		/// <summary>Sign of the scale of object 2, -1 if object is inside out, 1 if not</summary>
		internal float mScaleSign2;
		/// <summary>Radius of the sphere</summary>
		internal float mRadius;
		/// <summary>(Radius + Max SeparationDistance)^2</summary>
		internal float mRadiusPlusMaxSeparationSq;

		public static implicit operator CollideSphereVsTriangles(in sCollideSphereVsMesh_Visitor inValue)
		{
			CollideSphereVsTriangles result = new CollideSphereVsTriangles();
			result.mCollideShapeSettings = inValue.mCollideShapeSettings;
			result.mCollector = inValue.mCollector;
			result.mShape1 = inValue.mShape1;
			result.mScale2 = inValue.mScale2;
			result.mTransform2 = inValue.mTransform2;
			result.mSphereCenterIn2 = inValue.mSphereCenterIn2;
			result.mSubShapeID1 = inValue.mSubShapeID1;
			result.mScaleSign2 = inValue.mScaleSign2;
			result.mRadius = inValue.mRadius;
			result.mRadiusPlusMaxSeparationSq = inValue.mRadiusPlusMaxSeparationSq;
			return result;
		}

		// Members of sCollideSphereVsMesh_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return true;
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsSphere(mSphereCenterIn2, mRadiusPlusMaxSeparationSq, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
			return CountAndSortTrues(collides, ref ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			Collide(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void sCollideSphereVsMesh(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
		// Get the shapes
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		JPH.Assert(inShape2.GetType() == EShapeType.Mesh);
		SphereShape shape1 = JPH.sStaticCast<SphereShape>(inShape1);
		MeshShape shape2 = JPH.sStaticCast<MeshShape>(inShape2);

		sCollideSphereVsMesh_Visitor visitor = new sCollideSphereVsMesh_Visitor(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		shape2.WalkTreePerTriangle(inSubShapeIDCreator2, ref visitor);
	}

	private struct sCastConvexVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members of CastConvexVsTriangles
		/// <summary>
		/// Constructor
		/// @param inShapeCast The shape to cast against the triangles and its start and direction
		/// @param inShapeCastSettings Settings for performing the cast
		/// @param inScale Local space scale for the shape to cast against (scales relative to its center of mass).
		/// @param inCenterOfMassTransform2 Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.
		/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for the casting shape
		/// @param ioCollector The collector that receives the results.
		/// </summary>
		// Perf: Init instead of a constructor, called on a visitor that is not zeroed (the distance stack is uninitialised in the source), so every field except mInvDirection, mBoxCenter and mBoxExtent (set by the caller) is written here
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void Init(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, CastShapeCollector ioCollector)
		{
			mSupportBuffer = ConvexShape.SupportBuffer.sFromThreadPool(); // Port: field initialisers do not run for an uninitialised struct
			mSupport = null;
			mShapeCast = inShapeCast;
			mShapeCastSettings = inShapeCastSettings;
			mCenterOfMassTransform2 = inCenterOfMassTransform2;
			mScale = inScale;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mCollector = ioCollector;

			JPH.Assert(inShapeCast.mShape.GetType() == EShapeType.Convex);

			// Determine if shape is inside out or not
			mScaleSign = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast convex object with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle
			Vec3 v0 = mScale * inV0;
			Vec3 v1 = mScale * inV1;
			Vec3 v2 = mScale * inV2;

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign * (v1 - v0).Cross(v2 - v0);

			// Backface check
			bool back_facing = triangle_normal.Dot(mShapeCast.mDirection) > 0.0f;
			if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Create triangle support function
			TriangleConvexSupport triangle = new TriangleConvexSupport(v0, v1, v2);

			// Check if we already created the cast shape support function
			if (mSupport == null)
			{
				// Determine if we want to use the actual shape or a shrunken shape with convex radius
				ConvexShape.ESupportMode support_mode = mShapeCastSettings.mUseShrunkenShapeAndConvexRadius ? ConvexShape.ESupportMode.ExcludeConvexRadius : ConvexShape.ESupportMode.Default;

				// Create support function
				mSupport = (JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportFunction(support_mode, ref mSupportBuffer, mShapeCast.mScale);
			}

			System.Runtime.CompilerServices.Unsafe.SkipInit(out EPAPenetrationDepth epa); epa.Init(); // Port: the source leaves the GJK simplex arrays uninitialised, a constructed struct zeroes them (228 bytes) per call
			float fraction = mCollector.GetEarlyOutFraction();
			Vec3 contact_point_a = new Vec3(), contact_point_b = new Vec3(), contact_normal = new Vec3();
			// Port: the support is passed by value so this resolves to EPAPenetrationDepth's overload specialised for a convex shape against a triangle, as CastConvexVsTriangles.Cast does (the source's visitor derives from CastConvexVsTriangles)
			if (epa.CastShape(mShapeCast.mCenterOfMassStart, mShapeCast.mDirection, mShapeCastSettings.mCollisionTolerance, mShapeCastSettings.mPenetrationTolerance, mSupport, ref triangle, mSupport.GetConvexRadius() + mShapeCastSettings.mExtraConvexRadius, 0.0f, mShapeCastSettings.mReturnDeepestPoint, ref fraction, ref contact_point_a, ref contact_point_b, ref contact_normal))
			{
				// Check if we have enabled active edge detection
				if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
					&& inActiveEdges != 0b111
					&& !triangle_normal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
				{
					// Convert the active edge velocity hint to local space
					Vec3 active_edge_movement_direction = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

					// Update the contact normal to account for active edges
					// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
					contact_normal = ActiveEdges.FixNormal(v0, v1, v2, back_facing ? triangle_normal : -triangle_normal, inActiveEdges, contact_point_b, contact_normal, active_edge_movement_direction);
				}

				// Convert to world space
				contact_point_a = mCenterOfMassTransform2 * contact_point_a;
				contact_point_b = mCenterOfMassTransform2 * contact_point_b;
				Vec3 contact_normal_world = mCenterOfMassTransform2.Multiply3x3(contact_normal);

				// Its a hit, store the sub shape id's
				ShapeCastResult result = new ShapeCastResult(fraction, contact_point_a, contact_point_b, contact_normal_world, back_facing, mSubShapeIDCreator1.GetID(), inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

				// Early out if this hit is deeper than the collector's early out value
				if (fraction == 0.0f && -result.mPenetrationDepth >= mCollector.GetEarlyOutFraction())
					return;

				// Gather faces
				if (mShapeCastSettings.mCollectFacesMode == ECollectFacesMode.CollectFaces)
				{
					// Get supporting face of shape 1
					Mat44 transform_1_to_2 = mShapeCast.mCenterOfMassStart;
					transform_1_to_2.SetTranslation(transform_1_to_2.GetTranslation() + fraction * mShapeCast.mDirection);
					(JPH.sStaticCast<ConvexShape>(mShapeCast.mShape)).GetSupportingFace(new SubShapeID(), transform_1_to_2.Multiply3x3Transposed(-contact_normal), mShapeCast.mScale, mCenterOfMassTransform2 * transform_1_to_2, ref result.mShape1Face);

					// Get face of the triangle
					result.mShape2Face.resize(3);
					result.mShape2Face[0] = mCenterOfMassTransform2 * v0;
					result.mShape2Face[1] = mCenterOfMassTransform2 * v1;
					result.mShape2Face[2] = mCenterOfMassTransform2 * v2;

					// When inside out, we need to swap the triangle winding
					if (mScaleSign < 0.0f)
						(result.mShape2Face[1], result.mShape2Face[2]) = (result.mShape2Face[2], result.mShape2Face[1]);
				}

				mCollector.AddHit(result);
			}
		}

		internal ShapeCast mShapeCast;

		internal ShapeCastSettings mShapeCastSettings;

		internal Mat44 mCenterOfMassTransform2;

		internal Vec3 mScale;

		internal SubShapeIDCreator mSubShapeIDCreator1;

		internal CastShapeCollector mCollector;

		/// <summary>
		/// Buffer that holds the support function of the cast shape
		/// </summary>
		private ConvexShape.SupportBuffer mSupportBuffer; // Port: storage from this thread's pool (set in Init), released in Dispose

		/// <summary>Port: the end of this object's scope in the source, where its SupportBuffer members go out of scope. Returns their storage to the thread's pool; the Support objects must not be used after this.</summary>
		public void Dispose()
		{
			mSupportBuffer.Release();
		}

		/// <summary>
		/// Support function of the cast shape
		/// </summary>
		private ConvexShape.Support mSupport;

		/// <summary>
		/// Sign of the scale, -1 if object is inside out, 1 if not
		/// </summary>
		private float mScaleSign;

		// Members of sCastConvexVsMesh_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mCollector.GetPositiveEarlyOutFraction();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(mBoxExtent, ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mBoxCenter, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ref ioProperties, mDistanceStack[inStackTop..]);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			Cast(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}

		public RayInvDirection		mInvDirection;
		public Vec3					mBoxCenter;
		public Vec3					mBoxExtent;
		[System.Runtime.CompilerServices.InlineArray(NodeCodec.StackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array	mDistanceStack;
	}

	[SkipLocalsInit]
	private static void sCastConvexVsMesh(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Mesh);
		MeshShape shape = JPH.sStaticCast<MeshShape>(inShape);

		// Port: constructed in place with Init, a constructor call leaves a copy of the visitor in the caller; the distance stack is left uninitialised as in the source
		Unsafe.SkipInit(out sCastConvexVsMesh_Visitor visitor);
		visitor.Init(inShapeCast, inShapeCastSettings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		try
		{
			visitor.mInvDirection.Set(inShapeCast.mDirection);
			visitor.mBoxCenter = inShapeCast.mShapeWorldBounds.GetCenter();
			visitor.mBoxExtent = inShapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(inShapeCastSettings.mExtraConvexRadius);
			shape.WalkTreePerTriangle(inSubShapeIDCreator2, ref visitor);
		}
		finally
		{
			visitor.Dispose(); // Port: end of scope of the C++ object and its SupportBuffer
		}
	}

	private struct sCastSphereVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members of CastSphereVsTriangles
		/// <summary>
		/// Constructor
		/// @param inShapeCast The sphere to cast against the triangles and its start and direction
		/// @param inShapeCastSettings Settings for performing the cast
		/// @param inScale Local space scale for the shape to cast against (scales relative to its center of mass).
		/// @param inCenterOfMassTransform2 Is the center of mass transform of shape 2 (excluding scale), this is used to provide a transform to the shape cast result so that local quantities can be transformed into world space.
		/// @param inSubShapeIDCreator1 Class that tracks the current sub shape ID for the casting shape
		/// @param ioCollector The collector that receives the results.
		/// </summary>
		public sCastSphereVsMesh_Visitor(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, CastShapeCollector ioCollector)
		{
			mStart = inShapeCast.mCenterOfMassStart.GetTranslation();
			mDirection = inShapeCast.mDirection;
			mShapeCastSettings = inShapeCastSettings;
			mCenterOfMassTransform2 = inCenterOfMassTransform2;
			mScale = inScale;
			mSubShapeIDCreator1 = inSubShapeIDCreator1;
			mCollector = ioCollector;

			// Cast to sphere shape
			JPH.Assert(inShapeCast.mShape.GetSubType() == EShapeSubType.Sphere);
			SphereShape sphere = JPH.sStaticCast<SphereShape>(inShapeCast.mShape);

			// Scale the radius
			mRadius = sphere.GetRadius() * MathF.Abs(inShapeCast.mScale.GetX()) + inShapeCastSettings.mExtraConvexRadius;

			// Determine if shape is inside out or not
			mScaleSign = ScaleHelpers.IsInsideOut(inScale) ? -1.0f : 1.0f;
		}

		/// <summary>
		/// Cast sphere with a single triangle
		/// @param inV0 , inV1 , inV2: CCW triangle vertices
		/// @param inActiveEdges bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge
		/// @param inSubShapeID2 The sub shape ID for the triangle
		/// </summary>
		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		public void Cast(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// Scale triangle and make it relative to the start of the cast
			Vec3 v0 = mScale * inV0 - mStart;
			Vec3 v1 = mScale * inV1 - mStart;
			Vec3 v2 = mScale * inV2 - mStart;

			// Calculate triangle normal
			Vec3 triangle_normal = mScaleSign * (v1 - v0).Cross(v2 - v0);
			float triangle_normal_len = triangle_normal.Length();
			bool triangle_degenerate = triangle_normal_len < 1.0e-6f;
			if (!triangle_degenerate)
				triangle_normal /= triangle_normal_len;

			// Backface check
			float normal_dot_direction = triangle_normal.Dot(mDirection);
			bool back_facing = normal_dot_direction > 0.0f;
			if (mShapeCastSettings.mBackFaceModeTriangles == EBackFaceMode.IgnoreBackFaces && back_facing)
				return;

			// Test if distance between the sphere and plane of triangle is smaller or equal than the radius.
			// For a degenerate triangle, we cannot test a hit against the triangle plane, so we check only if there is an initial collision
			if (MathF.Abs(v0.Dot(triangle_normal)) <= mRadius || triangle_degenerate)
			{
				// Check if the sphere intersects at the start of the cast
				uint32 closest_feature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0, v1, v2, out closest_feature);
				float q_len_sq = q.LengthSq();
				if (q_len_sq <= Square(mRadius))
				{
					// Early out if this hit is deeper than the collector's early out value
					float q_len = Sqrt(q_len_sq);
					float penetration_depth = mRadius - q_len;
					if (-penetration_depth >= mCollector.GetEarlyOutFraction())
						return;

					// Generate contact point
					Vec3 contact_normal = q_len > 0.0f ? q / q_len : Vec3.sAxisY();
					Vec3 contact_point_a = q + contact_normal * penetration_depth;
					Vec3 contact_point_b = q;
					AddHitWithActiveEdgeDetection(v0, v1, v2, back_facing, triangle_normal, inActiveEdges, inSubShapeID2, 0.0f, contact_point_a, contact_point_b, contact_normal);
					return;
				}
			}
			else
			{
				// Check if cast is not parallel to the plane of the triangle
				float abs_normal_dot_direction = MathF.Abs(normal_dot_direction);
				if (abs_normal_dot_direction > 1.0e-6f)
				{
					// Calculate the point on the sphere that will hit the triangle's plane first and calculate a fraction where it will do so
					Vec3 d = Sign(normal_dot_direction) * mRadius * triangle_normal;
					float plane_intersection = (v0 - d).Dot(triangle_normal) / normal_dot_direction;

					// Check if sphere will hit in the interval that we're interested in
					if (plane_intersection * abs_normal_dot_direction < -mRadius	// Sphere hits the plane before the sweep, cannot intersect
						|| plane_intersection >= mCollector.GetEarlyOutFraction())	// Sphere hits the plane after the sweep / early out fraction, cannot intersect
						return;

					// We can only report an interior hit if we're hitting the plane during our sweep and not before
					if (plane_intersection >= 0.0f)
					{
						// Calculate the point of contact on the plane
						Vec3 p = d + plane_intersection * mDirection;

						// Check if this is an interior point
						float u, v, w;
						if (ClosestPoint.GetBaryCentricCoordinates(v0 - p, v1 - p, v2 - p, out u, out v, out w)
							&& u >= 0.0f && v >= 0.0f && w >= 0.0f)
						{
							// Interior point, we found the collision point. We don't need to check active edges.
							AddHit(back_facing, inSubShapeID2, plane_intersection, p, p, back_facing ? triangle_normal : -triangle_normal);
							return;
						}
					}
				}
			}

			// Test 3 edges
			float fraction = RayCylinder(mDirection, v0, v1, mRadius);
			fraction = RayCylinder(mDirection, v1, v2, mRadius) < fraction ? RayCylinder(mDirection, v1, v2, mRadius) : fraction;
			fraction = RayCylinder(mDirection, v2, v0, mRadius) < fraction ? RayCylinder(mDirection, v2, v0, mRadius) : fraction;

			// Test 3 vertices
			fraction = RaySphere(Vec3.sZero(), mDirection, v0, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v0, mRadius) : fraction;
			fraction = RaySphere(Vec3.sZero(), mDirection, v1, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v1, mRadius) : fraction;
			fraction = RaySphere(Vec3.sZero(), mDirection, v2, mRadius) < fraction ? RaySphere(Vec3.sZero(), mDirection, v2, mRadius) : fraction;

			// Check if we have a collision
			JPH.Assert(fraction >= 0.0f);
			if (fraction < mCollector.GetEarlyOutFraction())
			{
				// Calculate the center of the sphere at the point of contact
				Vec3 p = fraction * mDirection;

				// Get contact point and normal
				uint32 closest_feature;
				Vec3 q = ClosestPoint.GetClosestPointOnTriangle(v0 - p, v1 - p, v2 - p, out closest_feature);
				// The distance between p and the triangle should be mRadius, but for very long casts,
				// floating point accuracy can become low enough so that p is on the plane and q is zero.
				// For a degenerate triangle we don't have a triangle normal, so we fall back to the cast direction
				Vec3 contact_normal = q.NormalizedOr(triangle_degenerate ? mDirection : (back_facing ? triangle_normal : -triangle_normal));
				Vec3 contact_point_ab = p + q;
				AddHitWithActiveEdgeDetection(v0, v1, v2, back_facing, triangle_normal, inActiveEdges, inSubShapeID2, fraction, contact_point_ab, contact_point_ab, contact_normal);
			}
		}

		/// <summary>
		/// Starting location of the sphere
		/// </summary>
		internal Vec3 mStart;

		/// <summary>
		/// Direction and length of movement of sphere
		/// </summary>
		internal Vec3 mDirection;

		/// <summary>
		/// Scaled radius of sphere
		/// </summary>
		internal float mRadius;

		internal ShapeCastSettings mShapeCastSettings;

		internal Mat44 mCenterOfMassTransform2;

		internal Vec3 mScale;

		internal SubShapeIDCreator mSubShapeIDCreator1;

		internal CastShapeCollector mCollector;

		private void AddHit(bool inBackFacing, in SubShapeID inSubShapeID2, float inFraction, Vec3Arg inContactPointA, Vec3Arg inContactPointB, Vec3Arg inContactNormal)
		{
			// Convert to world space
			Vec3 contact_point_a = mCenterOfMassTransform2 * (mStart + inContactPointA);
			Vec3 contact_point_b = mCenterOfMassTransform2 * (mStart + inContactPointB);
			Vec3 contact_normal_world = mCenterOfMassTransform2.Multiply3x3(inContactNormal);

			// Its a hit, store the sub shape id's
			ShapeCastResult result = new ShapeCastResult(inFraction, contact_point_a, contact_point_b, contact_normal_world, inBackFacing, mSubShapeIDCreator1.GetID(), inSubShapeID2, TransformedShape.sGetBodyID(mCollector.GetContext()));

			// Note: We don't gather faces here because that's only useful if both shapes have a face. Since the sphere always has only 1 contact point, the manifold is always a point.

			mCollector.AddHit(result);
		}

		[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
		private void AddHitWithActiveEdgeDetection(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, bool inBackFacing, Vec3Arg inTriangleNormal, uint8 inActiveEdges, in SubShapeID inSubShapeID2, float inFraction, Vec3Arg inContactPointA, Vec3Arg inContactPointB, Vec3Arg inContactNormal)
		{
			// Check if we have enabled active edge detection
			Vec3 contact_normal = inContactNormal;
			if (mShapeCastSettings.mActiveEdgeMode == EActiveEdgeMode.CollideOnlyWithActive
				&& inActiveEdges != 0b111
				&& !inTriangleNormal.IsNearZero()) // Shouldn't take triangle normal if it's degenerate
			{
				// Convert the active edge velocity hint to local space
				Vec3 active_edge_movement_direction = mCenterOfMassTransform2.Multiply3x3Transposed(mShapeCastSettings.mActiveEdgeMovementDirection);

				// Update the contact normal to account for active edges
				// Note that we flip the triangle normal as the penetration axis is pointing towards the triangle instead of away
				contact_normal = ActiveEdges.FixNormal(inV0, inV1, inV2, inBackFacing ? inTriangleNormal : -inTriangleNormal, inActiveEdges, inContactPointB, inContactNormal, active_edge_movement_direction);
			}

			AddHit(inBackFacing, inSubShapeID2, inFraction, inContactPointA, inContactPointB, contact_normal);
		}

		// This is a simplified version of the ray cylinder test from: Real Time Collision Detection - Christer Ericson
		// Chapter 5.3.7, page 194-197. Some conditions have been removed as we're not interested in hitting the caps of the cylinder.
		// Note that the ray origin is assumed to be the origin here.
		private readonly float RayCylinder(Vec3Arg inRayDirection, Vec3Arg inCylinderA, Vec3Arg inCylinderB, float inRadius)
		{
			// Calculate cylinder axis
			Vec3 axis = inCylinderB - inCylinderA;

			// Make ray start relative to cylinder side A (moving cylinder A to the origin)
			Vec3 start = -inCylinderA;

			// Test if segment is fully on the A side of the cylinder
			float start_dot_axis = start.Dot(axis);
			float direction_dot_axis = inRayDirection.Dot(axis);
			float end_dot_axis = start_dot_axis + direction_dot_axis;
			if (start_dot_axis < 0.0f && end_dot_axis < 0.0f)
				return FLT_MAX;

			// Test if segment is fully on the B side of the cylinder
			float axis_len_sq = axis.LengthSq();
			if (start_dot_axis > axis_len_sq && end_dot_axis > axis_len_sq)
				return FLT_MAX;

			// Calculate a, b and c, the factors for quadratic equation
			// We're basically solving the ray: x = start + direction * t
			// The closest point to x on the segment A B is: w = (x . axis) * axis / (axis . axis)
			// The distance between x and w should be radius: (x - w) . (x - w) = radius^2
			// Solving this gives the following:
			float a = axis_len_sq * inRayDirection.LengthSq() - Square(direction_dot_axis);
			if (MathF.Abs(a) < 1.0e-6f)
				return FLT_MAX; // Segment runs parallel to cylinder axis, stop processing, we will either hit at fraction = 0 or we'll hit a vertex
			float b = axis_len_sq * start.Dot(inRayDirection) - direction_dot_axis * start_dot_axis; // should be multiplied by 2, instead we'll divide a and c by 2 when we solve the quadratic equation
			float c = axis_len_sq * (start.LengthSq() - Square(inRadius)) - Square(start_dot_axis);
			float det = DifferenceOfProducts(b, b, a, c); // normally 4 * a * c but since both a and c need to be divided by 2 we lose the 4
			if (det < 0.0f)
				return FLT_MAX; // No solution to quadratic equation

			// Solve fraction t where the ray hits the cylinder
			float t = -(b + Sqrt(det)) / a; // normally divided by 2 * a but since a should be divided by 2 we lose the 2
			if (t < 0.0f || t > 1.0f)
				return FLT_MAX; // Intersection lies outside segment
			if (start_dot_axis + t * direction_dot_axis < 0.0f || start_dot_axis + t * direction_dot_axis > axis_len_sq)
				return FLT_MAX; // Intersection outside the end point of the cylinder, stop processing, we will possibly hit a vertex
			return t;
		}

		/// <summary>
		/// Sign of the scale, -1 if object is inside out, 1 if not
		/// </summary>
		private float mScaleSign;

		// Members of sCastSphereVsMesh_Visitor
		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldAbort()
		{
			return mCollector.ShouldEarlyOut();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public readonly bool ShouldVisitNode(int inStackTop)
		{
			return mDistanceStack[inStackTop] < mCollector.GetPositiveEarlyOutFraction();
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public int VisitNodes(Vec4Arg inBoundsMinX, Vec4Arg inBoundsMinY, Vec4Arg inBoundsMinZ, Vec4Arg inBoundsMaxX, Vec4Arg inBoundsMaxY, Vec4Arg inBoundsMaxZ, ref UVec4 ioProperties, int inStackTop)
		{
			// Scale the bounding boxes of this node
			Vec4 bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z;
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, out bounds_min_x, out bounds_min_y, out bounds_min_z, out bounds_max_x, out bounds_max_y, out bounds_max_z);

			// Enlarge them by the radius of the sphere
			AABox4EnlargeWithExtent(Vec3.sReplicate(mRadius), ref bounds_min_x, ref bounds_min_y, ref bounds_min_z, ref bounds_max_x, ref bounds_max_y, ref bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mStart, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ref ioProperties, mDistanceStack[inStackTop..]);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			Cast(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}

		public RayInvDirection		mInvDirection;
		[System.Runtime.CompilerServices.InlineArray(NodeCodec.StackSize)]
		public struct mDistanceStack_Array { private float mElement0; }
		public mDistanceStack_Array	mDistanceStack;
	}

	[System.Runtime.CompilerServices.SkipLocalsInit] // Perf: locals are not zeroed on entry (the source leaves them uninitialised); C# definite assignment guarantees each is written before it is read, and the method has no stackalloc
	private static void sCastSphereVsMesh(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
		JPH.Assert(inShape.GetSubType() == EShapeSubType.Mesh);
		MeshShape shape = JPH.sStaticCast<MeshShape>(inShape);

		sCastSphereVsMesh_Visitor visitor = new sCastSphereVsMesh_Visitor(inShapeCast, inShapeCastSettings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		visitor.mInvDirection.Set(inShapeCast.mDirection);
		shape.WalkTreePerTriangle(inSubShapeIDCreator2, ref visitor);
	}

	/// <summary>
	/// Materials assigned to the triangles. Each triangle specifies which material it uses through its mMaterialIndex
	/// </summary>
	private PhysicsMaterialList mMaterials = new PhysicsMaterialList();

	private ByteBuffer mTree = new ByteBuffer();														// Resulting packed data structure

	/// <summary>
	/// 8 bit flags stored per triangle
	/// </summary>
	private enum ETriangleFlags
	{
		/// <summary>
		/// Material index
		/// </summary>
		FLAGS_MATERIAL_BITS			= 5,
		FLAGS_MATERIAL_MASK			= (1 << FLAGS_MATERIAL_BITS) - 1,

		/// <summary>
		/// Active edge bits
		/// </summary>
		FLAGS_ACTIVE_EGDE_SHIFT		= FLAGS_MATERIAL_BITS,
		FLAGS_ACTIVE_EDGE_BITS		= 3,
		FLAGS_ACTIVE_EDGE_MASK		= (1 << FLAGS_ACTIVE_EDGE_BITS) - 1
	}

	private const int FLAGS_MATERIAL_BITS = 5;
	private const int FLAGS_MATERIAL_MASK = (1 << FLAGS_MATERIAL_BITS) - 1;
	private const int FLAGS_ACTIVE_EGDE_SHIFT = FLAGS_MATERIAL_BITS;
	private const int FLAGS_ACTIVE_EDGE_BITS = 3;
	private const int FLAGS_ACTIVE_EDGE_MASK = (1 << FLAGS_ACTIVE_EDGE_BITS) - 1;

#if JPH_DEBUG_RENDERER
	private DebugRenderer.Geometry mGeometry;												// Debug rendering data
	private bool mCachedTrianglesColoredPerGroup = false;					// This is used to regenerate the triangle batch if the drawing settings change
	private bool mCachedUseMaterialColors = false;							// This is used to regenerate the triangle batch if the drawing settings change
#endif // JPH_DEBUG_RENDERER
}

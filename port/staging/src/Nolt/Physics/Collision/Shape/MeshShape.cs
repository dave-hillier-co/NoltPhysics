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
	// PORT-TODO(other): default argument PhysicsMaterialList() is not a C# constant; null stands for an empty list
	public MeshShapeSettings(TriangleList inTriangles, PhysicsMaterialList inMaterials = null)
	{
		mMaterials = inMaterials ?? new PhysicsMaterialList();

		Indexify(inTriangles, mTriangleVertices, mIndexedTriangles);

		Sanitize();
	}

	// PORT-TODO(other): default argument PhysicsMaterialList() is not a C# constant; null stands for an empty list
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
		HashSet<IndexedTriangle> triangles = new HashSet<IndexedTriangle>();
		triangles.EnsureCapacity(mIndexedTriangles.Count);
		TriangleCodec.ValidationContext validation_ctx = new TriangleCodec.ValidationContext(mIndexedTriangles, mTriangleVertices);
		for (int t = (int)mIndexedTriangles.Count - 1; t >= 0; --t)
		{
			IndexedTriangle tri = mIndexedTriangles[t];

			if (tri.IsDegenerate(mTriangleVertices)						// Degenerate triangle
				|| validation_ctx.IsDegenerate(tri)						// Triangle is degenerate in the quantized space
				|| !triangles.Add(tri.GetLowestIndexFirst())) // Duplicate triangle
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
		return ref inTree.Get<TriangleCodec.TriangleHeader>(NodeCodec.HeaderSize);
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
		base(EShapeType.Mesh, EShapeSubType.Mesh, inSettings, ref outResult)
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
				outResult.SetError(StringFormat("Triangle %d is degenerate!", t));
				return;
			}
			else
			{
				// Check vertex indices
				foreach (uint32 idx in triangle.mIdx)
					if (idx >= inSettings.mTriangleVertices.Count)
					{
						outResult.SetError(StringFormat("Vertex index %u is beyond vertex list (size: %u)", idx, (uint)inSettings.mTriangleVertices.Count));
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
				outResult.SetError(StringFormat("Supporting max %d materials per mesh", 1 << FLAGS_MATERIAL_BITS));
				return;
			}
			foreach (IndexedTriangle t in inSettings.mIndexedTriangles)
				if (t.mMaterialIndex >= mMaterials.Count)
				{
					outResult.SetError(StringFormat("Triangle material %u is beyond material list (size: %u)", t.mMaterialIndex, (uint)mMaterials.Count));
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
			// PORT-TODO(memory): placement new into the union storage; the splitter is created as an ordinary object
			storage.mBinning = new TriangleSplitterBinning(inSettings.mTriangleVertices, indexed_triangles);
			splitter = storage.mBinning;
			break;

		case MeshShapeSettings.EBuildQuality.FavorBuildSpeed:
			// PORT-TODO(memory): placement new into the union storage; the splitter is created as an ordinary object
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
		// PORT-TODO(type): pointer to a struct kind that is assigned and passed on
		AABBTreeBuilder.Node root = builder.Build(builder_stats);
		// splitter->~TriangleSplitter();

		// Convert to buffer
		AABBTreeToBuffer<TriangleCodec, NodeCodec> buffer = new AABBTreeToBuffer<TriangleCodec, NodeCodec>();
		string error = null;
		if (!buffer.Convert(builder.GetTriangles(), builder.GetNodes(), inSettings.mTriangleVertices, root, inSettings.mPerTriangleUserData, error))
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
		uint8 flags = TriangleCodec.DecodingContext.sGetFlags(block_start, triangle_idx);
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
		triangle_ctx.GetTriangle(block_start, triangle_idx, v1, v2, v3);

		// Calculate normal
		return (v3 - v2).Cross(v1 - v2).Normalized();
	}

	// See Shape::GetSupportingFace
	// PORT-TODO(type): Shape::SupportingFace alias target is not given in the brief
	public override void GetSupportingFace(in SubShapeID inSubShapeID, Vec3Arg inDirection, Vec3Arg inScale, Mat44Arg inCenterOfMassTransform, ref SupportingFace outVertices)
	{
		// Decode ID
		ReadOnlySpan<byte> block_start;
		uint32 triangle_idx;
		DecodeSubShapeID(inSubShapeID, out block_start, out triangle_idx);

		// Decode triangle
		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		outVertices.Resize(3);
		triangle_ctx.GetTriangle(block_start, triangle_idx, outVertices[0], outVertices[1], outVertices[2]);

		// Flip triangle if scaled inside out
		if (ScaleHelpers.IsInsideOut(inScale))
			(outVertices[1], outVertices[2]) = (outVertices[2], outVertices[1]);

		// Calculate transform with scale
		Mat44 transform = inCenterOfMassTransform.PreScaled(inScale);

		// Transform to world space
		foreach (ref Vec3 v in CollectionsMarshal.AsSpan(outVertices))
			v = transform * v;
	}

#if JPH_DEBUG_RENDERER
	private struct Draw_Visitor : INodeCodecVisitor<TriangleCodec.DecodingContext>
	{
		// PORT-TODO(other): aggregate initialisation in the source becomes a constructor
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
			return CountAndSortTrues(valid, ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			JPH.Assert(inNumTriangles <= MaxTrianglesPerLeaf);
			Span<Vec3> vertices = stackalloc Vec3[MaxTrianglesPerLeaf * 3];
			ioContext.Unpack(inTriangles, inNumTriangles, vertices);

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
				TriangleCodec.DecodingContext.sGetFlags(inTriangles, inNumTriangles, flags);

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
			return CountAndSortTrues(valid, ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			// Decode vertices and flags
			JPH.Assert(inNumTriangles <= MaxTrianglesPerLeaf);
			Span<Vec3> vertices = stackalloc Vec3[MaxTrianglesPerLeaf * 3];
			Span<uint8> flags = stackalloc uint8[MaxTrianglesPerLeaf];
			ioContext.Unpack(inTriangles, inNumTriangles, vertices, flags);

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
			return SortReverseAndStore(distance, mHit.mFraction, ioProperties, mDistanceStack[inStackTop..]);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			// Test against triangles
			uint32 triangle_idx;
			float fraction = ioContext.TestRay(mRayOrigin, mRayDirection, inTriangles, inNumTriangles, mHit.mFraction, triangle_idx);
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
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastRay");
#endif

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
			return SortReverseAndStore(distance, mCollector.GetEarlyOutFraction(), ioProperties, mDistanceStack[inStackTop..]);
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
	// PORT-TODO(other): default argument { } for a class-kind ShapeFilter is not a C# constant; null stands for it
	public override void CastRay(in RayCast inRay, in RayCastSettings inRayCastSettings, in SubShapeIDCreator inSubShapeIDCreator, CastRayCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CastRay");
#endif

		// Test shape filter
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
	// PORT-TODO(other): default argument { } for a class-kind ShapeFilter is not a C# constant; null stands for it
	public override void CollidePoint(Vec3Arg inPoint, in SubShapeIDCreator inSubShapeIDCreator, CollidePointCollector ioCollector, ShapeFilter inShapeFilter = null)
	{
		sCollidePointUsingRayCast(this, inPoint, inSubShapeIDCreator, ioCollector, inShapeFilter);
	}

	private struct CollideSoftBodyVertices_Visitor : IMeshTriangleVisitor
	{
		// Members of CollideSoftBodyVerticesVsTriangles
		// PORT-TODO(flatten): the base is not in the brief's list of flattened bases, so its members and inherited constructors are not repeated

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
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Get distance to vertex
			Vec4 dist_sq = AABox4DistanceSqToPoint(mLocalPosition, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(dist_sq, mClosestDistanceSq, ioProperties, mDistanceStack[inStackTop..]);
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
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("CollideSoftBodyVertices");
#endif

		CollideSoftBodyVertices_Visitor visitor = new CollideSoftBodyVertices_Visitor(inCenterOfMassTransform, inScale);

		for (CollideSoftBodyVertexIterator v = inVertices, sbv_end = inVertices + inNumVertices; v != sbv_end; ++v)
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
		// PORT-TODO(memory): JPH_ASSERT(IsAligned(&ioContext, alignof(MSGetTrianglesContext)));

		// PORT-TODO(memory): placement new of MSGetTrianglesContext into ioContext
		// new (&ioContext) MSGetTrianglesContext(this, inBox, inPositionCOM, inRotation, inScale);
	}

	// See Shape::GetTrianglesNext
	// PORT-TODO(type): pointer parameters outTriangleVertices and outMaterials are advanced by the callee and become spans
	public override int GetTrianglesNext(ref GetTrianglesContext ioContext, int inMaxTrianglesRequested, Span<Float3> outTriangleVertices, Span<PhysicsMaterial> outMaterials = default)
	{
		// static_assert(cGetTrianglesMinTrianglesRequested >= MaxTrianglesPerLeaf, "cGetTrianglesMinTrianglesRequested is too small");
		JPH.Assert(inMaxTrianglesRequested >= cGetTrianglesMinTrianglesRequested);

		// Check if we're done
		// PORT-TODO(cast): (MSGetTrianglesContext &)ioContext reinterprets the context storage
		ref MSGetTrianglesContext context = ref Unsafe.Unbox<MSGetTrianglesContext>(ioContext.mData);
		if (context.mDecodeCtx.IsDoneWalking())
			return 0;

		// Store parameters on context
		context.mMaxTrianglesRequested = inMaxTrianglesRequested;
		context.mTriangleVertices = outTriangleVertices;
		context.mMaterials = outMaterials;
		context.mShouldAbort = false; // Reset the abort flag
		context.mNumTrianglesFound = 0;

		// Continue (or start) walking the tree
		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		ReadOnlySpan<byte> buffer_start = mTree.Get(0);
		context.mDecodeCtx.WalkTree(buffer_start, triangle_ctx, ref context);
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

		// PORT-TODO(cast): static_cast<const ByteBufferVector &>(mTree) selects the Array<> overload of Write
		inStream.Write(mTree); // Make sure we use the Array<> overload
	}

	public override void SaveMaterialState(out PhysicsMaterialList outMaterials)
	{
		outMaterials = new PhysicsMaterialList(mMaterials);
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
			return CountAndSortTrues(valid, ioProperties);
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
	public static void sRegister()
	{
		ref ShapeFunctions f = ref ShapeFunctions.sGet(EShapeSubType.Mesh);
		f.mConstruct = () => { return new MeshShape(); };
		f.mColor = Color.sRed;

		foreach (EShapeSubType s in sConvexSubShapeTypes)
		{
			CollisionDispatch.sRegisterCollideShape(s, EShapeSubType.Mesh, sCollideConvexVsMesh);
			CollisionDispatch.sRegisterCastShape(s, EShapeSubType.Mesh, sCastConvexVsMesh);

			CollisionDispatch.sRegisterCastShape(EShapeSubType.Mesh, s, CollisionDispatch.sReversedCastShape);
			CollisionDispatch.sRegisterCollideShape(EShapeSubType.Mesh, s, CollisionDispatch.sReversedCollideShape);
		}

		// Specialized collision functions
		CollisionDispatch.sRegisterCollideShape(EShapeSubType.Sphere, EShapeSubType.Mesh, sCollideSphereVsMesh);
		CollisionDispatch.sRegisterCastShape(EShapeSubType.Sphere, EShapeSubType.Mesh, sCastSphereVsMesh);
	}

	// See: Shape::RestoreBinaryState
	protected override void RestoreBinaryState(StreamIn inStream)
	{
		base.RestoreBinaryState(inStream);

		// PORT-TODO(cast): static_cast<ByteBufferVector &>(mTree) selects the Array<> overload of Read
		inStream.Read(mTree); // Make sure we use the Array<> overload
	}

	// Context class for GetTrianglesStart/Next
	private ref struct MSGetTrianglesContext : INodeCodecVisitor<TriangleCodec.DecodingContext>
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
			AABox4Scale(mMeshScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mLocalBox, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
			return CountAndSortTrues(collides, ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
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
			ioContext.Unpack(inTriangles, inNumTriangles, vertices);

			// Store vertices as Float3
			if (mIsInsideOut)
			{
				// Scaled inside out, flip the triangles
				for (int v = 0, v_end = 3 * inNumTriangles; v < v_end; v += 3)
				{
					(mLocalToWorld * vertices[v]).StoreFloat3(mTriangleVertices[0]);
					mTriangleVertices = mTriangleVertices.Slice(1);
					(mLocalToWorld * vertices[v + 2]).StoreFloat3(mTriangleVertices[0]);
					mTriangleVertices = mTriangleVertices.Slice(1);
					(mLocalToWorld * vertices[v + 1]).StoreFloat3(mTriangleVertices[0]);
					mTriangleVertices = mTriangleVertices.Slice(1);
				}
			}
			else
			{
				// Normal scale
				for (int v = 0, v_end = 3 * inNumTriangles; v < v_end; ++v)
				{
					(mLocalToWorld * vertices[v]).StoreFloat3(mTriangleVertices[0]);
					mTriangleVertices = mTriangleVertices.Slice(1);
				}
			}

			if (!mMaterials.IsEmpty)
			{
				if (mShape.mMaterials.Count == 0)
				{
					// No materials, output default
					PhysicsMaterial default_material = PhysicsMaterial.sDefault;
					for (int m = 0; m < inNumTriangles; ++m)
					{
						mMaterials[0] = default_material;
						mMaterials = mMaterials.Slice(1);
					}
				}
				else
				{
					// Decode triangle flags
					Span<uint8> flags = stackalloc uint8[MaxTrianglesPerLeaf];
					TriangleCodec.DecodingContext.sGetFlags(inTriangles, inNumTriangles, flags);

					// Store materials
					for (int f = 0, f_end = inNumTriangles; f < f_end; ++f)
					{
						mMaterials[0] = mShape.mMaterials[flags[f] & FLAGS_MATERIAL_MASK];
						mMaterials = mMaterials.Slice(1);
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
		// PORT-TODO(type): Float3 * advanced through the output buffer becomes a span
		public Span<Float3>					mTriangleVertices;
		public int							mNumTrianglesFound;
		// PORT-TODO(type): const PhysicsMaterial ** that may be null becomes a span; an empty span stands for null
		public Span<PhysicsMaterial>		mMaterials;
		public bool							mShouldAbort;
		public bool							mIsInsideOut;
	}

	private const int NumTriangleBits = 3;										// How many bits to reserve to encode the triangle index
	private const int MaxTrianglesPerLeaf = 1 << NumTriangleBits;					// Number of triangles that are stored max per leaf aabb node

	// A struct to hold the two vertex indices of an edge
	private struct sFindActiveEdges_Edge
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
		Dictionary<sFindActiveEdges_Edge, sFindActiveEdges_TriangleIndices> edge_to_triangle = new Dictionary<sFindActiveEdges_Edge, sFindActiveEdges_TriangleIndices>();
		edge_to_triangle.EnsureCapacity(ioIndices.Count * 3);
		for (uint triangle_idx = 0; triangle_idx < ioIndices.Count; ++triangle_idx)
		{
			ref IndexedTriangle triangle = ref CollectionsMarshal.AsSpan(ioIndices)[(int)triangle_idx];
			for (uint edge_idx = 0; edge_idx < 3; ++edge_idx)
			{
				sFindActiveEdges_Edge edge = new sFindActiveEdges_Edge((int)triangle.mIdx[(int)edge_idx], (int)triangle.mIdx[(int)((edge_idx + 1) % 3)]);
				ref sFindActiveEdges_TriangleIndices indices = ref CollectionsMarshal.GetValueRefOrAddDefault(edge_to_triangle, edge, out bool edge_to_triangle_exists);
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
		foreach (KeyValuePair<sFindActiveEdges_Edge, sFindActiveEdges_TriangleIndices> edge in edge_to_triangle)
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
	private void WalkTree<Visitor>(ref Visitor ioVisitor) where Visitor : INodeCodecVisitor<TriangleCodec.DecodingContext>, allows ref struct
	{
		ref readonly NodeCodec.Header header = ref sGetNodeHeader(mTree);
		NodeCodec.DecodingContext node_ctx = new NodeCodec.DecodingContext(header);

		TriangleCodec.DecodingContext triangle_ctx = new TriangleCodec.DecodingContext(sGetTriangleHeader(mTree));
		ReadOnlySpan<byte> buffer_start = mTree.Get(0);
		node_ctx.WalkTree(buffer_start, triangle_ctx, ref ioVisitor);
	}

	private ref struct WalkTreePerTriangle_ChainedVisitor<Visitor> : INodeCodecVisitor<TriangleCodec.DecodingContext> where Visitor : IMeshTriangleVisitor, allows ref struct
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
		public void VisitTriangles(in TriangleCodec.DecodingContext ioContext, ReadOnlySpan<byte> inTriangles, int inNumTriangles, uint32 inTriangleBlockID)
		{
			// Create ID for triangle block
			SubShapeIDCreator block_sub_shape_id = mSubShapeIDCreator2.PushID(inTriangleBlockID, mTriangleBlockIDBits);

			// Decode vertices and flags
			JPH.Assert(inNumTriangles <= MaxTrianglesPerLeaf);
			Span<Vec3> vertices = stackalloc Vec3[MaxTrianglesPerLeaf * 3];
			Span<uint8> flags = stackalloc uint8[MaxTrianglesPerLeaf];
			ioContext.Unpack(inTriangles, inNumTriangles, vertices, flags);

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
	private void WalkTreePerTriangle<Visitor>(in SubShapeIDCreator inSubShapeIDCreator2, ref Visitor ioVisitor) where Visitor : IMeshTriangleVisitor, allows ref struct
	{
		WalkTreePerTriangle_ChainedVisitor<Visitor> visitor = new WalkTreePerTriangle_ChainedVisitor<Visitor>(ref ioVisitor, inSubShapeIDCreator2, NodeCodec.DecodingContext.sTriangleBlockIDBits(sGetNodeHeader(mTree)));
		WalkTree(ref visitor);
	}

	/// <summary>
	/// Decode a sub shape ID
	/// </summary>
	private void DecodeSubShapeID(in SubShapeID inSubShapeID, out ReadOnlySpan<byte> outTriangleBlock, out uint32 outTriangleIndex)
	{
		// Get block
		SubShapeID triangle_idx_subshape_id = new SubShapeID();
		uint32 block_id = inSubShapeID.PopID(NodeCodec.DecodingContext.sTriangleBlockIDBits(sGetNodeHeader(mTree)), triangle_idx_subshape_id);
		outTriangleBlock = NodeCodec.DecodingContext.sGetTriangleBlockStart(mTree.Get(0), block_id);

		// Fetch the triangle index
		SubShapeID remainder = new SubShapeID();
		outTriangleIndex = triangle_idx_subshape_id.PopID(NumTriangleBits, remainder);
		JPH.Assert(remainder.IsEmpty(), "Invalid subshape ID");
	}

	// Helper functions called by CollisionDispatch
	private struct sCollideConvexVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members of CollideConvexVsTriangles
		// PORT-TODO(flatten): the base is not in the brief's list of flattened bases, so its members and inherited constructors are not repeated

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
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsBox(mBoundsOf1InSpaceOf2, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
			return CountAndSortTrues(collides, ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			Collide(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}
	}

	private static void sCollideConvexVsMesh(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCollideConvexVsMesh");
#endif

		// Get the shapes
		JPH.Assert(inShape1.GetType() == EShapeType.Convex);
		JPH.Assert(inShape2.GetType() == EShapeType.Mesh);
		ConvexShape shape1 = (ConvexShape)inShape1;
		MeshShape shape2 = (MeshShape)inShape2;

		sCollideConvexVsMesh_Visitor visitor = new sCollideConvexVsMesh_Visitor(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		shape2.WalkTreePerTriangle(inSubShapeIDCreator2, ref visitor);
	}

	private struct sCollideSphereVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members of CollideSphereVsTriangles
		/// <summary>
		/// Constructor
		/// </summary>
		/// <param name="inShape1">The sphere to collide against triangles</param>
		/// <param name="inScale1">Local space scale for the sphere (scales relative to its center of mass)</param>
		/// <param name="inScale2">Local space scale for the triangles</param>
		/// <param name="inCenterOfMassTransform1">Transform that takes the center of mass of 1 into world space</param>
		/// <param name="inCenterOfMassTransform2">Transform that takes the center of mass of 2 into world space</param>
		/// <param name="inSubShapeID1">Sub shape ID of the convex object</param>
		/// <param name="inCollideShapeSettings">Settings for the collide shape query</param>
		/// <param name="ioCollector">The collector that will receive the results</param>
		public sCollideSphereVsMesh_Visitor(SphereShape inShape1, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeID inSubShapeID1, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector)
		{
			// PORT-TODO(flatten): the body of the CollideSphereVsTriangles constructor is in CollideSphereVsTriangles.cpp, which is not part of this brief
		}

		/// <summary>
		/// Collide sphere with a single triangle
		/// </summary>
		/// <param name="inV0">, inV1 , inV2: CCW triangle vertices</param>
		/// <param name="inActiveEdges">bit 0 = edge v0..v1 is active, bit 1 = edge v1..v2 is active, bit 2 = edge v2..v0 is active
		/// An active edge is an edge that is not connected to another triangle in such a way that it is impossible to collide with the edge</param>
		/// <param name="inSubShapeID2">The sub shape ID for the triangle</param>
		public void Collide(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, in SubShapeID inSubShapeID2)
		{
			// PORT-TODO(flatten): the body of CollideSphereVsTriangles::Collide is in CollideSphereVsTriangles.cpp, which is not part of this brief
		}

		// PORT-TODO(flatten): the implicit conversion to CollideSphereVsTriangles is not declared; the base cannot be built from these fields without its constructor body
		public ref readonly CollideShapeSettings	mCollideShapeSettings;					// Settings for this collision operation
		public CollideShapeCollector				mCollector;								// The collector that will receive the results
		public SphereShape							mShape1;								// The shape that we're colliding with
		public Vec3									mScale2;								// The scale of the shape (in shape local space) of the shape we're colliding against
		public Mat44								mTransform2;							// Transform of the shape we're colliding against
		public Vec3									mSphereCenterIn2;						// The center of the sphere in the space of 2
		public SubShapeID							mSubShapeID1;							// Sub shape ID of colliding shape
		public float								mScaleSign2;							// Sign of the scale of object 2, -1 if object is inside out, 1 if not
		public float								mRadius;								// Radius of the sphere
		public float								mRadiusPlusMaxSeparationSq;				// (Radius + Max SeparationDistance)^2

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
			AABox4Scale(mScale2, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test which nodes collide
			UVec4 collides = AABox4VsSphere(mSphereCenterIn2, mRadiusPlusMaxSeparationSq, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);
			return CountAndSortTrues(collides, ioProperties);
		}

		[MethodImpl(MethodImplOptions.AggressiveInlining)]
		public void VisitTriangle(Vec3Arg inV0, Vec3Arg inV1, Vec3Arg inV2, uint8 inActiveEdges, SubShapeID inSubShapeID2)
		{
			Collide(inV0, inV1, inV2, inActiveEdges, inSubShapeID2);
		}
	}

	private static void sCollideSphereVsMesh(Shape inShape1, Shape inShape2, Vec3Arg inScale1, Vec3Arg inScale2, Mat44Arg inCenterOfMassTransform1, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, in CollideShapeSettings inCollideShapeSettings, CollideShapeCollector ioCollector, ShapeFilter inShapeFilter)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCollideSphereVsMesh");
#endif

		// Get the shapes
		JPH.Assert(inShape1.GetSubType() == EShapeSubType.Sphere);
		JPH.Assert(inShape2.GetType() == EShapeType.Mesh);
		SphereShape shape1 = (SphereShape)inShape1;
		MeshShape shape2 = (MeshShape)inShape2;

		sCollideSphereVsMesh_Visitor visitor = new sCollideSphereVsMesh_Visitor(shape1, inScale1, inScale2, inCenterOfMassTransform1, inCenterOfMassTransform2, inSubShapeIDCreator1.GetID(), inCollideShapeSettings, ioCollector);
		shape2.WalkTreePerTriangle(inSubShapeIDCreator2, ref visitor);
	}

	private struct sCastConvexVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members of CastConvexVsTriangles
		// PORT-TODO(flatten): the base is not in the brief's list of flattened bases, so its members and inherited constructors are not repeated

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
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Enlarge them by the casted shape's box extents
			AABox4EnlargeWithExtent(mBoxExtent, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mBoxCenter, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ioProperties, mDistanceStack[inStackTop..]);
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

	private static void sCastConvexVsMesh(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCastConvexVsMesh");
#endif

		JPH.Assert(inShape.GetSubType() == EShapeSubType.Mesh);
		MeshShape shape = (MeshShape)inShape;

		sCastConvexVsMesh_Visitor visitor = new sCastConvexVsMesh_Visitor(inShapeCast, inShapeCastSettings, inScale, inCenterOfMassTransform2, inSubShapeIDCreator1, ioCollector);
		visitor.mInvDirection.Set(inShapeCast.mDirection);
		visitor.mBoxCenter = inShapeCast.mShapeWorldBounds.GetCenter();
		visitor.mBoxExtent = inShapeCast.mShapeWorldBounds.GetExtent() + Vec3.sReplicate(inShapeCastSettings.mExtraConvexRadius);
		shape.WalkTreePerTriangle(inSubShapeIDCreator2, ref visitor);
	}

	private struct sCastSphereVsMesh_Visitor : IMeshTriangleVisitor
	{
		// Members of CastSphereVsTriangles
		// PORT-TODO(flatten): the base is not in the brief's list of flattened bases, so its members and inherited constructors are not repeated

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
			AABox4Scale(mScale, inBoundsMinX, inBoundsMinY, inBoundsMinZ, inBoundsMaxX, inBoundsMaxY, inBoundsMaxZ, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Enlarge them by the radius of the sphere
			AABox4EnlargeWithExtent(Vec3.sReplicate(mRadius), bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Test bounds of 4 children
			Vec4 distance = RayAABox4(mStart, mInvDirection, bounds_min_x, bounds_min_y, bounds_min_z, bounds_max_x, bounds_max_y, bounds_max_z);

			// Sort so that highest values are first (we want to first process closer hits and we process stack top to bottom)
			return SortReverseAndStore(distance, mCollector.GetPositiveEarlyOutFraction(), ioProperties, mDistanceStack[inStackTop..]);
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

	private static void sCastSphereVsMesh(in ShapeCast inShapeCast, in ShapeCastSettings inShapeCastSettings, Shape inShape, Vec3Arg inScale, ShapeFilter inShapeFilter, Mat44Arg inCenterOfMassTransform2, in SubShapeIDCreator inSubShapeIDCreator1, in SubShapeIDCreator inSubShapeIDCreator2, CastShapeCollector ioCollector)
	{
#if JPH_PROFILE_ENABLED
		using var profile = new ProfileMeasurement("sCastSphereVsMesh");
#endif

		JPH.Assert(inShape.GetSubType() == EShapeSubType.Mesh);
		MeshShape shape = (MeshShape)inShape;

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

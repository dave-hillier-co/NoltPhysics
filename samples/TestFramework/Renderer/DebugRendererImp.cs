// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// Hack to still compile DebugRenderer inside the test framework when Jolt is compiled without
// Make sure the debug renderer symbols don't get imported or exported

/// <summary>
/// Implementation of DebugRenderer
/// </summary>
public sealed class DebugRendererImp : DebugRenderer
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DebugRendererImp(Renderer inRenderer, Font inFont)
	{
		mRenderer = inRenderer;
		mFont = inFont;

		// Create input layout for lines
		Span<PipelineState.EInputDescription> line_vertex_desc = [PipelineState.EInputDescription.Position, PipelineState.EInputDescription.Color];

		// Lines
		VertexShader vtx_line = mRenderer.CreateVertexShader("LineVertexShader");
		PixelShader pix_line = mRenderer.CreatePixelShader("LinePixelShader");
		mLineState = mRenderer.CreatePipelineState(vtx_line, line_vertex_desc, pix_line, PipelineState.EDrawPass.Normal, PipelineState.EFillMode.Solid, PipelineState.ETopology.Line, PipelineState.EDepthTest.On, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);

		// Create input layout for triangles
		Span<PipelineState.EInputDescription> triangles_vertex_desc = [PipelineState.EInputDescription.Position, PipelineState.EInputDescription.Normal, PipelineState.EInputDescription.TexCoord, PipelineState.EInputDescription.Color, PipelineState.EInputDescription.InstanceTransform, PipelineState.EInputDescription.InstanceInvTransform, PipelineState.EInputDescription.InstanceColor];

		// Triangles
		VertexShader vtx_triangle = mRenderer.CreateVertexShader("TriangleVertexShader");
		PixelShader pix_triangle = mRenderer.CreatePixelShader("TrianglePixelShader");
		mTriangleStateBF = mRenderer.CreatePipelineState(vtx_triangle, triangles_vertex_desc, pix_triangle, PipelineState.EDrawPass.Normal, PipelineState.EFillMode.Solid, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.On, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);
		mTriangleStateFF = mRenderer.CreatePipelineState(vtx_triangle, triangles_vertex_desc, pix_triangle, PipelineState.EDrawPass.Normal, PipelineState.EFillMode.Solid, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.On, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.FrontFace);
		mTriangleStateWire = mRenderer.CreatePipelineState(vtx_triangle, triangles_vertex_desc, pix_triangle, PipelineState.EDrawPass.Normal, PipelineState.EFillMode.Wireframe, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.On, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);

		// Shadow pass
		VertexShader vtx_shadow = mRenderer.CreateVertexShader("TriangleDepthVertexShader");
		PixelShader pix_shadow = mRenderer.CreatePixelShader("TriangleDepthPixelShader");
		mShadowStateBF = mRenderer.CreatePipelineState(vtx_shadow, triangles_vertex_desc, pix_shadow, PipelineState.EDrawPass.Shadow, PipelineState.EFillMode.Solid, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.On, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);
		mShadowStateFF = mRenderer.CreatePipelineState(vtx_shadow, triangles_vertex_desc, pix_shadow, PipelineState.EDrawPass.Shadow, PipelineState.EFillMode.Solid, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.On, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.FrontFace);
		mShadowStateWire = mRenderer.CreatePipelineState(vtx_shadow, triangles_vertex_desc, pix_shadow, PipelineState.EDrawPass.Shadow, PipelineState.EFillMode.Wireframe, PipelineState.ETopology.Triangle, PipelineState.EDepthTest.On, PipelineState.EBlendMode.AlphaBlend, PipelineState.ECullMode.Backface);

		// Create instances buffer
		for (uint n = 0; n < Renderer.cFrameCount; ++n)
			mInstancesBuffer[n] = mRenderer.CreateRenderInstances();

		// Create empty batch
		Vertex empty_vertex = new Vertex { Position = new Float3(0, 0, 0), Normal = new Float3(1, 0, 0), UV = new Float2(0, 0), Color = Color.White };
		Span<uint32> empty_indices = [0, 0, 0];
		mEmptyBatch = CreateTriangleBatch(new ReadOnlySpan<Vertex>(in empty_vertex), empty_indices);

		// Initialize base class
		base.Initialize();
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	[SkipLocalsInit]
	public override void DrawLine(RVec3Arg inFrom, RVec3Arg inTo, Color inColor)
	{
		RVec3 offset = mRenderer.GetBaseOffset();

		Line line;
		Unsafe.SkipInit(out line);
		((Vec3)(inFrom - offset)).StoreFloat3(out line.mFrom);
		line.mFromColor = inColor;
		((Vec3)(inTo - offset)).StoreFloat3(out line.mTo);
		line.mToColor = inColor;

		using var @lock = mLinesLock.EnterScope();
		mLines.Add(line);
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override unsafe void DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, Color inColor, CastShadow inCastShadow = CastShadow.Off)
	{
		RVec3 offset = mRenderer.GetBaseOffset();

		Vec3 v1 = (Vec3)(inV1 - offset);
		Vec3 v2 = (Vec3)(inV2 - offset);
		Vec3 v3 = (Vec3)(inV3 - offset);

		using var @lock = mPrimitivesLock.EnterScope();

		EnsurePrimitiveSpace(3);

		// Set alpha to zero if we don't want to cast shadows to notify the pixel shader
		Color color = new Color(inColor, (byte)(inCastShadow == CastShadow.Off ? 0 : 0xff));

		// Construct triangle in separate buffer and then copy it to the target memory block (may be uncached memory)
		Triangle triangle = new Triangle(v1, v2, v3, color);
		*(Triangle *)mLockedVertices = triangle;
		mLockedVertices += 3;

		// Update bounding box
		mLockedPrimitiveBounds.Encapsulate(v1);
		mLockedPrimitiveBounds.Encapsulate(v2);
		mLockedPrimitiveBounds.Encapsulate(v3);
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> inTriangles)
	{
		if (inTriangles.IsEmpty)
			return mEmptyBatch;

		RenderPrimitive primitive = mRenderer.CreateRenderPrimitive(PipelineState.ETopology.Triangle);
		primitive.CreateVertexBuffer(3 * inTriangles.Length, Unsafe.SizeOf<Vertex>(), MemoryMarshal.AsBytes(inTriangles));

		return primitive;
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> inVertices, ReadOnlySpan<uint32> inIndices)
	{
		if (inVertices.IsEmpty || inIndices.IsEmpty)
			return mEmptyBatch;

		RenderPrimitive primitive = mRenderer.CreateRenderPrimitive(PipelineState.ETopology.Triangle);
		primitive.CreateVertexBuffer(inVertices.Length, Unsafe.SizeOf<Vertex>(), MemoryMarshal.AsBytes(inVertices));
		primitive.CreateIndexBuffer(inIndices.Length, inIndices);

		return primitive;
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override void DrawGeometry(RMat44Arg inModelMatrix, in AABox inWorldSpaceBounds, float inLODScaleSq, Color inModelColor, Geometry inGeometry, CullMode inCullMode, CastShadow inCastShadow, DrawMode inDrawMode)
	{
		using var @lock = mPrimitivesLock.EnterScope();

		RVec3 offset = mRenderer.GetBaseOffset();

		Mat44 model_matrix = inModelMatrix.PostTranslated(-offset).ToMat44();
		AABox world_space_bounds = inWorldSpaceBounds;
		world_space_bounds.Translate((Vec3)(-offset));

		// Our pixel shader uses alpha only to turn on/off shadows
		Color color = inCastShadow == CastShadow.On ? new Color(inModelColor, 255) : new Color(inModelColor, 0);

		if (inDrawMode == DrawMode.Wireframe)
		{
			mWireframePrimitives.try_emplace(inGeometry, new Instances());
			mWireframePrimitives[inGeometry].mInstances.Add(new InstanceWithLODInfo(model_matrix, model_matrix.GetDirectionPreservingMatrix(), color, world_space_bounds, inLODScaleSq));
			++mNumInstances;
		}
		else
		{
			if (inCullMode != CullMode.CullFrontFace)
			{
				mPrimitives.try_emplace(inGeometry, new Instances());
				mPrimitives[inGeometry].mInstances.Add(new InstanceWithLODInfo(model_matrix, model_matrix.GetDirectionPreservingMatrix(), color, world_space_bounds, inLODScaleSq));
				++mNumInstances;
			}

			if (inCullMode != CullMode.CullBackFace)
			{
				mPrimitivesBackFacing.try_emplace(inGeometry, new Instances());
				mPrimitivesBackFacing[inGeometry].mInstances.Add(new InstanceWithLODInfo(model_matrix, model_matrix.GetDirectionPreservingMatrix(), color, world_space_bounds, inLODScaleSq));
				++mNumInstances;
			}
		}
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override void DrawText3D(RVec3Arg inPosition, string inString, Color inColor, float inHeight)
	{
		RVec3 offset = mRenderer.GetBaseOffset();

		Vec3 pos = (Vec3)(inPosition - offset);

		using var @lock = mTextsLock.EnterScope();
		mTexts.Add(new Text(pos, inString, inColor, inHeight));
	}

	/// <summary>
	/// Draw all primitives from the light source
	/// </summary>
	public unsafe void DrawShadowPass()
	{
		using var @lock = mPrimitivesLock.EnterScope();

		// Finish the last primitive
		FinalizePrimitive();

		// Get the camera and light frustum for culling
		Vec3 camera_pos = (Vec3)(mRenderer.GetCameraState().mPos - mRenderer.GetBaseOffset());
		ref readonly Frustum camera_frustum = ref mRenderer.GetCameraFrustum();
		ref readonly Frustum light_frustum = ref mRenderer.GetLightFrustum();

		// Resize instances buffer and copy all visible instance data into it
		if (mNumInstances > 0)
		{
			// Create instances buffer
			RenderInstances instances_buffer = mInstancesBuffer[mRenderer.GetCurrentFrameIndex()];
			instances_buffer.CreateBuffer(2 * mNumInstances, Unsafe.SizeOf<Instance>());
			Instance *dst_instance = (Instance *)System.Reflection.Pointer.Unbox(instances_buffer.Lock());

			// Next write index
			int dst_index = 0;

			// This keeps track of which instances use which lod, first array: 0 = light pass, 1 = geometry pass
			List<List<int>>[] lod_indices = new List<List<int>>[2];
			lod_indices[0] = new List<List<int>>();
			lod_indices[1] = new List<List<int>>();

			foreach (UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>> primitive_map in new[] { mPrimitives, mTempPrimitives, mPrimitivesBackFacing, mWireframePrimitives })
				foreach (ref (Geometry, Instances) v in primitive_map)
				{
					// Get LODs
					List<LOD> geometry_lods = v.Item1.LODs;
					size_t num_lods = (size_t)geometry_lods.Count;
					JPH.Assert(num_lods > 0);

					// Ensure that our lod index array is big enough (to avoid reallocating memory too often)
					if ((size_t)lod_indices[0].Count < num_lods)
						while ((size_t)lod_indices[0].Count < num_lods)
							lod_indices[0].Add(new List<int>());
					if ((size_t)lod_indices[1].Count < num_lods)
						while ((size_t)lod_indices[1].Count < num_lods)
							lod_indices[1].Add(new List<int>());

					// Iterate over all instances
					List<InstanceWithLODInfo> instances = v.Item2.mInstances;
					for (size_t i = 0; i < (size_t)instances.Count; ++i)
					{
						ref readonly InstanceWithLODInfo src_instance = ref CollectionsMarshal.AsSpan(instances)[(int)i];

						// Check if it overlaps with the light or camera frustum
						bool light_overlaps = light_frustum.Overlaps(src_instance.mWorldSpaceBounds);
						bool camera_overlaps = camera_frustum.Overlaps(src_instance.mWorldSpaceBounds);
						if (light_overlaps || camera_overlaps)
						{
							// Figure out which LOD to use
							ref readonly LOD lod = ref v.Item1.GetLOD(camera_pos, src_instance.mWorldSpaceBounds, src_instance.mLODScaleSq);
							ref readonly LOD geometry_lods_data = ref MemoryMarshal.GetReference(CollectionsMarshal.AsSpan(geometry_lods));
							size_t lod_index = (size_t)(Unsafe.ByteOffset(in geometry_lods_data, in lod) / Unsafe.SizeOf<LOD>());

							// Store which index goes in which LOD
							if (light_overlaps)
								lod_indices[0][(int)lod_index].Add((int)i);
							if (camera_overlaps)
								lod_indices[1][(int)lod_index].Add((int)i);
						}
					}

					// Loop over both passes: 0 = light, 1 = geometry
					List<int>[] start_idx = [v.Item2.mLightStartIdx, v.Item2.mGeometryStartIdx];
					for (int type = 0; type < 2; ++type)
					{
						// Reserve space for instance indices
						List<int> type_start_idx = start_idx[type];
						type_start_idx.Resize((int)(num_lods + 1));

						// Write out geometry pass instances
						for (size_t lod = 0; lod < num_lods; ++lod)
						{
							// Write start index for this LOD
							type_start_idx[(int)lod] = dst_index;

							// Copy instances
							List<int> this_lod_indices = lod_indices[type][(int)lod];
							foreach (int i in this_lod_indices)
							{
								Instance src_instance = instances[i];
								dst_instance[dst_index++] = src_instance;
							}

							// Prepare for next iteration (will preserve memory)
							this_lod_indices.Clear();
						}

						// Write out end of last LOD
						type_start_idx[^1] = dst_index;
					}
				}

			instances_buffer.Unlock();
		}

		if (!mPrimitives.empty() || !mTempPrimitives.empty())
		{
			// Front face culling, we want to render the back side of the geometry for casting shadows
			mShadowStateFF.Activate();

			// Draw all primitives as seen from the light
			if (mNumInstances > 0)
				foreach (ref (Geometry, Instances) v in mPrimitives)
					DrawInstances(v.Item1, v.Item2.mLightStartIdx);
			foreach (ref (Geometry, Instances) v in mTempPrimitives)
				DrawInstances(v.Item1, v.Item2.mLightStartIdx);
		}

		if (!mPrimitivesBackFacing.empty())
		{
			// Back face culling, we want to render the front side of back facing geometry
			mShadowStateBF.Activate();

			// Draw all primitives as seen from the light
			foreach (ref (Geometry, Instances) v in mPrimitivesBackFacing)
				DrawInstances(v.Item1, v.Item2.mLightStartIdx);
		}

		if (!mWireframePrimitives.empty())
		{
			// Switch to wireframe mode
			mShadowStateWire.Activate();

			// Draw all wireframe primitives as seen from the light
			foreach (ref (Geometry, Instances) v in mWireframePrimitives)
				DrawInstances(v.Item1, v.Item2.mLightStartIdx);
		}
	}

	/// <summary>
	/// Draw all primitives that were added
	/// </summary>
	public void Draw()
	{
		DrawLines();
		DrawTriangles();
		DrawTexts();
	}

	/// <summary>
	/// Clear all primitives (to be called after drawing)
	/// </summary>
	public void Clear()
	{
		ClearLines();
		ClearTriangles();
		ClearTexts();
		NextFrame();
	}

	/// <summary>
	/// Helper functions to draw sub parts
	/// </summary>
	private void DrawLines()
	{
		using var @lock = mLinesLock.EnterScope();

		// Draw the lines
		if (mLines.Count != 0)
		{
			RenderPrimitive primitive = mRenderer.CreateRenderPrimitive(PipelineState.ETopology.Line);
			primitive.CreateVertexBuffer(mLines.Count * 2, Unsafe.SizeOf<Line>() / 2);
			Span<byte> data = primitive.LockVertexBuffer();
			MemoryMarshal.AsBytes(CollectionsMarshal.AsSpan(mLines)).CopyTo(data);
			primitive.UnlockVertexBuffer();
			mLineState.Activate();
			primitive.Draw();
		}
	}

	/// <summary>
	/// Helper functions to draw sub parts
	/// </summary>
	private void DrawTriangles()
	{
		// Bind the shadow map texture
		mRenderer.GetShadowMap().Bind();

		if (!mPrimitives.empty() || !mTempPrimitives.empty())
		{
			// Bind the normal shader, back face culling
			mTriangleStateBF.Activate();

			// Draw all primitives
			if (mNumInstances > 0)
				foreach (ref (Geometry, Instances) v in mPrimitives)
					DrawInstances(v.Item1, v.Item2.mGeometryStartIdx);
			foreach (ref (Geometry, Instances) v in mTempPrimitives)
				DrawInstances(v.Item1, v.Item2.mGeometryStartIdx);
		}

		if (!mPrimitivesBackFacing.empty())
		{
			// Front face culling, the next batch needs to render inside out
			mTriangleStateFF.Activate();

			// Draw all back primitives
			foreach (ref (Geometry, Instances) v in mPrimitivesBackFacing)
				DrawInstances(v.Item1, v.Item2.mGeometryStartIdx);
		}

		if (!mWireframePrimitives.empty())
		{
			// Wire frame mode
			mTriangleStateWire.Activate();

			// Draw all wireframe primitives
			foreach (ref (Geometry, Instances) v in mWireframePrimitives)
				DrawInstances(v.Item1, v.Item2.mGeometryStartIdx);
		}
	}

	/// <summary>
	/// Helper functions to draw sub parts
	/// </summary>
	private void DrawTexts()
	{
		using var @lock = mTextsLock.EnterScope();

		ref readonly CameraState camera_state = ref mRenderer.GetCameraState();

		foreach (ref readonly Text t in CollectionsMarshal.AsSpan(mTexts))
		{
			Vec3 forward = camera_state.mForward;
			Vec3 right = forward.Cross(camera_state.mUp).Normalized();
			Vec3 up = right.Cross(forward).Normalized();
			Mat44 transform = new Mat44(new Vec4(right, 0), new Vec4(up, 0), new Vec4(forward, 0), new Vec4(t.mPosition, 1));

			mFont.DrawText3D(transform * Mat44.Scale(t.mHeight), t.mText, t.mColor);
		}
	}

	/// <summary>
	/// Helper functions to clear sub parts
	/// </summary>
	private void ClearLines()
	{
		using var @lock = mLinesLock.EnterScope();
		mLines.Clear();
	}

	/// <summary>
	/// Helper functions to clear sub parts
	/// </summary>
	private void ClearTriangles()
	{
		using var @lock = mPrimitivesLock.EnterScope();

		// Close any primitive that's being built
		FinalizePrimitive();

		// Move primitives to draw back to the free list
		ClearMap(mWireframePrimitives);
		ClearMap(mPrimitives);
		mTempPrimitives.clear(); // These are created by FinalizePrimitive() and need to be cleared every frame
		ClearMap(mPrimitivesBackFacing);
		mNumInstances = 0;
	}

	/// <summary>
	/// Helper functions to clear sub parts
	/// </summary>
	private void ClearTexts()
	{
		using var @lock = mTextsLock.EnterScope();
		mTexts.Clear();
	}

	/// <summary>
	/// Finalize the current locked primitive and add it to the primitives to draw
	/// </summary>
	private unsafe void FinalizePrimitive()
	{
		if (mLockedPrimitive != null)
		{
			// Unlock the primitive
			mLockedPrimitive.UnlockVertexBuffer();

			// Set number of indices to draw
			mLockedPrimitive.SetNumVtxToDraw((int)(mLockedVertices - mLockedVerticesStart));

			// Add to draw list
			Geometry geometry = new Geometry(mLockedPrimitive, mLockedPrimitiveBounds);
			mTempPrimitives.try_emplace(geometry, new Instances());
			mTempPrimitives[geometry].mInstances.Add(new InstanceWithLODInfo(Mat44.Identity(), Mat44.Identity(), Color.White, mLockedPrimitiveBounds, 1.0f));
			++mNumInstances;

			// Clear pointers
			mLockedPrimitive = null;
			mLockedVerticesStart = null;
			mLockedVertices = null;
			mLockedVerticesEnd = null;
			mLockedPrimitiveBounds = new AABox();
		}
	}

	/// <summary>
	/// Ensure that the current locked primitive has space for a primitive consisting inVtxSize vertices
	/// </summary>
	private unsafe void EnsurePrimitiveSpace(int inVtxSize)
	{
		const int cVertexBufferSize = 10240;

		if (mLockedPrimitive == null
			|| mLockedVerticesEnd - mLockedVertices < inVtxSize)
		{
			FinalizePrimitive();

			// Create new
			mLockedPrimitive = mRenderer.CreateRenderPrimitive(PipelineState.ETopology.Triangle);
			mLockedPrimitive.CreateVertexBuffer(cVertexBufferSize, Unsafe.SizeOf<Vertex>());

			// Lock buffers
			Span<byte> locked_vertices = mLockedPrimitive.LockVertexBuffer();
			mLockedVerticesStart = mLockedVertices = (Vertex *)Unsafe.AsPointer(ref MemoryMarshal.GetReference(locked_vertices));
			mLockedVerticesEnd = mLockedVertices + cVertexBufferSize;
		}
	}

	private Renderer mRenderer;

	/// <summary>
	/// Shaders for triangles
	/// </summary>
	private PipelineState mTriangleStateBF;
	private PipelineState mTriangleStateFF;
	private PipelineState mTriangleStateWire;

	/// <summary>
	/// Shaders for shadow pass for triangles
	/// </summary>
	private PipelineState mShadowStateBF;
	private PipelineState mShadowStateFF;
	private PipelineState mShadowStateWire;

	/// <summary>
	/// Lock that protects the triangle batches from being accessed from multiple threads
	/// </summary>
	private Lock mPrimitivesLock = new Lock();

	private RefTargetVirtual mEmptyBatch;

	/// <summary>
	/// Properties for a single rendered instance
	/// </summary>
	private struct Instance
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Instance(Mat44Arg inModelMatrix, Mat44Arg inModelMatrixInvTrans, Color inModelColor)
		{
			mModelMatrix = inModelMatrix;
			mModelMatrixInvTrans = inModelMatrixInvTrans;
			mModelColor = inModelColor;
		}

		public Mat44 mModelMatrix;
		public Mat44 mModelMatrixInvTrans;
		public Color mModelColor;
	}

	/// <summary>
	/// Rendered instance with added information for lodding
	/// </summary>
	private struct InstanceWithLODInfo
	{
		// Members of Instance
		public Mat44 mModelMatrix;
		public Mat44 mModelMatrixInvTrans;
		public Color mModelColor;

		// Members of InstanceWithLODInfo
		/// <summary>
		/// Constructor
		/// </summary>
		public InstanceWithLODInfo(Mat44Arg inModelMatrix, Mat44Arg inModelMatrixInvTrans, Color inModelColor, in AABox inWorldSpaceBounds, float inLODScaleSq)
		{
			mModelMatrix = inModelMatrix;
			mModelMatrixInvTrans = inModelMatrixInvTrans;
			mModelColor = inModelColor;
			mWorldSpaceBounds = inWorldSpaceBounds;
			mLODScaleSq = inLODScaleSq;
		}

		public static implicit operator Instance(in InstanceWithLODInfo inValue) => new Instance(inValue.mModelMatrix, inValue.mModelMatrixInvTrans, inValue.mModelColor);

		/// <summary>
		/// Bounding box for culling
		/// </summary>
		public AABox mWorldSpaceBounds;

		/// <summary>
		/// Square of scale factor for LODding (1 = original, > 1 = lod out further, < 1 = lod out earlier)
		/// </summary>
		public float mLODScaleSq;
	}

	/// <summary>
	/// Properties for a batch of instances that have the same primitive
	/// </summary>
	private struct Instances
	{
		public List<InstanceWithLODInfo> mInstances = new List<InstanceWithLODInfo>();

		/// <summary>
		/// Start index in mInstancesBuffer for each of the LOD in the geometry pass. Length is one longer than the number of LODs to indicate how many instances the last lod has.
		/// </summary>
		public List<int> mGeometryStartIdx = new List<int>();

		/// <summary>
		/// Start index in mInstancesBuffer for each of the LOD in the light pass. Length is one longer than the number of LODs to indicate how many instances the last lod has.
		/// </summary>
		public List<int> mLightStartIdx = new List<int>();

		public Instances() { }

		public Instances(in Instances inRHS)
		{
			mInstances = new List<InstanceWithLODInfo>(inRHS.mInstances);
			mGeometryStartIdx = new List<int>(inRHS.mGeometryStartIdx);
			mLightStartIdx = new List<int>(inRHS.mLightStartIdx);
		}
	}

	// using InstanceMap = UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>>;

	/// <summary>
	/// Clear map of instances and make it ready for the next frame
	/// </summary>
	private void ClearMap(UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>> ioInstances)
	{
		List<Geometry> to_delete = new List<Geometry>();

		foreach (ref (Geometry, Instances) kv in ioInstances)
		{
			if (kv.Item2.mInstances.Count == 0)
				to_delete.Add(kv.Item1);
			else
				kv.Item2.mInstances.Clear();
		}

		foreach (Geometry b in to_delete)
			ioInstances.erase(b);
	}

	/// <summary>
	/// Helper function to draw instances
	/// </summary>
	private void DrawInstances(Geometry inGeometry, List<int> inStartIdx)
	{
		RenderInstances instances_buffer = mInstancesBuffer[mRenderer.GetCurrentFrameIndex()];

		if (inStartIdx.Count != 0)
		{
			// Get LODs
			List<LOD> geometry_lods = inGeometry.LODs;

			// Write instances for all LODS
			int next_start_idx = inStartIdx[0];
			for (size_t lod = 0; lod < (size_t)geometry_lods.Count; ++lod)
			{
				int start_idx = next_start_idx;
				next_start_idx = inStartIdx[(int)lod + 1];
				int num_instances = next_start_idx - start_idx;
				instances_buffer.Draw((RenderPrimitive)geometry_lods[(int)lod].TriangleBatch, start_idx, num_instances);
			}
		}
	}

	/// <summary>
	/// List of primitives that are finished and ready for drawing
	/// </summary>
	private UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>> mWireframePrimitives = new UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>>();
	private UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>> mPrimitives = new UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>>();
	private UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>> mTempPrimitives = new UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>>();
	private UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>> mPrimitivesBackFacing = new UnorderedMap<Geometry, Instances, ReferenceHash<Geometry>, ReferenceKeyEqual<Geometry>>();
	private int mNumInstances = 0;
	private RenderInstances[] mInstancesBuffer = new RenderInstances[Renderer.cFrameCount];

	/// <summary>
	/// Primitive that is being built + its properties
	/// </summary>
	private RenderPrimitive mLockedPrimitive;
	private unsafe Vertex *mLockedVerticesStart = null;
	private unsafe Vertex *mLockedVertices = null;
	private unsafe Vertex *mLockedVerticesEnd = null;
	private AABox mLockedPrimitiveBounds;

	/// <summary>
	/// A single text string
	/// </summary>
	private struct Text
	{
		/// <summary>
		/// Constructor
		/// </summary>
		public Text(Vec3Arg inPosition, string inText, Color inColor, float inHeight)
		{
			mPosition = inPosition;
			mText = inText;
			mColor = inColor;
			mHeight = inHeight;
		}

		public Vec3 mPosition;
		public string mText;
		public Color mColor;
		public float mHeight;
	}

	/// <summary>
	/// All text strings that are to be drawn on screen
	/// </summary>
	private List<Text> mTexts = new List<Text>();
	private Lock mTextsLock = new Lock();

	/// <summary>
	/// Font with which to draw the texts
	/// </summary>
	private Font mFont;

	/// <summary>
	/// A single line segment
	/// </summary>
	private struct Line
	{
		public Float3 mFrom;
		public Color mFromColor;
		public Float3 mTo;
		public Color mToColor;
	}

	/// <summary>
	/// The list of line segments
	/// </summary>
	private List<Line> mLines = new List<Line>();
	private Lock mLinesLock = new Lock();

	/// <summary>
	/// The shaders for the line segments
	/// </summary>
	private PipelineState mLineState;
}

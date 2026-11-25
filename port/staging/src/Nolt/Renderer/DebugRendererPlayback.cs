// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that can read a recorded stream from DebugRendererRecorder and plays it back trough a DebugRenderer
/// </summary>
// PORT-TODO(macro): JPH_DEBUG_RENDERER_EXPORT has no rule in the brief; the export macro is dropped
public class DebugRendererPlayback
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DebugRendererPlayback(DebugRenderer inRenderer)
	{
		mRenderer = inRenderer;
	}

	/// <summary>
	/// Copy constructor (memberwise copy; collections are copied as new containers)
	/// </summary>
	public DebugRendererPlayback(DebugRendererPlayback inRHS)
	{
		mRenderer = inRHS.mRenderer;
		mBatches = new Dictionary<uint32, Ref<RefTargetVirtual>>(inRHS.mBatches);
		mGeometries = new Dictionary<uint32, Ref<DebugRenderer.Geometry>>(inRHS.mGeometries);
		mFrames = inRHS.mFrames.ConvertAll(f => new DebugRendererRecorder.Frame(f));
	}

	/// <summary>
	/// Parse a stream of frames
	/// </summary>
	public void Parse(StreamIn inStream)
	{
		// using ECommand = DebugRendererRecorder::ECommand;

		for (;;)
		{
			// Read the next command
			DebugRendererRecorder.ECommand command;
			inStream.Read(command);

			if (inStream.IsEOF() || inStream.IsFailed())
				return;

			if (command == DebugRendererRecorder.ECommand.CreateBatch)
			{
				uint32 id;
				inStream.Read(id);

				uint32 triangle_count;
				inStream.Read(triangle_count);

				DebugRenderer.Triangle[] triangles = new DebugRenderer.Triangle[triangle_count];
				inStream.ReadBytes(MemoryMarshal.AsBytes(triangles.AsSpan()));

				mBatches.TryAdd(id, mRenderer.CreateTriangleBatch(triangles));
			}
			else if (command == DebugRendererRecorder.ECommand.CreateBatchIndexed)
			{
				uint32 id;
				inStream.Read(id);

				uint32 vertex_count;
				inStream.Read(vertex_count);

				DebugRenderer.Vertex[] vertices = new DebugRenderer.Vertex[vertex_count];
				inStream.ReadBytes(MemoryMarshal.AsBytes(vertices.AsSpan()));

				uint32 index_count;
				inStream.Read(index_count);

				// PORT-TODO(memory): NativeMemory.Alloc returns a raw pointer that is read as bytes and passed on as a span; the pointer-to-span conversions need an unsafe context
				uint32 *indices = (uint32 *)NativeMemory.Alloc((nuint)(index_count * (uint)Unsafe.SizeOf<uint32>()));
				inStream.ReadBytes(new Span<byte>(indices, (int)(index_count * (uint)Unsafe.SizeOf<uint32>())));

				mBatches.TryAdd(id, mRenderer.CreateTriangleBatch(vertices, new ReadOnlySpan<uint32>(indices, (int)index_count)));

				NativeMemory.Free(indices);
			}
			else if (command == DebugRendererRecorder.ECommand.CreateGeometry)
			{
				uint32 geometry_id;
				inStream.Read(geometry_id);

				AABox bounds = new AABox();
				inStream.Read(bounds.mMin);
				inStream.Read(bounds.mMax);

				Ref<DebugRenderer.Geometry> geometry = new DebugRenderer.Geometry(bounds);
				CollectionsMarshal.GetValueRefOrAddDefault(mGeometries, geometry_id, out _) = geometry;

				uint32 num_lods;
				inStream.Read(num_lods);
				for (uint32 l = 0; l < num_lods; ++l)
				{
					DebugRenderer.LOD lod = new DebugRenderer.LOD();
					inStream.Read(lod.mDistance);

					uint32 batch_id;
					inStream.Read(batch_id);
					mBatches.TryGetValue(batch_id, out var v);
					lod.mTriangleBatch = v;

					// PORT-TODO(type): Ref<T> has no type-map entry for member access through ->
					geometry.mLODs.Add(lod);
				}
			}
			else if (command == DebugRendererRecorder.ECommand.EndFrame)
			{
				mFrames.Add(new DebugRendererRecorder.Frame());
				DebugRendererRecorder.Frame frame = mFrames[^1];

				// Read all lines
				uint32 num_lines = 0;
				inStream.Read(num_lines);
				frame.mLines.Resize((int)num_lines);
				foreach (ref DebugRendererRecorder.LineBlob line in CollectionsMarshal.AsSpan(frame.mLines))
				{
					inStream.Read(line.mFrom);
					inStream.Read(line.mTo);
					inStream.Read(line.mColor);
				}

				// Read all triangles
				uint32 num_triangles = 0;
				inStream.Read(num_triangles);
				frame.mTriangles.Resize((int)num_triangles);
				foreach (ref DebugRendererRecorder.TriangleBlob triangle in CollectionsMarshal.AsSpan(frame.mTriangles))
				{
					inStream.Read(triangle.mV1);
					inStream.Read(triangle.mV2);
					inStream.Read(triangle.mV3);
					inStream.Read(triangle.mColor);
					inStream.Read(triangle.mCastShadow);
				}

				// Read all texts
				uint32 num_texts = 0;
				inStream.Read(num_texts);
				frame.mTexts.Resize((int)num_texts);
				foreach (ref DebugRendererRecorder.TextBlob text in CollectionsMarshal.AsSpan(frame.mTexts))
				{
					inStream.Read(text.mPosition);
					inStream.Read(text.mString);
					inStream.Read(text.mColor);
					inStream.Read(text.mHeight);
				}

				// Read all geometries
				uint32 num_geometries = 0;
				inStream.Read(num_geometries);
				frame.mGeometries.Resize((int)num_geometries);
				foreach (ref DebugRendererRecorder.GeometryBlob geom in CollectionsMarshal.AsSpan(frame.mGeometries))
				{
					inStream.Read(geom.mModelMatrix);
					inStream.Read(geom.mModelColor);
					inStream.Read(geom.mGeometryID);
					inStream.Read(geom.mCullMode);
					inStream.Read(geom.mCastShadow);
					inStream.Read(geom.mDrawMode);
				}
			}
			else
				JPH.Assert(false);
		}
	}

	/// <summary>
	/// Get the number of parsed frames
	/// </summary>
	public uint GetNumFrames()
	{
		return (uint)mFrames.Count;
	}

	/// <summary>
	/// Draw a frame
	/// </summary>
	public void DrawFrame(uint inFrameNumber)
	{
		DebugRendererRecorder.Frame frame = mFrames[(int)inFrameNumber];

		foreach (DebugRendererRecorder.LineBlob line in frame.mLines)
			mRenderer.DrawLine(line.mFrom, line.mTo, line.mColor);

		foreach (DebugRendererRecorder.TriangleBlob triangle in frame.mTriangles)
			mRenderer.DrawTriangle(triangle.mV1, triangle.mV2, triangle.mV3, triangle.mColor, triangle.mCastShadow);

		foreach (DebugRendererRecorder.TextBlob text in frame.mTexts)
			mRenderer.DrawText3D(text.mPosition, text.mString, text.mColor, text.mHeight);

		foreach (DebugRendererRecorder.GeometryBlob geom in frame.mGeometries)
		{
			mGeometries.TryGetValue(geom.mGeometryID, out var v);
			mRenderer.DrawGeometry(geom.mModelMatrix, geom.mModelColor, v, geom.mCullMode, geom.mCastShadow, geom.mDrawMode);
		}
	}

	/// <summary>
	/// The debug renderer we're using to do the actual rendering
	/// </summary>
	private DebugRenderer mRenderer;

	/// <summary>
	/// Mapping of ID to batch
	/// </summary>
	private Dictionary<uint32, Ref<RefTargetVirtual>> mBatches = new Dictionary<uint32, Ref<RefTargetVirtual>>();

	/// <summary>
	/// Mapping of ID to geometry
	/// </summary>
	private Dictionary<uint32, Ref<DebugRenderer.Geometry>> mGeometries = new Dictionary<uint32, Ref<DebugRenderer.Geometry>>();

	// using Frame = DebugRendererRecorder::Frame;

	/// <summary>
	/// The list of parsed frames
	/// </summary>
	private List<DebugRendererRecorder.Frame> mFrames = new List<DebugRendererRecorder.Frame>();
}

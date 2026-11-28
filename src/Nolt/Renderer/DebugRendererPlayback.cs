// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Port: the source header is only compiled with JPH_DEBUG_RENDERER (#error otherwise)
#if JPH_DEBUG_RENDERER
namespace Nolt;

/// <summary>
/// Class that can read a recorded stream from DebugRendererRecorder and plays it back trough a DebugRenderer
/// </summary>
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
		mBatches = new Dictionary<uint32, RefTargetVirtual>(inRHS.mBatches);
		mGeometries = new Dictionary<uint32, DebugRenderer.Geometry>(inRHS.mGeometries);
		mFrames = inRHS.mFrames.ConvertAll(f =>
		{
			DebugRendererRecorder.Frame copy = new DebugRendererRecorder.Frame();
			copy.mLines = new List<DebugRendererRecorder.LineBlob>(f.mLines);
			copy.mTriangles = new List<DebugRendererRecorder.TriangleBlob>(f.mTriangles);
			copy.mTexts = new List<DebugRendererRecorder.TextBlob>(f.mTexts);
			copy.mGeometries = new List<DebugRendererRecorder.GeometryBlob>(f.mGeometries);
			return copy;
		});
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
			DebugRendererRecorder.ECommand command = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
			inStream.Read(ref command);

			if (inStream.IsEOF() || inStream.IsFailed())
				return;

			if (command == DebugRendererRecorder.ECommand.CreateBatch)
			{
				uint32 id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				inStream.Read(ref id);

				uint32 triangle_count = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				inStream.Read(ref triangle_count);

				DebugRenderer.Triangle[] triangles = new DebugRenderer.Triangle[triangle_count];
				inStream.ReadBytes(MemoryMarshal.AsBytes(triangles.AsSpan()));

				mBatches.TryAdd(id, mRenderer.CreateTriangleBatch(triangles));
			}
			else if (command == DebugRendererRecorder.ECommand.CreateBatchIndexed)
			{
				uint32 id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				inStream.Read(ref id);

				uint32 vertex_count = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				inStream.Read(ref vertex_count);

				DebugRenderer.Vertex[] vertices = new DebugRenderer.Vertex[vertex_count];
				inStream.ReadBytes(MemoryMarshal.AsBytes(vertices.AsSpan()));

				uint32 index_count = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				inStream.Read(ref index_count);

				unsafe
				{
					uint32 *indices = (uint32 *)NativeMemory.Alloc((nuint)(index_count * (uint)Unsafe.SizeOf<uint32>()));
					inStream.ReadBytes(new Span<byte>(indices, (int)(index_count * (uint)Unsafe.SizeOf<uint32>())));

					mBatches.TryAdd(id, mRenderer.CreateTriangleBatch(vertices, new ReadOnlySpan<uint32>(indices, (int)index_count)));

					NativeMemory.Free(indices);
				}
			}
			else if (command == DebugRendererRecorder.ECommand.CreateGeometry)
			{
				uint32 geometry_id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				inStream.Read(ref geometry_id);

				AABox bounds = new AABox();
				inStream.Read(ref bounds.mMin);
				inStream.Read(ref bounds.mMax);

				DebugRenderer.Geometry geometry = new DebugRenderer.Geometry(bounds);
				CollectionsMarshal.GetValueRefOrAddDefault(mGeometries, geometry_id, out _) = geometry;

				uint32 num_lods = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				inStream.Read(ref num_lods);
				for (uint32 l = 0; l < num_lods; ++l)
				{
					DebugRenderer.LOD lod = new DebugRenderer.LOD();
					inStream.Read(ref lod.mDistance);

					uint32 batch_id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
					inStream.Read(ref batch_id);
					mBatches.TryGetValue(batch_id, out var v);
					lod.mTriangleBatch = v;

					geometry.mLODs.Add(lod);
				}
			}
			else if (command == DebugRendererRecorder.ECommand.EndFrame)
			{
				mFrames.Add(new DebugRendererRecorder.Frame());
				DebugRendererRecorder.Frame frame = mFrames[^1];

				// Read all lines
				uint32 num_lines = 0;
				inStream.Read(ref num_lines);
				frame.mLines.Resize((int)num_lines);
				foreach (ref DebugRendererRecorder.LineBlob line in CollectionsMarshal.AsSpan(frame.mLines))
				{
					inStream.Read(ref line.mFrom);
					inStream.Read(ref line.mTo);
					inStream.Read(ref line.mColor);
				}

				// Read all triangles
				uint32 num_triangles = 0;
				inStream.Read(ref num_triangles);
				frame.mTriangles.Resize((int)num_triangles);
				foreach (ref DebugRendererRecorder.TriangleBlob triangle in CollectionsMarshal.AsSpan(frame.mTriangles))
				{
					inStream.Read(ref triangle.mV1);
					inStream.Read(ref triangle.mV2);
					inStream.Read(ref triangle.mV3);
					inStream.Read(ref triangle.mColor);
					inStream.Read(ref triangle.mCastShadow);
				}

				// Read all texts
				uint32 num_texts = 0;
				inStream.Read(ref num_texts);
				frame.mTexts.Resize((int)num_texts);
				foreach (ref DebugRendererRecorder.TextBlob text in CollectionsMarshal.AsSpan(frame.mTexts))
				{
					inStream.Read(ref text.mPosition);
					inStream.Read(ref text.mString);
					inStream.Read(ref text.mColor);
					inStream.Read(ref text.mHeight);
				}

				// Read all geometries
				uint32 num_geometries = 0;
				inStream.Read(ref num_geometries);
				frame.mGeometries.Resize((int)num_geometries);
				foreach (ref DebugRendererRecorder.GeometryBlob geom in CollectionsMarshal.AsSpan(frame.mGeometries))
				{
					inStream.Read(ref geom.mModelMatrix);
					inStream.Read(ref geom.mModelColor);
					inStream.Read(ref geom.mGeometryID);
					inStream.Read(ref geom.mCullMode);
					inStream.Read(ref geom.mCastShadow);
					inStream.Read(ref geom.mDrawMode);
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
	private Dictionary<uint32, RefTargetVirtual> mBatches = new Dictionary<uint32, RefTargetVirtual>();

	/// <summary>
	/// Mapping of ID to geometry
	/// </summary>
	private Dictionary<uint32, DebugRenderer.Geometry> mGeometries = new Dictionary<uint32, DebugRenderer.Geometry>();

	// using Frame = DebugRendererRecorder::Frame;

	/// <summary>
	/// The list of parsed frames
	/// </summary>
	private List<DebugRendererRecorder.Frame> mFrames = new List<DebugRendererRecorder.Frame>();
}
#endif // JPH_DEBUG_RENDERER

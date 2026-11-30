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
	public DebugRendererPlayback(DebugRenderer renderer)
	{
		_renderer = renderer;
	}

	/// <summary>
	/// Copy constructor (memberwise copy; collections are copied as new containers)
	/// </summary>
	public DebugRendererPlayback(DebugRendererPlayback rhs)
	{
		_renderer = rhs._renderer;
		_batches = new UnorderedMap<uint32, RefTargetVirtual>(rhs._batches);
		_geometries = new UnorderedMap<uint32, DebugRenderer.Geometry>(rhs._geometries);
		_frames = rhs._frames.ConvertAll(f =>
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
	public void Parse(StreamIn stream)
	{
		// using ECommand = DebugRendererRecorder::ECommand;

		for (;;)
		{
			// Read the next command
			DebugRendererRecorder.ECommand command = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
			stream.Read(ref command);

			if (stream.IsEOF() || stream.IsFailed())
				return;

			if (command == DebugRendererRecorder.ECommand.CreateBatch)
			{
				uint32 id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref id);

				uint32 triangleCount = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref triangleCount);

				DebugRenderer.Triangle[] triangles = new DebugRenderer.Triangle[triangleCount];
				stream.ReadBytes(MemoryMarshal.AsBytes(triangles.AsSpan()));

				_batches.insert((id, _renderer.CreateTriangleBatch(triangles)));
			}
			else if (command == DebugRendererRecorder.ECommand.CreateBatchIndexed)
			{
				uint32 id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref id);

				uint32 vertexCount = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref vertexCount);

				DebugRenderer.Vertex[] vertices = new DebugRenderer.Vertex[vertexCount];
				stream.ReadBytes(MemoryMarshal.AsBytes(vertices.AsSpan()));

				uint32 indexCount = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref indexCount);

				unsafe
				{
					uint32 *indices = (uint32 *)NativeMemory.Alloc((nuint)(indexCount * (uint)Unsafe.SizeOf<uint32>()));
					stream.ReadBytes(new Span<byte>(indices, (int)(indexCount * (uint)Unsafe.SizeOf<uint32>())));

					_batches.insert((id, _renderer.CreateTriangleBatch(vertices, new ReadOnlySpan<uint32>(indices, (int)indexCount))));

					NativeMemory.Free(indices);
				}
			}
			else if (command == DebugRendererRecorder.ECommand.CreateGeometry)
			{
				uint32 geometryId = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref geometryId);

				AABox bounds = new AABox();
				stream.Read(ref bounds.mMin);
				stream.Read(ref bounds.mMax);

				DebugRenderer.Geometry geometry = new DebugRenderer.Geometry(bounds);
				_geometries[geometryId] = geometry;

				uint32 numLods = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref numLods);
				for (uint32 l = 0; l < numLods; ++l)
				{
					DebugRenderer.LOD lod = new DebugRenderer.LOD();
					stream.Read(ref lod.mDistance);

					uint32 batchId = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
					stream.Read(ref batchId);
					lod.mTriangleBatch = _batches.find(batchId).GetValue().Item2;

					geometry.mLODs.Add(lod);
				}
			}
			else if (command == DebugRendererRecorder.ECommand.EndFrame)
			{
				_frames.Add(new DebugRendererRecorder.Frame());
				DebugRendererRecorder.Frame frame = _frames[^1];

				// Read all lines
				uint32 numLines = 0;
				stream.Read(ref numLines);
				frame.mLines.Resize((int)numLines);
				foreach (ref DebugRendererRecorder.LineBlob line in CollectionsMarshal.AsSpan(frame.mLines))
				{
					stream.Read(ref line.mFrom);
					stream.Read(ref line.mTo);
					stream.Read(ref line.mColor);
				}

				// Read all triangles
				uint32 numTriangles = 0;
				stream.Read(ref numTriangles);
				frame.mTriangles.Resize((int)numTriangles);
				foreach (ref DebugRendererRecorder.TriangleBlob triangle in CollectionsMarshal.AsSpan(frame.mTriangles))
				{
					stream.Read(ref triangle.mV1);
					stream.Read(ref triangle.mV2);
					stream.Read(ref triangle.mV3);
					stream.Read(ref triangle.mColor);
					stream.Read(ref triangle.mCastShadow);
				}

				// Read all texts
				uint32 numTexts = 0;
				stream.Read(ref numTexts);
				frame.mTexts.Resize((int)numTexts);
				foreach (ref DebugRendererRecorder.TextBlob text in CollectionsMarshal.AsSpan(frame.mTexts))
				{
					stream.Read(ref text.mPosition);
					stream.Read(ref text.mString);
					stream.Read(ref text.mColor);
					stream.Read(ref text.mHeight);
				}

				// Read all geometries
				uint32 numGeometries = 0;
				stream.Read(ref numGeometries);
				frame.mGeometries.Resize((int)numGeometries);
				foreach (ref DebugRendererRecorder.GeometryBlob geom in CollectionsMarshal.AsSpan(frame.mGeometries))
				{
					stream.Read(ref geom.mModelMatrix);
					stream.Read(ref geom.mModelColor);
					stream.Read(ref geom.mGeometryID);
					stream.Read(ref geom.mCullMode);
					stream.Read(ref geom.mCastShadow);
					stream.Read(ref geom.mDrawMode);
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
		return (uint)_frames.Count;
	}

	/// <summary>
	/// Draw a frame
	/// </summary>
	public void DrawFrame(uint frameNumber)
	{
		DebugRendererRecorder.Frame frame = _frames[(int)frameNumber];

		foreach (DebugRendererRecorder.LineBlob line in frame.mLines)
			_renderer.DrawLine(line.mFrom, line.mTo, line.mColor);

		foreach (DebugRendererRecorder.TriangleBlob triangle in frame.mTriangles)
			_renderer.DrawTriangle(triangle.mV1, triangle.mV2, triangle.mV3, triangle.mColor, triangle.mCastShadow);

		foreach (DebugRendererRecorder.TextBlob text in frame.mTexts)
			_renderer.DrawText3D(text.mPosition, text.mString, text.mColor, text.mHeight);

		foreach (DebugRendererRecorder.GeometryBlob geom in frame.mGeometries)
		{
			_renderer.DrawGeometry(geom.mModelMatrix, geom.mModelColor, _geometries.find(geom.mGeometryID).GetValue().Item2, geom.mCullMode, geom.mCastShadow, geom.mDrawMode);
		}
	}

	/// <summary>
	/// The debug renderer we're using to do the actual rendering
	/// </summary>
	private DebugRenderer _renderer;

	/// <summary>
	/// Mapping of ID to batch
	/// </summary>
	private UnorderedMap<uint32, RefTargetVirtual> _batches = new UnorderedMap<uint32, RefTargetVirtual>();

	/// <summary>
	/// Mapping of ID to geometry
	/// </summary>
	private UnorderedMap<uint32, DebugRenderer.Geometry> _geometries = new UnorderedMap<uint32, DebugRenderer.Geometry>();

	// using Frame = DebugRendererRecorder::Frame;

	/// <summary>
	/// The list of parsed frames
	/// </summary>
	private List<DebugRendererRecorder.Frame> _frames = new List<DebugRendererRecorder.Frame>();
}
#endif // JPH_DEBUG_RENDERER

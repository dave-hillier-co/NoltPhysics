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
		_batches = new UnorderedMap<uint, RefTargetVirtual>(rhs._batches);
		_geometries = new UnorderedMap<uint, DebugRenderer.Geometry>(rhs._geometries);
		_frames = rhs._frames.ConvertAll(f =>
		{
			DebugRendererRecorder.Frame copy = new DebugRendererRecorder.Frame();
			copy.Lines = new List<DebugRendererRecorder.LineBlob>(f.Lines);
			copy.Triangles = new List<DebugRendererRecorder.TriangleBlob>(f.Triangles);
			copy.Texts = new List<DebugRendererRecorder.TextBlob>(f.Texts);
			copy.Geometries = new List<DebugRendererRecorder.GeometryBlob>(f.Geometries);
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
			DebugRendererRecorder.Command command = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
			stream.Read(ref command);

			if (stream.IsEOF() || stream.IsFailed())
				return;

			if (command == DebugRendererRecorder.Command.CreateBatch)
			{
				uint id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref id);

				uint triangleCount = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref triangleCount);

				DebugRenderer.Triangle[] triangles = new DebugRenderer.Triangle[triangleCount];
				stream.ReadBytes(MemoryMarshal.AsBytes(triangles.AsSpan()));

				_batches.insert((id, _renderer.CreateTriangleBatch(triangles)));
			}
			else if (command == DebugRendererRecorder.Command.CreateBatchIndexed)
			{
				uint id = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref id);

				uint vertexCount = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref vertexCount);

				DebugRenderer.Vertex[] vertices = new DebugRenderer.Vertex[vertexCount];
				stream.ReadBytes(MemoryMarshal.AsBytes(vertices.AsSpan()));

				uint indexCount = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref indexCount);

				unsafe
				{
					uint *indices = (uint *)NativeMemory.Alloc((nuint)(indexCount * (uint)Unsafe.SizeOf<uint>()));
					stream.ReadBytes(new Span<byte>(indices, (int)(indexCount * (uint)Unsafe.SizeOf<uint>())));

					_batches.insert((id, _renderer.CreateTriangleBatch(vertices, new ReadOnlySpan<uint>(indices, (int)indexCount))));

					NativeMemory.Free(indices);
				}
			}
			else if (command == DebugRendererRecorder.Command.CreateGeometry)
			{
				uint geometryId = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref geometryId);

				AABox bounds = new AABox();
				stream.Read(ref bounds.Min);
				stream.Read(ref bounds.Max);

				DebugRenderer.Geometry geometry = new DebugRenderer.Geometry(bounds);
				_geometries[geometryId] = geometry;

				uint numLods = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
				stream.Read(ref numLods);
				for (uint l = 0; l < numLods; ++l)
				{
					DebugRenderer.LOD lod = new DebugRenderer.LOD();
					stream.Read(ref lod.Distance);

					uint batchId = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
					stream.Read(ref batchId);
					lod.TriangleBatch = _batches.find(batchId).GetValue().Item2;

					geometry.LODs.Add(lod);
				}
			}
			else if (command == DebugRendererRecorder.Command.EndFrame)
			{
				_frames.Add(new DebugRendererRecorder.Frame());
				DebugRendererRecorder.Frame frame = _frames[^1];

				// Read all lines
				uint numLines = 0;
				stream.Read(ref numLines);
				frame.Lines.Resize((int)numLines);
				foreach (ref DebugRendererRecorder.LineBlob line in CollectionsMarshal.AsSpan(frame.Lines))
				{
					stream.Read(ref line.From);
					stream.Read(ref line.To);
					stream.Read(ref line.Color);
				}

				// Read all triangles
				uint numTriangles = 0;
				stream.Read(ref numTriangles);
				frame.Triangles.Resize((int)numTriangles);
				foreach (ref DebugRendererRecorder.TriangleBlob triangle in CollectionsMarshal.AsSpan(frame.Triangles))
				{
					stream.Read(ref triangle.V1);
					stream.Read(ref triangle.V2);
					stream.Read(ref triangle.V3);
					stream.Read(ref triangle.Color);
					stream.Read(ref triangle.CastShadow);
				}

				// Read all texts
				uint numTexts = 0;
				stream.Read(ref numTexts);
				frame.Texts.Resize((int)numTexts);
				foreach (ref DebugRendererRecorder.TextBlob text in CollectionsMarshal.AsSpan(frame.Texts))
				{
					stream.Read(ref text.Position);
					stream.Read(ref text.String);
					stream.Read(ref text.Color);
					stream.Read(ref text.Height);
				}

				// Read all geometries
				uint numGeometries = 0;
				stream.Read(ref numGeometries);
				frame.Geometries.Resize((int)numGeometries);
				foreach (ref DebugRendererRecorder.GeometryBlob geom in CollectionsMarshal.AsSpan(frame.Geometries))
				{
					stream.Read(ref geom.ModelMatrix);
					stream.Read(ref geom.ModelColor);
					stream.Read(ref geom.GeometryID);
					stream.Read(ref geom.CullMode);
					stream.Read(ref geom.CastShadow);
					stream.Read(ref geom.DrawMode);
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

		foreach (DebugRendererRecorder.LineBlob line in frame.Lines)
			_renderer.DrawLine(line.From, line.To, line.Color);

		foreach (DebugRendererRecorder.TriangleBlob triangle in frame.Triangles)
			_renderer.DrawTriangle(triangle.V1, triangle.V2, triangle.V3, triangle.Color, triangle.CastShadow);

		foreach (DebugRendererRecorder.TextBlob text in frame.Texts)
			_renderer.DrawText3D(text.Position, text.String, text.Color, text.Height);

		foreach (DebugRendererRecorder.GeometryBlob geom in frame.Geometries)
		{
			_renderer.DrawGeometry(geom.ModelMatrix, geom.ModelColor, _geometries.find(geom.GeometryID).GetValue().Item2, geom.CullMode, geom.CastShadow, geom.DrawMode);
		}
	}

	/// <summary>
	/// The debug renderer we're using to do the actual rendering
	/// </summary>
	private DebugRenderer _renderer;

	/// <summary>
	/// Mapping of ID to batch
	/// </summary>
	private UnorderedMap<uint, RefTargetVirtual> _batches = new UnorderedMap<uint, RefTargetVirtual>();

	/// <summary>
	/// Mapping of ID to geometry
	/// </summary>
	private UnorderedMap<uint, DebugRenderer.Geometry> _geometries = new UnorderedMap<uint, DebugRenderer.Geometry>();

	// using Frame = DebugRendererRecorder::Frame;

	/// <summary>
	/// The list of parsed frames
	/// </summary>
	private List<DebugRendererRecorder.Frame> _frames = new List<DebugRendererRecorder.Frame>();
}
#endif // JPH_DEBUG_RENDERER

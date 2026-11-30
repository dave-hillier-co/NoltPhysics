// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

#if JPH_DEBUG_RENDERER

namespace Nolt;

/// <summary>
/// Implementation of DebugRenderer that records the API invocations to be played back later
/// </summary>
public sealed class DebugRendererRecorder : DebugRenderer
{
	/// <summary>
	/// Constructor
	/// </summary>
	public DebugRendererRecorder(StreamOut stream)
	{
		_stream = stream;
		Initialize();
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override void DrawLine(RVec3Arg from, RVec3Arg to, Color color)
	{
		using var @lock = _mutex.EnterScope();

		_currentFrame.Lines.Add(new LineBlob { From = from, To = to, Color = color });
	}

	public override void DrawTriangle(RVec3Arg v1, RVec3Arg v2, RVec3Arg v3, Color color, CastShadow castShadow)
	{
		using var @lock = _mutex.EnterScope();

		_currentFrame.Triangles.Add(new TriangleBlob { V1 = v1, V2 = v2, V3 = v3, Color = color, CastShadow = castShadow });
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> triangles)
	{
		if (triangles.Length == 0)
			return new BatchImpl(0);

		using var @lock = _mutex.EnterScope();

		_stream.Write(Command.CreateBatch);

		uint batchId = _nextBatchID++;
		JPH.Assert(batchId != 0);
		_stream.Write(batchId);
		_stream.Write((uint)triangles.Length);
		_stream.WriteBytes(MemoryMarshal.AsBytes(triangles));

		return new BatchImpl(batchId);
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> vertices, ReadOnlySpan<uint> indices)
	{
		if (vertices.Length == 0 || indices.Length == 0)
			return new BatchImpl(0);

		using var @lock = _mutex.EnterScope();

		_stream.Write(Command.CreateBatchIndexed);

		uint batchId = _nextBatchID++;
		JPH.Assert(batchId != 0);
		_stream.Write(batchId);
		_stream.Write((uint)vertices.Length);
		_stream.WriteBytes(MemoryMarshal.AsBytes(vertices));
		_stream.Write((uint)indices.Length);
		_stream.WriteBytes(MemoryMarshal.AsBytes(indices));

		return new BatchImpl(batchId);
	}

	public override void DrawGeometry(RMat44Arg modelMatrix, in AABox worldSpaceBounds, float lodScaleSq, Color modelColor, Geometry geometry, CullMode cullMode, CastShadow castShadow, DrawMode drawMode)
	{
		using var @lock = _mutex.EnterScope();

		// See if this geometry was used before
		ref uint geometryId = ref CollectionsMarshal.GetValueRefOrAddDefault(_geometries, geometry, out _);
		if (geometryId == 0)
		{
			_stream.Write(Command.CreateGeometry);

			// Create a new ID
			geometryId = _nextGeometryID++;
			JPH.Assert(geometryId != 0);
			_stream.Write(geometryId);

			// Save bounds
			_stream.Write(geometry.Bounds.Min);
			_stream.Write(geometry.Bounds.Max);

			// Save the LODs
			_stream.Write((uint)geometry.LODs.Count);
			foreach (LOD lod in geometry.LODs)
			{
				_stream.Write(lod.Distance);
				_stream.Write(((BatchImpl)lod.TriangleBatch).ID);
			}
		}

		_currentFrame.Geometries.Add(new GeometryBlob { ModelMatrix = modelMatrix, ModelColor = modelColor, GeometryID = geometryId, CullMode = cullMode, CastShadow = castShadow, DrawMode = drawMode });
	}

	public override void DrawText3D(RVec3Arg position, string inString, Color color, float height)
	{
		using var @lock = _mutex.EnterScope();

		_currentFrame.Texts.Add(new TextBlob(position, inString, color, height));
	}

	/// <summary>
	/// Mark the end of a frame
	/// </summary>
	public void EndFrame()
	{
		using var @lock = _mutex.EnterScope();

		_stream.Write(Command.EndFrame);

		// Write all lines
		_stream.Write((uint)_currentFrame.Lines.Count);
		foreach (LineBlob line in _currentFrame.Lines)
		{
			_stream.Write(line.From);
			_stream.Write(line.To);
			_stream.Write(line.Color);
		}
		_currentFrame.Lines.Clear();

		// Write all triangles
		_stream.Write((uint)_currentFrame.Triangles.Count);
		foreach (TriangleBlob triangle in _currentFrame.Triangles)
		{
			_stream.Write(triangle.V1);
			_stream.Write(triangle.V2);
			_stream.Write(triangle.V3);
			_stream.Write(triangle.Color);
			_stream.Write(triangle.CastShadow);
		}
		_currentFrame.Triangles.Clear();

		// Write all texts
		_stream.Write((uint)_currentFrame.Texts.Count);
		foreach (TextBlob text in _currentFrame.Texts)
		{
			_stream.Write(text.Position);
			_stream.Write(text.String);
			_stream.Write(text.Color);
			_stream.Write(text.Height);
		}
		_currentFrame.Texts.Clear();

		// Write all geometries
		_stream.Write((uint)_currentFrame.Geometries.Count);
		foreach (GeometryBlob geom in _currentFrame.Geometries)
		{
			_stream.Write(geom.ModelMatrix);
			_stream.Write(geom.ModelColor);
			_stream.Write(geom.GeometryID);
			_stream.Write(geom.CullMode);
			_stream.Write(geom.CastShadow);
			_stream.Write(geom.DrawMode);
		}
		_currentFrame.Geometries.Clear();
	}

	/// <summary>
	/// Control commands written into the stream
	/// </summary>
	public enum Command : byte
	{
		CreateBatch,
		CreateBatchIndexed,
		CreateGeometry,
		EndFrame
	}

	/// <summary>
	/// Holds a single line segment
	/// </summary>
	public struct LineBlob
	{
		public RVec3 From;
		public RVec3 To;
		public Color Color;
	}

	/// <summary>
	/// Holds a single triangle
	/// </summary>
	public struct TriangleBlob
	{
		public RVec3 V1;
		public RVec3 V2;
		public RVec3 V3;
		public Color Color;
		public CastShadow CastShadow;
	}

	/// <summary>
	/// Holds a single text entry
	/// </summary>
	public struct TextBlob
	{
		public TextBlob(RVec3Arg position, string inString, Color color, float height)
		{
			Position = position;
			String = inString;
			Color = color;
			Height = height;
		}

		public RVec3 Position;
		public string String;
		public Color Color;
		public float Height;
	}

	/// <summary>
	/// Holds a single geometry draw call
	/// </summary>
	public struct GeometryBlob
	{
		public RMat44 ModelMatrix;
		public Color ModelColor;
		public uint GeometryID;
		public CullMode CullMode;
		public CastShadow CastShadow;
		public DrawMode DrawMode;
	}

	/// <summary>
	/// All information for a single frame
	/// </summary>
	public class Frame
	{
		public List<LineBlob> Lines = new List<LineBlob>();
		public List<TriangleBlob> Triangles = new List<TriangleBlob>();
		public List<TextBlob> Texts = new List<TextBlob>();
		public List<GeometryBlob> Geometries = new List<GeometryBlob>();
	}

	/// <summary>
	/// Implementation specific batch object
	/// </summary>
	private class BatchImpl : RefTargetVirtual
	{
		public BatchImpl(uint id)
		{
			ID = id;
		}

		public uint ID;
	}

	/// <summary>
	/// Lock that prevents concurrent access to the internal structures
	/// </summary>
	private Lock _mutex = new Lock();

	/// <summary>
	/// Stream that recorded data will be sent to
	/// </summary>
	private StreamOut _stream;

	/// <summary>
	/// Next available ID
	/// </summary>
	private uint _nextBatchID = 1;
	private uint _nextGeometryID = 1;

	/// <summary>
	/// Cached geometries and their IDs
	/// </summary>
	private Dictionary<Geometry, uint> _geometries = new Dictionary<Geometry, uint>();

	/// <summary>
	/// Data that is being accumulated for the current frame
	/// </summary>
	private Frame _currentFrame = new Frame();
}

#endif // JPH_DEBUG_RENDERER

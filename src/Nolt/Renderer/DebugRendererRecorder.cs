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
	public override void DrawLine(RVec3Arg from, RVec3Arg to, ColorArg color)
	{
		using var @lock = _mutex.EnterScope();

		_currentFrame.mLines.Add(new LineBlob { mFrom = from, mTo = to, mColor = color });
	}

	public override void DrawTriangle(RVec3Arg v1, RVec3Arg v2, RVec3Arg v3, ColorArg color, ECastShadow castShadow)
	{
		using var @lock = _mutex.EnterScope();

		_currentFrame.mTriangles.Add(new TriangleBlob { mV1 = v1, mV2 = v2, mV3 = v3, mColor = color, mCastShadow = castShadow });
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> triangles)
	{
		if (triangles.Length == 0)
			return new BatchImpl(0);

		using var @lock = _mutex.EnterScope();

		_stream.Write(ECommand.CreateBatch);

		uint32 batchId = _nextBatchID++;
		JPH.Assert(batchId != 0);
		_stream.Write(batchId);
		_stream.Write((uint32)triangles.Length);
		_stream.WriteBytes(MemoryMarshal.AsBytes(triangles));

		return new BatchImpl(batchId);
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> vertices, ReadOnlySpan<uint32> indices)
	{
		if (vertices.Length == 0 || indices.Length == 0)
			return new BatchImpl(0);

		using var @lock = _mutex.EnterScope();

		_stream.Write(ECommand.CreateBatchIndexed);

		uint32 batchId = _nextBatchID++;
		JPH.Assert(batchId != 0);
		_stream.Write(batchId);
		_stream.Write((uint32)vertices.Length);
		_stream.WriteBytes(MemoryMarshal.AsBytes(vertices));
		_stream.Write((uint32)indices.Length);
		_stream.WriteBytes(MemoryMarshal.AsBytes(indices));

		return new BatchImpl(batchId);
	}

	public override void DrawGeometry(RMat44Arg modelMatrix, in AABox worldSpaceBounds, float lodScaleSq, ColorArg modelColor, Geometry geometry, ECullMode cullMode, ECastShadow castShadow, EDrawMode drawMode)
	{
		using var @lock = _mutex.EnterScope();

		// See if this geometry was used before
		ref uint32 geometryId = ref CollectionsMarshal.GetValueRefOrAddDefault(_geometries, geometry, out _);
		if (geometryId == 0)
		{
			_stream.Write(ECommand.CreateGeometry);

			// Create a new ID
			geometryId = _nextGeometryID++;
			JPH.Assert(geometryId != 0);
			_stream.Write(geometryId);

			// Save bounds
			_stream.Write(geometry.mBounds.mMin);
			_stream.Write(geometry.mBounds.mMax);

			// Save the LODs
			_stream.Write((uint32)geometry.mLODs.Count);
			foreach (LOD lod in geometry.mLODs)
			{
				_stream.Write(lod.mDistance);
				_stream.Write(((BatchImpl)lod.mTriangleBatch).mID);
			}
		}

		_currentFrame.mGeometries.Add(new GeometryBlob { mModelMatrix = modelMatrix, mModelColor = modelColor, mGeometryID = geometryId, mCullMode = cullMode, mCastShadow = castShadow, mDrawMode = drawMode });
	}

	public override void DrawText3D(RVec3Arg position, string inString, ColorArg color, float height)
	{
		using var @lock = _mutex.EnterScope();

		_currentFrame.mTexts.Add(new TextBlob(position, inString, color, height));
	}

	/// <summary>
	/// Mark the end of a frame
	/// </summary>
	public void EndFrame()
	{
		using var @lock = _mutex.EnterScope();

		_stream.Write(ECommand.EndFrame);

		// Write all lines
		_stream.Write((uint32)_currentFrame.mLines.Count);
		foreach (LineBlob line in _currentFrame.mLines)
		{
			_stream.Write(line.mFrom);
			_stream.Write(line.mTo);
			_stream.Write(line.mColor);
		}
		_currentFrame.mLines.Clear();

		// Write all triangles
		_stream.Write((uint32)_currentFrame.mTriangles.Count);
		foreach (TriangleBlob triangle in _currentFrame.mTriangles)
		{
			_stream.Write(triangle.mV1);
			_stream.Write(triangle.mV2);
			_stream.Write(triangle.mV3);
			_stream.Write(triangle.mColor);
			_stream.Write(triangle.mCastShadow);
		}
		_currentFrame.mTriangles.Clear();

		// Write all texts
		_stream.Write((uint32)_currentFrame.mTexts.Count);
		foreach (TextBlob text in _currentFrame.mTexts)
		{
			_stream.Write(text.mPosition);
			_stream.Write(text.mString);
			_stream.Write(text.mColor);
			_stream.Write(text.mHeight);
		}
		_currentFrame.mTexts.Clear();

		// Write all geometries
		_stream.Write((uint32)_currentFrame.mGeometries.Count);
		foreach (GeometryBlob geom in _currentFrame.mGeometries)
		{
			_stream.Write(geom.mModelMatrix);
			_stream.Write(geom.mModelColor);
			_stream.Write(geom.mGeometryID);
			_stream.Write(geom.mCullMode);
			_stream.Write(geom.mCastShadow);
			_stream.Write(geom.mDrawMode);
		}
		_currentFrame.mGeometries.Clear();
	}

	/// <summary>
	/// Control commands written into the stream
	/// </summary>
	public enum ECommand : uint8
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
		public RVec3 mFrom;
		public RVec3 mTo;
		public Color mColor;
	}

	/// <summary>
	/// Holds a single triangle
	/// </summary>
	public struct TriangleBlob
	{
		public RVec3 mV1;
		public RVec3 mV2;
		public RVec3 mV3;
		public Color mColor;
		public ECastShadow mCastShadow;
	}

	/// <summary>
	/// Holds a single text entry
	/// </summary>
	public struct TextBlob
	{
		public TextBlob(RVec3Arg position, string inString, ColorArg color, float height)
		{
			mPosition = position;
			mString = inString;
			mColor = color;
			mHeight = height;
		}

		public RVec3 mPosition;
		public string mString;
		public Color mColor;
		public float mHeight;
	}

	/// <summary>
	/// Holds a single geometry draw call
	/// </summary>
	public struct GeometryBlob
	{
		public RMat44 mModelMatrix;
		public Color mModelColor;
		public uint32 mGeometryID;
		public ECullMode mCullMode;
		public ECastShadow mCastShadow;
		public EDrawMode mDrawMode;
	}

	/// <summary>
	/// All information for a single frame
	/// </summary>
	public class Frame
	{
		public List<LineBlob> mLines = new List<LineBlob>();
		public List<TriangleBlob> mTriangles = new List<TriangleBlob>();
		public List<TextBlob> mTexts = new List<TextBlob>();
		public List<GeometryBlob> mGeometries = new List<GeometryBlob>();
	}

	/// <summary>
	/// Implementation specific batch object
	/// </summary>
	private class BatchImpl : RefTargetVirtual
	{
		public BatchImpl(uint32 id)
		{
			mID = id;
		}

		public uint32 mID;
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
	private uint32 _nextBatchID = 1;
	private uint32 _nextGeometryID = 1;

	/// <summary>
	/// Cached geometries and their IDs
	/// </summary>
	private Dictionary<Geometry, uint32> _geometries = new Dictionary<Geometry, uint32>();

	/// <summary>
	/// Data that is being accumulated for the current frame
	/// </summary>
	private Frame _currentFrame = new Frame();
}

#endif // JPH_DEBUG_RENDERER

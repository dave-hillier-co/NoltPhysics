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
		mStream = stream;
		Initialize();
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override void DrawLine(RVec3Arg from, RVec3Arg to, ColorArg color)
	{
		using var @lock = mMutex.EnterScope();

		mCurrentFrame.mLines.Add(new LineBlob { mFrom = from, mTo = to, mColor = color });
	}

	public override void DrawTriangle(RVec3Arg v1, RVec3Arg v2, RVec3Arg v3, ColorArg color, ECastShadow castShadow)
	{
		using var @lock = mMutex.EnterScope();

		mCurrentFrame.mTriangles.Add(new TriangleBlob { mV1 = v1, mV2 = v2, mV3 = v3, mColor = color, mCastShadow = castShadow });
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> triangles)
	{
		if (triangles.Length == 0)
			return new BatchImpl(0);

		using var @lock = mMutex.EnterScope();

		mStream.Write(ECommand.CreateBatch);

		uint32 batch_id = mNextBatchID++;
		JPH.Assert(batch_id != 0);
		mStream.Write(batch_id);
		mStream.Write((uint32)triangles.Length);
		mStream.WriteBytes(MemoryMarshal.AsBytes(triangles));

		return new BatchImpl(batch_id);
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> vertices, ReadOnlySpan<uint32> indices)
	{
		if (vertices.Length == 0 || indices.Length == 0)
			return new BatchImpl(0);

		using var @lock = mMutex.EnterScope();

		mStream.Write(ECommand.CreateBatchIndexed);

		uint32 batch_id = mNextBatchID++;
		JPH.Assert(batch_id != 0);
		mStream.Write(batch_id);
		mStream.Write((uint32)vertices.Length);
		mStream.WriteBytes(MemoryMarshal.AsBytes(vertices));
		mStream.Write((uint32)indices.Length);
		mStream.WriteBytes(MemoryMarshal.AsBytes(indices));

		return new BatchImpl(batch_id);
	}

	public override void DrawGeometry(RMat44Arg modelMatrix, in AABox worldSpaceBounds, float lodScaleSq, ColorArg modelColor, Geometry geometry, ECullMode cullMode, ECastShadow castShadow, EDrawMode drawMode)
	{
		using var @lock = mMutex.EnterScope();

		// See if this geometry was used before
		ref uint32 geometry_id = ref CollectionsMarshal.GetValueRefOrAddDefault(mGeometries, geometry, out _);
		if (geometry_id == 0)
		{
			mStream.Write(ECommand.CreateGeometry);

			// Create a new ID
			geometry_id = mNextGeometryID++;
			JPH.Assert(geometry_id != 0);
			mStream.Write(geometry_id);

			// Save bounds
			mStream.Write(geometry.mBounds.mMin);
			mStream.Write(geometry.mBounds.mMax);

			// Save the LODs
			mStream.Write((uint32)geometry.mLODs.Count);
			foreach (LOD lod in geometry.mLODs)
			{
				mStream.Write(lod.mDistance);
				mStream.Write(((BatchImpl)lod.mTriangleBatch).mID);
			}
		}

		mCurrentFrame.mGeometries.Add(new GeometryBlob { mModelMatrix = modelMatrix, mModelColor = modelColor, mGeometryID = geometry_id, mCullMode = cullMode, mCastShadow = castShadow, mDrawMode = drawMode });
	}

	public override void DrawText3D(RVec3Arg position, string inString, ColorArg color, float height)
	{
		using var @lock = mMutex.EnterScope();

		mCurrentFrame.mTexts.Add(new TextBlob(position, inString, color, height));
	}

	/// <summary>
	/// Mark the end of a frame
	/// </summary>
	public void EndFrame()
	{
		using var @lock = mMutex.EnterScope();

		mStream.Write(ECommand.EndFrame);

		// Write all lines
		mStream.Write((uint32)mCurrentFrame.mLines.Count);
		foreach (LineBlob line in mCurrentFrame.mLines)
		{
			mStream.Write(line.mFrom);
			mStream.Write(line.mTo);
			mStream.Write(line.mColor);
		}
		mCurrentFrame.mLines.Clear();

		// Write all triangles
		mStream.Write((uint32)mCurrentFrame.mTriangles.Count);
		foreach (TriangleBlob triangle in mCurrentFrame.mTriangles)
		{
			mStream.Write(triangle.mV1);
			mStream.Write(triangle.mV2);
			mStream.Write(triangle.mV3);
			mStream.Write(triangle.mColor);
			mStream.Write(triangle.mCastShadow);
		}
		mCurrentFrame.mTriangles.Clear();

		// Write all texts
		mStream.Write((uint32)mCurrentFrame.mTexts.Count);
		foreach (TextBlob text in mCurrentFrame.mTexts)
		{
			mStream.Write(text.mPosition);
			mStream.Write(text.mString);
			mStream.Write(text.mColor);
			mStream.Write(text.mHeight);
		}
		mCurrentFrame.mTexts.Clear();

		// Write all geometries
		mStream.Write((uint32)mCurrentFrame.mGeometries.Count);
		foreach (GeometryBlob geom in mCurrentFrame.mGeometries)
		{
			mStream.Write(geom.mModelMatrix);
			mStream.Write(geom.mModelColor);
			mStream.Write(geom.mGeometryID);
			mStream.Write(geom.mCullMode);
			mStream.Write(geom.mCastShadow);
			mStream.Write(geom.mDrawMode);
		}
		mCurrentFrame.mGeometries.Clear();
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
	private Lock mMutex = new Lock();

	/// <summary>
	/// Stream that recorded data will be sent to
	/// </summary>
	private StreamOut mStream;

	/// <summary>
	/// Next available ID
	/// </summary>
	private uint32 mNextBatchID = 1;
	private uint32 mNextGeometryID = 1;

	/// <summary>
	/// Cached geometries and their IDs
	/// </summary>
	private Dictionary<Geometry, uint32> mGeometries = new Dictionary<Geometry, uint32>();

	/// <summary>
	/// Data that is being accumulated for the current frame
	/// </summary>
	private Frame mCurrentFrame = new Frame();
}

#endif // JPH_DEBUG_RENDERER

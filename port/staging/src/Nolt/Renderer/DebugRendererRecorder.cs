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
	public DebugRendererRecorder(StreamOut inStream)
	{
		mStream = inStream;
		Initialize();
	}

	/// <summary>
	/// Implementation of DebugRenderer interface
	/// </summary>
	public override void DrawLine(RVec3Arg inFrom, RVec3Arg inTo, ColorArg inColor)
	{
		using var @lock = mMutex.EnterScope();

		mCurrentFrame.mLines.Add(new LineBlob { mFrom = inFrom, mTo = inTo, mColor = inColor });
	}

	public override void DrawTriangle(RVec3Arg inV1, RVec3Arg inV2, RVec3Arg inV3, ColorArg inColor, ECastShadow inCastShadow)
	{
		using var @lock = mMutex.EnterScope();

		mCurrentFrame.mTriangles.Add(new TriangleBlob { mV1 = inV1, mV2 = inV2, mV3 = inV3, mColor = inColor, mCastShadow = inCastShadow });
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Triangle> inTriangles)
	{
		if (inTriangles.Length == 0)
			return new BatchImpl(0);

		using var @lock = mMutex.EnterScope();

		mStream.Write(ECommand.CreateBatch);

		uint32 batch_id = mNextBatchID++;
		JPH.Assert(batch_id != 0);
		mStream.Write(batch_id);
		mStream.Write((uint32)inTriangles.Length);
		mStream.WriteBytes(MemoryMarshal.AsBytes(inTriangles));

		return new BatchImpl(batch_id);
	}

	public override RefTargetVirtual CreateTriangleBatch(ReadOnlySpan<Vertex> inVertices, ReadOnlySpan<uint32> inIndices)
	{
		if (inVertices.Length == 0 || inIndices.Length == 0)
			return new BatchImpl(0);

		using var @lock = mMutex.EnterScope();

		mStream.Write(ECommand.CreateBatchIndexed);

		uint32 batch_id = mNextBatchID++;
		JPH.Assert(batch_id != 0);
		mStream.Write(batch_id);
		mStream.Write((uint32)inVertices.Length);
		mStream.WriteBytes(MemoryMarshal.AsBytes(inVertices));
		mStream.Write((uint32)inIndices.Length);
		mStream.WriteBytes(MemoryMarshal.AsBytes(inIndices));

		return new BatchImpl(batch_id);
	}

	public override void DrawGeometry(RMat44Arg inModelMatrix, in AABox inWorldSpaceBounds, float inLODScaleSq, ColorArg inModelColor, GeometryRef inGeometry, ECullMode inCullMode, ECastShadow inCastShadow, EDrawMode inDrawMode)
	{
		using var @lock = mMutex.EnterScope();

		// See if this geometry was used before
		ref uint32 geometry_id = ref CollectionsMarshal.GetValueRefOrAddDefault(mGeometries, inGeometry, out _);
		if (geometry_id == 0)
		{
			mStream.Write(ECommand.CreateGeometry);

			// Create a new ID
			geometry_id = mNextGeometryID++;
			JPH.Assert(geometry_id != 0);
			mStream.Write(geometry_id);

			// Save bounds
			mStream.Write(inGeometry.mBounds.mMin);
			mStream.Write(inGeometry.mBounds.mMax);

			// Save the LODs
			mStream.Write((uint32)inGeometry.mLODs.Count);
			foreach (LOD lod in inGeometry.mLODs)
			{
				mStream.Write(lod.mDistance);
				mStream.Write(((BatchImpl)lod.mTriangleBatch).mID);
			}
		}

		mCurrentFrame.mGeometries.Add(new GeometryBlob { mModelMatrix = inModelMatrix, mModelColor = inModelColor, mGeometryID = geometry_id, mCullMode = inCullMode, mCastShadow = inCastShadow, mDrawMode = inDrawMode });
	}

	public override void DrawText3D(RVec3Arg inPosition, string inString, ColorArg inColor, float inHeight)
	{
		using var @lock = mMutex.EnterScope();

		mCurrentFrame.mTexts.Add(new TextBlob(inPosition, inString, inColor, inHeight));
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
		public TextBlob(RVec3Arg inPosition, string inString, ColorArg inColor, float inHeight)
		{
			mPosition = inPosition;
			mString = inString;
			mColor = inColor;
			mHeight = inHeight;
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
		public BatchImpl(uint32 inID)
		{
			mID = inID;
		}

		// PORT-TODO(memory): RefTargetVirtual reference counting has no C# counterpart; the garbage collector owns the batch
		public override void AddRef()
		{
			Interlocked.Add(ref mRefCount, 1);
		}

		// PORT-TODO(memory): RefTargetVirtual reference counting has no C# counterpart; the garbage collector owns the batch
		public override void Release()
		{
			if (Interlocked.Add(ref mRefCount, uint.MaxValue) == 0)
			{
				// delete this
			}
		}

		public uint32 mRefCount = 0;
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
	private Dictionary<GeometryRef, uint32> mGeometries = new Dictionary<GeometryRef, uint32>();

	/// <summary>
	/// Data that is being accumulated for the current frame
	/// </summary>
	private Frame mCurrentFrame = new Frame();
}

#endif // JPH_DEBUG_RENDERER

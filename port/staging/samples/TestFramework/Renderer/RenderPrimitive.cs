// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Simple wrapper around vertex and index buffers
/// </summary>
public abstract class RenderPrimitive : RefTargetVirtual
{
	// Destructor

	/// <summary>
	/// Erase all primitive data
	/// </summary>
	public void Clear()
	{
		ReleaseVertexBuffer();
		ReleaseIndexBuffer();
	}

	/// <summary>
	/// Check if this primitive contains any data
	/// </summary>
	public bool IsEmpty()
	{
		return mNumVtx == 0 && mNumIdx == 0;
	}

	/// <summary>
	/// Vertex buffer management functions
	/// </summary>
	public virtual void CreateVertexBuffer(int inNumVtx, int inVtxSize, ReadOnlySpan<byte> inData = default)
	{
		ReleaseVertexBuffer();

		mNumVtx = inNumVtx;
		mNumVtxToDraw = inNumVtx;
		mVtxSize = inVtxSize;
	}

	public virtual void ReleaseVertexBuffer()
	{
		mNumVtx = 0;
		mNumVtxToDraw = 0;
		mVtxSize = 0;
	}

	// PORT-TODO(type): void * with no byte count; the source returns the mapped vertex data, whose size is mNumVtx * mVtxSize and is not in the signature
	public abstract Span<byte> LockVertexBuffer();

	public abstract void UnlockVertexBuffer();

	public int GetNumVtx()
	{
		return mNumVtx;
	}

	public int GetNumVtxToDraw()
	{
		return mNumVtxToDraw;
	}

	public void SetNumVtxToDraw(int inUsed)
	{
		mNumVtxToDraw = inUsed;
	}

	/// <summary>
	/// Index buffer management functions
	/// </summary>
	// PORT-TODO(type): const uint32 *inData follows its count inNumIdx; the pointer rule covers only a count parameter after the pointer, so the count is kept
	public virtual void CreateIndexBuffer(int inNumIdx, ReadOnlySpan<uint32> inData = default)
	{
		ReleaseIndexBuffer();

		mNumIdx = inNumIdx;
		mNumIdxToDraw = inNumIdx;
	}

	public virtual void ReleaseIndexBuffer()
	{
		mNumIdx = 0;
		mNumIdxToDraw = 0;
	}

	// PORT-TODO(type): uint32 * with no count; the source returns the mapped index data, whose length is mNumIdx and is not in the signature
	public abstract Span<uint32> LockIndexBuffer();

	public abstract void UnlockIndexBuffer();

	public int GetNumIdx()
	{
		return mNumIdx;
	}

	public int GetNumIdxToDraw()
	{
		return mNumIdxToDraw;
	}

	public void SetNumIdxToDraw(int inUsed)
	{
		mNumIdxToDraw = inUsed;
	}

	/// <summary>
	/// Draw the primitive
	/// </summary>
	public abstract void Draw();

	// Implement RefTargetVirtual, so we can conveniently use this class as DebugRenderer::Batch

	protected int mNumVtx = 0;
	protected int mNumVtxToDraw = 0;
	protected int mVtxSize = 0;

	protected int mNumIdx = 0;
	protected int mNumIdxToDraw = 0;
}

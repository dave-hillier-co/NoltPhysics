// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Vulkan implementation of a render primitive
/// </summary>
public class RenderPrimitiveVK : RenderPrimitive, IGPUResource
{
	/// <summary>
	/// Constructor
	/// </summary>
	public RenderPrimitiveVK(RendererVK inRenderer)
	{
		mRenderer = inRenderer;
	}

	~RenderPrimitiveVK()
	{
		mRenderer.EnqueueRelease(this);
	}

	public void ReleaseGPU()
	{
		Clear();
	}

	/// <summary>
	/// Vertex buffer management functions
	/// </summary>
	public override unsafe void CreateVertexBuffer(int inNumVtx, int inVtxSize, void* inData = null)
	{
		base.CreateVertexBuffer(inNumVtx, inVtxSize, inData);

		VkDeviceSize size = (VkDeviceSize)inNumVtx * (VkDeviceSize)inVtxSize;
		if (inData != null)
		{
			mRenderer.CreateDeviceLocalBuffer(inData, size, VkBufferUsageFlags.BufferUsageVertexBufferBit, mVertexBuffer);
			mVertexBufferDeviceLocal = true;
		}
		else
			mRenderer.CreateBuffer(size, VkBufferUsageFlags.BufferUsageVertexBufferBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit, mVertexBuffer);
	}

	public override void ReleaseVertexBuffer()
	{
		mRenderer.FreeBufferDelayed(mVertexBuffer);
		mVertexBufferDeviceLocal = false;

		base.ReleaseVertexBuffer();
	}

	public override unsafe void* LockVertexBuffer()
	{
		JPH.Assert(!mVertexBufferDeviceLocal);

		return mRenderer.MapBuffer(mVertexBuffer);
	}

	public override void UnlockVertexBuffer()
	{
		mRenderer.UnmapBuffer(mVertexBuffer);
	}

	/// <summary>
	/// Index buffer management functions
	/// </summary>
	public override unsafe void CreateIndexBuffer(int inNumIdx, uint* inData = null)
	{
		base.CreateIndexBuffer(inNumIdx, inData);

		VkDeviceSize size = (VkDeviceSize)inNumIdx * 4;
		if (inData != null)
		{
			mRenderer.CreateDeviceLocalBuffer(inData, size, VkBufferUsageFlags.BufferUsageIndexBufferBit, mIndexBuffer);
			mIndexBufferDeviceLocal = true;
		}
		else
			mRenderer.CreateBuffer(size, VkBufferUsageFlags.BufferUsageIndexBufferBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit, mIndexBuffer);
	}

	public override void ReleaseIndexBuffer()
	{
		mRenderer.FreeBufferDelayed(mIndexBuffer);
		mIndexBufferDeviceLocal = false;

		base.ReleaseIndexBuffer();
	}

	public override unsafe uint* LockIndexBuffer()
	{
		JPH.Assert(!mIndexBufferDeviceLocal);

		return (uint*)mRenderer.MapBuffer(mIndexBuffer);
	}

	public override void UnlockIndexBuffer()
	{
		mRenderer.UnmapBuffer(mIndexBuffer);
	}

	/// <summary>
	/// Draw the primitive
	/// </summary>
	public override unsafe void Draw()
	{
		VkCommandBuffer command_buffer = mRenderer.GetCommandBuffer();

		VkBuffer* vertex_buffers = stackalloc VkBuffer[] { mVertexBuffer.mBuffer };
		VkDeviceSize* offsets = stackalloc VkDeviceSize[] { 0 };
		mRenderer.mVk.CmdBindVertexBuffers(command_buffer, 0, 1, vertex_buffers, offsets);

		if (mIndexBuffer.mBuffer.Handle == 0)
		{
			mRenderer.mVk.CmdDraw(command_buffer, (uint)mNumVtxToDraw, 1, 0, 0);
		}
		else
		{
			mRenderer.mVk.CmdBindIndexBuffer(command_buffer, mIndexBuffer.mBuffer, 0, VkIndexType.Uint32);

			mRenderer.mVk.CmdDrawIndexed(command_buffer, (uint)mNumIdxToDraw, 1, 0, 0, 0);
		}
	}

	internal RendererVK mRenderer;

	internal BufferVK mVertexBuffer = new BufferVK();
	internal bool mVertexBufferDeviceLocal = false;

	internal BufferVK mIndexBuffer = new BufferVK();
	internal bool mIndexBufferDeviceLocal = false;
}

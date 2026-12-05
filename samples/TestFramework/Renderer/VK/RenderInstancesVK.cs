// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class RenderPrimitive;

/// <summary>
/// Vulkan implementation of a render instances object
/// </summary>
public class RenderInstancesVK : RenderInstances, IGPUResource
{
	/// <summary>
	/// Constructor
	/// </summary>
	public RenderInstancesVK(RendererVK inRenderer)
	{
		mRenderer = inRenderer;
	}

	public void ReleaseGPU()
	{
		Clear();
	}

	~RenderInstancesVK()
	{
		mRenderer.EnqueueRelease(this);
	}

	/// <summary>
	/// Erase all instance data
	/// </summary>
	public override void Clear()
	{
		mRenderer.FreeBufferDelayed(mInstancesBuffer);
	}

	/// <summary>
	/// Instance buffer management functions
	/// </summary>
	public override void CreateBuffer(int inNumInstances, int inInstanceSize)
	{
		Clear();

		mRenderer.CreateBuffer((VkDeviceSize)inNumInstances * (VkDeviceSize)inInstanceSize, VkBufferUsageFlags.BufferUsageVertexBufferBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit, out mInstancesBuffer);
	}

	public override unsafe object Lock()
	{
		return System.Reflection.Pointer.Box(mRenderer.MapBuffer(ref mInstancesBuffer), typeof(void*));
	}

	public override void Unlock()
	{
		mRenderer.UnmapBuffer(ref mInstancesBuffer);
	}

	/// <summary>
	/// Draw the instances when context has been set by Renderer::BindShader
	/// </summary>
	public override unsafe void Draw(RenderPrimitive inPrimitive, int inStartInstance, int inNumInstances)
	{
		if (inNumInstances <= 0)
			return;

		VkCommandBuffer command_buffer = mRenderer.GetCommandBuffer();
		RenderPrimitiveVK primitive = (RenderPrimitiveVK)inPrimitive;

		VkBuffer* buffers = stackalloc VkBuffer[] { primitive.mVertexBuffer.mBuffer, mInstancesBuffer.mBuffer };
		VkDeviceSize* offsets = stackalloc VkDeviceSize[] { 0, 0 };
		mRenderer.mVk.CmdBindVertexBuffers(command_buffer, 0, 2, buffers, offsets);

		if (primitive.mIndexBuffer.mBuffer.Handle == 0)
		{
			mRenderer.mVk.CmdDraw(command_buffer, (uint)primitive.GetNumVtxToDraw(), (uint)inNumInstances, 0, (uint)inStartInstance);
		}
		else
		{
			mRenderer.mVk.CmdBindIndexBuffer(command_buffer, primitive.mIndexBuffer.mBuffer, 0, VkIndexType.Uint32);

			mRenderer.mVk.CmdDrawIndexed(command_buffer, (uint)primitive.GetNumIdxToDraw(), (uint)inNumInstances, 0, 0, (uint)inStartInstance);
		}
	}

	private RendererVK mRenderer;

	private BufferVK mInstancesBuffer = new BufferVK();
}

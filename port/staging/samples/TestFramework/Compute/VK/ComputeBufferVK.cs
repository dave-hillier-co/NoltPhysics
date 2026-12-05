// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class ComputeSystemVK;

/// <summary>
/// Buffer that can be read from / written to by a compute shader
/// </summary>
public sealed class ComputeBufferVK : ComputeBuffer, IGPUResource
{
	/// <summary>
	/// Constructor
	/// </summary>
	public ComputeBufferVK(ComputeSystemVK inComputeSystem, EType inType, uint64 inSize, uint inStride) : base(inType, inSize, inStride)
	{
		mComputeSystem = inComputeSystem;
	}

	// PORT-TODO(destructor): the finalizer must hand this object to the renderer's delayed release (mRenderer.EnqueueRelease); this unit has no renderer field, only mComputeSystem
	~ComputeBufferVK()
	{
		mRenderer.EnqueueRelease(this);
	}

	public void ReleaseGPU()
	{
		mComputeSystem.FreeBuffer(mBufferGPU);
		mComputeSystem.FreeBuffer(mBufferCPU);
	}

	public unsafe bool Initialize(void* inData)
	{
		VkDeviceSize buffer_size = (VkDeviceSize)(mSize * mStride);

		switch (mType)
		{
		case EType.Buffer:
			JPH.Assert(inData != null);
			goto case EType.UploadBuffer;

		case EType.UploadBuffer:
		case EType.RWBuffer:
			if (!mComputeSystem.CreateBuffer(buffer_size, VkBufferUsageFlags.BufferUsageTransferSrcBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit | VkMemoryPropertyFlags.MemoryPropertyHostCachedBit, mBufferCPU))
				return false;
			if (!mComputeSystem.CreateBuffer(buffer_size, VkBufferUsageFlags.BufferUsageStorageBufferBit | VkBufferUsageFlags.BufferUsageTransferSrcBit | VkBufferUsageFlags.BufferUsageTransferDstBit, VkMemoryPropertyFlags.MemoryPropertyDeviceLocalBit, mBufferGPU))
				return false;
			if (inData != null)
			{
				void* data = mComputeSystem.MapBuffer(mBufferCPU);
				// PORT-TODO(memory): memcpy from a raw mapped pointer into a raw mapped pointer has no span form
				memcpy(data, inData, (size_t)buffer_size);
				mComputeSystem.UnmapBuffer(mBufferCPU);
				mNeedsSync = true;
			}
			break;

		case EType.ConstantBuffer:
			if (!mComputeSystem.CreateBuffer(buffer_size, VkBufferUsageFlags.BufferUsageUniformBufferBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit | VkMemoryPropertyFlags.MemoryPropertyHostCachedBit, mBufferCPU))
				return false;
			if (inData != null)
			{
				void* data = mComputeSystem.MapBuffer(mBufferCPU);
				// PORT-TODO(memory): memcpy from a raw mapped pointer into a raw mapped pointer has no span form
				memcpy(data, inData, (size_t)buffer_size);
				mComputeSystem.UnmapBuffer(mBufferCPU);
			}
			break;

		case EType.ReadbackBuffer:
			JPH.Assert(inData == null, "Can't upload data to a readback buffer");
			if (!mComputeSystem.CreateBuffer(buffer_size, VkBufferUsageFlags.BufferUsageTransferDstBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit | VkMemoryPropertyFlags.MemoryPropertyHostCachedBit, mBufferCPU))
				return false;
			break;
		}

		return true;
	}

	public override ComputeBufferResult CreateReadBackBuffer()
	{
		return mComputeSystem.CreateComputeBuffer(ComputeBuffer.EType.ReadbackBuffer, mSize, mStride);
	}

	public VkBuffer GetBufferCPU()
	{
		return mBufferCPU.mBuffer;
	}

	public VkBuffer GetBufferGPU()
	{
		return mBufferGPU.mBuffer;
	}

	public BufferVK ReleaseBufferCPU()
	{
		BufferVK tmp = mBufferCPU;
		mBufferCPU = new BufferVK();
		return tmp;
	}

	public unsafe void Barrier(VkCommandBuffer inCommandBuffer, VkPipelineStageFlags inToStage, VkAccessFlagBits inToFlags, bool inForce)
	{
		if (mAccessStage == inToStage && mAccessFlagBits == inToFlags && !inForce)
			return;

		VkBufferMemoryBarrier b = default;
		b.SType = VkStructureType.BufferMemoryBarrier;
		b.SrcAccessMask = mAccessFlagBits;
		b.DstAccessMask = inToFlags;
		b.SrcQueueFamilyIndex = Vk.QueueFamilyIgnored;
		b.DstQueueFamilyIndex = Vk.QueueFamilyIgnored;
		b.Buffer = mBufferGPU.mBuffer.Handle != 0 ? mBufferGPU.mBuffer : mBufferCPU.mBuffer;
		b.Offset = 0;
		b.Size = Vk.WholeSize;
		mComputeSystem.mVk.CmdPipelineBarrier(inCommandBuffer, mAccessStage, inToStage, 0, 0, null, 1, &b, 0, null);

		mAccessStage = inToStage;
		mAccessFlagBits = inToFlags;
	}

	public unsafe bool SyncCPUToGPU(VkCommandBuffer inCommandBuffer)
	{
		if (!mNeedsSync)
			return false;

		// Barrier before write
		Barrier(inCommandBuffer, VkPipelineStageFlags.PipelineStageTransferBit, VkAccessFlags.AccessTransferWriteBit, false);

		// Copy from CPU to GPU
		VkBufferCopy copy = default;
		copy.SrcOffset = 0;
		copy.DstOffset = 0;
		copy.Size = GetSize() * GetStride();
		mComputeSystem.mVk.CmdCopyBuffer(inCommandBuffer, mBufferCPU.mBuffer, mBufferGPU.mBuffer, 1, &copy);

		mNeedsSync = false;
		return true;
	}

	protected override unsafe void* MapInternal(EMode inMode)
	{
		switch (inMode)
		{
		case EMode.Read:
			JPH.Assert(mType == EType.ReadbackBuffer);
			break;

		case EMode.Write:
			JPH.Assert(mType == EType.UploadBuffer || mType == EType.ConstantBuffer);
			mNeedsSync = true;
			break;
		}

		return mComputeSystem.MapBuffer(mBufferCPU);
	}

	protected override void UnmapInternal()
	{
		mComputeSystem.UnmapBuffer(mBufferCPU);
	}

	private ComputeSystemVK mComputeSystem;
	private BufferVK mBufferCPU;
	private BufferVK mBufferGPU;

	/// <summary>
	/// If this buffer needs to be synced from CPU to GPU
	/// </summary>
	private bool mNeedsSync = false;

	/// <summary>
	/// Access flags of the last usage, used for barriers
	/// </summary>
	private VkAccessFlagBits mAccessFlagBits = VkAccessFlags.AccessShaderReadBit;

	/// <summary>
	/// Pipeline stage of the last usage, used for barriers
	/// </summary>
	private VkPipelineStageFlags mAccessStage = VkPipelineStageFlags.PipelineStageComputeShaderBit;
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A command queue for Vulkan for executing compute workloads on the GPU.
/// </summary>
public sealed class ComputeQueueVK : ComputeQueue, IGPUResource
{
	/// <summary>
	/// Constructor / Destructor
	/// </summary>
	public ComputeQueueVK(ComputeSystemVK inComputeSystem)
	{
		mComputeSystem = inComputeSystem;
	}

	// PORT-TODO(other): The finalizer must enqueue this object with the renderer (mRenderer.EnqueueRelease(this)). This unit holds no renderer reference, so the enqueue target is not chosen here.
	~ComputeQueueVK()
	{
	}

	public unsafe void ReleaseGPU()
	{
		Wait();

		VkDevice device = mComputeSystem.GetDevice();

		if (mCommandBuffer.Handle != 0)
		{
			fixed (VkCommandBuffer* pCommandBuffer = &mCommandBuffer)
			{
				mComputeSystem.mVk.FreeCommandBuffers(device, mCommandPool, 1, pCommandBuffer);
			}
		}

		if (mCommandPool.Handle != 0)
			mComputeSystem.mVk.DestroyCommandPool(device, mCommandPool, null);

		if (mDescriptorPool.Handle != 0)
			mComputeSystem.mVk.DestroyDescriptorPool(device, mDescriptorPool, null);

		if (mFence.Handle != 0)
			mComputeSystem.mVk.DestroyFence(device, mFence, null);
	}

	/// <summary>
	/// Initialize the queue
	/// </summary>
	public unsafe bool Initialize(uint32 inComputeQueueIndex, ComputeQueueResult outResult)
	{
		// Get the queue
		VkDevice device = mComputeSystem.GetDevice();
		fixed (VkQueue* pQueue = &mQueue)
		{
			mComputeSystem.mVk.GetDeviceQueue(device, inComputeQueueIndex, 0, pQueue);
		}

		// Create a command pool
		VkCommandPoolCreateInfo pool_info = default;
		pool_info.SType = VkStructureType.CommandPoolCreateInfo;
		pool_info.Flags = VkCommandPoolCreateFlags.CommandPoolCreateResetCommandBufferBit;
		pool_info.QueueFamilyIndex = inComputeQueueIndex;
		fixed (VkCommandPool* pCommandPool = &mCommandPool)
		{
			if (VKFailed(mComputeSystem.mVk.CreateCommandPool(device, &pool_info, null, pCommandPool), outResult))
				return false;
		}

		// Create descriptor pool
		VkDescriptorPoolSize[] descriptor_pool_sizes = [
			new VkDescriptorPoolSize { Type = VkDescriptorType.UniformBuffer, DescriptorCount = 1024 },
			new VkDescriptorPoolSize { Type = VkDescriptorType.StorageBuffer, DescriptorCount = 16 * 1024 },
		];
		VkDescriptorPoolCreateInfo descriptor_info = default;
		descriptor_info.SType = VkStructureType.DescriptorPoolCreateInfo;
		fixed (VkDescriptorPoolSize* pPoolSizes = descriptor_pool_sizes)
		{
			descriptor_info.PoolSizeCount = (uint32)descriptor_pool_sizes.Length;
			descriptor_info.PPoolSizes = pPoolSizes;
			descriptor_info.MaxSets = 256;
			fixed (VkDescriptorPool* pDescriptorPool = &mDescriptorPool)
			{
				if (VKFailed(mComputeSystem.mVk.CreateDescriptorPool(device, &descriptor_info, null, pDescriptorPool), outResult))
					return false;
			}
		}

		// Create a command buffer
		VkCommandBufferAllocateInfo alloc_info = default;
		alloc_info.SType = VkStructureType.CommandBufferAllocateInfo;
		alloc_info.CommandPool = mCommandPool;
		alloc_info.Level = VkCommandBufferLevel.Primary;
		alloc_info.CommandBufferCount = 1;
		fixed (VkCommandBuffer* pCommandBuffer = &mCommandBuffer)
		{
			if (VKFailed(mComputeSystem.mVk.AllocateCommandBuffers(device, &alloc_info, pCommandBuffer), outResult))
				return false;
		}

		// Create a fence
		VkFenceCreateInfo fence_info = default;
		fence_info.SType = VkStructureType.FenceCreateInfo;
		fixed (VkFence* pFence = &mFence)
		{
			if (VKFailed(mComputeSystem.mVk.CreateFence(device, &fence_info, null, pFence), outResult))
				return false;
		}

		return true;
	}

	public override void SetShader(ComputeShader inShader)
	{
		mShader = (ComputeShaderVK)inShader;
		mBufferInfos = new List<VkDescriptorBufferInfo>(mShader.GetBufferInfos());
	}

	public override void SetConstantBuffer(string inName, ComputeBuffer? inBuffer)
	{
		if (inBuffer == null)
			return;
		JPH.Assert(inBuffer.GetType() == ComputeBuffer.EType.ConstantBuffer);

		if (!BeginCommandBuffer())
			return;

		ComputeBufferVK buffer = (ComputeBufferVK)inBuffer;
		buffer.Barrier(mCommandBuffer, VkPipelineStageFlags.PipelineStageComputeShaderBit, VkAccessFlags.AccessUniformReadBit, false);

		uint index = mShader.NameToBufferInfoIndex(inName);
		JPH.Assert(mShader.GetLayoutBindings()[(int)index].DescriptorType == VkDescriptorType.UniformBuffer);
		CollectionsMarshal.AsSpan(mBufferInfos)[(int)index].Buffer = buffer.GetBufferCPU();

		mUsedBuffers.insert(buffer);
	}

	// Copy the CPU buffer to the GPU buffer if needed
	private void SyncCPUToGPU(ComputeBufferVK inBuffer)
	{
		// Ensure that any CPU writes are visible to the GPU
		if (inBuffer.SyncCPUToGPU(mCommandBuffer)
			&& (inBuffer.GetType() == ComputeBuffer.EType.Buffer || inBuffer.GetType()  == ComputeBuffer.EType.RWBuffer))
		{
			// After the first upload, the CPU buffer is no longer needed for Buffer and RWBuffer types
			mDelayedFreedBuffers.Add(inBuffer.ReleaseBufferCPU());
		}
	}

	public override void SetBuffer(string inName, ComputeBuffer? inBuffer)
	{
		if (inBuffer == null)
			return;
		JPH.Assert(inBuffer.GetType() == ComputeBuffer.EType.UploadBuffer || inBuffer.GetType() == ComputeBuffer.EType.Buffer || inBuffer.GetType() == ComputeBuffer.EType.RWBuffer);

		if (!BeginCommandBuffer())
			return;

		ComputeBufferVK buffer = (ComputeBufferVK)inBuffer;
		SyncCPUToGPU(buffer);
		buffer.Barrier(mCommandBuffer, VkPipelineStageFlags.PipelineStageComputeShaderBit, VkAccessFlags.AccessShaderReadBit, false);

		uint index = mShader.NameToBufferInfoIndex(inName);
		JPH.Assert(mShader.GetLayoutBindings()[(int)index].DescriptorType == VkDescriptorType.StorageBuffer);
		CollectionsMarshal.AsSpan(mBufferInfos)[(int)index].Buffer = buffer.GetBufferGPU();

		mUsedBuffers.insert(buffer);
	}

	public override void SetRWBuffer(string inName, ComputeBuffer? inBuffer, EBarrier inBarrier = EBarrier.Yes)
	{
		if (inBuffer == null)
			return;
		JPH.Assert(inBuffer.GetType() == ComputeBuffer.EType.RWBuffer);

		if (!BeginCommandBuffer())
			return;

		ComputeBufferVK buffer = (ComputeBufferVK)inBuffer;
		SyncCPUToGPU(buffer);
		buffer.Barrier(mCommandBuffer, VkPipelineStageFlags.PipelineStageComputeShaderBit, (VkAccessFlags)(VkAccessFlags.AccessShaderReadBit | VkAccessFlags.AccessShaderWriteBit), inBarrier == EBarrier.Yes);

		uint index = mShader.NameToBufferInfoIndex(inName);
		JPH.Assert(mShader.GetLayoutBindings()[(int)index].DescriptorType == VkDescriptorType.StorageBuffer);
		CollectionsMarshal.AsSpan(mBufferInfos)[(int)index].Buffer = buffer.GetBufferGPU();

		mUsedBuffers.insert(buffer);
	}

	public unsafe override void ScheduleReadback(ComputeBuffer? inDst, ComputeBuffer? inSrc)
	{
		if (inDst == null || inSrc == null)
			return;
		JPH.Assert(inDst.GetType() == ComputeBuffer.EType.ReadbackBuffer);

		if (!BeginCommandBuffer())
			return;

		ComputeBufferVK src_vk = (ComputeBufferVK)inSrc;
		ComputeBufferVK dst_vk = (ComputeBufferVK)inDst;

		// Barrier to start reading from GPU buffer and writing to CPU buffer
		src_vk.Barrier(mCommandBuffer, VkPipelineStageFlags.PipelineStageTransferBit, VkAccessFlags.AccessTransferReadBit, false);
		dst_vk.Barrier(mCommandBuffer, VkPipelineStageFlags.PipelineStageTransferBit, VkAccessFlags.AccessTransferWriteBit, false);

		// Copy
		VkBufferCopy copy = default;
		copy.SrcOffset = 0;
		copy.DstOffset = 0;
		copy.Size = src_vk.GetSize() * src_vk.GetStride();
		mComputeSystem.mVk.CmdCopyBuffer(mCommandBuffer, src_vk.GetBufferGPU(), dst_vk.GetBufferCPU(), 1, &copy);

		// Barrier to indicate that CPU can read from the buffer
		dst_vk.Barrier(mCommandBuffer, VkPipelineStageFlags.PipelineStageHostBit, VkAccessFlags.AccessHostReadBit, false);

		mUsedBuffers.insert(src_vk);
		mUsedBuffers.insert(dst_vk);
	}

	public unsafe override void Dispatch(uint inThreadGroupsX, uint inThreadGroupsY, uint inThreadGroupsZ)
	{
		if (!BeginCommandBuffer())
			return;

		mComputeSystem.mVk.CmdBindPipeline(mCommandBuffer, VkPipelineBindPoint.Compute, mShader.GetPipeline());

		VkDevice device = mComputeSystem.GetDevice();
		List<VkDescriptorSetLayoutBinding> ds_bindings = mShader.GetLayoutBindings();
		if (!(ds_bindings.Count == 0))
		{
			// Create a descriptor set
			VkDescriptorSetAllocateInfo alloc_info = default;
			alloc_info.SType = VkStructureType.DescriptorSetAllocateInfo;
			alloc_info.DescriptorPool = mDescriptorPool;
			alloc_info.DescriptorSetCount = 1;
			VkDescriptorSetLayout ds_layout = mShader.GetDescriptorSetLayout();
			alloc_info.PSetLayouts = &ds_layout;
			VkDescriptorSet descriptor_set = default;
			if (VKFailed(mComputeSystem.mVk.AllocateDescriptorSets(device, &alloc_info, &descriptor_set)))
				return;

			// Write the values to the descriptor set
			List<VkWriteDescriptorSet> writes = new List<VkWriteDescriptorSet>();
			writes.EnsureCapacity(ds_bindings.Count);
			fixed (VkDescriptorBufferInfo* pBufferInfos = CollectionsMarshal.AsSpan(mBufferInfos))
			{
				for (uint32 i = 0; i < (uint32)ds_bindings.Count; ++i)
				{
					VkWriteDescriptorSet w = default;
					w.SType = VkStructureType.WriteDescriptorSet;
					w.DstSet = descriptor_set;
					w.DstBinding = ds_bindings[(int)i].Binding;
					w.DstArrayElement = 0;
					w.DescriptorCount = ds_bindings[(int)i].DescriptorCount;
					w.DescriptorType = ds_bindings[(int)i].DescriptorType;
					w.PBufferInfo = &pBufferInfos[i];
					writes.Add(w);
				}
				fixed (VkWriteDescriptorSet* pWrites = CollectionsMarshal.AsSpan(writes))
				{
					mComputeSystem.mVk.UpdateDescriptorSets(device, (uint32)writes.Count, pWrites, 0, null);
				}
			}

			// Bind the descriptor set
			mComputeSystem.mVk.CmdBindDescriptorSets(mCommandBuffer, VkPipelineBindPoint.Compute, mShader.GetPipelineLayout(), 0, 1, &descriptor_set, 0, null);
		}

		mComputeSystem.mVk.CmdDispatch(mCommandBuffer, inThreadGroupsX, inThreadGroupsY, inThreadGroupsZ);
	}

	public unsafe override void Execute()
	{
		// End command buffer
		if (!mCommandBufferRecording)
			return;
		if (VKFailed(mComputeSystem.mVk.EndCommandBuffer(mCommandBuffer)))
			return;
		mCommandBufferRecording = false;

		// Reset fence
		VkDevice device = mComputeSystem.GetDevice();
		fixed (VkFence* pFence = &mFence)
		{
			if (VKFailed(mComputeSystem.mVk.ResetFences(device, 1, pFence)))
				return;
		}

		// Submit
		VkSubmitInfo submit = default;
		submit.SType = VkStructureType.SubmitInfo;
		submit.CommandBufferCount = 1;
		fixed (VkCommandBuffer* pCommandBuffer = &mCommandBuffer)
		{
			submit.PCommandBuffers = pCommandBuffer;
			if (VKFailed(mComputeSystem.mVk.QueueSubmit(mQueue, 1, &submit, mFence)))
				return;
		}

		// Clear the current shader
		mShader = null;

		// Mark that we're executing
		mIsExecuting = true;
	}

	public unsafe override void Wait()
	{
		if (!mIsExecuting)
			return;

		// Wait for the work to complete
		VkDevice device = mComputeSystem.GetDevice();
		fixed (VkFence* pFence = &mFence)
		{
			if (VKFailed(mComputeSystem.mVk.WaitForFences(device, 1, pFence, Vk.True, ulong.MaxValue)))
				return;
		}

		// Reset command buffer so it can be reused
		if (mCommandBuffer.Handle != 0)
			mComputeSystem.mVk.ResetCommandBuffer(mCommandBuffer, 0);

		// Allow reusing the descriptors for next run
		mComputeSystem.mVk.ResetDescriptorPool(device, mDescriptorPool, 0);

		// Buffers can be freed now
		mUsedBuffers.clear();

		// Free delayed buffers
		foreach (ref BufferVK buffer in CollectionsMarshal.AsSpan(mDelayedFreedBuffers))
			mComputeSystem.FreeBuffer(buffer);
		mDelayedFreedBuffers.Clear();

		mIsExecuting = false;
	}

	private unsafe bool BeginCommandBuffer()
	{
		if (!mCommandBufferRecording)
		{
			VkCommandBufferBeginInfo begin_info = default;
			begin_info.SType = VkStructureType.CommandBufferBeginInfo;
			begin_info.Flags = VkCommandBufferUsageFlags.CommandBufferUsageOneTimeSubmitBit;
			if (VKFailed(mComputeSystem.mVk.BeginCommandBuffer(mCommandBuffer, &begin_info)))
				return false;
			mCommandBufferRecording = true;
		}
		return true;
	}

	private ComputeSystemVK mComputeSystem;
	private VkQueue mQueue = default;
	private VkCommandPool mCommandPool = default;
	private VkDescriptorPool mDescriptorPool = default;
	private VkCommandBuffer mCommandBuffer = default;
	/// <summary>
	/// If we are currently recording commands into the command buffer
	/// </summary>
	private bool mCommandBufferRecording = false;
	private VkFence mFence = default;
	/// <summary>
	/// If Execute has been called and we are waiting for it to finish
	/// </summary>
	private bool mIsExecuting = false;
	/// <summary>
	/// Shader that has been activated
	/// </summary>
	private ComputeShaderVK? mShader;
	/// <summary>
	/// List of parameters that will be sent to the current shader
	/// </summary>
	private List<VkDescriptorBufferInfo> mBufferInfos = new List<VkDescriptorBufferInfo>();
	/// <summary>
	/// Buffers that are in use by the current execution, these will be retained until execution is finished so that we don't free buffers that are in use
	/// </summary>
	private UnorderedSet<ComputeBuffer> mUsedBuffers = new UnorderedSet<ComputeBuffer>();
	/// <summary>
	/// Hardware buffers that need to be freed after execution is done
	/// </summary>
	private List<BufferVK> mDelayedFreedBuffers = new List<BufferVK>();
}

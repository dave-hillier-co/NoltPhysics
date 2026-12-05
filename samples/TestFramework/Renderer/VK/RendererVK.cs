// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>Vulkan renderer</summary>
public unsafe partial class RendererVK : Renderer, IDisposable
{
	/// <summary>Constructor / destructor</summary>
	public RendererVK()
	{
		// Ensure ComputeSystem doesn't get destructed
		// ComputeSystem::SetEmbedded();

		// C++ default constructs every element of the array of arrays
		for (int i = 0; i < mPerFrameFreedBuffers.Length; ++i)
			mPerFrameFreedBuffers[i] = new List<BufferVK>();
	}

	// PORT-TODO(destructor): destroys Vulkan objects at a known point; needs an explicit owner calling Dispose
	public void Dispose()
	{

		mVk.DeviceWaitIdle(mDevice);

		// Destroy the shadow map
		mShadowMap.ReleaseGPU();
		GC.SuppressFinalize(mShadowMap);
		mShadowMap = null;
		fixed (VkFramebuffer* pShadowFrameBuffer = &mShadowFrameBuffer)
			mVk.DestroyFramebuffer(mDevice, *pShadowFrameBuffer, null);

		// Release constant buffers
		foreach (ref ComputeBuffer cb in mVertexShaderConstantBufferProjection.AsSpan())
			cb = null;
		foreach (ref ComputeBuffer cb in mVertexShaderConstantBufferOrtho.AsSpan())
			cb = null;
		foreach (ref ComputeBuffer cb in mPixelShaderConstantBuffer.AsSpan())
			cb = null;

		// Free all buffers
		foreach (List<BufferVK> buffers in mPerFrameFreedBuffers)
		{
			foreach (ref BufferVK buffer in CollectionsMarshal.AsSpan(buffers))
				FreeBuffer(ref buffer);
			buffers.Clear();
		}

		foreach (VkFence fence in mInFlightFences)
			mVk.DestroyFence(mDevice, fence, null);

		for (uint32 i = 0; i < cFrameCount; ++i)
			fixed (VkCommandBuffer* pCommandBuffer = &mCommandBuffers[i])
				mVk.FreeCommandBuffers(mDevice, mCommandPool, 1, pCommandBuffer);

		mVk.DestroyCommandPool(mDevice, mCommandPool, null);

		mVk.DestroyPipelineLayout(mDevice, mPipelineLayout, null);

		mVk.DestroyRenderPass(mDevice, mRenderPassShadow, null);
		mVk.DestroyRenderPass(mDevice, mRenderPass, null);

		mVk.DestroyDescriptorPool(mDevice, mDescriptorPool, null);

		mVk.DestroySampler(mDevice, mTextureSamplerShadow, null);
		mVk.DestroySampler(mDevice, mTextureSamplerRepeat, null);

		mVk.DestroyDescriptorSetLayout(mDevice, mDescriptorSetLayoutUBO, null);
		mVk.DestroyDescriptorSetLayout(mDevice, mDescriptorSetLayoutTexture, null);

		DestroySwapChain();

		mVkKhrSurface.DestroySurface(mInstance, mSurface, null);
	}

	// See: Renderer
	public override void Initialize(ApplicationWindow inWindow)
	{
		base.Initialize(inWindow);

		// Flip the sign of the projection matrix
		mPerspectiveYSign = -1.0f;

		ComputeSystemResult result = default;
		if (!mCompute.Initialize(ref result))
			FatalError(result.GetError());

		// Load Vulkan device functions
		mVk.TryGetDeviceExtension(mInstance, mDevice, out mCompute.mVkKhrSwapchain);

		VkCommandPoolCreateInfo pool_info = default;
		pool_info.SType = VkStructureType.CommandPoolCreateInfo;
		pool_info.Flags = VkCommandPoolCreateFlags.CommandPoolCreateResetCommandBufferBit;
		pool_info.QueueFamilyIndex = mGraphicsQueueIndex;
		fixed (VkCommandPool* pCommandPool = &mCommandPool)
			FatalErrorIfFailed(mVk.CreateCommandPool(mDevice, &pool_info, null, pCommandPool));

		VkCommandBufferAllocateInfo command_buffer_info = default;
		command_buffer_info.SType = VkStructureType.CommandBufferAllocateInfo;
		command_buffer_info.CommandPool = mCommandPool;
		command_buffer_info.Level = VkCommandBufferLevel.Primary;
		command_buffer_info.CommandBufferCount = 1;
		for (uint32 i = 0; i < cFrameCount; ++i)
			fixed (VkCommandBuffer* pCommandBuffer = &mCommandBuffers[i])
				FatalErrorIfFailed(mVk.AllocateCommandBuffers(mDevice, &command_buffer_info, pCommandBuffer));

		VkFenceCreateInfo fence_info = default;
		fence_info.SType = VkStructureType.FenceCreateInfo;
		fence_info.Flags = VkFenceCreateFlags.FenceCreateSignaledBit;
		for (uint32 i = 0; i < cFrameCount; ++i)
			fixed (VkFence* pFence = &mInFlightFences[i])
				FatalErrorIfFailed(mVk.CreateFence(mDevice, &fence_info, null, pFence));

		// Create constant buffer. One per frame to avoid overwriting the constant buffer while the GPU is still using it.
		for (uint n = 0; n < cFrameCount; ++n)
		{
			ComputeBufferResult buffer_result = CreateComputeBuffer(ComputeBuffer.EType.ConstantBuffer, 1, (uint)Unsafe.SizeOf<VertexShaderConstantBuffer>());
			if (buffer_result.HasError)
				FatalError(buffer_result.GetError());
			mVertexShaderConstantBufferProjection[n] = buffer_result.Get();

			buffer_result = CreateComputeBuffer(ComputeBuffer.EType.ConstantBuffer, 1, (uint)Unsafe.SizeOf<VertexShaderConstantBuffer>());
			if (buffer_result.HasError)
				FatalError(buffer_result.GetError());
			mVertexShaderConstantBufferOrtho[n] = buffer_result.Get();

			buffer_result = CreateComputeBuffer(ComputeBuffer.EType.ConstantBuffer, 1, (uint)Unsafe.SizeOf<PixelShaderConstantBuffer>());
			if (buffer_result.HasError)
				FatalError(buffer_result.GetError());
			mPixelShaderConstantBuffer[n] = buffer_result.Get();
		}

		// Create descriptor set layout for the uniform buffers
		Span<VkDescriptorSetLayoutBinding> ubo_layout_binding = stackalloc VkDescriptorSetLayoutBinding[2];
		ubo_layout_binding[0].Binding = 0;
		ubo_layout_binding[0].DescriptorCount = 1;
		ubo_layout_binding[0].DescriptorType = VkDescriptorType.UniformBuffer;
		ubo_layout_binding[0].StageFlags = VkShaderStageFlags.ShaderStageVertexBit;
		ubo_layout_binding[1].Binding = 1;
		ubo_layout_binding[1].DescriptorCount = 1;
		ubo_layout_binding[1].DescriptorType = VkDescriptorType.UniformBuffer;
		ubo_layout_binding[1].StageFlags = VkShaderStageFlags.ShaderStageFragmentBit;
		VkDescriptorSetLayoutCreateInfo ubo_dsl = default;
		ubo_dsl.SType = VkStructureType.DescriptorSetLayoutCreateInfo;
		ubo_dsl.BindingCount = (uint32)ubo_layout_binding.Length;
		fixed (VkDescriptorSetLayoutBinding* pUboLayoutBinding = ubo_layout_binding)
		fixed (VkDescriptorSetLayout* pDescriptorSetLayoutUBO = &mDescriptorSetLayoutUBO)
		{
			ubo_dsl.PBindings = pUboLayoutBinding;
			FatalErrorIfFailed(mVk.CreateDescriptorSetLayout(mDevice, &ubo_dsl, null, pDescriptorSetLayoutUBO));
		}

		// Create descriptor set layout for the texture binding
		VkDescriptorSetLayoutBinding texture_layout_binding = default;
		texture_layout_binding.Binding = 0;
		texture_layout_binding.DescriptorCount = 1;
		texture_layout_binding.DescriptorType = VkDescriptorType.CombinedImageSampler;
		texture_layout_binding.StageFlags = VkShaderStageFlags.ShaderStageFragmentBit;
		VkDescriptorSetLayoutCreateInfo texture_dsl = default;
		texture_dsl.SType = VkStructureType.DescriptorSetLayoutCreateInfo;
		texture_dsl.BindingCount = 1;
		texture_dsl.PBindings = &texture_layout_binding;
		fixed (VkDescriptorSetLayout* pDescriptorSetLayoutTexture = &mDescriptorSetLayoutTexture)
			FatalErrorIfFailed(mVk.CreateDescriptorSetLayout(mDevice, &texture_dsl, null, pDescriptorSetLayoutTexture));

		// Create pipeline layout
		VkPipelineLayoutCreateInfo pipeline_layout = default;
		Span<VkDescriptorSetLayout> layout_handles = [mDescriptorSetLayoutUBO, mDescriptorSetLayoutTexture];
		pipeline_layout.SType = VkStructureType.PipelineLayoutCreateInfo;
		pipeline_layout.SetLayoutCount = (uint32)layout_handles.Length;
		pipeline_layout.PushConstantRangeCount = 0;
		fixed (VkDescriptorSetLayout* pLayoutHandles = layout_handles)
		fixed (VkPipelineLayout* pPipelineLayout = &mPipelineLayout)
		{
			pipeline_layout.PSetLayouts = pLayoutHandles;
			FatalErrorIfFailed(mVk.CreatePipelineLayout(mDevice, &pipeline_layout, null, pPipelineLayout));
		}

		// Create descriptor pool
		Span<VkDescriptorPoolSize> descriptor_pool_sizes = [
			new VkDescriptorPoolSize { Type = VkDescriptorType.UniformBuffer, DescriptorCount = 128 },
			new VkDescriptorPoolSize { Type = VkDescriptorType.CombinedImageSampler, DescriptorCount = 128 },
		];
		VkDescriptorPoolCreateInfo descriptor_info = default;
		descriptor_info.SType = VkStructureType.DescriptorPoolCreateInfo;
		descriptor_info.PoolSizeCount = (uint32)descriptor_pool_sizes.Length;
		descriptor_info.MaxSets = 256;
		fixed (VkDescriptorPoolSize* pDescriptorPoolSizes = descriptor_pool_sizes)
		fixed (VkDescriptorPool* pDescriptorPool = &mDescriptorPool)
		{
			descriptor_info.PPoolSizes = pDescriptorPoolSizes;
			FatalErrorIfFailed(mVk.CreateDescriptorPool(mDevice, &descriptor_info, null, pDescriptorPool));
		}

		// Allocate descriptor sets for 3d rendering
		List<VkDescriptorSetLayout> layouts = new List<VkDescriptorSetLayout>();
		layouts.Resize((int)cFrameCount, mDescriptorSetLayoutUBO);
		VkDescriptorSetAllocateInfo descriptor_set_alloc_info = default;
		descriptor_set_alloc_info.SType = VkStructureType.DescriptorSetAllocateInfo;
		descriptor_set_alloc_info.DescriptorPool = mDescriptorPool;
		descriptor_set_alloc_info.DescriptorSetCount = cFrameCount;
		fixed (VkDescriptorSetLayout* pLayouts = CollectionsMarshal.AsSpan(layouts))
		{
			descriptor_set_alloc_info.PSetLayouts = pLayouts;
			fixed (VkDescriptorSet* pDescriptorSets = mDescriptorSets)
				FatalErrorIfFailed(mVk.AllocateDescriptorSets(mDevice, &descriptor_set_alloc_info, pDescriptorSets));
			Span<VkWriteDescriptorSet> descriptor_write = stackalloc VkWriteDescriptorSet[2];
			for (uint i = 0; i < cFrameCount; i++)
			{
				VkDescriptorBufferInfo vs_buffer_info = default;
				vs_buffer_info.Buffer = ((ComputeBufferVK)mVertexShaderConstantBufferProjection[i]).GetBufferCPU();
				vs_buffer_info.Range = (ulong)Unsafe.SizeOf<VertexShaderConstantBuffer>();

				VkDescriptorBufferInfo ps_buffer_info = default;
				ps_buffer_info.Buffer = ((ComputeBufferVK)mPixelShaderConstantBuffer[i]).GetBufferCPU();
				ps_buffer_info.Range = (ulong)Unsafe.SizeOf<PixelShaderConstantBuffer>();

				descriptor_write[0].SType = VkStructureType.WriteDescriptorSet;
				descriptor_write[0].DstSet = mDescriptorSets[i];
				descriptor_write[0].DstBinding = 0;
				descriptor_write[0].DescriptorType = VkDescriptorType.UniformBuffer;
				descriptor_write[0].DescriptorCount = 1;
				descriptor_write[0].PBufferInfo = &vs_buffer_info;
				descriptor_write[1].SType = VkStructureType.WriteDescriptorSet;
				descriptor_write[1].DstSet = mDescriptorSets[i];
				descriptor_write[1].DstBinding = 1;
				descriptor_write[1].DescriptorType = VkDescriptorType.UniformBuffer;
				descriptor_write[1].DescriptorCount = 1;
				descriptor_write[1].PBufferInfo = &ps_buffer_info;
				fixed (VkWriteDescriptorSet* pDescriptorWrite = descriptor_write)
					mVk.UpdateDescriptorSets(mDevice, 2, pDescriptorWrite, 0, null);
			}

			// Allocate descriptor sets for 2d rendering
			fixed (VkDescriptorSet* pDescriptorSetsOrtho = mDescriptorSetsOrtho)
				FatalErrorIfFailed(mVk.AllocateDescriptorSets(mDevice, &descriptor_set_alloc_info, pDescriptorSetsOrtho));
		}
		for (uint i = 0; i < cFrameCount; i++)
		{
			VkDescriptorBufferInfo vs_buffer_info = default;
			vs_buffer_info.Buffer = ((ComputeBufferVK)mVertexShaderConstantBufferOrtho[i]).GetBufferCPU();
			vs_buffer_info.Range = (ulong)Unsafe.SizeOf<VertexShaderConstantBuffer>();

			VkWriteDescriptorSet descriptor_write = default;
			descriptor_write.SType = VkStructureType.WriteDescriptorSet;
			descriptor_write.DstSet = mDescriptorSetsOrtho[i];
			descriptor_write.DstBinding = 0;
			descriptor_write.DescriptorType = VkDescriptorType.UniformBuffer;
			descriptor_write.DescriptorCount = 1;
			descriptor_write.PBufferInfo = &vs_buffer_info;
			mVk.UpdateDescriptorSets(mDevice, 1, &descriptor_write, 0, null);
		}

		// Create regular texture sampler
		VkSamplerCreateInfo sampler_info = default;
		sampler_info.SType = VkStructureType.SamplerCreateInfo;
		sampler_info.MagFilter = VkFilter.Linear;
		sampler_info.MinFilter = VkFilter.Linear;
		sampler_info.AddressModeU = VkSamplerAddressMode.Repeat;
		sampler_info.AddressModeV = VkSamplerAddressMode.Repeat;
		sampler_info.AddressModeW = VkSamplerAddressMode.Repeat;
		sampler_info.BorderColor = VkBorderColor.IntOpaqueBlack;
		sampler_info.UnnormalizedCoordinates = Vk.False;
		sampler_info.MinLod = 0.0f;
		sampler_info.MaxLod = Vk.LodClampNone;
		sampler_info.MipmapMode = VkSamplerMipmapMode.Nearest;
		fixed (VkSampler* pTextureSamplerRepeat = &mTextureSamplerRepeat)
			FatalErrorIfFailed(mVk.CreateSampler(mDevice, &sampler_info, null, pTextureSamplerRepeat));

		// Create sampler for shadow maps
		sampler_info.AddressModeU = VkSamplerAddressMode.ClampToEdge;
		sampler_info.AddressModeV = VkSamplerAddressMode.ClampToEdge;
		sampler_info.AddressModeW = VkSamplerAddressMode.ClampToEdge;
		fixed (VkSampler* pTextureSamplerShadow = &mTextureSamplerShadow)
			FatalErrorIfFailed(mVk.CreateSampler(mDevice, &sampler_info, null, pTextureSamplerShadow));

		{
			// Create shadow render pass
			VkAttachmentDescription shadowmap_attachment = default;
			shadowmap_attachment.Format = FindDepthFormat();
			shadowmap_attachment.Samples = VkSampleCountFlags.SampleCount1Bit;
			shadowmap_attachment.LoadOp = VkAttachmentLoadOp.Clear;
			shadowmap_attachment.StoreOp = VkAttachmentStoreOp.Store;
			shadowmap_attachment.StencilLoadOp = VkAttachmentLoadOp.DontCare;
			shadowmap_attachment.StencilStoreOp = VkAttachmentStoreOp.DontCare;
			shadowmap_attachment.InitialLayout = VkImageLayout.Undefined;
			shadowmap_attachment.FinalLayout = VkImageLayout.ShaderReadOnlyOptimal;
			VkAttachmentReference shadowmap_attachment_ref = default;
			shadowmap_attachment_ref.Attachment = 0;
			shadowmap_attachment_ref.Layout = VkImageLayout.DepthStencilAttachmentOptimal;
			VkSubpassDescription subpass_shadow = default;
			subpass_shadow.PipelineBindPoint = VkPipelineBindPoint.Graphics;
			subpass_shadow.PDepthStencilAttachment = &shadowmap_attachment_ref;
			VkSubpassDependency dependencies_shadow = default;
			dependencies_shadow.SrcSubpass = Vk.SubpassExternal;
			dependencies_shadow.DstSubpass = 0;
			dependencies_shadow.SrcStageMask = VkPipelineStageFlags.PipelineStageLateFragmentTestsBit;
			dependencies_shadow.SrcAccessMask = VkAccessFlags.AccessDepthStencilAttachmentWriteBit;
			dependencies_shadow.DstStageMask = VkPipelineStageFlags.PipelineStageEarlyFragmentTestsBit;
			dependencies_shadow.DstAccessMask = VkAccessFlags.AccessDepthStencilAttachmentWriteBit;
			VkRenderPassCreateInfo render_pass_shadow = default;
			render_pass_shadow.SType = VkStructureType.RenderPassCreateInfo;
			render_pass_shadow.AttachmentCount = 1;
			render_pass_shadow.PAttachments = &shadowmap_attachment;
			render_pass_shadow.SubpassCount = 1;
			render_pass_shadow.PSubpasses = &subpass_shadow;
			render_pass_shadow.DependencyCount = 1;
			render_pass_shadow.PDependencies = &dependencies_shadow;
			fixed (VkRenderPass* pRenderPassShadow = &mRenderPassShadow)
				FatalErrorIfFailed(mVk.CreateRenderPass(mDevice, &render_pass_shadow, null, pRenderPassShadow));
		}

		// Create depth only texture (no color buffer, as seen from light)
		mShadowMap = new TextureVK(this, (int)cShadowMapSize, (int)cShadowMapSize);

		// Create frame buffer for the shadow pass
		Span<VkImageView> attachments = [mShadowMap.GetImageView()];
		VkFramebufferCreateInfo frame_buffer_info = default;
		frame_buffer_info.SType = VkStructureType.FramebufferCreateInfo;
		frame_buffer_info.RenderPass = mRenderPassShadow;
		frame_buffer_info.AttachmentCount = (uint32)attachments.Length;
		frame_buffer_info.Width = cShadowMapSize;
		frame_buffer_info.Height = cShadowMapSize;
		frame_buffer_info.Layers = 1;
		fixed (VkImageView* pAttachments = attachments)
		fixed (VkFramebuffer* pShadowFrameBuffer = &mShadowFrameBuffer)
		{
			frame_buffer_info.PAttachments = pAttachments;
			FatalErrorIfFailed(mVk.CreateFramebuffer(mDevice, &frame_buffer_info, null, pShadowFrameBuffer));
		}

		{
			// Create normal render pass
			Span<VkAttachmentDescription> attachments_normal = stackalloc VkAttachmentDescription[2];
			ref VkAttachmentDescription color_attachment = ref attachments_normal[0];
			color_attachment.Format = mSelectedFormat.Format;
			color_attachment.Samples = VkSampleCountFlags.SampleCount1Bit;
			color_attachment.LoadOp = VkAttachmentLoadOp.Clear;
			color_attachment.StoreOp = VkAttachmentStoreOp.Store;
			color_attachment.StencilLoadOp = VkAttachmentLoadOp.DontCare;
			color_attachment.StencilStoreOp = VkAttachmentStoreOp.DontCare;
			color_attachment.InitialLayout = VkImageLayout.Undefined;
			color_attachment.FinalLayout = VkImageLayout.PresentSrcKhr;
			VkAttachmentReference color_attachment_ref = default;
			color_attachment_ref.Attachment = 0;
			color_attachment_ref.Layout = VkImageLayout.ColorAttachmentOptimal;
			ref VkAttachmentDescription depth_attachment = ref attachments_normal[1];
			depth_attachment.Format = FindDepthFormat();
			depth_attachment.Samples = VkSampleCountFlags.SampleCount1Bit;
			depth_attachment.LoadOp = VkAttachmentLoadOp.Clear;
			depth_attachment.StoreOp = VkAttachmentStoreOp.DontCare;
			depth_attachment.StencilLoadOp = VkAttachmentLoadOp.DontCare;
			depth_attachment.StencilStoreOp = VkAttachmentStoreOp.DontCare;
			depth_attachment.InitialLayout = VkImageLayout.Undefined;
			depth_attachment.FinalLayout = VkImageLayout.DepthStencilAttachmentOptimal;
			VkAttachmentReference depth_attachment_ref = default;
			depth_attachment_ref.Attachment = 1;
			depth_attachment_ref.Layout = VkImageLayout.DepthStencilAttachmentOptimal;
			VkSubpassDescription subpass_normal = default;
			subpass_normal.PipelineBindPoint = VkPipelineBindPoint.Graphics;
			subpass_normal.ColorAttachmentCount = 1;
			subpass_normal.PColorAttachments = &color_attachment_ref;
			subpass_normal.PDepthStencilAttachment = &depth_attachment_ref;
			VkSubpassDependency dependencies_normal = default;
			dependencies_normal.SrcSubpass = Vk.SubpassExternal;
			dependencies_normal.DstSubpass = 0;
			dependencies_normal.SrcStageMask = VkPipelineStageFlags.PipelineStageColorAttachmentOutputBit | VkPipelineStageFlags.PipelineStageLateFragmentTestsBit;
			dependencies_normal.SrcAccessMask = VkAccessFlags.AccessDepthStencilAttachmentWriteBit;
			dependencies_normal.DstStageMask = VkPipelineStageFlags.PipelineStageColorAttachmentOutputBit | VkPipelineStageFlags.PipelineStageFragmentShaderBit;
			dependencies_normal.DstAccessMask = VkAccessFlags.AccessColorAttachmentWriteBit | VkAccessFlags.AccessShaderReadBit;
			VkRenderPassCreateInfo render_pass_normal = default;
			render_pass_normal.SType = VkStructureType.RenderPassCreateInfo;
			render_pass_normal.AttachmentCount = (uint32)attachments_normal.Length;
			render_pass_normal.SubpassCount = 1;
			render_pass_normal.PSubpasses = &subpass_normal;
			render_pass_normal.DependencyCount = 1;
			render_pass_normal.PDependencies = &dependencies_normal;
			fixed (VkAttachmentDescription* pAttachmentsNormal = attachments_normal)
			fixed (VkRenderPass* pRenderPass = &mRenderPass)
			{
				render_pass_normal.PAttachments = pAttachmentsNormal;
				FatalErrorIfFailed(mVk.CreateRenderPass(mDevice, &render_pass_normal, null, pRenderPass));
			}
		}

		// Create the swap chain
		CreateSwapChain(mPhysicalDevice);

	}

	public override ComputeSystem GetComputeSystem() { return mCompute; }
	public override bool BeginFrame(in CameraState inCamera, float inWorldScale)
	{
		base.BeginFrame(inCamera, inWorldScale);

		// If we have no swap chain, bail out
		if (mSwapChain.Handle == 0)
		{
			base.EndFrame();
			return false;
		}

		// Update frame index
		mFrameIndex = (mFrameIndex + 1) % cFrameCount;

		// Wait for this frame to complete
		fixed (VkFence* pInFlightFence = &mInFlightFences[mFrameIndex])
			mVk.WaitForFences(mDevice, 1, pInFlightFence, Vk.True, ulong.MaxValue);

		VkSemaphore semaphore = AllocateSemaphore();
		VkResult result;
		fixed (uint32* pImageIndex = &mImageIndex)
			result = mSubOptimalSwapChain ? VkResult.ErrorOutOfDateKhr : mVkKhrSwapchain.AcquireNextImage(mDevice, mSwapChain, ulong.MaxValue, semaphore, default, pImageIndex);
		if (result == VkResult.ErrorOutOfDateKhr)
		{
			mVk.DeviceWaitIdle(mDevice);
			DestroySwapChain();
			CreateSwapChain(mPhysicalDevice);
			if (mSwapChain.Handle == 0)
			{
				FreeSemaphore(semaphore);
				base.EndFrame();
				return false;
			}
			fixed (uint32* pImageIndex = &mImageIndex)
				result = mVkKhrSwapchain.AcquireNextImage(mDevice, mSwapChain, ulong.MaxValue, semaphore, default, pImageIndex);
			mSubOptimalSwapChain = false;
		}
		else if (result == VkResult.SuboptimalKhr)
		{
			// Render this frame with the suboptimal swap chain as we've already acquired an image
			mSubOptimalSwapChain = true;
			result = VkResult.Success;
		}
		FatalErrorIfFailed(result);

		// The previous semaphore is now no longer in use, associate the new semaphore with the image
		FreeSemaphore(mImageAvailableSemaphores[(int)mImageIndex]);
		mImageAvailableSemaphores[(int)mImageIndex] = semaphore;

		fixed (VkFence* pInFlightFence = &mInFlightFences[mFrameIndex])
			mVk.ResetFences(mDevice, 1, pInFlightFence);

		// Release the buffers that belonged to the previous frame with this index. Nothing should be using them anymore.
		List<BufferVK> buffers = mPerFrameFreedBuffers[mFrameIndex];
		foreach (ref BufferVK buffer in CollectionsMarshal.AsSpan(buffers))
			FreeBuffer(ref buffer);
		buffers.Clear();

		// Release the GPU resources the collector finalized (RendererVK.Release.cs). Their delayed frees go into this frame's list,
		// freed when this frame index comes round again, as a destructor running during the frame does in the source.
		ReleaseQueuedGPUResources();

		VkCommandBuffer command_buffer = GetCommandBuffer();
		FatalErrorIfFailed(mVk.ResetCommandBuffer(command_buffer, 0));

		VkCommandBufferBeginInfo command_buffer_begin_info = default;
		command_buffer_begin_info.SType = VkStructureType.CommandBufferBeginInfo;
		command_buffer_begin_info.Flags = VkCommandBufferUsageFlags.CommandBufferUsageOneTimeSubmitBit;
		FatalErrorIfFailed(mVk.BeginCommandBuffer(command_buffer, &command_buffer_begin_info));

		// Begin the shadow pass
		VkClearValue clear_value = new VkClearValue { DepthStencil = new Silk.NET.Vulkan.ClearDepthStencilValue(0.0f, 0) };
		VkRenderPassBeginInfo render_pass_begin_info = default;
		render_pass_begin_info.SType = VkStructureType.RenderPassBeginInfo;
		render_pass_begin_info.RenderPass = mRenderPassShadow;
		render_pass_begin_info.Framebuffer = mShadowFrameBuffer;
		render_pass_begin_info.RenderArea.Extent = new VkExtent2D { Width = cShadowMapSize, Height = cShadowMapSize };
		render_pass_begin_info.ClearValueCount = 1;
		render_pass_begin_info.PClearValues = &clear_value;
		mVk.CmdBeginRenderPass(command_buffer, &render_pass_begin_info, VkSubpassContents.Inline);

		// Set constants for vertex shader in projection mode
		VertexShaderConstantBuffer* vs = (VertexShaderConstantBuffer*)System.Reflection.Pointer.Unbox(mVertexShaderConstantBufferProjection[mFrameIndex].Map(ComputeBuffer.EMode.Write));
		*vs = mVSBuffer;
		mVertexShaderConstantBufferProjection[mFrameIndex].Unmap();

		// Set constants for vertex shader in ortho mode
		vs = (VertexShaderConstantBuffer*)System.Reflection.Pointer.Unbox(mVertexShaderConstantBufferOrtho[mFrameIndex].Map(ComputeBuffer.EMode.Write));
		*vs = mVSBufferOrtho;
		mVertexShaderConstantBufferOrtho[mFrameIndex].Unmap();

		// Set constants for pixel shader
		PixelShaderConstantBuffer* ps = (PixelShaderConstantBuffer*)System.Reflection.Pointer.Unbox(mPixelShaderConstantBuffer[mFrameIndex].Map(ComputeBuffer.EMode.Write));
		*ps = mPSBuffer;
		mPixelShaderConstantBuffer[mFrameIndex].Unmap();

		// Set the view port and scissor rect to the shadow map size
		UpdateViewPortAndScissorRect(0, 0, cShadowMapSize, cShadowMapSize);

		// Switch to 3d projection mode
		SetProjectionMode();

		return true;
	}

	public override void EndShadowPass()
	{
		VkCommandBuffer command_buffer = GetCommandBuffer();

		// End the shadow pass
		mVk.CmdEndRenderPass(command_buffer);

		// Begin the normal render pass
		Span<VkClearValue> clear_values = stackalloc VkClearValue[2];
		clear_values[0].Color = new Silk.NET.Vulkan.ClearColorValue(0.098f, 0.098f, 0.439f, 1.000f);
		clear_values[1].DepthStencil = new Silk.NET.Vulkan.ClearDepthStencilValue(0.0f, 0); // Reverse-Z clears to 0
		VkRenderPassBeginInfo render_pass_begin_info = default;
		render_pass_begin_info.SType = VkStructureType.RenderPassBeginInfo;
		render_pass_begin_info.RenderPass = mRenderPass;
		JPH.Assert(mImageIndex < mSwapChainFramebuffers.Count);
		render_pass_begin_info.Framebuffer = mSwapChainFramebuffers[(int)mImageIndex];
		render_pass_begin_info.RenderArea.Extent = mSwapChainExtent;
		render_pass_begin_info.ClearValueCount = (uint32)clear_values.Length;
		fixed (VkClearValue* pClearValues = clear_values)
		{
			render_pass_begin_info.PClearValues = pClearValues;
			mVk.CmdBeginRenderPass(command_buffer, &render_pass_begin_info, VkSubpassContents.Inline);
		}

		// Set the view port and scissor rect to the screen size
		UpdateViewPortAndScissorRect(0, 0, mSwapChainExtent.Width, mSwapChainExtent.Height);
	}

	public override void EndFrame()
	{
		VkCommandBuffer command_buffer = GetCommandBuffer();
		mVk.CmdEndRenderPass(command_buffer);

		FatalErrorIfFailed(mVk.EndCommandBuffer(command_buffer));

		Span<VkSemaphore> wait_semaphores = [mImageAvailableSemaphores[(int)mImageIndex]];
		Span<VkSemaphore> signal_semaphores = [mRenderFinishedSemaphores[(int)mImageIndex]];
		Span<VkPipelineStageFlags> wait_stages = [VkPipelineStageFlags.PipelineStageColorAttachmentOutputBit];
		VkSubmitInfo submit_info = default;
		submit_info.SType = VkStructureType.SubmitInfo;
		submit_info.WaitSemaphoreCount = 1;
		submit_info.CommandBufferCount = 1;
		submit_info.PCommandBuffers = &command_buffer;
		submit_info.SignalSemaphoreCount = 1;
		Span<VkSwapchainKHR> swap_chains = [mSwapChain];
		VkPresentInfoKHR present_info = default;
		present_info.SType = VkStructureType.PresentInfoKhr;
		present_info.WaitSemaphoreCount = 1;
		present_info.SwapchainCount = 1;
		fixed (VkSemaphore* pWaitSemaphores = wait_semaphores)
		fixed (VkSemaphore* pSignalSemaphores = signal_semaphores)
		fixed (VkPipelineStageFlags* pWaitStages = wait_stages)
		fixed (VkSwapchainKHR* pSwapChains = swap_chains)
		fixed (uint32* pImageIndices = &mImageIndex)
		fixed (VkFence* pInFlightFence = &mInFlightFences[mFrameIndex])
		{
			submit_info.PWaitSemaphores = pWaitSemaphores;
			submit_info.PWaitDstStageMask = pWaitStages;
			submit_info.PSignalSemaphores = pSignalSemaphores;
			FatalErrorIfFailed(mVk.QueueSubmit(mGraphicsQueue, 1, &submit_info, *pInFlightFence));

			present_info.PWaitSemaphores = pSignalSemaphores;
			present_info.PSwapchains = pSwapChains;
			present_info.PImageIndices = pImageIndices;
			mVkKhrSwapchain.QueuePresent(mPresentQueue, &present_info);
		}

		base.EndFrame();
	}

	public override void SetProjectionMode()
	{
		JPH.Assert(mInFrame);

		// Bind descriptor set for 3d rendering
		fixed (VkDescriptorSet* pDescriptorSet = &mDescriptorSets[mFrameIndex])
			mVk.CmdBindDescriptorSets(GetCommandBuffer(), VkPipelineBindPoint.Graphics, mPipelineLayout, 0, 1, pDescriptorSet, 0, null);
	}

	public override void SetOrthoMode()
	{
		JPH.Assert(mInFrame);

		// Bind descriptor set for 2d rendering
		fixed (VkDescriptorSet* pDescriptorSet = &mDescriptorSetsOrtho[mFrameIndex])
			mVk.CmdBindDescriptorSets(GetCommandBuffer(), VkPipelineBindPoint.Graphics, mPipelineLayout, 0, 1, pDescriptorSet, 0, null);
	}

	public override Texture CreateTexture(Surface inSurface)
	{
		return new TextureVK(this, inSurface);
	}

	public override VertexShader CreateVertexShader(string inName)
	{
		List<uint8> data = ReadData("Shaders/VK/" + inName + ".spv");

		VkShaderModuleCreateInfo create_info = default;
		create_info.SType = VkStructureType.ShaderModuleCreateInfo;
		create_info.CodeSize = (nuint)data.Count;
		VkShaderModule shader_module;
		fixed (uint8* pData = CollectionsMarshal.AsSpan(data))
		{
			create_info.PCode = (uint32*)pData;
			FatalErrorIfFailed(mVk.CreateShaderModule(mDevice, &create_info, null, &shader_module));
		}

		return new VertexShaderVK(this, shader_module);
	}

	public override PixelShader CreatePixelShader(string inName)
	{
		List<uint8> data = ReadData("Shaders/VK/" + inName + ".spv");

		VkShaderModuleCreateInfo create_info = default;
		create_info.SType = VkStructureType.ShaderModuleCreateInfo;
		create_info.CodeSize = (nuint)data.Count;
		VkShaderModule shader_module;
		fixed (uint8* pData = CollectionsMarshal.AsSpan(data))
		{
			create_info.PCode = (uint32*)pData;
			FatalErrorIfFailed(mVk.CreateShaderModule(mDevice, &create_info, null, &shader_module));
		}

		return new PixelShaderVK(this, shader_module);
	}

	public override PipelineState CreatePipelineState(VertexShader inVertexShader, ReadOnlySpan<PipelineState.EInputDescription> inInputDescription, PixelShader inPixelShader, PipelineState.EDrawPass inDrawPass, PipelineState.EFillMode inFillMode, PipelineState.ETopology inTopology, PipelineState.EDepthTest inDepthTest, PipelineState.EBlendMode inBlendMode, PipelineState.ECullMode inCullMode)
	{
		return new PipelineStateVK(this, (VertexShaderVK)inVertexShader, inInputDescription, (PixelShaderVK)inPixelShader, inDrawPass, inFillMode, inTopology, inDepthTest, inBlendMode, inCullMode);
	}

	public override RenderPrimitive CreateRenderPrimitive(PipelineState.ETopology inType)
	{
		return new RenderPrimitiveVK(this);
	}

	public override RenderInstances CreateRenderInstances()
	{
		return new RenderInstancesVK(this);
	}

	public override Texture GetShadowMap() { return mShadowMap; }
	public override void OnWindowResize()
	{
		// If we don't have a surface, the swap chain will be created when the surface is created
		if (mSurface.Handle == 0)
			return;

		mVk.DeviceWaitIdle(mDevice);
		DestroySwapChain();
		CreateSwapChain(mPhysicalDevice);
	}

	public VkDescriptorPool GetDescriptorPool() { return mDescriptorPool; }
	public VkDescriptorSetLayout GetDescriptorSetLayoutTexture() { return mDescriptorSetLayoutTexture; }
	public VkSampler GetTextureSamplerRepeat() { return mTextureSamplerRepeat; }
	public VkSampler GetTextureSamplerShadow() { return mTextureSamplerShadow; }
	public VkRenderPass GetRenderPassShadow() { return mRenderPassShadow; }
	public VkRenderPass GetRenderPass() { return mRenderPass; }
	public VkPipelineLayout GetPipelineLayout() { return mPipelineLayout; }
	public VkCommandBuffer GetCommandBuffer() { JPH.Assert(mInFrame); return mCommandBuffers[mFrameIndex]; }
	public VkCommandBuffer StartTempCommandBuffer()
	{
		VkCommandBufferAllocateInfo alloc_info = default;
		alloc_info.SType = VkStructureType.CommandBufferAllocateInfo;
		alloc_info.Level = VkCommandBufferLevel.Primary;
		alloc_info.CommandPool = mCommandPool;
		alloc_info.CommandBufferCount = 1;

		VkCommandBuffer command_buffer;
		mVk.AllocateCommandBuffers(mDevice, &alloc_info, &command_buffer);

		VkCommandBufferBeginInfo begin_info = default;
		begin_info.SType = VkStructureType.CommandBufferBeginInfo;
		begin_info.Flags = VkCommandBufferUsageFlags.CommandBufferUsageOneTimeSubmitBit;
		mVk.BeginCommandBuffer(command_buffer, &begin_info);

		return command_buffer;
	}

	public void EndTempCommandBuffer(VkCommandBuffer inCommandBuffer)
	{
		mVk.EndCommandBuffer(inCommandBuffer);

		VkSubmitInfo submit_info = default;
		submit_info.SType = VkStructureType.SubmitInfo;
		submit_info.CommandBufferCount = 1;
		submit_info.PCommandBuffers = &inCommandBuffer;

		mVk.QueueSubmit(mGraphicsQueue, 1, &submit_info, default);
		mVk.QueueWaitIdle(mGraphicsQueue); // Inefficient, but we only use this during initialization

		mVk.FreeCommandBuffers(mDevice, mCommandPool, 1, &inCommandBuffer);
	}

	public void CopyBuffer(VkBuffer inSrc, VkBuffer inDst, VkDeviceSize inSize)
	{
		VkCommandBuffer command_buffer = StartTempCommandBuffer();

		VkBufferCopy region = default;
		region.Size = inSize;
		mVk.CmdCopyBuffer(command_buffer, inSrc, inDst, 1, &region);

		EndTempCommandBuffer(command_buffer);
	}

	[SkipLocalsInit]
	public void CreateDeviceLocalBuffer(void* inData, VkDeviceSize inSize, VkBufferUsageFlags inUsage, out BufferVK outBuffer)
	{
		outBuffer = default;

		BufferVK staging_buffer;
		Unsafe.SkipInit(out staging_buffer);
		CreateBuffer(inSize, VkBufferUsageFlags.BufferUsageTransferSrcBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit, out staging_buffer);

		void* data = MapBuffer(ref staging_buffer);
		new ReadOnlySpan<byte>(inData, (int)(size_t)inSize).CopyTo(new Span<byte>(data, (int)(size_t)inSize));
		UnmapBuffer(ref staging_buffer);

		CreateBuffer(inSize, inUsage | VkBufferUsageFlags.BufferUsageTransferDstBit, VkMemoryPropertyFlags.MemoryPropertyDeviceLocalBit, out outBuffer);

		CopyBuffer(staging_buffer.mBuffer, outBuffer.mBuffer, inSize);

		FreeBuffer(ref staging_buffer);
	}

	public void CreateImage(uint32 inWidth, uint32 inHeight, VkFormat inFormat, VkImageTiling inTiling, VkImageUsageFlags inUsage, VkMemoryPropertyFlags inProperties, out VkImage outImage, MemoryVK ioMemory)
	{
		outImage = default;

		VkImageCreateInfo image_info = default;
		image_info.SType = VkStructureType.ImageCreateInfo;
		image_info.ImageType = VkImageType.ImageType2D;
		image_info.Extent.Width = inWidth;
		image_info.Extent.Height = inHeight;
		image_info.Extent.Depth = 1;
		image_info.MipLevels = 1;
		image_info.ArrayLayers = 1;
		image_info.Format = inFormat;
		image_info.Tiling = inTiling;
		image_info.InitialLayout = VkImageLayout.Undefined;
		image_info.Usage = inUsage;
		image_info.Samples = VkSampleCountFlags.SampleCount1Bit;
		image_info.SharingMode = VkSharingMode.Exclusive;
		fixed (VkImage* pOutImage = &outImage)
			FatalErrorIfFailed(mVk.CreateImage(mDevice, &image_info, null, pOutImage));

		VkMemoryRequirements mem_requirements;
		mVk.GetImageMemoryRequirements(mDevice, outImage, &mem_requirements);

		AllocateMemory(mem_requirements.Size, mem_requirements.MemoryTypeBits, inProperties, ioMemory);

		mVk.BindImageMemory(mDevice, outImage, ioMemory.mMemory, 0);
	}

	public void DestroyImage(VkImage inImage, MemoryVK ioMemory)
	{
		mVk.DestroyImage(mDevice, inImage, null);

		FreeMemory(ioMemory);
	}

	public VkImageView CreateImageView(VkImage inImage, VkFormat inFormat, VkImageAspectFlags inAspectFlags)
	{
		VkImageViewCreateInfo view_info = default;
		view_info.SType = VkStructureType.ImageViewCreateInfo;
		view_info.Image = inImage;
		view_info.ViewType = VkImageViewType.ImageViewType2D;
		view_info.Format = inFormat;
		view_info.SubresourceRange.AspectMask = inAspectFlags;
		view_info.SubresourceRange.LevelCount = 1;
		view_info.SubresourceRange.LayerCount = 1;

		VkImageView image_view;
		FatalErrorIfFailed(mVk.CreateImageView(mDevice, &view_info, null, &image_view));

		return image_view;
	}

	public VkFormat FindDepthFormat()
	{
		Span<VkFormat> candidates = [VkFormat.D32Sfloat, VkFormat.D32SfloatS8Uint, VkFormat.D24UnormS8Uint];
		foreach (VkFormat format in candidates)
		{
			VkFormatProperties props;
			mVk.GetPhysicalDeviceFormatProperties(mPhysicalDevice, format, &props);

			if ((props.OptimalTilingFeatures & VkFormatFeatureFlags.FormatFeatureDepthStencilAttachmentBit) == VkFormatFeatureFlags.FormatFeatureDepthStencilAttachmentBit)
				return format;
		}

		FatalError("Failed to find format!");
		return default;
	}

	public bool SupportsWireframe() { return mSupportsWireframe; }
	public void FreeBufferDelayed(in BufferVK inBuffer) { mPerFrameFreedBuffers[mFrameIndex].Add(inBuffer); }

	// Vulkan instance function pointers

	// Vulkan device function pointers

	// Callbacks from ComputeSystemVKImpl
	protected void OnInstanceCreated()
	{
		// Load instance-level Vulkan functions
		mVk.TryGetInstanceExtension(mInstance, out mCompute.mVkKhrSurface);

		CreateSurface();
	}

	protected void GetInstanceExtensions(List<string> outExtensions)
	{
		outExtensions.AddRange(((ApplicationWindowSilk)mWindow).GetRequiredInstanceExtensions());
	}

	protected void GetDeviceExtensions(List<string> outExtensions)
	{
		outExtensions.Add(KhrSwapchain.ExtensionName);
	}

	protected void GetEnabledFeatures(ref VkPhysicalDeviceFeatures2 ioFeatures)
	{
		// Enable wireframe rendering if supported (e.g. many Mali GPUs on Android don't support it)
		VkPhysicalDeviceFeatures2 supported_features2 = default;
		supported_features2.SType = VkStructureType.PhysicalDeviceFeatures2;
		mVk.GetPhysicalDeviceFeatures2(mPhysicalDevice, &supported_features2);
		mSupportsWireframe = supported_features2.Features.FillModeNonSolid == Vk.True;
		if (mSupportsWireframe)
			ioFeatures.Features.FillModeNonSolid = Vk.True;
		else
			Trace("VK: Device does not support fillModeNonSolid, wireframe will be drawn as solid");
	}

	protected bool HasPresentSupport(VkPhysicalDevice inDevice, uint32 inQueueFamilyIndex)
	{
		VkBool32 present_support = false;
		mVkKhrSurface.GetPhysicalDeviceSurfaceSupport(inDevice, inQueueFamilyIndex, mSurface, &present_support);
		return present_support == Vk.True;
	}

	protected VkSurfaceFormatKHR SelectFormat(VkPhysicalDevice inDevice)
	{
		uint32 format_count;
		mVkKhrSurface.GetPhysicalDeviceSurfaceFormats(inDevice, mSurface, &format_count, null);
		if (format_count == 0)
			return new VkSurfaceFormatKHR { Format = VkFormat.Undefined, ColorSpace = VkColorSpaceKHR.ColorSpaceSrgbNonlinearKhr };
		List<VkSurfaceFormatKHR> formats = new List<VkSurfaceFormatKHR>();
		formats.Resize((int)format_count);
		fixed (VkSurfaceFormatKHR* pFormats = CollectionsMarshal.AsSpan(formats))
			mVkKhrSurface.GetPhysicalDeviceSurfaceFormats(inDevice, mSurface, &format_count, pFormats);

		// Select BGRA8 / RGBA8 UNORM format if available, otherwise the 1st format
		foreach (VkSurfaceFormatKHR format in formats)
			if ((format.Format == VkFormat.B8G8R8A8Unorm || format.Format == VkFormat.R8G8B8A8Unorm) && format.ColorSpace == VkColorSpaceKHR.ColorSpaceSrgbNonlinearKhr)
				return format;
		return formats[0];
	}

	private void CreateSurface()
	{
		mSurface = ((ApplicationWindowSilk)mWindow).CreateSurface(mInstance);
	}

	private void CreateSwapChain(VkPhysicalDevice inDevice)
	{
		// Check if we have a surface
		if (mSurface.Handle == 0)
			return;

		// Select the format
		VkSurfaceFormatKHR format = SelectFormat(inDevice);
		mSwapChainImageFormat = format.Format;

		// Determine swap chain extent
		VkSurfaceCapabilitiesKHR capabilities;
		mVkKhrSurface.GetPhysicalDeviceSurfaceCapabilities(inDevice, mSurface, &capabilities);
		mSwapChainExtent = capabilities.CurrentExtent;
		if (mSwapChainExtent.Width == uint.MaxValue || mSwapChainExtent.Height == uint.MaxValue)
			mSwapChainExtent = new VkExtent2D { Width = (uint32)mWindow.GetWindowWidth(), Height = (uint32)mWindow.GetWindowHeight() };
		mSwapChainExtent.Width = Clamp(mSwapChainExtent.Width, capabilities.MinImageExtent.Width, capabilities.MaxImageExtent.Width);
		mSwapChainExtent.Height = Clamp(mSwapChainExtent.Height, capabilities.MinImageExtent.Height, capabilities.MaxImageExtent.Height);
		Trace($"VK: Create swap chain {mSwapChainExtent.Width}x{mSwapChainExtent.Height}");

		// Early out if our window has been minimized
		if (mSwapChainExtent.Width == 0 || mSwapChainExtent.Height == 0)
			return;

		// Create the swap chain
		uint32 desired_image_count = ((capabilities.MaxImageCount < cFrameCount ? capabilities.MaxImageCount : cFrameCount) < capabilities.MinImageCount ? capabilities.MinImageCount : (capabilities.MaxImageCount < cFrameCount ? capabilities.MaxImageCount : cFrameCount));
		VkSwapchainCreateInfoKHR swapchain_create_info = default;
		swapchain_create_info.SType = VkStructureType.SwapchainCreateInfoKhr;
		swapchain_create_info.Surface = mSurface;
		swapchain_create_info.MinImageCount = desired_image_count;
		swapchain_create_info.ImageFormat = format.Format;
		swapchain_create_info.ImageColorSpace = format.ColorSpace;
		swapchain_create_info.ImageExtent = mSwapChainExtent;
		swapchain_create_info.ImageArrayLayers = 1;
		swapchain_create_info.ImageUsage = VkImageUsageFlags.ImageUsageColorAttachmentBit;
		Span<uint32> queue_family_indices = [mGraphicsQueueIndex, mPresentQueueIndex];
		fixed (uint32* pQueueFamilyIndices = queue_family_indices)
		{
			if (mGraphicsQueueIndex != mPresentQueueIndex)
			{
				swapchain_create_info.ImageSharingMode = VkSharingMode.Concurrent;
				swapchain_create_info.QueueFamilyIndexCount = 2;
				swapchain_create_info.PQueueFamilyIndices = pQueueFamilyIndices;
			}
			else
			{
				swapchain_create_info.ImageSharingMode = VkSharingMode.Exclusive;
			}
			swapchain_create_info.ImageSharingMode = VkSharingMode.Exclusive;
			swapchain_create_info.PreTransform = capabilities.CurrentTransform;
			swapchain_create_info.CompositeAlpha = VkCompositeAlphaFlagsKHR.CompositeAlphaOpaqueBitKhr;
			foreach (VkCompositeAlphaFlagsKHR composite_alpha in (ReadOnlySpan<VkCompositeAlphaFlagsKHR>)[VkCompositeAlphaFlagsKHR.CompositeAlphaOpaqueBitKhr, VkCompositeAlphaFlagsKHR.CompositeAlphaInheritBitKhr, VkCompositeAlphaFlagsKHR.CompositeAlphaPreMultipliedBitKhr, VkCompositeAlphaFlagsKHR.CompositeAlphaPostMultipliedBitKhr])
				if ((capabilities.SupportedCompositeAlpha & composite_alpha) != 0)
				{
					// Select the first supported mode (Android e.g. may not support opaque)
					swapchain_create_info.CompositeAlpha = composite_alpha;
					break;
				}
			swapchain_create_info.PresentMode = VkPresentModeKHR.PresentModeFifoKhr;
			swapchain_create_info.Clipped = Vk.True;
			fixed (VkSwapchainKHR* pSwapChain = &mSwapChain)
				FatalErrorIfFailed(mVkKhrSwapchain.CreateSwapchain(mDevice, &swapchain_create_info, null, pSwapChain));
		}

		// Get the actual swap chain image count
		uint32 image_count;
		FatalErrorIfFailed(mVkKhrSwapchain.GetSwapchainImages(mDevice, mSwapChain, &image_count, null));

		// Get the swap chain images
		mSwapChainImages.Resize((int)image_count);
		fixed (VkImage* pSwapChainImages = CollectionsMarshal.AsSpan(mSwapChainImages))
			FatalErrorIfFailed(mVkKhrSwapchain.GetSwapchainImages(mDevice, mSwapChain, &image_count, pSwapChainImages));

		// Create image views
		mSwapChainImageViews.Resize((int)image_count);
		for (uint32 i = 0; i < image_count; ++i)
			mSwapChainImageViews[(int)i] = CreateImageView(mSwapChainImages[(int)i], mSwapChainImageFormat, VkImageAspectFlags.ImageAspectColorBit);

		// Create depth buffer
		VkFormat depth_format = FindDepthFormat();
		VkImageUsageFlags depth_usage = VkImageUsageFlags.ImageUsageDepthStencilAttachmentBit;
		VkMemoryPropertyFlags depth_memory_properties = VkMemoryPropertyFlags.MemoryPropertyDeviceLocalBit;

		// Test and utilize support for transient memory for the depth buffer
		VkImageFormatProperties depth_transient_properties = default;
		VkResult depth_transient_support = mVk.GetPhysicalDeviceImageFormatProperties(mPhysicalDevice, depth_format, VkImageType.ImageType2D, VkImageTiling.Optimal, depth_usage | VkImageUsageFlags.ImageUsageTransientAttachmentBit, 0, &depth_transient_properties);
		if (depth_transient_support == VkResult.Success)
		{
			depth_usage |= VkImageUsageFlags.ImageUsageTransientAttachmentBit;

			// Test and utilize lazily allocated memory for the depth buffer
			for (size_t i = 0; i < mMemoryProperties.MemoryTypeCount; i++)
				if ((mMemoryProperties.MemoryTypes[(int)i].PropertyFlags & VkMemoryPropertyFlags.MemoryPropertyLazilyAllocatedBit) != 0)
				{
					depth_memory_properties = VkMemoryPropertyFlags.MemoryPropertyLazilyAllocatedBit;
					break;
				}
		}

		CreateImage(mSwapChainExtent.Width, mSwapChainExtent.Height, depth_format, VkImageTiling.Optimal, depth_usage, depth_memory_properties, out mDepthImage, mDepthImageMemory);
		mDepthImageView = CreateImageView(mDepthImage, depth_format, VkImageAspectFlags.ImageAspectDepthBit);

		// Create frame buffers for the normal pass
		mSwapChainFramebuffers.Resize((int)image_count);
		for (size_t i = 0; i < (size_t)mSwapChainFramebuffers.Count; i++)
		{
			Span<VkImageView> attachments = [mSwapChainImageViews[(int)i], mDepthImageView];
			VkFramebufferCreateInfo frame_buffer_info = default;
			frame_buffer_info.SType = VkStructureType.FramebufferCreateInfo;
			frame_buffer_info.RenderPass = mRenderPass;
			frame_buffer_info.AttachmentCount = (uint32)attachments.Length;
			frame_buffer_info.Width = mSwapChainExtent.Width;
			frame_buffer_info.Height = mSwapChainExtent.Height;
			frame_buffer_info.Layers = 1;
			fixed (VkImageView* pAttachments = attachments)
			fixed (VkFramebuffer* pFrameBuffer = &CollectionsMarshal.AsSpan(mSwapChainFramebuffers)[(int)i])
			{
				frame_buffer_info.PAttachments = pAttachments;
				FatalErrorIfFailed(mVk.CreateFramebuffer(mDevice, &frame_buffer_info, null, pFrameBuffer));
			}
		}

		// Allocate space to remember the image available semaphores
		mImageAvailableSemaphores.Resize((int)image_count, default);

		// Allocate the render finished semaphores
		mRenderFinishedSemaphores.Resize((int)image_count, default);
		for (uint32 i = 0; i < image_count; ++i)
			mRenderFinishedSemaphores[(int)i] = AllocateSemaphore();
	}

	private void DestroySwapChain()
	{
		// Destroy semaphores
		foreach (VkSemaphore semaphore in mImageAvailableSemaphores)
			mVk.DestroySemaphore(mDevice, semaphore, null);
		mImageAvailableSemaphores.Clear();

		foreach (VkSemaphore semaphore in mRenderFinishedSemaphores)
			mVk.DestroySemaphore(mDevice, semaphore, null);
		mRenderFinishedSemaphores.Clear();

		foreach (VkSemaphore semaphore in mAvailableSemaphores)
			mVk.DestroySemaphore(mDevice, semaphore, null);
		mAvailableSemaphores.Clear();

		// Destroy depth buffer
		if (mDepthImageView.Handle != 0)
		{
			mVk.DestroyImageView(mDevice, mDepthImageView, null);
			mDepthImageView = default;

			DestroyImage(mDepthImage, mDepthImageMemory);
			mDepthImage = default;
		}

		foreach (VkFramebuffer frame_buffer in mSwapChainFramebuffers)
			mVk.DestroyFramebuffer(mDevice, frame_buffer, null);
		mSwapChainFramebuffers.Clear();

		foreach (VkImageView view in mSwapChainImageViews)
			mVk.DestroyImageView(mDevice, view, null);
		mSwapChainImageViews.Clear();

		mSwapChainImages.Clear();

		if (mSwapChain.Handle != 0)
		{
			mVkKhrSwapchain.DestroySwapchain(mDevice, mSwapChain, null);
			mSwapChain = default;
		}
	}

	private void UpdateViewPortAndScissorRect(int32 inX, int32 inY, uint32 inWidth, uint32 inHeight)
	{
		VkCommandBuffer command_buffer = GetCommandBuffer();

		// Update the view port rect
		VkViewport viewport = default;
		viewport.X = (float)inX;
		viewport.Y = (float)inY;
		viewport.Width = (float)inWidth;
		viewport.Height = (float)inHeight;
		viewport.MinDepth = 0.0f;
		viewport.MaxDepth = 1.0f;
		mVk.CmdSetViewport(command_buffer, 0, 1, &viewport);

		// Update the scissor rect
		VkRect2D scissor = default;
		scissor.Offset = new Silk.NET.Vulkan.Offset2D { X = inX, Y = inY };
		scissor.Extent = new VkExtent2D { Width = inWidth, Height = inHeight };
		mVk.CmdSetScissor(command_buffer, 0, 1, &scissor);
	}

	private VkSemaphore AllocateSemaphore()
	{
		VkSemaphore semaphore;

		if (mAvailableSemaphores.Count == 0)
		{
			VkSemaphoreCreateInfo semaphore_info = default;
			semaphore_info.SType = VkStructureType.SemaphoreCreateInfo;
			FatalErrorIfFailed(mVk.CreateSemaphore(mDevice, &semaphore_info, null, &semaphore));
		}
		else
		{
			semaphore = mAvailableSemaphores[^1];
			mAvailableSemaphores.RemoveAt(mAvailableSemaphores.Count - 1);
		}

		return semaphore;
	}

	private void FreeSemaphore(VkSemaphore inSemaphore)
	{
		if (inSemaphore.Handle != 0)
			mAvailableSemaphores.Add(inSemaphore);
	}

	private VkSurfaceKHR mSurface = default;
	/// <summary>If the device supports fillModeNonSolid</summary>
	private bool mSupportsWireframe = false;
	private VkSwapchainKHR mSwapChain = default;
	private bool mSubOptimalSwapChain = false;
	private List<VkImage> mSwapChainImages = new List<VkImage>();
	private VkFormat mSwapChainImageFormat;
	private VkExtent2D mSwapChainExtent;
	private List<VkImageView> mSwapChainImageViews = new List<VkImageView>();
	private VkImage mDepthImage = default;
	private MemoryVK mDepthImageMemory = new MemoryVK();
	private VkImageView mDepthImageView = default;
	private VkDescriptorSetLayout mDescriptorSetLayoutUBO = default;
	private VkDescriptorSetLayout mDescriptorSetLayoutTexture = default;
	private VkDescriptorPool mDescriptorPool = default;
	private VkDescriptorSet[] mDescriptorSets = new VkDescriptorSet[cFrameCount];
	private VkDescriptorSet[] mDescriptorSetsOrtho = new VkDescriptorSet[cFrameCount];
	private VkSampler mTextureSamplerShadow = default;
	private VkSampler mTextureSamplerRepeat = default;
	private VkRenderPass mRenderPassShadow = default;
	private VkRenderPass mRenderPass = default;
	private VkPipelineLayout mPipelineLayout = default;
	private VkFramebuffer mShadowFrameBuffer = default;
	private List<VkFramebuffer> mSwapChainFramebuffers = new List<VkFramebuffer>();
	private uint32 mImageIndex = 0;
	private VkCommandPool mCommandPool = default;
	private VkCommandBuffer[] mCommandBuffers = new VkCommandBuffer[cFrameCount];
	private List<VkSemaphore> mAvailableSemaphores = new List<VkSemaphore>();
	private List<VkSemaphore> mImageAvailableSemaphores = new List<VkSemaphore>();
	private List<VkSemaphore> mRenderFinishedSemaphores = new List<VkSemaphore>();
	private VkFence[] mInFlightFences = new VkFence[cFrameCount];
	private TextureVK mShadowMap;
	private ComputeBuffer[] mVertexShaderConstantBufferProjection = new ComputeBuffer[cFrameCount];
	private ComputeBuffer[] mVertexShaderConstantBufferOrtho = new ComputeBuffer[cFrameCount];
	private ComputeBuffer[] mPixelShaderConstantBuffer = new ComputeBuffer[cFrameCount];
	private List<BufferVK>[] mPerFrameFreedBuffers = new List<BufferVK>[cFrameCount];
}

// extern Renderer *CreateRendererVK();

// The default renderer is Vulkan if we don't have DirectX 12 or Metal

public partial class Renderer
{
	public static Renderer sCreate()
	{
		return new RendererVK();
	}
}

public static partial class TestFrameworkGlobals
{
	public static Renderer CreateRendererVK()
	{
		return new RendererVK();
	}
}

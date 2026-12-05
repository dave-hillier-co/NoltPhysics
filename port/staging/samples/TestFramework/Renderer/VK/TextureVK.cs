// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class TextureVK : Texture, IGPUResource
{
	/// <summary>
	/// Constructor, called by Renderer::CreateTextureVK
	/// </summary>
	public unsafe TextureVK(RendererVK inRenderer, Surface inSurface) : base(inSurface.GetWidth(), inSurface.GetHeight())	// Create a normal TextureVK
	{
		mRenderer = inRenderer;
		ESurfaceFormat format = inSurface.GetFormat();
		VkFormat vk_format = VkFormat.B8G8R8A8Unorm;
		switch (format)
		{
		case ESurfaceFormat.A4L4:			vk_format = VkFormat.R8G8Unorm;					format = ESurfaceFormat.A8L8; break;
		case ESurfaceFormat.L8:				vk_format = VkFormat.R8Unorm;					break;
		case ESurfaceFormat.A8:				vk_format = VkFormat.A8UnormKhr;				break;
		case ESurfaceFormat.A8L8:			vk_format = VkFormat.R8G8Unorm;					break;
		case ESurfaceFormat.R5G6B5:			vk_format = VkFormat.B5G6R5UnormPack16;			break;
		case ESurfaceFormat.X1R5G5B5:		vk_format = VkFormat.B5G5R5A1UnormPack16;		format = ESurfaceFormat.A1R5G5B5; break;
		case ESurfaceFormat.X4R4G4B4:		vk_format = VkFormat.B4G4R4A4UnormPack16;		format = ESurfaceFormat.A4R4G4B4; break;
		case ESurfaceFormat.A1R5G5B5:		vk_format = VkFormat.B5G5R5A1UnormPack16;		break;
		case ESurfaceFormat.A4R4G4B4:		vk_format = VkFormat.B4G4R4A4UnormPack16;		break;
		case ESurfaceFormat.R8G8B8:			vk_format = VkFormat.B8G8R8Unorm;				break;
		case ESurfaceFormat.B8G8R8:			vk_format = VkFormat.B8G8R8Unorm;				break;
		case ESurfaceFormat.X8R8G8B8:		vk_format = VkFormat.B8G8R8A8Unorm;				format = ESurfaceFormat.A8R8G8B8; break;
		case ESurfaceFormat.X8B8G8R8:		vk_format = VkFormat.B8G8R8A8Unorm;				format = ESurfaceFormat.X8R8G8B8; break;
		case ESurfaceFormat.A8R8G8B8:		vk_format = VkFormat.B8G8R8A8Unorm;				break;
		case ESurfaceFormat.A8B8G8R8:		vk_format = VkFormat.B8G8R8A8Unorm;				format = ESurfaceFormat.A8R8G8B8; break;
		case ESurfaceFormat.Invalid:
		default:							JPH.Assert(false);								break;
		}

		// Blit the surface to another temporary surface if the format changed
		Surface surface = inSurface;
		Surface tmp = null;
		if (format != inSurface.GetFormat())
		{
			tmp = new SoftwareSurface(mWidth, mHeight, format);
			BlitSurface(inSurface, tmp);
			surface = tmp;
		}

		int bpp = surface.GetBytesPerPixel();
		VkDeviceSize image_size = (VkDeviceSize)mWidth * (VkDeviceSize)mHeight * (VkDeviceSize)bpp;

		BufferVK staging_buffer;
		mRenderer.CreateBuffer(image_size, VkBufferUsageFlags.BufferUsageTransferSrcBit, VkMemoryPropertyFlags.MemoryPropertyHostVisibleBit | VkMemoryPropertyFlags.MemoryPropertyHostCoherentBit, staging_buffer);

		// Copy data to upload texture
		surface.Lock(ESurfaceLockMode.Read);
		void* data = mRenderer.MapBuffer(staging_buffer);
		for (int y = 0; y < mHeight; ++y)
			// PORT-TODO(memory): memcpy of one row into mapped memory from the surface data; no span form is known for these pointers
			memcpy((uint8*)data + y * mWidth * bpp, surface.GetData() + y * surface.GetStride(), mWidth * bpp);
		mRenderer.UnmapBuffer(staging_buffer);
		surface.UnLock();

		// Create destination image
		mRenderer.CreateImage(mWidth, mHeight, vk_format, VkImageTiling.Optimal, VkImageUsageFlags.ImageUsageTransferDstBit | VkImageUsageFlags.ImageUsageSampledBit, VkMemoryPropertyFlags.MemoryPropertyDeviceLocalBit, mImage, mImageMemory);

		VkCommandBuffer command_buffer = mRenderer.StartTempCommandBuffer();

		// Make the image suitable for transferring to
		TransitionImageLayout(command_buffer, mImage, vk_format, VkImageLayout.Undefined, VkImageLayout.TransferDstOptimal);

		// Copy the data to the destination image
		VkBufferImageCopy region = default;
		region.ImageSubresource.AspectMask = VkImageAspectFlags.ImageAspectColorBit;
		region.ImageSubresource.LayerCount = 1;
		region.ImageExtent = new VkExtent3D { Width = (uint32)mWidth, Height = (uint32)mHeight, Depth = 1 };
		mRenderer.mVk.CmdCopyBufferToImage(command_buffer, staging_buffer.mBuffer, mImage, VkImageLayout.TransferDstOptimal, 1, &region);

		// Make the image suitable for sampling
		TransitionImageLayout(command_buffer, mImage, vk_format, VkImageLayout.TransferDstOptimal, VkImageLayout.ShaderReadOnlyOptimal);

		mRenderer.EndTempCommandBuffer(command_buffer);

		// Destroy temporary buffer
		mRenderer.FreeBuffer(staging_buffer);

		CreateImageViewAndDescriptorSet(vk_format, VkImageAspectFlags.ImageAspectColorBit, mRenderer.GetTextureSamplerRepeat());
	}

	public TextureVK(RendererVK inRenderer, int inWidth, int inHeight) : base(inWidth, inHeight)	// Create a render target (depth only)
	{
		mRenderer = inRenderer;
		VkFormat vk_format = mRenderer.FindDepthFormat();

		// Create render target
		mRenderer.CreateImage(mWidth, mHeight, vk_format, VkImageTiling.Optimal, VkImageUsageFlags.ImageUsageInputAttachmentBit | VkImageUsageFlags.ImageUsageDepthStencilAttachmentBit | VkImageUsageFlags.ImageUsageSampledBit, VkMemoryPropertyFlags.MemoryPropertyDeviceLocalBit, mImage, mImageMemory);

		CreateImageViewAndDescriptorSet(vk_format, VkImageAspectFlags.ImageAspectDepthBit, mRenderer.GetTextureSamplerShadow());
	}

	~TextureVK()
	{
		mRenderer.EnqueueRelease(this);
	}

	public unsafe void ReleaseGPU()
	{
		if (mImage.Handle != 0)
		{
			VkDevice device = mRenderer.GetDevice();

			mRenderer.mVk.DeviceWaitIdle(device);

			mRenderer.mVk.DestroyImageView(device, mImageView, null);

			mRenderer.DestroyImage(mImage, mImageMemory);
		}
	}

	/// <summary>
	/// Bind texture to the pixel shader
	/// </summary>
	public override unsafe void Bind()
	{
		if (mDescriptorSet.Handle != 0)
		{
			fixed (VkDescriptorSet* descriptor_set_ptr = &mDescriptorSet)
			{
				mRenderer.mVk.CmdBindDescriptorSets(mRenderer.GetCommandBuffer(), VkPipelineBindPoint.Graphics, mRenderer.GetPipelineLayout(), 1, 1, descriptor_set_ptr, 0, null);
			}
		}
	}

	public VkImageView GetImageView() { return mImageView; }

	private unsafe void CreateImageViewAndDescriptorSet(VkFormat inFormat, VkImageAspectFlags inAspectFlags, VkSampler inSampler)
	{
		VkDevice device = mRenderer.GetDevice();

		// Create image view
		mImageView = mRenderer.CreateImageView(mImage, inFormat, inAspectFlags);

		// Allocate descriptor set for binding the texture
		VkDescriptorSetLayout layout = mRenderer.GetDescriptorSetLayoutTexture();
		VkDescriptorSetAllocateInfo descriptor_set_alloc_info = default;
		descriptor_set_alloc_info.SType = VkStructureType.DescriptorSetAllocateInfo;
		descriptor_set_alloc_info.DescriptorPool = mRenderer.GetDescriptorPool();
		descriptor_set_alloc_info.DescriptorSetCount = 1;
		descriptor_set_alloc_info.PSetLayouts = &layout;
		fixed (VkDescriptorSet* descriptor_set_ptr = &mDescriptorSet)
		{
			FatalErrorIfFailed(mRenderer.mVk.AllocateDescriptorSets(device, &descriptor_set_alloc_info, descriptor_set_ptr));
		}

		VkDescriptorImageInfo image_info = default;
		image_info.ImageLayout = VkImageLayout.ShaderReadOnlyOptimal;
		image_info.ImageView = mImageView;
		image_info.Sampler = inSampler;

		VkWriteDescriptorSet descriptor_write = default;
		descriptor_write.SType = VkStructureType.WriteDescriptorSet;
		descriptor_write.DstSet = mDescriptorSet;
		descriptor_write.DstBinding = 0;
		descriptor_write.DstArrayElement = 0;
		descriptor_write.DescriptorType = VkDescriptorType.CombinedImageSampler;
		descriptor_write.DescriptorCount = 1;
		descriptor_write.PImageInfo = &image_info;
		mRenderer.mVk.UpdateDescriptorSets(device, 1, &descriptor_write, 0, null);
	}

	private unsafe void TransitionImageLayout(VkCommandBuffer inCommandBuffer, VkImage inImage, VkFormat inFormat, VkImageLayout inOldLayout, VkImageLayout inNewLayout)
	{
		VkImageMemoryBarrier barrier = default;
		barrier.SType = VkStructureType.ImageMemoryBarrier;
		barrier.OldLayout = inOldLayout;
		barrier.NewLayout = inNewLayout;
		barrier.SrcQueueFamilyIndex = Vk.QueueFamilyIgnored;
		barrier.DstQueueFamilyIndex = Vk.QueueFamilyIgnored;
		barrier.Image = inImage;
		barrier.SubresourceRange.AspectMask = VkImageAspectFlags.ImageAspectColorBit;
		barrier.SubresourceRange.LevelCount = 1;
		barrier.SubresourceRange.LayerCount = 1;

		if (inOldLayout == VkImageLayout.Undefined && inNewLayout == VkImageLayout.TransferDstOptimal)
		{
			barrier.SrcAccessMask = 0;
			barrier.DstAccessMask = VkAccessFlags.AccessTransferWriteBit;
			mRenderer.mVk.CmdPipelineBarrier(inCommandBuffer, VkPipelineStageFlags.PipelineStageTopOfPipeBit, VkPipelineStageFlags.PipelineStageTransferBit, 0, 0, null, 0, null, 1, &barrier);
		}
		else if (inOldLayout == VkImageLayout.TransferDstOptimal && inNewLayout == VkImageLayout.ShaderReadOnlyOptimal)
		{
			barrier.SrcAccessMask = VkAccessFlags.AccessTransferWriteBit;
			barrier.DstAccessMask = VkAccessFlags.AccessShaderReadBit;
			mRenderer.mVk.CmdPipelineBarrier(inCommandBuffer, VkPipelineStageFlags.PipelineStageTransferBit, VkPipelineStageFlags.PipelineStageFragmentShaderBit, 0, 0, null, 0, null, 1, &barrier);
		}
	}

	private RendererVK mRenderer;
	private VkImage mImage = default;
	private MemoryVK mImageMemory = new MemoryVK();
	private VkImageView mImageView = default;
	private VkDescriptorSet mDescriptorSet = default;
}

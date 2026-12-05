// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>Simple wrapper class to manage a Vulkan memory block</summary>
public unsafe class MemoryVK
{
	// ~MemoryVK()
	// {
	// 	// We should have unmapped and freed the block before destruction
	// 	// JPH_ASSERT(mMappedCount == 0);
	// 	// JPH_ASSERT(mMemory == VK_NULL_HANDLE);
	// }

	/// <summary>The Vulkan memory handle</summary>
	public VkDeviceMemory mMemory = default;

	/// <summary>Size of the memory block</summary>
	public VkDeviceSize mSize = 0;

	/// <summary>Size of each of the buffers that this memory block has been divided into</summary>
	public VkDeviceSize mBufferSize = 0;

	/// <summary>Vulkan memory properties used to allocate this block</summary>
	public VkMemoryPropertyFlags mProperties = 0;

	/// <summary>How often buffers using this memory block were mapped</summary>
	public int mMappedCount = 0;

	/// <summary>The CPU address of the memory block when mapped</summary>
	public void* mMappedPtr = null;
}

/// <summary>Simple wrapper class to manage a Vulkan buffer</summary>
public struct BufferVK
{
	/// <summary>The memory block that contains the buffer (note that filling this in is optional if you do your own buffer allocation)</summary>
	public MemoryVK mMemory;

	/// <summary>The Vulkan buffer handle</summary>
	public VkBuffer mBuffer = default;

	/// <summary>Offset in the memory block where the buffer starts</summary>
	public VkDeviceSize mOffset = 0;

	/// <summary>Real size of the buffer</summary>
	public VkDeviceSize mSize = 0;

	public BufferVK()
	{
	}
}

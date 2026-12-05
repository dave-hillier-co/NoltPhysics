// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// This extends ComputeSystemVK to provide a default implementation for memory allocation and mapping.
/// It uses a simple block based allocator to reduce the number of allocations done to Vulkan.
/// </summary>
public class ComputeSystemVKWithAllocator : ComputeSystemVK
{
	// Initialize the compute system
	// PORT-TODO(type): ComputeSystemResult is not in the struct-or-class table, so outResult is passed plainly until its kind is confirmed
	public bool Initialize(VkInstance inInstance, VkPhysicalDevice inPhysicalDevice, VkDevice inDevice, uint32 inComputeQueueIndex, ComputeSystemResult outResult)
	{
		return base.Initialize(inPhysicalDevice, inDevice, inComputeQueueIndex, outResult);
	}

	/// <summary>
	/// Allow the application to override buffer creation and memory mapping in case it uses its own allocator
	/// </summary>
	[SkipLocalsInit]
	public override unsafe bool CreateBuffer(VkDeviceSize inSize, VkBufferUsageFlags inUsage, VkMemoryPropertyFlags inProperties, out BufferVK outBuffer)
	{
		outBuffer = new BufferVK();

		// Create a new buffer
		outBuffer.mSize = inSize;

		VkBufferCreateInfo create_info = default;
		create_info.SType = VkStructureType.BufferCreateInfo;
		create_info.Size = inSize;
		create_info.Usage = inUsage;
		create_info.SharingMode = VkSharingMode.Exclusive;
		bool create_failed;
		fixed (VkBuffer* buffer_ptr = &outBuffer.mBuffer)
		{
			create_failed = VKFailed(mVk.CreateBuffer(mDevice, &create_info, null, buffer_ptr));
		}
		if (create_failed)
		{
			outBuffer.mBuffer = default;
			return false;
		}

		Unsafe.SkipInit(out VkMemoryRequirements mem_requirements);
		mVk.GetBufferMemoryRequirements(mDevice, outBuffer.mBuffer, &mem_requirements);

		if (mem_requirements.Size > cMaxAllocSize)
		{
			// Allocate block directly
			MemoryVK memory_vk = new MemoryVK();
			memory_vk.mBufferSize = mem_requirements.Size;
			AllocateMemory(mem_requirements.Size, mem_requirements.MemoryTypeBits, inProperties, memory_vk);
			outBuffer.mMemory = memory_vk;
			outBuffer.mOffset = 0;
		}
		else
		{
			// Round allocation to the next power of 2 so that we can use a simple block based allocator
			VkDeviceSize buffer_size = ((VkDeviceSize)GetNextPowerOf2((uint32)mem_requirements.Size) < cMinAllocSize) ? cMinAllocSize : (VkDeviceSize)GetNextPowerOf2((uint32)mem_requirements.Size);

			// Ensure that we have memory available from the right pool
			List<Memory> mem_array = mMemoryCache.try_emplace(new MemoryKey { mSize = buffer_size, mProperties = inProperties }, new List<Memory>()).Item1.GetValue().Item2;
			if (mem_array.Count == 0)
			{
				// Allocate a bigger block
				MemoryVK memory_vk = new MemoryVK();
				memory_vk.mBufferSize = buffer_size;
				AllocateMemory(cBlockSize, mem_requirements.MemoryTypeBits, inProperties, memory_vk);

				// Divide into sub blocks
				for (VkDeviceSize offset = 0; offset < cBlockSize; offset += buffer_size)
					mem_array.Add(new Memory { mMemory = memory_vk, mOffset = offset });
			}

			// Claim memory from the pool
			ref Memory memory = ref CollectionsMarshal.AsSpan(mem_array)[^1];
			outBuffer.mMemory = memory.mMemory;
			outBuffer.mOffset = memory.mOffset;
			mem_array.RemoveAt(mem_array.Count - 1);
		}

		// Bind the memory to the buffer
		mVk.BindBufferMemory(mDevice, outBuffer.mBuffer, outBuffer.mMemory.mMemory, outBuffer.mOffset);
		return true;
	}

	public override unsafe void FreeBuffer(ref BufferVK ioBuffer)
	{
		if (ioBuffer.mBuffer.Handle != 0)
		{
			// Destroy the buffer
			mVk.DestroyBuffer(mDevice, ioBuffer.mBuffer, null);
			ioBuffer.mBuffer = default;

			// Hand the memory back to the cache
			VkDeviceSize buffer_size = ioBuffer.mMemory.mBufferSize;
			if (buffer_size > cMaxAllocSize)
				FreeMemory(ioBuffer.mMemory);
			else
				mMemoryCache.try_emplace(new MemoryKey { mSize = buffer_size, mProperties = ioBuffer.mMemory.mProperties }, new List<Memory>()).Item1.GetValue().Item2.Add(new Memory { mMemory = ioBuffer.mMemory, mOffset = ioBuffer.mOffset });

			ioBuffer = new BufferVK();
		}
	}

	public override unsafe void* MapBuffer(ref BufferVK ioBuffer)
	{
		if (++ioBuffer.mMemory.mMappedCount == 1)
		{
			fixed (void** mapped_ptr = &ioBuffer.mMemory.mMappedPtr)
			{
				if (VKFailed(mVk.MapMemory(mDevice, ioBuffer.mMemory.mMemory, 0, Vk.WholeSize, 0, mapped_ptr)))
				{
					ioBuffer.mMemory.mMappedCount = 0;
					return null;
				}
			}
		}

		return (uint8*)ioBuffer.mMemory.mMappedPtr + ioBuffer.mOffset;
	}

	public override unsafe void UnmapBuffer(ref BufferVK ioBuffer)
	{
		JPH.Assert(ioBuffer.mMemory.mMappedCount > 0);
		if (--ioBuffer.mMemory.mMappedCount == 0)
		{
			mVk.UnmapMemory(mDevice, ioBuffer.mMemory.mMemory);
			ioBuffer.mMemory.mMappedPtr = null;
		}
	}

	protected override unsafe bool InitializeMemory()
	{
		// Get memory properties
		fixed (VkPhysicalDeviceMemoryProperties* memory_properties = &mMemoryProperties)
		{
			mVk.GetPhysicalDeviceMemoryProperties(mPhysicalDevice, memory_properties);
		}

		return true;
	}

	protected override void ShutdownMemory()
	{
		// Free all memory
		foreach ((MemoryKey, List<Memory>) mc in mMemoryCache)
			foreach (Memory m in mc.Item2)
				if (m.mOffset == 0)
					FreeMemory(m.mMemory);
		mMemoryCache.clear();
	}

	protected uint32 FindMemoryType(uint32 inTypeFilter, VkMemoryPropertyFlags inProperties)
	{
		for (uint32 i = 0; i < mMemoryProperties.MemoryTypeCount; i++)
			if (((inTypeFilter & (uint32)(1 << (int)i)) != 0)
				&& (mMemoryProperties.MemoryTypes[(int)i].PropertyFlags & inProperties) == inProperties)
				return i;

		// Host cached is a performance hint, some GPUs (e.g. Mali) don't have memory that is both host coherent and host cached, so try again without it
		if ((inProperties & VkMemoryPropertyFlags.MemoryPropertyHostCachedBit) != 0)
			return FindMemoryType(inTypeFilter, inProperties & ~VkMemoryPropertyFlags.MemoryPropertyHostCachedBit);

		JPH.Assert(false, "Failed to find memory type!");
		return 0;
	}

	protected unsafe void AllocateMemory(VkDeviceSize inSize, uint32 inMemoryTypeBits, VkMemoryPropertyFlags inProperties, MemoryVK ioMemory)
	{
		JPH.Assert(ioMemory.mMemory.Handle == 0);

		ioMemory.mSize = inSize;
		ioMemory.mProperties = inProperties;

		VkMemoryAllocateInfo alloc_info = default;
		alloc_info.SType = VkStructureType.MemoryAllocateInfo;
		alloc_info.AllocationSize = inSize;
		alloc_info.MemoryTypeIndex = FindMemoryType(inMemoryTypeBits, inProperties);
		fixed (VkDeviceMemory* memory_ptr = &ioMemory.mMemory)
		{
			mVk.AllocateMemory(mDevice, &alloc_info, null, memory_ptr);
		}
	}

	protected unsafe void FreeMemory(MemoryVK ioMemory)
	{
		mVk.FreeMemory(mDevice, ioMemory.mMemory, null);
		ioMemory.mMemory = default;
	}

	protected VkPhysicalDeviceMemoryProperties mMemoryProperties;

	// Smaller allocations (from cMinAllocSize to cMaxAllocSize) will be done in blocks of cBlockSize bytes.
	// We do this because there is a limit to the number of allocations that we can make in Vulkan.
	private const VkDeviceSize cMinAllocSize = 512;
	private const VkDeviceSize cMaxAllocSize = 65536;
	private const VkDeviceSize cBlockSize = 524288;

	private struct MemoryKey : IEquatable<MemoryKey>
	{
		public static bool operator ==(in MemoryKey inLHS, in MemoryKey inRHS)
		{
			return inLHS.mSize == inRHS.mSize && inLHS.mProperties == inRHS.mProperties;
		}

		// Required by C#: not in the source
		public static bool operator !=(in MemoryKey inLHS, in MemoryKey inRHS)
		{
			return !(inLHS == inRHS);
		}

		public readonly bool Equals(MemoryKey inRHS)
		{
			return this == inRHS;
		}

		public override readonly bool Equals(object inObject)
		{
			return inObject is MemoryKey other && this == other;
		}

		public override readonly int GetHashCode()
		{
			return (int)new MemoryKeyHasher().Invoke(this);
		}

		public VkDeviceSize mSize;
		public VkMemoryPropertyFlags mProperties;
	}

	private readonly struct MemoryKeyHasher : IHashFunction<MemoryKey>
	{
		public ulong Invoke(in MemoryKey t)
		{
			return HashCombineArgs((uint32)t.mProperties, t.mSize); // std::hash of the enum: its underlying value (the library's Hash has no enum case)
		}
	}

	private struct Memory
	{
		public MemoryVK mMemory;
		public VkDeviceSize mOffset;
	}

	// using MemoryCache = UnorderedMap<MemoryKey, Array<Memory>, MemoryKeyHasher>;

	private UnorderedMap<MemoryKey, List<Memory>, MemoryKeyHasher, DefaultKeyEqual<MemoryKey>> mMemoryCache = new();
}

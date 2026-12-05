// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Interface to run a workload on the GPU using Vulkan.
/// Minimal implementation that can integrate with your own Vulkan setup.
/// </summary>
public abstract class ComputeSystemVK : ComputeSystem
{
	// Initialize / shutdown the compute system
	// PORT-TODO(type): ComputeSystemResult is not in the struct-or-class table, so outResult is passed as a class reference
	public unsafe bool Initialize(VkPhysicalDevice inPhysicalDevice, VkDevice inDevice, uint32 inComputeQueueIndex, ComputeSystemResult outResult)
	{
		mPhysicalDevice = inPhysicalDevice;
		mDevice = inDevice;
		mComputeQueueIndex = inComputeQueueIndex;

		// Load Vulkan device functions
		// Get function to set a debug name
		// PORT-TODO(other): load mVkExtDebugUtils with mVk.TryGetDeviceExtension; it needs the VkInstance, which Initialize does not receive

		if (!InitializeMemory())
		{
			outResult.SetError("Failed to initialize memory subsystem");
			return false;
		}

		// Create the dummy buffer. This is used to bind to shaders for which we have no buffer. We can't rely on VK_EXT_robustness2 being available to set nullDescriptor = VK_TRUE (it is unavailable on macOS).
		if (!CreateBuffer(1024, VkBufferUsageFlags.BufferUsageStorageBufferBit, VkMemoryPropertyFlags.MemoryPropertyDeviceLocalBit, out mDummyBuffer))
		{
			outResult.SetError("Failed to create dummy buffer");
			return false;
		}

		return true;
	}

	public unsafe void Shutdown()
	{
		if (mDevice.Handle != 0)
			mVk.DeviceWaitIdle(mDevice);

		// Free the dummy buffer
		FreeBuffer(ref mDummyBuffer);

		ShutdownMemory();
	}

	// See: ComputeSystem
	public override unsafe ComputeShaderResult CreateComputeShader(string inName, uint32 inGroupSizeX, uint32 inGroupSizeY, uint32 inGroupSizeZ)
	{
		ComputeShaderResult result = new ComputeShaderResult();

		// Read shader source file
		List<byte> data = new List<byte>();
		string file_name = (string)inName + ".spv";
		string error = "";
		if (!mShaderLoader(file_name, data, error))
		{
			result.SetError(error);
			return result;
		}

		ComputeShaderVK shader = new ComputeShaderVK(this, inGroupSizeX, inGroupSizeY, inGroupSizeZ);
		if (!shader.Initialize(data, mDummyBuffer.mBuffer, result))
			return result;

		// Name the pipeline so we can easily find it in a profile
		if (mVkExtDebugUtils != null)
		{
			VkDebugUtilsObjectNameInfoEXT info = default;
			info.SType = VkStructureType.DebugUtilsObjectNameInfoExt;
			info.PNext = null;
			info.ObjectType = VkObjectType.Pipeline;
			info.ObjectHandle = (uint64)shader.GetPipeline().Handle;
			byte* name = (byte*)SilkMarshal.StringToPtr(inName);
			info.PObjectName = name;
			mVkExtDebugUtils.SetDebugUtilsObjectName(mDevice, &info);
			SilkMarshal.Free((nint)name);
		}

		result.Set(shader);
		return result;
	}

	// See: ComputeSystem
	public override unsafe ComputeBufferResult CreateComputeBuffer(ComputeBuffer.EType inType, uint64 inSize, uint inStride, void* inData = null)
	{
		ComputeBufferResult result = new ComputeBufferResult();

		ComputeBufferVK buffer = new ComputeBufferVK(this, inType, inSize, inStride);
		if (!buffer.Initialize(inData))
		{
			result.SetError("Failed to create compute buffer");
			return result;
		}

		result.Set(buffer);
		return result;
	}

	// See: ComputeSystem
	public override ComputeQueueResult CreateComputeQueue()
	{
		ComputeQueueResult result = new ComputeQueueResult();
		ComputeQueueVK q = new ComputeQueueVK(this);
		if (!q.Initialize(mComputeQueueIndex, result))
			return result;
		result.Set(q);
		return result;
	}

	/// <summary>
	/// Access to the Vulkan device
	/// </summary>
	public VkDevice GetDevice()
	{
		return mDevice;
	}

	/// <summary>
	/// Allow the application to override buffer creation and memory mapping in case it uses its own allocator
	/// </summary>
	public abstract bool CreateBuffer(VkDeviceSize inSize, VkBufferUsageFlags inUsage, VkMemoryPropertyFlags inProperties, out BufferVK outBuffer);

	public abstract void FreeBuffer(ref BufferVK ioBuffer);

	public abstract unsafe void* MapBuffer(ref BufferVK ioBuffer);

	public abstract void UnmapBuffer(ref BufferVK ioBuffer);

	// Vulkan device function pointers
	public Vk mVk = Vk.GetApi();
	public KhrSurface mVkKhrSurface;
	public KhrSwapchain mVkKhrSwapchain;
	public ExtDebugUtils mVkExtDebugUtils;

	/// <summary>
	/// Initialize / shutdown the memory subsystem
	/// </summary>
	protected abstract bool InitializeMemory();

	protected abstract void ShutdownMemory();

	protected VkPhysicalDevice mPhysicalDevice = default;
	protected VkDevice mDevice = default;
	protected uint32 mComputeQueueIndex = 0;

	// Buffer that can be bound when we have no buffer
	private BufferVK mDummyBuffer = new BufferVK();
}

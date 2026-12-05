// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Globalization;

namespace Nolt;

/// <summary>
/// Implementation of ComputeSystemVK that fully initializes Vulkan
/// </summary>
public class ComputeSystemVKImpl : ComputeSystemVKWithAllocator, IDisposable
{
	/// <summary>
	/// Destructor
	/// </summary>
	public unsafe void Dispose()
	{
		Shutdown();

		if (mDevice.Handle != 0)
			mVk.DestroyDevice(mDevice, null);

#if DEBUG
		if (mInstance.Handle != 0 && mDebugMessenger.Handle != 0 && mVkExtDebugUtils != null)
			mVkExtDebugUtils.DestroyDebugUtilsMessenger(mInstance, mDebugMessenger, null);
#endif

		if (mInstance.Handle != 0)
			mVk.DestroyInstance(mInstance, null);
	}

	/// <summary>
	/// Hoisted from the local struct Device in Initialize
	/// </summary>
	private struct Initialize_Device
	{
		public VkPhysicalDevice mPhysicalDevice;
		public string mName;
		public VkSurfaceFormatKHR mFormat;
		public uint32 mGraphicsQueueIndex;
		public uint32 mPresentQueueIndex;
		public uint32 mComputeQueueIndex;
		public int mScore;
	}

	/// <summary>
	/// Initialize the compute system
	/// </summary>
	public unsafe bool Initialize(ref ComputeSystemResult outResult)
	{
		mVk = Vk.GetApi();

		// Check vkGetInstanceProcAddr
		// if (mVkGetInstanceProcAddr == nullptr)
		// {
		// 	outResult.SetError("Failed to get vkGetInstanceProcAddr");
		// 	return false;
		// }

		// Required instance extensions
		List<string> required_instance_extensions = new List<string>();
		required_instance_extensions.Add(KhrSurface.ExtensionName);
		if (OperatingSystem.IsMacOS()) // JPH_PLATFORM_MACOS
		{
			required_instance_extensions.Add("VK_KHR_portability_enumeration");
			required_instance_extensions.Add("VK_KHR_get_physical_device_properties2");
		}
		GetInstanceExtensions(required_instance_extensions);

		// Required device extensions
		List<string> required_device_extensions = new List<string>();
		required_device_extensions.Add("VK_EXT_scalar_block_layout");
		if (OperatingSystem.IsMacOS()) // JPH_PLATFORM_MACOS
			required_device_extensions.Add("VK_KHR_portability_subset"); // VK_KHR_PORTABILITY_SUBSET_EXTENSION_NAME
		GetDeviceExtensions(required_device_extensions);

		// Load pre-instance Vulkan functions
		// Query supported instance extensions
		uint32 instance_extension_count = 0;
		if (VKFailed(mVk.EnumerateInstanceExtensionProperties((byte*)null, &instance_extension_count, null), ref outResult))
			return false;
		List<VkExtensionProperties> instance_extensions = new List<VkExtensionProperties>();
		instance_extensions.Resize((int)instance_extension_count);
		fixed (VkExtensionProperties* instance_extensions_data = CollectionsMarshal.AsSpan(instance_extensions))
		{
			if (VKFailed(mVk.EnumerateInstanceExtensionProperties((byte*)null, &instance_extension_count, instance_extensions_data), ref outResult))
				return false;
		}

#if DEBUG
		// Enable the debug utils extension if it is supported (e.g. on Android it is often only available through the validation layer)
		bool has_debug_utils = false;
		foreach (VkExtensionProperties ext in instance_extensions)
			if (SilkMarshal.PtrToString((nint)ext.ExtensionName) == ExtDebugUtils.ExtensionName)
			{
				required_instance_extensions.Add(ExtDebugUtils.ExtensionName);
				has_debug_utils = true;
				break;
			}
#endif // JPH_DEBUG

		// Query supported validation layers
		uint32 validation_layer_count = default;
		mVk.EnumerateInstanceLayerProperties(&validation_layer_count, null);
		List<VkLayerProperties> validation_layers = new List<VkLayerProperties>();
		validation_layers.Resize((int)validation_layer_count);
		fixed (VkLayerProperties* validation_layers_data = CollectionsMarshal.AsSpan(validation_layers))
		{
			mVk.EnumerateInstanceLayerProperties(&validation_layer_count, validation_layers_data);
		}

		VkApplicationInfo app_info = default;
		app_info.SType = VkStructureType.ApplicationInfo;
		app_info.ApiVersion = Vk.Version11;

		// Create Vulkan instance
		VkInstanceCreateInfo instance_create_info = default;
		instance_create_info.SType = VkStructureType.InstanceCreateInfo;
		if (OperatingSystem.IsMacOS()) // JPH_PLATFORM_MACOS
			instance_create_info.Flags = Silk.NET.Vulkan.InstanceCreateFlags.EnumeratePortabilityBitKhr;
		instance_create_info.PApplicationInfo = &app_info;

#if DEBUG
		// Enable validation layer if supported
		string[] desired_validation_layers = ["VK_LAYER_KHRONOS_validation"];
		foreach (VkLayerProperties p in validation_layers)
			if (SilkMarshal.PtrToString((nint)p.LayerName) == desired_validation_layers[0])
			{
				instance_create_info.EnabledLayerCount = 1;
				instance_create_info.PpEnabledLayerNames = (byte**)SilkMarshal.StringArrayToPtr(desired_validation_layers);
				break;
			}

		// Setup debug messenger callback if the extension is supported
		VkDebugUtilsMessengerCreateInfoEXT messenger_create_info = default;
		if (has_debug_utils)
		{
			messenger_create_info.SType = VkStructureType.DebugUtilsMessengerCreateInfoExt;
			messenger_create_info.MessageSeverity = VkDebugUtilsMessageSeverityFlagsEXT.DebugUtilsMessageSeverityVerboseBitExt | VkDebugUtilsMessageSeverityFlagsEXT.DebugUtilsMessageSeverityInfoBitExt | VkDebugUtilsMessageSeverityFlagsEXT.DebugUtilsMessageSeverityWarningBitExt | VkDebugUtilsMessageSeverityFlagsEXT.DebugUtilsMessageSeverityErrorBitExt;
			messenger_create_info.MessageType = VkDebugUtilsMessageTypeFlagsEXT.DebugUtilsMessageTypeGeneralBitExt | VkDebugUtilsMessageTypeFlagsEXT.DebugUtilsMessageTypeValidationBitExt | VkDebugUtilsMessageTypeFlagsEXT.DebugUtilsMessageTypePerformanceBitExt;
			messenger_create_info.PfnUserCallback = new PfnDebugUtilsMessengerCallbackEXT(&sVulkanDebugCallback);
			instance_create_info.PNext = &messenger_create_info;
		}
#endif

		instance_create_info.EnabledExtensionCount = (uint32)required_instance_extensions.Count;
		nint instance_extension_names = SilkMarshal.StringArrayToPtr(required_instance_extensions);
		instance_create_info.PpEnabledExtensionNames = (byte**)instance_extension_names;
		VkInstance instance = default;
		VkResult create_instance_result = mVk.CreateInstance(&instance_create_info, null, &instance);
		mInstance = instance;
		SilkMarshal.Free(instance_extension_names);
#if DEBUG
		SilkMarshal.Free((nint)instance_create_info.PpEnabledLayerNames);
#endif
		if (VKFailed(create_instance_result, ref outResult))
			return false;

		// Load instance-level Vulkan functions

		// Get vkGetDeviceProcAddr
		// if (mVkGetDeviceProcAddr == nullptr)
		// {
		// 	outResult.SetError("Failed to get vkGetDeviceProcAddr");
		// 	return false;
		// }

#if DEBUG
		// Finalize debug messenger callback
		VkDebugUtilsMessengerEXT debug_messenger = default;
		if (mVk.TryGetInstanceExtension(mInstance, out mVkExtDebugUtils) && VKFailed(mVkExtDebugUtils.CreateDebugUtilsMessenger(mInstance, &messenger_create_info, null, &debug_messenger), ref outResult))
			return false;
		mDebugMessenger = debug_messenger;
#endif

		// Notify that instance has been created
		OnInstanceCreated();

		// Select device
		uint32 device_count = 0;
		if (VKFailed(mVk.EnumeratePhysicalDevices(mInstance, &device_count, null), ref outResult))
			return false;
		List<VkPhysicalDevice> devices = new List<VkPhysicalDevice>();
		devices.Resize((int)device_count);
		fixed (VkPhysicalDevice* devices_data = CollectionsMarshal.AsSpan(devices))
		{
			if (VKFailed(mVk.EnumeratePhysicalDevices(mInstance, &device_count, devices_data), ref outResult))
				return false;
		}
		List<Initialize_Device> available_devices = new List<Initialize_Device>();
		foreach (VkPhysicalDevice device in devices)
		{
			// Get device properties
			VkPhysicalDeviceProperties properties = default;
			mVk.GetPhysicalDeviceProperties(device, &properties);

			// Test if it is an appropriate type
			int score = 0;
			switch (properties.DeviceType)
			{
			case VkPhysicalDeviceType.DiscreteGpu:
				score = 30;
				break;
			case VkPhysicalDeviceType.IntegratedGpu:
				score = 20;
				break;
			case VkPhysicalDeviceType.VirtualGpu:
				score = 10;
				break;
			case VkPhysicalDeviceType.Cpu:
				score = 5;
				break;
			case VkPhysicalDeviceType.Other:
			case (VkPhysicalDeviceType)0x7FFFFFFF:
				continue;
			}

			// Check if the device supports all our required extensions
			uint32 device_extension_count = default;
			mVk.EnumerateDeviceExtensionProperties(device, (byte*)null, &device_extension_count, null);
			List<VkExtensionProperties> available_extensions = new List<VkExtensionProperties>();
			available_extensions.Resize((int)device_extension_count);
			fixed (VkExtensionProperties* available_extensions_data = CollectionsMarshal.AsSpan(available_extensions))
			{
				mVk.EnumerateDeviceExtensionProperties(device, (byte*)null, &device_extension_count, available_extensions_data);
			}
			int found_extensions = 0;
			foreach (string required_device_extension in required_device_extensions)
				foreach (VkExtensionProperties ext in available_extensions)
					if (SilkMarshal.PtrToString((nint)ext.ExtensionName) == required_device_extension)
					{
						found_extensions++;
						break;
					}
			if (found_extensions != (int)required_device_extensions.Count)
				continue;

			// Find the right queues
			uint32 queue_family_count = 0;
			mVk.GetPhysicalDeviceQueueFamilyProperties(device, &queue_family_count, null);
			List<VkQueueFamilyProperties> queue_families = new List<VkQueueFamilyProperties>();
			queue_families.Resize((int)queue_family_count);
			fixed (VkQueueFamilyProperties* queue_families_data = CollectionsMarshal.AsSpan(queue_families))
			{
				mVk.GetPhysicalDeviceQueueFamilyProperties(device, &queue_family_count, queue_families_data);
			}
			uint32 graphics_queue = ~(uint32)0;
			uint32 present_queue = ~(uint32)0;
			uint32 compute_queue = ~(uint32)0;
			for (uint32 i = 0; i < (uint32)queue_families.Count; ++i)
			{
				if ((queue_families[(int)i].QueueFlags & VkQueueFlags.QueueGraphicsBit) != 0)
				{
					graphics_queue = i;

					if ((queue_families[(int)i].QueueFlags & VkQueueFlags.QueueComputeBit) != 0)
						compute_queue = i;
				}

				if (HasPresentSupport(device, i))
					present_queue = i;

				if (graphics_queue != ~(uint32)0 && present_queue != ~(uint32)0 && compute_queue != ~(uint32)0)
					break;
			}
			if (graphics_queue == ~(uint32)0 || present_queue == ~(uint32)0 || compute_queue == ~(uint32)0)
				continue;

			// Select surface format
			VkSurfaceFormatKHR selected_format = SelectFormat(device);
			if (selected_format.Format == VkFormat.Undefined)
				continue;

			// Add the device
			available_devices.Add(new Initialize_Device { mPhysicalDevice = device, mName = SilkMarshal.PtrToString((nint)properties.DeviceName), mFormat = selected_format, mGraphicsQueueIndex = graphics_queue, mPresentQueueIndex = present_queue, mComputeQueueIndex = compute_queue, mScore = score });
		}
		if (available_devices.Count == 0)
		{
			outResult.SetError("No suitable Vulkan device found");
			return false;
		}

		// Sort the devices by score
		QuickSort(CollectionsMarshal.AsSpan(available_devices), 0, available_devices.Count, (Initialize_Device inLHS, Initialize_Device inRHS) => {
			return inLHS.mScore > inRHS.mScore;
		});
		ref Initialize_Device selected_device = ref CollectionsMarshal.AsSpan(available_devices)[0];

		// Create device
		float queue_priority = 1.0f;
		Span<VkDeviceQueueCreateInfo> queue_create_info = stackalloc VkDeviceQueueCreateInfo[3];
		foreach (ref VkDeviceQueueCreateInfo q in queue_create_info)
		{
			q.SType = VkStructureType.DeviceQueueCreateInfo;
			q.QueueCount = 1;
			q.PQueuePriorities = &queue_priority;
		}
		uint32 num_queues = 0;
		queue_create_info[(int)num_queues++].QueueFamilyIndex = selected_device.mGraphicsQueueIndex;
		bool found = false;
		for (uint32 i = 0; i < num_queues; ++i)
			if (queue_create_info[(int)i].QueueFamilyIndex == selected_device.mPresentQueueIndex)
			{
				found = true;
				break;
			}
		if (!found)
			queue_create_info[(int)num_queues++].QueueFamilyIndex = selected_device.mPresentQueueIndex;
		found = false;
		for (uint32 i = 0; i < num_queues; ++i)
			if (queue_create_info[(int)i].QueueFamilyIndex == selected_device.mComputeQueueIndex)
			{
				found = true;
				break;
			}
		if (!found)
			queue_create_info[(int)num_queues++].QueueFamilyIndex = selected_device.mComputeQueueIndex;

		VkPhysicalDeviceScalarBlockLayoutFeatures enable_scalar_block = default;
		enable_scalar_block.SType = VkStructureType.PhysicalDeviceScalarBlockLayoutFeatures;
		enable_scalar_block.ScalarBlockLayout = Vk.True;

		// Allow the derived class to query the features of the selected device
		mPhysicalDevice = selected_device.mPhysicalDevice;

		VkPhysicalDeviceFeatures2 enabled_features2 = default;
		enabled_features2.SType = VkStructureType.PhysicalDeviceFeatures2;
		GetEnabledFeatures(ref enabled_features2);
		enable_scalar_block.PNext = enabled_features2.PNext;
		enabled_features2.PNext = &enable_scalar_block;

		VkDeviceCreateInfo device_create_info = default;
		device_create_info.SType = VkStructureType.DeviceCreateInfo;
		device_create_info.QueueCreateInfoCount = num_queues;
		device_create_info.EnabledExtensionCount = (uint32)required_device_extensions.Count;
		nint device_extension_names = SilkMarshal.StringArrayToPtr(required_device_extensions);
		device_create_info.PpEnabledExtensionNames = (byte**)device_extension_names;
		device_create_info.PNext = &enabled_features2;
		device_create_info.PEnabledFeatures = null;

		// Port: renamed from device, which the device loop above declares in an enclosing scope
		VkDevice logical_device = default;
		VkResult create_device_result;
		fixed (VkDeviceQueueCreateInfo* queue_create_info_data = queue_create_info)
		{
			device_create_info.PQueueCreateInfos = queue_create_info_data;
			create_device_result = mVk.CreateDevice(selected_device.mPhysicalDevice, &device_create_info, null, &logical_device);
		}
		SilkMarshal.Free(device_extension_names);
		if (VKFailed(create_device_result, ref outResult))
			return false;

		// Store selected format
		mSelectedFormat = selected_device.mFormat;

		// Initialize the compute system (loads device-level functions)
		if (!base.Initialize(mInstance, selected_device.mPhysicalDevice, logical_device, selected_device.mComputeQueueIndex, outResult))
			return false;

		// Get the queues
		mGraphicsQueueIndex = selected_device.mGraphicsQueueIndex;
		mPresentQueueIndex = selected_device.mPresentQueueIndex;
		VkQueue graphics_queue_handle = default;
		mVk.GetDeviceQueue(mDevice, mGraphicsQueueIndex, 0, &graphics_queue_handle);
		mGraphicsQueue = graphics_queue_handle;
		VkQueue present_queue_handle = default;
		mVk.GetDeviceQueue(mDevice, mPresentQueueIndex, 0, &present_queue_handle);
		mPresentQueue = present_queue_handle;

		return true;
	}

	/// <summary>
	/// Override to perform actions once the instance has been created
	/// </summary>
	protected virtual void OnInstanceCreated() { /* Do nothing */ }

	/// <summary>
	/// Override to add platform specific instance extensions
	/// </summary>
	protected virtual void GetInstanceExtensions(List<string> outExtensions) { /* Add nothing */ }

	/// <summary>
	/// Override to add platform specific device extensions
	/// </summary>
	protected virtual void GetDeviceExtensions(List<string> outExtensions) { /* Add nothing */ }

	/// <summary>
	/// Override to enable specific features. mPhysicalDevice is set to the selected device when this is called, so you can check if a feature is supported.
	/// </summary>
	protected virtual void GetEnabledFeatures(ref VkPhysicalDeviceFeatures2 ioFeatures) { /* Add nothing */ }

	/// <summary>
	/// Override to check for present support on a given device and queue family
	/// </summary>
	protected virtual bool HasPresentSupport(VkPhysicalDevice inDevice, uint32 inQueueFamilyIndex) { return true; }

	/// <summary>
	/// Override to select the surface format
	/// </summary>
	protected virtual VkSurfaceFormatKHR SelectFormat(VkPhysicalDevice inDevice) { return new VkSurfaceFormatKHR { Format = VkFormat.B8G8R8A8Unorm, ColorSpace = VkColorSpaceKHR.ColorSpaceSrgbNonlinearKhr }; }

	protected VkInstance mInstance = default;
#if DEBUG
	protected VkDebugUtilsMessengerEXT mDebugMessenger = default;
#endif
	protected uint32 mGraphicsQueueIndex = 0;
	protected uint32 mPresentQueueIndex = 0;
	protected VkQueue mGraphicsQueue = default;
	protected VkQueue mPresentQueue = default;
	protected VkSurfaceFormatKHR mSelectedFormat;

	// Pre instance functions

	// Post instance functions

#if DEBUG

	[UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
	private static unsafe VkBool32 sVulkanDebugCallback(VkDebugUtilsMessageSeverityFlagBitsEXT inSeverity, VkDebugUtilsMessageTypeFlagsEXT inType, VkDebugUtilsMessengerCallbackDataEXT* inCallbackData, void* inUserData)
	{
		if ((inSeverity & (VkDebugUtilsMessageSeverityFlagsEXT.DebugUtilsMessageSeverityWarningBitExt | VkDebugUtilsMessageSeverityFlagsEXT.DebugUtilsMessageSeverityErrorBitExt)) != 0)
			Trace(string.Create(CultureInfo.InvariantCulture, $"VK: {SilkMarshal.PtrToString((nint)inCallbackData->PMessage)}"));

		// Assert on errors from the validation layer (ignore generic or performance errors)
		JPH.Assert((inSeverity & VkDebugUtilsMessageSeverityFlagsEXT.DebugUtilsMessageSeverityErrorBitExt) == 0 || (inType & VkDebugUtilsMessageTypeFlagsEXT.DebugUtilsMessageTypeValidationBitExt) == 0);

		return Vk.False;
	}

#endif // JPH_DEBUG
}

public static partial class TestFrameworkGlobals
{
	public static ComputeSystemResult CreateComputeSystemVK()
	{
		ComputeSystemResult result = new ComputeSystemResult();

		ComputeSystemVKImpl compute = new ComputeSystemVKImpl();
		if (!compute.Initialize(ref result))
			return result;

		result.Set(compute);
		return result;
	}
}

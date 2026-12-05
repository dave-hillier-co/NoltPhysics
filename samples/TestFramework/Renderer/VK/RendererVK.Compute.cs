// Port: written by hand (dispositions: TestFramework/Renderer/VK/RendererVK, note). The source's RendererVK derives from both
// Renderer and ComputeSystemVKImpl; C# has one base class. RendererVK keeps Renderer as its base and holds the compute system,
// a nested subclass of ComputeSystemVKImpl: it forwards the hooks the source overrides (OnInstanceCreated, GetInstanceExtensions,
// GetDeviceExtensions, GetEnabledFeatures, HasPresentSupport, SelectFormat) to the renderer's methods of the same names, and
// exposes the members the renderer uses, which the members below forward to, so the translated body keeps the source's names.
// A forwarder has the access the member has on the compute base, as inheritance would give it.

namespace Nolt;

public partial class RendererVK
{
	private sealed class ComputeVK : ComputeSystemVKImpl
	{
		public ComputeVK(RendererVK inRenderer)
		{
			mRenderer = inRenderer;
		}

		protected override void OnInstanceCreated() => mRenderer.OnInstanceCreated();
		protected override void GetInstanceExtensions(List<string> outExtensions) => mRenderer.GetInstanceExtensions(outExtensions);
		protected override void GetDeviceExtensions(List<string> outExtensions) => mRenderer.GetDeviceExtensions(outExtensions);
		protected override void GetEnabledFeatures(ref VkPhysicalDeviceFeatures2 ioFeatures) => mRenderer.GetEnabledFeatures(ref ioFeatures);
		protected override bool HasPresentSupport(VkPhysicalDevice inDevice, uint32 inQueueFamilyIndex) => mRenderer.HasPresentSupport(inDevice, inQueueFamilyIndex);
		protected override VkSurfaceFormatKHR SelectFormat(VkPhysicalDevice inDevice) => mRenderer.SelectFormat(inDevice);

		// The base's implementation, for the renderer's SelectFormat to fall back on
		public VkSurfaceFormatKHR BaseSelectFormat(VkPhysicalDevice inDevice) => base.SelectFormat(inDevice);

		public VkInstance Instance => mInstance;
		public VkPhysicalDevice PhysicalDevice => mPhysicalDevice;
		public VkDevice Device => mDevice;
		public ref readonly VkPhysicalDeviceMemoryProperties MemoryProperties => ref mMemoryProperties;
		public uint32 GraphicsQueueIndex => mGraphicsQueueIndex;
		public uint32 PresentQueueIndex => mPresentQueueIndex;
		public VkQueue GraphicsQueue => mGraphicsQueue;
		public VkQueue PresentQueue => mPresentQueue;
		public VkSurfaceFormatKHR SelectedFormat => mSelectedFormat;

		public void AllocateMemoryForRenderer(VkDeviceSize inSize, uint32 inMemoryTypeBits, VkMemoryPropertyFlags inProperties, MemoryVK ioMemory) => AllocateMemory(inSize, inMemoryTypeBits, inProperties, ioMemory);
		public void FreeMemoryForRenderer(MemoryVK ioMemory) => FreeMemory(ioMemory);

		private readonly RendererVK mRenderer;
	}

	/// <summary>The compute system that the source's RendererVK is through its second base class</summary>
	private ComputeVK mCompute => field ??= new ComputeVK(this);

	public Vk mVk => mCompute.mVk;
	public KhrSurface mVkKhrSurface => mCompute.mVkKhrSurface;
	public KhrSwapchain mVkKhrSwapchain => mCompute.mVkKhrSwapchain;
	private VkInstance mInstance => mCompute.Instance;
	private VkPhysicalDevice mPhysicalDevice => mCompute.PhysicalDevice;
	private VkDevice mDevice => mCompute.Device;
	private ref readonly VkPhysicalDeviceMemoryProperties mMemoryProperties => ref mCompute.MemoryProperties;
	private uint32 mGraphicsQueueIndex => mCompute.GraphicsQueueIndex;
	private uint32 mPresentQueueIndex => mCompute.PresentQueueIndex;
	private VkQueue mGraphicsQueue => mCompute.GraphicsQueue;
	private VkQueue mPresentQueue => mCompute.PresentQueue;
	private VkSurfaceFormatKHR mSelectedFormat => mCompute.SelectedFormat;

	public VkDevice GetDevice() => mCompute.GetDevice();
	public ComputeShaderResult CreateComputeShader(string inName, uint32 inGroupSizeX, uint32 inGroupSizeY = 1, uint32 inGroupSizeZ = 1) => mCompute.CreateComputeShader(inName, inGroupSizeX, inGroupSizeY, inGroupSizeZ);
	public ComputeBufferResult CreateComputeBuffer(ComputeBuffer.EType inType, uint64 inSize, uint inStride, ReadOnlySpan<byte> inData = default) => mCompute.CreateComputeBuffer(inType, inSize, inStride, inData);
	public ComputeQueueResult CreateComputeQueue() => mCompute.CreateComputeQueue();

	private void AllocateMemory(VkDeviceSize inSize, uint32 inMemoryTypeBits, VkMemoryPropertyFlags inProperties, MemoryVK ioMemory) => mCompute.AllocateMemoryForRenderer(inSize, inMemoryTypeBits, inProperties, ioMemory);
	private void FreeMemory(MemoryVK ioMemory) => mCompute.FreeMemoryForRenderer(ioMemory);
	public bool CreateBuffer(VkDeviceSize inSize, VkBufferUsageFlags inUsage, VkMemoryPropertyFlags inProperties, out BufferVK outBuffer) => mCompute.CreateBuffer(inSize, inUsage, inProperties, out outBuffer);
	public void FreeBuffer(ref BufferVK ioBuffer) => mCompute.FreeBuffer(ref ioBuffer);
	public unsafe void* MapBuffer(ref BufferVK ioBuffer) => mCompute.MapBuffer(ref ioBuffer);
	public void UnmapBuffer(ref BufferVK ioBuffer) => mCompute.UnmapBuffer(ref ioBuffer);
}

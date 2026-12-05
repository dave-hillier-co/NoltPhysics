// Port: written by hand (type map entry "GPU resources owned through Ref<T> and unique_ptr"). In the source a GPU resource's
// destructor runs when its last reference goes; here the collector finalizes it on its own thread, so the finalizer only queues
// it with the compute system that created its Vulkan objects, and the owner of the device releases the queued resources at a
// point where the GPU no longer uses them: RendererVK at the start of a frame, after waiting for that frame's fence and freeing its delayed buffers.

using System.Collections.Concurrent;

namespace Nolt;

public abstract partial class ComputeSystemVK
{
	/// <summary>Queue a GPU resource for release on the render thread. Safe to call from a finalizer.</summary>
	public void EnqueueRelease(IGPUResource inResource)
	{
		mReleaseQueue.Enqueue(inResource);
	}

	/// <summary>Release the queued GPU resources. Called where the GPU no longer uses them.</summary>
	public void ReleaseQueuedGPUResources()
	{
		while (mReleaseQueue.TryDequeue(out IGPUResource resource))
			resource.ReleaseGPU();
	}

	private readonly ConcurrentQueue<IGPUResource> mReleaseQueue = new();
}

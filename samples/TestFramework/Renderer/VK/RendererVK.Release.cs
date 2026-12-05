// Port: written by hand (type map entry "GPU resources owned through Ref<T> and unique_ptr"). The renderer's GPU resources share
// the release queue of the compute system that owns the device (Compute/VK/ComputeSystemVK.Release.cs); the frame start calls
// ReleaseQueuedGPUResources() after it has waited for the frame's fence and freed that frame's delayed buffers, so the frees the
// releases make wait a full round of frames.

namespace Nolt;

public partial class RendererVK
{
	/// <summary>Queue a GPU resource for release on the render thread. Safe to call from a finalizer.</summary>
	public void EnqueueRelease(IGPUResource inResource) => mCompute.EnqueueRelease(inResource);

	/// <summary>Release the queued GPU resources. Called at the start of a frame, after the frame's fence wait.</summary>
	private void ReleaseQueuedGPUResources() => mCompute.ReleaseQueuedGPUResources();
}

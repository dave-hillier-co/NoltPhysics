// A TestFramework object that owns Vulkan objects. The source releases them in the destructor; here the collector decides when
// the object dies, so its finalizer hands it to RendererVK.EnqueueRelease and the renderer calls ReleaseGPU on the render thread
// once the GPU has finished with the frame (type map entry "GPU resources owned through Ref<T> and unique_ptr").

namespace Nolt;

public interface IGPUResource
{
	void ReleaseGPU();
}

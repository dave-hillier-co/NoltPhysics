// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Interface to run a workload on the GPU
/// </summary>
public abstract class ComputeSystem
{
	// Destructor

	/// <summary>
	/// Compile a compute shader
	/// </summary>
	public abstract ComputeShaderResult CreateComputeShader(string inName, uint32 inGroupSizeX, uint32 inGroupSizeY = 1, uint32 inGroupSizeZ = 1);

	/// <summary>
	/// Create a buffer for use with a compute shader
	/// </summary>
	// PORT-TODO(type): inData is const void * and inSize is kept as a separate size; null (no initial data) is not distinguished from an empty span
	public abstract ComputeBufferResult CreateComputeBuffer(ComputeBuffer.EType inType, uint64 inSize, uint inStride, ReadOnlySpan<byte> inData = default);

	/// <summary>
	/// Create a queue for executing compute shaders
	/// </summary>
	public abstract ComputeQueueResult CreateComputeQueue();

	/// <summary>
	/// Callback used when loading shaders
	/// </summary>
	public delegate bool ShaderLoader(string inName, List<uint8> outData, out string outError);

	public ShaderLoader mShaderLoader = (string _, List<uint8> _, out string outError) =>
	{
		JPH.Assert(false, "Override this function");
		outError = "Not implemented";
		return false;
	};
}

// using ComputeSystemResult = Result<Ref<ComputeSystem>>;

// Factory function to create a compute system using Vulkan
// extern JPH_EXPORT ComputeSystemResult CreateComputeSystemVK();

public static partial class TestFrameworkGlobals
{
	/// <summary>
	/// Factory function to create the default compute system for this platform
	/// </summary>
	public static ComputeSystemResult CreateComputeSystem()
	{
		return CreateComputeSystemVK();
	}
}

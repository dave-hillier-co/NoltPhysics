// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>Vertex shader handle for Vulkan</summary>
public class VertexShaderVK : VertexShader, IGPUResource
{
	/// <summary>Constructor</summary>
	public unsafe VertexShaderVK(RendererVK inRenderer, VkShaderModule inShaderModule)
	{
		mRenderer = inRenderer;
		mStageInfo.SType = VkStructureType.PipelineShaderStageCreateInfo;
		mStageInfo.Stage = VkShaderStageFlags.ShaderStageVertexBit;
		mStageInfo.Module = inShaderModule;
		fixed (byte* name = "main"u8)
		{
			mStageInfo.PName = name;
		}
	}

	/// <summary>Destructor</summary>
	public unsafe void ReleaseGPU()
	{
		mRenderer.mVk.DestroyShaderModule(mRenderer.GetDevice(), mStageInfo.Module, null);
	}

	~VertexShaderVK()
	{
		mRenderer.EnqueueRelease(this);
	}

	public RendererVK mRenderer;
	public VkPipelineShaderStageCreateInfo mStageInfo = default;
}

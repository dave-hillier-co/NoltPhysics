// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Pixel shader handle for Vulkan
/// </summary>
public class PixelShaderVK : PixelShader, IGPUResource
{
	/// <summary>
	/// Constructor
	/// </summary>
	public unsafe PixelShaderVK(RendererVK inRenderer, VkShaderModule inShaderModule)
	{
		mRenderer = inRenderer;
		mStageInfo.SType = VkStructureType.PipelineShaderStageCreateInfo;
		mStageInfo.Stage = VkShaderStageFlags.ShaderStageFragmentBit;
		mStageInfo.Module = inShaderModule;
		// PORT-TODO(other): pName is kept past the constructor, so no fixed block covers the u8 literal; the string is allocated here and never freed
		mStageInfo.PName = (byte*)SilkMarshal.StringToPtr("main");
	}

	/// <summary>
	/// Destructor
	/// </summary>
	~PixelShaderVK()
	{
		mRenderer.EnqueueRelease(this);
	}

	public unsafe void ReleaseGPU()
	{
		mRenderer.mVk.DestroyShaderModule(mRenderer.GetDevice(), mStageInfo.Module, null);
	}

	public RendererVK mRenderer;
	public VkPipelineShaderStageCreateInfo mStageInfo = default;
}

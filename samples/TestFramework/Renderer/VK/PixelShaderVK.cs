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
		mStageInfo.PName = (byte*)sMainName;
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

	// C++ pName points at a string literal with static storage duration; allocate it once for the process
	static readonly nint sMainName = SilkMarshal.StringToPtr("main");

	public RendererVK mRenderer;
	public VkPipelineShaderStageCreateInfo mStageInfo = default;
}

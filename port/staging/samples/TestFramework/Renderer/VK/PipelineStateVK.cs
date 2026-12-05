// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Vulkan pipeline state object
/// </summary>
public class PipelineStateVK : PipelineState, IGPUResource
{
	/// <summary>
	/// Constructor
	/// </summary>
	public unsafe PipelineStateVK(RendererVK inRenderer, VertexShaderVK inVertexShader, ReadOnlySpan<EInputDescription> inInputDescription, PixelShaderVK inPixelShader, EDrawPass inDrawPass, EFillMode inFillMode, ETopology inTopology, EDepthTest inDepthTest, EBlendMode inBlendMode, ECullMode inCullMode)
	{
		mRenderer = inRenderer;
		mVertexShader = inVertexShader;
		mPixelShader = inPixelShader;

		Span<VkPipelineShaderStageCreateInfo> shader_stages = [inVertexShader.mStageInfo, inPixelShader.mStageInfo];

		// TODO: This doesn't follow the SPIR-V alignment rules
		List<VkVertexInputAttributeDescription> attribute_descriptions = new List<VkVertexInputAttributeDescription>();
		VkVertexInputAttributeDescription temp_vtx = default, temp_instance = default;
		temp_instance.Binding = 1;
		uint instance_alignment = 1;
		for (uint i = 0; i < (uint)inInputDescription.Length; ++i)
			switch (inInputDescription[(int)i])
			{
			case EInputDescription.Position:
			case EInputDescription.Normal:
				temp_vtx.Format = VkFormat.R32G32B32Sfloat;
				attribute_descriptions.Add(temp_vtx);
				temp_vtx.Offset += 3 * sizeof(float);
				break;

			case EInputDescription.Color:
				temp_vtx.Format = VkFormat.R8G8B8A8Unorm;
				attribute_descriptions.Add(temp_vtx);
				temp_vtx.Offset += 4 * sizeof(uint8);
				break;

			case EInputDescription.TexCoord:
				temp_vtx.Format = VkFormat.R32G32Sfloat;
				attribute_descriptions.Add(temp_vtx);
				temp_vtx.Offset += 2 * sizeof(float);
				break;

			case EInputDescription.InstanceColor:
				instance_alignment = (instance_alignment < 4u ? 4u : instance_alignment);
				temp_instance.Format = VkFormat.R8G8B8A8Unorm;
				attribute_descriptions.Add(temp_instance);
				temp_instance.Offset += 4 * sizeof(uint8);
				break;

			case EInputDescription.InstanceTransform:
			case EInputDescription.InstanceInvTransform:
				instance_alignment = (instance_alignment < 16u ? 16u : instance_alignment);
				temp_instance.Format = VkFormat.R32G32B32A32Sfloat;
				for (int j = 0; j < 4; ++j)
				{
					attribute_descriptions.Add(temp_instance);
					temp_instance.Offset += 4 * sizeof(float);
				}
				break;
			}

		for (uint32 i = 0; i < (uint32)attribute_descriptions.Count; ++i)
			CollectionsMarshal.AsSpan(attribute_descriptions)[(int)i].Location = i;

		Span<VkVertexInputBindingDescription> binding_description = stackalloc VkVertexInputBindingDescription[2];
		binding_description[0].Binding = 0;
		binding_description[0].Stride = temp_vtx.Offset;
		binding_description[0].InputRate = VkVertexInputRate.Vertex;
		binding_description[1].Binding = 1;
		binding_description[1].Stride = AlignUp(temp_instance.Offset, instance_alignment);
		binding_description[1].InputRate = VkVertexInputRate.Instance;

		fixed (VkPipelineShaderStageCreateInfo* shader_stages_ptr = shader_stages)
		fixed (VkVertexInputAttributeDescription* attribute_descriptions_ptr = CollectionsMarshal.AsSpan(attribute_descriptions))
		fixed (VkVertexInputBindingDescription* binding_description_ptr = binding_description)
		{
			VkPipelineVertexInputStateCreateInfo vertex_input_info = default;
			vertex_input_info.SType = VkStructureType.PipelineVertexInputStateCreateInfo;
			vertex_input_info.VertexBindingDescriptionCount = (uint)(temp_instance.Offset > 0 ? 2 : 1);
			vertex_input_info.PVertexBindingDescriptions = binding_description_ptr;
			vertex_input_info.VertexAttributeDescriptionCount = (uint32)attribute_descriptions.Count;
			vertex_input_info.PVertexAttributeDescriptions = attribute_descriptions_ptr;

			VkPipelineInputAssemblyStateCreateInfo input_assembly = default;
			input_assembly.SType = VkStructureType.PipelineInputAssemblyStateCreateInfo;
			input_assembly.Topology = inTopology == ETopology.Triangle ? VkPrimitiveTopology.TriangleList : VkPrimitiveTopology.LineList;
			input_assembly.PrimitiveRestartEnable = Vk.False;

			VkPipelineViewportStateCreateInfo viewport_state = default;
			viewport_state.SType = VkStructureType.PipelineViewportStateCreateInfo;
			viewport_state.ViewportCount = 1;
			viewport_state.ScissorCount = 1;

			VkPipelineRasterizationStateCreateInfo rasterizer = default;
			rasterizer.SType = VkStructureType.PipelineRasterizationStateCreateInfo;
			rasterizer.DepthClampEnable = Vk.False;
			rasterizer.RasterizerDiscardEnable = Vk.False;
			rasterizer.PolygonMode = inFillMode == EFillMode.Wireframe && inRenderer.SupportsWireframe() ? VkPolygonMode.Line : VkPolygonMode.Fill;
			rasterizer.LineWidth = 1.0f;
			rasterizer.CullMode = inCullMode == ECullMode.Backface ? VkCullModeFlags.CullModeBackBit : VkCullModeFlags.CullModeFrontBit;
			rasterizer.FrontFace = VkFrontFace.CounterClockwise;
			rasterizer.DepthBiasEnable = Vk.False;

			VkPipelineMultisampleStateCreateInfo multisampling = default;
			multisampling.SType = VkStructureType.PipelineMultisampleStateCreateInfo;
			multisampling.SampleShadingEnable = Vk.False;
			multisampling.RasterizationSamples = VkSampleCountFlags.SampleCount1Bit;

			VkPipelineDepthStencilStateCreateInfo depth_stencil = default;
			depth_stencil.SType = VkStructureType.PipelineDepthStencilStateCreateInfo;
			depth_stencil.DepthTestEnable = inDepthTest == EDepthTest.On ? Vk.True : Vk.False;
			depth_stencil.DepthWriteEnable = inDepthTest == EDepthTest.On ? Vk.True : Vk.False;
			depth_stencil.DepthCompareOp = VkCompareOp.GreaterOrEqual; // Reverse-Z, greater is closer

			VkPipelineColorBlendAttachmentState color_blend_attachment = default;
			color_blend_attachment.ColorWriteMask = VkColorComponentFlags.ColorComponentRBit | VkColorComponentFlags.ColorComponentGBit | VkColorComponentFlags.ColorComponentBBit | VkColorComponentFlags.ColorComponentABit;
			switch (inBlendMode)
			{
			case EBlendMode.Write:
				color_blend_attachment.BlendEnable = Vk.False;
				break;

			case EBlendMode.AlphaBlend:
				color_blend_attachment.BlendEnable = Vk.True;
				color_blend_attachment.SrcColorBlendFactor = VkBlendFactor.SrcAlpha;
				color_blend_attachment.DstColorBlendFactor = VkBlendFactor.OneMinusSrcAlpha;
				color_blend_attachment.ColorBlendOp = VkBlendOp.Add;
				color_blend_attachment.SrcAlphaBlendFactor = VkBlendFactor.Zero;
				color_blend_attachment.DstAlphaBlendFactor = VkBlendFactor.Zero;
				color_blend_attachment.AlphaBlendOp = VkBlendOp.Add;
				break;
			}

			VkPipelineColorBlendStateCreateInfo color_blending = default;
			color_blending.SType = VkStructureType.PipelineColorBlendStateCreateInfo;
			color_blending.LogicOpEnable = Vk.False;
			color_blending.LogicOp = VkLogicOp.Copy;
			color_blending.AttachmentCount = 1;
			color_blending.PAttachments = &color_blend_attachment;

			Span<VkDynamicState> dynamic_states = [VkDynamicState.Viewport, VkDynamicState.Scissor];
			fixed (VkDynamicState* dynamic_states_ptr = dynamic_states)
			{
				VkPipelineDynamicStateCreateInfo dynamic_state = default;
				dynamic_state.SType = VkStructureType.PipelineDynamicStateCreateInfo;
				dynamic_state.DynamicStateCount = (uint32)dynamic_states.Length;
				dynamic_state.PDynamicStates = dynamic_states_ptr;

				VkGraphicsPipelineCreateInfo pipeline_info = default;
				pipeline_info.SType = VkStructureType.GraphicsPipelineCreateInfo;
				pipeline_info.StageCount = (uint32)shader_stages.Length;
				pipeline_info.PStages = shader_stages_ptr;
				pipeline_info.PVertexInputState = &vertex_input_info;
				pipeline_info.PInputAssemblyState = &input_assembly;
				pipeline_info.PViewportState = &viewport_state;
				pipeline_info.PRasterizationState = &rasterizer;
				pipeline_info.PMultisampleState = &multisampling;
				pipeline_info.PDepthStencilState = &depth_stencil;
				pipeline_info.PColorBlendState = &color_blending;
				pipeline_info.PDynamicState = &dynamic_state;
				pipeline_info.Layout = mRenderer.GetPipelineLayout();
				pipeline_info.RenderPass = inDrawPass == EDrawPass.Normal ? mRenderer.GetRenderPass() : mRenderer.GetRenderPassShadow();
				fixed (VkPipeline* mGraphicsPipeline_ptr = &mGraphicsPipeline)
				{
					FatalErrorIfFailed(mRenderer.mVk.CreateGraphicsPipelines(mRenderer.GetDevice(), default, 1, &pipeline_info, null, mGraphicsPipeline_ptr));
				}
			}
		}
	}

	~PipelineStateVK()
	{
		mRenderer.EnqueueRelease(this);
	}

	public unsafe void ReleaseGPU()
	{
		mRenderer.mVk.DeviceWaitIdle(mRenderer.GetDevice());

		mRenderer.mVk.DestroyPipeline(mRenderer.GetDevice(), mGraphicsPipeline, null);
	}

	/// <summary>
	/// Make this pipeline state active (any primitives rendered after this will use this state)
	/// </summary>
	public override unsafe void Activate()
	{
		mRenderer.mVk.CmdBindPipeline(mRenderer.GetCommandBuffer(), VkPipelineBindPoint.Graphics, mGraphicsPipeline);
	}

	private RendererVK mRenderer;
	private VertexShaderVK mVertexShader;
	private PixelShaderVK mPixelShader;

	private VkPipeline mGraphicsPipeline;
}

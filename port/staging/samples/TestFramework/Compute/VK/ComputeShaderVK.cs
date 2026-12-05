// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class ComputeSystemVK;

/// <summary>Compute shader handle for Vulkan</summary>
public class ComputeShaderVK : ComputeShader, IGPUResource
{
	/// <summary>Constructor / destructor</summary>
	public ComputeShaderVK(ComputeSystemVK inComputeSystem, uint32 inGroupSizeX, uint32 inGroupSizeY, uint32 inGroupSizeZ) : base(inGroupSizeX, inGroupSizeY, inGroupSizeZ)
	{
		mComputeSystem = inComputeSystem;
	}

	// The source destructor body is ReleaseGPU (see the GPU resources rule); it is neither virtual nor override.
	public unsafe void ReleaseGPU()
	{
		VkDevice device = mComputeSystem.GetDevice();

		if (mShaderModule.Handle != 0)
			mComputeSystem.mVk.DestroyShaderModule(device, mShaderModule, null);

		if (mDescriptorSetLayout.Handle != 0)
			mComputeSystem.mVk.DestroyDescriptorSetLayout(device, mDescriptorSetLayout, null);

		if (mPipelineLayout.Handle != 0)
			mComputeSystem.mVk.DestroyPipelineLayout(device, mPipelineLayout, null);

		if (mPipeline.Handle != 0)
			mComputeSystem.mVk.DestroyPipeline(device, mPipeline, null);
	}

	// PORT-TODO(destructor): the finalizer must enqueue this object with mRenderer.EnqueueRelease(this); this class holds no renderer reference, only mComputeSystem
	~ComputeShaderVK()
	{
	}

	/// <summary>Initialize from SPIR-V code</summary>
	public unsafe bool Initialize(List<uint8> inSPVCode, VkBuffer inDummyBuffer, out ComputeShaderResult outResult)
	{
		outResult = default;

		// PORT-TODO(cast): reinterpret_cast of a byte array to uint32 words; MemoryMarshal.Cast is the closest form and the aliasing needs review
		ReadOnlySpan<uint32> spv_words = MemoryMarshal.Cast<uint8, uint32>(CollectionsMarshal.AsSpan(inSPVCode));
		size_t spv_word_count = (size_t)(inSPVCode.Count / Unsafe.SizeOf<uint32>());

		// Minimal SPIR-V parser to extract name to binding info
		UnorderedMap<uint32, string> id_to_name = new UnorderedMap<uint32, string>();
		UnorderedMap<uint32, uint32> id_to_binding = new UnorderedMap<uint32, uint32>();
		UnorderedMap<uint32, VkDescriptorType> id_to_descriptor_type = new UnorderedMap<uint32, VkDescriptorType>();
		UnorderedMap<uint32, uint32> pointer_to_pointee = new UnorderedMap<uint32, uint32>();
		UnorderedMap<uint32, uint32> var_to_ptr_type = new UnorderedMap<uint32, uint32>();
		size_t i = 5; // Skip 5 word header
		while (i < spv_word_count)
		{
			// Parse next word
			uint32 word = spv_words[(int)i];
			uint16 opcode = (uint16)(word & 0xffff);
			uint16 word_count = (uint16)(word >> 16);
			if (word_count == 0 || i + word_count > spv_word_count)
				break;

			switch (opcode)
			{
			case 5: // OpName
				if (word_count >= 2)
				{
					uint32 target_id = spv_words[(int)(i + 1)];
					// PORT-TODO(cast): const char *name = reinterpret_cast<const char*>(&spv_words[i + 2]); the name is the NUL-terminated text starting at that word, and no string form is defined for it yet
					// if (*name != 0)
					// 	id_to_name.insert({ target_id, name });
				}
				break;

			case 16: // OpExecutionMode
				if (word_count >= 6)
				{
					uint32 execution_mode = spv_words[(int)(i + 2)];
					if (execution_mode == 17) // LocalSize
					{
						// Assert that the group size provided matches the one in the shader
						JPH.Assert(GetGroupSizeX() == spv_words[(int)(i + 3)], "Group size X mismatch");
						JPH.Assert(GetGroupSizeY() == spv_words[(int)(i + 4)], "Group size Y mismatch");
						JPH.Assert(GetGroupSizeZ() == spv_words[(int)(i + 5)], "Group size Z mismatch");
					}
				}
				break;

			case 32: // OpTypePointer
				if (word_count >= 4)
				{
					uint32 result_id = spv_words[(int)(i + 1)];
					uint32 type_id = spv_words[(int)(i + 3)];
					pointer_to_pointee.insert((result_id, type_id));
				}
				break;

			case 59: // OpVariable
				if (word_count >= 3)
				{
					uint32 ptr_type_id = spv_words[(int)(i + 1)];
					uint32 result_id = spv_words[(int)(i + 2)];
					var_to_ptr_type.insert((result_id, ptr_type_id));
				}
				break;

			case 71: // OpDecorate
				if (word_count >= 3)
				{
					uint32 target_id = spv_words[(int)(i + 1)];
					uint32 decoration = spv_words[(int)(i + 2)];
					if (decoration == 2) // Block
					{
						id_to_descriptor_type.insert((target_id, VkDescriptorType.UniformBuffer));
					}
					else if (decoration == 3) // BufferBlock
					{
						id_to_descriptor_type.insert((target_id, VkDescriptorType.StorageBuffer));
					}
					else if (decoration == 33 && word_count >= 4) // Binding
					{
						uint32 binding = spv_words[(int)(i + 3)];
						id_to_binding.insert((target_id, binding));
					}
				}
				break;

			default:
				break;
			}

			i += word_count;
		}

		// Build name to binding map
		UnorderedMap<string, ValueTuple<uint32, VkDescriptorType>> name_to_binding = new UnorderedMap<string, ValueTuple<uint32, VkDescriptorType>>();
		foreach ((uint32, uint32) entry in id_to_binding)
		{
			uint32 target_id = entry.Item1;
			uint32 binding = entry.Item2;

			// Get the name of the variable
			var it_name = id_to_name.find(target_id);
			if (it_name != id_to_name.end())
			{
				// Find variable that links to the target
				var it_var_ptr = var_to_ptr_type.find(target_id);
				if (it_var_ptr != var_to_ptr_type.end())
				{
					// Find type pointed at
					uint32 ptr_type = it_var_ptr.GetValue().Item2;
					var it_pointee = pointer_to_pointee.find(ptr_type);
					if (it_pointee != pointer_to_pointee.end())
					{
						uint32 pointee_type = it_pointee.GetValue().Item2;

						// Find descriptor type
						var it_descriptor_type = id_to_descriptor_type.find(pointee_type);
						VkDescriptorType descriptor_type = it_descriptor_type != id_to_descriptor_type.end() ? it_descriptor_type.GetValue().Item2 : VkDescriptorType.StorageBuffer;

						name_to_binding.insert((it_name.GetValue().Item2, (binding, descriptor_type)));
						continue;
					}
				}
			}
		}

		VkDevice device = mComputeSystem.GetDevice();

		// Create layout bindings and buffer infos
		if (!name_to_binding.empty())
		{
			mLayoutBindings.EnsureCapacity((int)name_to_binding.size());
			mBufferInfos.EnsureCapacity((int)name_to_binding.size());

			mBindingNames.EnsureCapacity((int)name_to_binding.size());
			foreach ((string, ValueTuple<uint32, VkDescriptorType>) b in name_to_binding)
			{
				string name = b.Item1;
				uint binding = b.Item2.Item1;
				VkDescriptorType descriptor_type = b.Item2.Item2;

				VkDescriptorSetLayoutBinding l = default;
				l.Binding = binding;
				l.DescriptorCount = 1;
				l.StageFlags = VkShaderStageFlags.ShaderStageComputeBit;
				l.DescriptorType = descriptor_type;
				mLayoutBindings.Add(l);

				mBindingNames.Add(name); // Add all strings to a pool to keep them alive
				mNameToBufferInfoIndex[mBindingNames[^1]] = (uint32)mBufferInfos.Count;

				VkDescriptorBufferInfo bi = default;
				bi.Offset = 0;
				bi.Range = Vk.WholeSize;
				bi.Buffer = inDummyBuffer; // Avoid: The Vulkan spec states: If the nullDescriptor feature is not enabled, buffer must not be VK_NULL_HANDLE
				mBufferInfos.Add(bi);
			}

			// Create descriptor set layout
			VkDescriptorSetLayoutCreateInfo layout_info = default;
			layout_info.SType = VkStructureType.DescriptorSetLayoutCreateInfo;
			layout_info.BindingCount = (uint32)mLayoutBindings.Count;
			fixed (VkDescriptorSetLayoutBinding* pBindings = CollectionsMarshal.AsSpan(mLayoutBindings))
			fixed (VkDescriptorSetLayout* pDescriptorSetLayout = &mDescriptorSetLayout)
			{
				layout_info.PBindings = pBindings;
				if (VKFailed(mComputeSystem.mVk.CreateDescriptorSetLayout(device, &layout_info, null, pDescriptorSetLayout), ref outResult))
					return false;
			}
		}

		// Create pipeline layout
		VkPipelineLayoutCreateInfo pl_info = default;
		pl_info.SType = VkStructureType.PipelineLayoutCreateInfo;
		pl_info.SetLayoutCount = (uint32)(mDescriptorSetLayout.Handle != 0 ? 1 : 0);
		fixed (VkDescriptorSetLayout* pSetLayout = &mDescriptorSetLayout)
		fixed (VkPipelineLayout* pPipelineLayout = &mPipelineLayout)
		{
			pl_info.PSetLayouts = mDescriptorSetLayout.Handle != 0 ? pSetLayout : null;
			if (VKFailed(mComputeSystem.mVk.CreatePipelineLayout(device, &pl_info, null, pPipelineLayout), ref outResult))
				return false;
		}

		// Create shader module
		VkShaderModuleCreateInfo create_info = default;
		create_info.SType = VkStructureType.ShaderModuleCreateInfo;
		create_info.CodeSize = (nuint)inSPVCode.Count;
		fixed (uint32* pCode = spv_words)
		fixed (VkShaderModule* pShaderModule = &mShaderModule)
		{
			create_info.PCode = pCode;
			if (VKFailed(mComputeSystem.mVk.CreateShaderModule(device, &create_info, null, pShaderModule), ref outResult))
				return false;
		}

		// Create compute pipeline
		VkComputePipelineCreateInfo pipe_info = default;
		pipe_info.SType = VkStructureType.ComputePipelineCreateInfo;
		pipe_info.Stage.SType = VkStructureType.PipelineShaderStageCreateInfo;
		pipe_info.Stage.Stage = VkShaderStageFlags.ShaderStageComputeBit;
		pipe_info.Stage.Module = mShaderModule;
		fixed (uint8* pName = "main"u8)
		fixed (VkPipeline* pPipeline = &mPipeline)
		{
			pipe_info.Stage.PName = pName;
			pipe_info.Layout = mPipelineLayout;
			if (VKFailed(mComputeSystem.mVk.CreateComputePipelines(device, default, 1, &pipe_info, null, pPipeline), ref outResult))
				return false;
		}

		return true;
	}

	/// <summary>Get index of parameter in buffer infos</summary>
	public uint32 NameToBufferInfoIndex(string inName)
	{
		var it = mNameToBufferInfoIndex.find(inName);
		JPH.Assert(it != mNameToBufferInfoIndex.end());
		return it.GetValue().Item2;
	}

	/// <summary>Getters</summary>
	public VkPipeline GetPipeline()
	{
		return mPipeline;
	}

	public VkPipelineLayout GetPipelineLayout()
	{
		return mPipelineLayout;
	}

	public VkDescriptorSetLayout GetDescriptorSetLayout()
	{
		return mDescriptorSetLayout;
	}

	public List<VkDescriptorSetLayoutBinding> GetLayoutBindings()
	{
		return mLayoutBindings;
	}

	public List<VkDescriptorBufferInfo> GetBufferInfos()
	{
		return mBufferInfos;
	}

	private ComputeSystemVK mComputeSystem;
	private VkShaderModule mShaderModule = default;
	private VkPipelineLayout mPipelineLayout = default;
	private VkPipeline mPipeline = default;
	private VkDescriptorSetLayout mDescriptorSetLayout = default;
	/// <summary>A list of binding names, mNameToBufferInfoIndex points to these strings</summary>
	private List<string> mBindingNames = new List<string>();
	/// <summary>Binding name to buffer index, using a string_view so we can do find() without an allocation</summary>
	private UnorderedMap<string, uint32> mNameToBufferInfoIndex = new UnorderedMap<string, uint32>();
	private List<VkDescriptorSetLayoutBinding> mLayoutBindings = new List<VkDescriptorSetLayoutBinding>();
	private List<VkDescriptorBufferInfo> mBufferInfos = new List<VkDescriptorBufferInfo>();
}

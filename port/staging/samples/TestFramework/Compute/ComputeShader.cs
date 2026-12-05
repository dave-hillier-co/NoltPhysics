// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Compute shader handle
/// </summary>
public class ComputeShader
{
	/// <summary>
	/// Constructor / destructor
	/// </summary>
	public ComputeShader(uint32 inGroupSizeX, uint32 inGroupSizeY, uint32 inGroupSizeZ)
	{
		mGroupSizeX = inGroupSizeX;
		mGroupSizeY = inGroupSizeY;
		mGroupSizeZ = inGroupSizeZ;
	}

	/// <summary>
	/// Get group sizes
	/// </summary>
	public uint32 GetGroupSizeX() { return mGroupSizeX; }
	public uint32 GetGroupSizeY() { return mGroupSizeY; }
	public uint32 GetGroupSizeZ() { return mGroupSizeZ; }

	private uint32 mGroupSizeX;
	private uint32 mGroupSizeY;
	private uint32 mGroupSizeZ;
}

// using ComputeShaderResult = Result<Ref<ComputeShader>>;

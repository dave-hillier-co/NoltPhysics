// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Defines how primitives should be rendered
/// </summary>
public abstract class PipelineState
{
	public enum EInputDescription
	{
		/// <summary>3 float position</summary>
		Position,
		/// <summary>4 uint8 color</summary>
		Color,
		/// <summary>3 float normal</summary>
		Normal,
		/// <summary>2 float texture coordinate</summary>
		TexCoord,
		/// <summary>4 uint8 per instance color</summary>
		InstanceColor,
		/// <summary>4x4 float per instance transform</summary>
		InstanceTransform,
		/// <summary>4x4 float per instance inverse transform</summary>
		InstanceInvTransform,
	}

	/// <summary>
	/// In which draw pass to use this pipeline state
	/// </summary>
	public enum EDrawPass
	{
		Shadow,
		Normal
	}

	/// <summary>
	/// The type of topology to emit
	/// </summary>
	public enum ETopology
	{
		Triangle,
		Line
	}

	/// <summary>
	/// Fill mode of the triangles
	/// </summary>
	public enum EFillMode
	{
		Solid,
		Wireframe
	}

	/// <summary>
	/// If depth write / depth test is on
	/// </summary>
	public enum EDepthTest
	{
		Off,
		On
	}

	/// <summary>
	/// How to blend the pixel from the shader in the back buffer
	/// </summary>
	public enum EBlendMode
	{
		Write,
		AlphaBlend,
	}

	/// <summary>
	/// How to cull triangles
	/// </summary>
	public enum ECullMode
	{
		Backface,
		FrontFace,
	}

	/// <summary>
	/// Destructor
	/// </summary>

	/// <summary>
	/// Make this pipeline state active (any primitives rendered after this will use this state)
	/// </summary>
	public abstract void Activate();
}

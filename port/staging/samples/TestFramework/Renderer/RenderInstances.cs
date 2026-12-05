// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Buffer that holds a list of instances (usually model transform etc.) for instance based rendering
/// </summary>
public abstract class RenderInstances
{
	// Destructor

	/// <summary>
	/// Erase all instance data
	/// </summary>
	public abstract void Clear();

	/// <summary>
	/// Instance buffer management functions
	/// </summary>
	public abstract void CreateBuffer(int inNumInstances, int inInstanceSize);

	// PORT-TODO(type): void * return with no byte count; the mapped instance buffer is returned as object
	public abstract object Lock();

	public abstract void Unlock();

	/// <summary>
	/// Draw the instances when context has been set by Renderer::BindShader
	/// </summary>
	public abstract void Draw(RenderPrimitive inPrimitive, int inStartInstance, int inNumInstances);
}

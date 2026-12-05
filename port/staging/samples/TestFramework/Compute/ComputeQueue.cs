// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// A command queue for executing compute workloads on the GPU.
///
/// Note that only a single thread should be using a ComputeQueue at any time (although an implementation could be made that is thread safe).
/// </summary>
public abstract class ComputeQueue
{
	// Destructor
	// virtual ~ComputeQueue() = default;

	/// <summary>
	/// Activate a shader. Shader must be set first before buffers can be bound.
	/// After every Dispatch call, the shader must be set again and all buffers must be bound again.
	/// </summary>
	public abstract void SetShader(ComputeShader inShader);

	/// <summary>
	/// If a barrier should be placed before accessing the buffer
	/// </summary>
	public enum EBarrier
	{
		Yes,
		No
	}

	/// <summary>
	/// Bind a constant buffer to the shader. Note that the contents of the buffer cannot be modified until execution finishes.
	/// A reference to the buffer is added to make sure it stays alive until execution finishes.
	/// @param inName Name of the buffer as specified in the shader.
	/// @param inBuffer The buffer to bind.
	/// </summary>
	public abstract void SetConstantBuffer(string inName, ComputeBuffer inBuffer);

	/// <summary>
	/// Bind a read only buffer to the shader. Note that the contents of the buffer cannot be modified on CPU until execution finishes (only relevant for buffers of type UploadBuffer).
	/// A reference to the buffer is added to make sure it stays alive until execution finishes.
	/// @param inName Name of the buffer as specified in the shader.
	/// @param inBuffer The buffer to bind.
	/// </summary>
	public abstract void SetBuffer(string inName, ComputeBuffer inBuffer);

	/// <summary>
	/// Bind a read/write buffer to the shader.
	/// A reference to the buffer is added to make sure it stays alive until execution finishes.
	/// @param inName Name of the buffer as specified in the shader.
	/// @param inBuffer The buffer to bind.
	/// @param inBarrier If set to Yes, a barrier will be placed before accessing the buffer to ensure all previous writes to the buffer are visible.
	/// </summary>
	public abstract void SetRWBuffer(string inName, ComputeBuffer inBuffer, EBarrier inBarrier = EBarrier.Yes);

	/// <summary>
	/// Dispatch a compute shader with the specified number of thread groups
	/// </summary>
	public abstract void Dispatch(uint inThreadGroupsX, uint inThreadGroupsY = 1, uint inThreadGroupsZ = 1);

	/// <summary>
	/// Schedule buffer to be copied from GPU to CPU.
	/// A reference to the buffers is added to make sure they stay alive until execution finishes.
	/// </summary>
	public abstract void ScheduleReadback(ComputeBuffer inDst, ComputeBuffer inSrc);

	/// <summary>
	/// Execute accumulated command list.
	/// No more commands can be added until Wait is called.
	/// </summary>
	public abstract void Execute();

	/// <summary>
	/// After executing, this waits until execution is done.
	/// This also makes sure that any readback operations have completed and the data is available on CPU.
	/// </summary>
	public abstract void Wait();

	/// <summary>
	/// Execute and wait for the command list to finish
	/// @see Execute, Wait
	/// </summary>
	public void ExecuteAndWait()
	{
		Execute();
		Wait();
	}
}

// using ComputeQueueResult = Result<Ref<ComputeQueue>>;

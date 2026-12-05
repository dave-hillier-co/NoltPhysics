// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2025 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// class ComputeBuffer;
// using ComputeBufferResult = Result<Ref<ComputeBuffer>>;

/// <summary>
/// Buffer that can be read from / written to by a compute shader
/// </summary>
public abstract class ComputeBuffer
{
	/// <summary>
	/// Type of buffer
	/// </summary>
	public enum EType
	{
		/// <summary>
		/// Buffer that can be written on the CPU and then uploaded to the GPU.
		/// </summary>
		UploadBuffer,

		/// <summary>
		/// Buffer to be sent from the GPU to the CPU, used to read back data.
		/// </summary>
		ReadbackBuffer,

		/// <summary>
		/// A smallish buffer that is used to pass constants to a shader.
		/// </summary>
		ConstantBuffer,

		/// <summary>
		/// Buffer that can be read from by a shader. Must be initialized with data at construction time and is read only thereafter.
		/// </summary>
		Buffer,

		/// <summary>
		/// Buffer that can be read from and written to by a shader.
		/// </summary>
		RWBuffer,
	}

	/// <summary>
	/// Constructor / Destructor
	/// </summary>
	public ComputeBuffer(EType inType, uint64 inSize, uint inStride)
	{
		mType = inType;
		mSize = inSize;
		mStride = inStride;
	}

	// virtual ~ComputeBuffer() { JPH_ASSERT(!mIsMapped); }

	/// <summary>
	/// Properties
	/// </summary>
	public EType GetType()
	{
		return mType;
	}

	public uint64 GetSize()
	{
		return mSize;
	}

	public uint GetStride()
	{
		return mStride;
	}

	/// <summary>
	/// Mode in which the buffer is accessed
	/// </summary>
	public enum EMode
	{
		/// <summary>
		/// Read only access to the buffer
		/// </summary>
		Read,

		/// <summary>
		/// Write only access to the buffer (this will discard all previous data in the buffer)
		/// </summary>
		Write,
	}

	/// <summary>
	/// Map / unmap buffer (get pointer to data).
	/// </summary>
	// PORT-TODO(memory): void * with no byte count; the mapped pointer has no C# form in the signature. Typed as object until the call sites are known.
	public object? Map(EMode inMode)
	{
		JPH.Assert(!mIsMapped);
#if JPH_ENABLE_ASSERTS
		mIsMapped = true;
#endif
		return MapInternal(inMode);
	}

	// PORT-TODO(cast): reinterpret_cast of the mapped pointer to T* has no C# form; returns the mapped memory as T.
	public T Map<T>(EMode inMode)
	{
		JPH.Assert(!mIsMapped);
#if JPH_ENABLE_ASSERTS
		mIsMapped = true;
#endif
		JPH.Assert((uint)Unsafe.SizeOf<T>() == mStride);
		return (T)MapInternal(inMode);
	}

	public void Unmap()
	{
		JPH.Assert(mIsMapped);
#if JPH_ENABLE_ASSERTS
		mIsMapped = false;
#endif
		UnmapInternal();
	}

	/// <summary>
	/// Create a readback buffer of the same size and stride that can be used to read the data stored in this buffer on CPU.
	/// Note that this could also be implemented as 'return this' in case the underlying implementation allows locking GPU data on CPU directly.
	/// </summary>
	public abstract ComputeBufferResult CreateReadBackBuffer();

	protected EType mType;
	protected uint64 mSize;
	protected uint mStride;
#if JPH_ENABLE_ASSERTS
	// PORT-TODO(other): JPH_ASSERT arguments name mIsMapped, which is declared only when JPH_ENABLE_ASSERTS is defined; the Assert calls may not compile without the symbol.
	protected bool mIsMapped = false;
#endif // JPH_ENABLE_ASSERTS

	// PORT-TODO(memory): void * with no byte count; typed as object until the call sites are known.
	protected abstract object? MapInternal(EMode inMode);
	protected abstract void UnmapInternal();
}

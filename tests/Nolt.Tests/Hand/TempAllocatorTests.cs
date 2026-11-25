// Tests for the hand-written TempAllocator (src/Nolt/Core/TempAllocator.cs).

namespace Nolt.Tests.Hand;

public unsafe class TempAllocatorTests
{
	[Fact]
	public void ImplAllocatesAndFreesLifo()
	{
		using TempAllocatorImpl allocator = new TempAllocatorImpl(1024);
		Xunit.Assert.True(allocator.IsEmpty());
		Xunit.Assert.Equal((size_t)1024, allocator.GetSize());

		Xunit.Assert.True(allocator.Allocate(0) == null);
		allocator.Free(null, 0);

		uint8 *a = (uint8 *)allocator.Allocate(10);
		int *b = (int *)allocator.Allocate(5 * sizeof(int));
		float *c = (float *)allocator.Allocate(100);
		Xunit.Assert.Equal(0, (int)((nint)a % JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.Equal(0, (int)((nint)b % JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.Equal(0, (int)((nint)c % JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.True((uint8 *)b == a + AlignUp(10u, JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.True((uint8 *)c == (uint8 *)b + AlignUp(20u, JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.Equal((size_t)(AlignUp(10u, JPH_RVECTOR_ALIGNMENT) + AlignUp(20u, JPH_RVECTOR_ALIGNMENT) + AlignUp(100u, JPH_RVECTOR_ALIGNMENT)), allocator.GetUsage());
		Xunit.Assert.True(allocator.OwnsMemory(c));
		Xunit.Assert.False(allocator.IsEmpty());

		for (int i = 0; i < 5; ++i)
			b[i] = i;
		c[24] = 1.0f;

		Xunit.Assert.True(allocator.CanAllocate((uint)(1024 - allocator.GetUsage())));
		Xunit.Assert.False(allocator.CanAllocate((uint)(1024 - allocator.GetUsage()) + 1));

		allocator.Free(c, 100);
		allocator.Free(b, 5 * sizeof(int));
		allocator.Free(a, 10);
		Xunit.Assert.True(allocator.IsEmpty());

		// The same block is handed out again
		Xunit.Assert.True(allocator.Allocate(10) == a);
		allocator.Free(a, 10);
	}

	[Fact]
	public void MallocAllocatesAndFrees()
	{
		TempAllocator allocator = new TempAllocatorMalloc();
		Xunit.Assert.True(allocator.Allocate(0) == null);
		float *p = (float *)allocator.Allocate(64 * sizeof(float));
		p[63] = 3.0f;
		Xunit.Assert.Equal(3.0f, p[63]);
		allocator.Free(p, 64 * sizeof(float));
		allocator.Free(null, 0);
	}

	[Fact]
	public void FallbackUsesMallocWhenFixedBlockIsFull()
	{
		using TempAllocatorImplWithMallocFallback allocator = new TempAllocatorImplWithMallocFallback(64);
		TempAllocator base_allocator = allocator;

		uint8 *a = (uint8 *)base_allocator.Allocate(48);		// Fits in the fixed block
		uint8 *b = (uint8 *)base_allocator.Allocate(128);		// Does not fit, falls back
		uint8 *c = (uint8 *)base_allocator.Allocate(16);		// Fits in what is left of the fixed block
		Xunit.Assert.True(c == a + 48);
		Xunit.Assert.True(b < a || b >= a + 64);
		for (int i = 0; i < 128; ++i)
			b[i] = (uint8)i;

		base_allocator.Free(c, 16);
		base_allocator.Free(b, 128);
		base_allocator.Free(a, 48);
		base_allocator.Free(null, 0);

		// Fixed block is empty again
		uint8 *d = (uint8 *)base_allocator.Allocate(64);
		Xunit.Assert.True(d == a);
		base_allocator.Free(d, 64);
	}
}

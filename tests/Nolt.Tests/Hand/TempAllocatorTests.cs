// Tests for the hand-written TempAllocator (src/Nolt/Core/TempAllocator.cs).

namespace Nolt.Tests.Hand;

public unsafe class TempAllocatorTests
{
	[Fact]
	public void ImplAllocatesAndFreesLifo()
	{
		using TempAllocatorImpl allocator = new(1024);
		Xunit.Assert.True(allocator.IsEmpty());
		Xunit.Assert.Equal((nuint)1024, allocator.GetSize());

		Xunit.Assert.True(allocator.Allocate(0) == null);
		allocator.Free(null, 0);

		byte *a = (byte *)allocator.Allocate(10);
		int *b = (int *)allocator.Allocate(5 * sizeof(int));
		float *c = (float *)allocator.Allocate(100);
		Xunit.Assert.Equal(0, (int)((nint)a % JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.Equal(0, (int)((nint)b % JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.Equal(0, (int)((nint)c % JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.True((byte *)b == a + AlignUp(10u, JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.True((byte *)c == (byte *)b + AlignUp(20u, JPH_RVECTOR_ALIGNMENT));
		Xunit.Assert.Equal((nuint)(AlignUp(10u, JPH_RVECTOR_ALIGNMENT) + AlignUp(20u, JPH_RVECTOR_ALIGNMENT) + AlignUp(100u, JPH_RVECTOR_ALIGNMENT)), allocator.GetUsage());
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
		using TempAllocatorImplWithMallocFallback allocator = new(64);
		TempAllocator baseAllocator = allocator;

		byte *a = (byte *)baseAllocator.Allocate(48);		// Fits in the fixed block
		byte *b = (byte *)baseAllocator.Allocate(128);		// Does not fit, falls back
		byte *c = (byte *)baseAllocator.Allocate(16);		// Fits in what is left of the fixed block
		Xunit.Assert.True(c == a + 48);
		Xunit.Assert.True(b < a || b >= a + 64);
		for (int i = 0; i < 128; ++i)
			b[i] = (byte)i;

		baseAllocator.Free(c, 16);
		baseAllocator.Free(b, 128);
		baseAllocator.Free(a, 48);
		baseAllocator.Free(null, 0);

		// Fixed block is empty again
		byte *d = (byte *)baseAllocator.Allocate(64);
		Xunit.Assert.True(d == a);
		baseAllocator.Free(d, 64);
	}
}

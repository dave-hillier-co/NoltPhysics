using System.Threading.Tasks;

namespace Nolt.Tests.Hand;

public class ManagedScratchPoolTests
{
	private sealed class Scratch
	{
		public int InUse;
	}

	[Fact]
	public void RetentionIsBoundedAndRentRemovesExclusiveOwnership()
	{
		BoundedScratchPool<Scratch> pool = new(2);
		Scratch first = new(), second = new(), overflow = new();
		pool.Return(first);
		pool.Return(second);
		pool.Return(overflow);
		Scratch a = pool.TryRent()!;
		Scratch b = pool.TryRent()!;
		Xunit.Assert.NotNull(a);
		Xunit.Assert.NotNull(b);
		Xunit.Assert.NotSame(a, b);
		Xunit.Assert.NotSame(overflow, a);
		Xunit.Assert.NotSame(overflow, b);
		Xunit.Assert.Null(pool.TryRent());
	}

	[Fact]
	public void ConcurrentAndNestedRentersNeverShareLiveStorage()
	{
		BoundedScratchPool<Scratch> pool = new(4);
		Parallel.For(0, 16, _ =>
		{
			for (int iteration = 0; iteration < 1000; ++iteration)
			{
				Scratch outer = pool.TryRent() ?? new();
				Xunit.Assert.Equal(0, Interlocked.Exchange(ref outer.InUse, 1));
				Scratch inner = pool.TryRent() ?? new();
				Xunit.Assert.NotSame(outer, inner);
				Xunit.Assert.Equal(0, Interlocked.Exchange(ref inner.InUse, 1));
				Volatile.Write(ref outer.InUse, 0);
				pool.Return(outer); // Release need not follow nesting order.
				Thread.SpinWait(20);
				Volatile.Write(ref inner.InUse, 0);
				pool.Return(inner);
			}
		});
	}

#if NOLT_MANAGED_JOBS
	[Fact]
	public void NestedSupportBuffersPreserveOuterSupport()
	{
		ConvexShape.SupportBuffer outer = ConvexShape.SupportBuffer.sFromThreadPool();
		ConvexShape.SupportBuffer inner = ConvexShape.SupportBuffer.sFromThreadPool();
		try
		{
			ConvexShape.Support a = new BoxShape(new Vec3(1, 2, 3), 0).GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref outer, Vec3.sOne());
			Vec3 before = a.GetSupport(Vec3.sAxisX());
			ConvexShape.Support b = new BoxShape(new Vec3(4, 5, 6), 0).GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref inner, Vec3.sOne());
			Xunit.Assert.NotSame(a, b);
			Xunit.Assert.Equal(before, a.GetSupport(Vec3.sAxisX()));
			Xunit.Assert.NotEqual(before, b.GetSupport(Vec3.sAxisX()));
		}
		finally
		{
			inner.Release();
			outer.Release();
		}
	}

	[Theory]
	[InlineData(false)]
	[InlineData(true)]
	public void ReturningHullSupportDoesNotRetainShape(bool scaled)
	{
		WeakReference shape = CreateAndReleaseHullSupport(scaled);
		GC.Collect();
		GC.WaitForPendingFinalizers();
		GC.Collect();
		Xunit.Assert.False(shape.IsAlive);
	}

	[MethodImpl(MethodImplOptions.NoInlining)]
	private static WeakReference CreateAndReleaseHullSupport(bool scaled)
	{
		List<Vec3> points = new();
		for (int i = 0; i < 8; ++i)
			points.Add(new Vec3((i & 1) == 0 ? -1 : 1, (i & 2) == 0 ? -1 : 1, (i & 4) == 0 ? -1 : 1));
		ConvexHullShape shape = (ConvexHullShape)new ConvexHullShapeSettings(points).Create().Get();
		ConvexShape.SupportBuffer buffer = ConvexShape.SupportBuffer.sFromThreadPool();
		shape.GetSupportFunction(ConvexShape.ESupportMode.IncludeConvexRadius, ref buffer, scaled ? new Vec3(2, 3, 4) : Vec3.sOne());
		WeakReference reference = new(shape);
		buffer.Release();
		return reference;
	}

	public sealed class CustomSupport : ConvexShape.Support
	{
		public object? Captured;
		public override Vec3 GetSupport(Vec3 direction) => Vec3.sZero();
		public override float GetConvexRadius() => 0;
	}

	[Fact]
	public void UnknownSupportImplementationsAreNotRetained()
	{
		WeakReference payload = CreateAndReleaseCustomSupport();
		GC.Collect();
		GC.WaitForPendingFinalizers();
		GC.Collect();
		Xunit.Assert.False(payload.IsAlive);
	}

	[MethodImpl(MethodImplOptions.NoInlining)]
	private static WeakReference CreateAndReleaseCustomSupport()
	{
		ConvexShape.SupportBuffer buffer = ConvexShape.SupportBuffer.sFromThreadPool();
		CustomSupport support = buffer.Construct<CustomSupport>();
		support.Captured = new object();
		WeakReference reference = new(support.Captured);
		buffer.Release();
		return reference;
	}
#endif
}

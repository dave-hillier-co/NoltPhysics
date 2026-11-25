namespace Nolt.Tests.Hand;

public class PortRandomTests
{
	[Fact]
	public void Mt19937KnownOutputs()
	{
		var r = new Mt19937();
		Xunit.Assert.Equal(3499211612u, r.Invoke());
		uint32 v = 0;
		var r2 = new Mt19937(5489u);
		for (int i = 0; i < 10000; ++i)
			v = r2.Invoke();
		Xunit.Assert.Equal(4123659995u, v);
	}

	[Fact]
	public void Mt19937SeedAndCopy()
	{
		var a = new Mt19937(123);
		var b = new Mt19937(a);
		for (int i = 0; i < 1000; ++i)
			Xunit.Assert.Equal(a.Invoke(), b.Invoke());
		a.seed(123);
		var c = new Mt19937(123);
		Xunit.Assert.Equal(c.Invoke(), a.Invoke());
	}

	[Fact]
	public void UnitTestRandomDerivesFromMt19937()
	{
		Mt19937 r = new UnitTestRandom();
		Xunit.Assert.Equal(3499211612u, r.Invoke());
	}

	[Fact]
	public void RealDistributionInRangeAndDeterministic()
	{
		var r1 = new Mt19937(42);
		var r2 = new Mt19937(42);
		var f = new UniformRealDistribution<float>(-2.0f, 3.0f);
		var g = new UniformRealDistribution<float>(-2.0f, 3.0f);
		var d = new UniformRealDistribution<double>(5, 6);
		var e = new UniformRealDistribution<double>(5, 6);
		var unit = new UniformRealDistribution<float>();
		for (int i = 0; i < 10000; ++i)
		{
			float x = f.Invoke(r1);
			Xunit.Assert.InRange(x, -2.0f, 3.0f);
			Xunit.Assert.Equal(x, g.Invoke(r2));
			double y = d.Invoke(r1);
			Xunit.Assert.InRange(y, 5.0, 6.0);
			Xunit.Assert.Equal(y, e.Invoke(r2));
			Xunit.Assert.InRange(unit.Invoke(r1), 0.0f, 1.0f);
			unit.Invoke(r2);
		}
	}

	[Fact]
	public void RealDistributionMatchesGenerateCanonical()
	{
		// float: one draw, (float)u / 2^32, clamped below 1
		var r = new Mt19937();
		var d = new UniformRealDistribution<float>();
		float expected = 3499211612u / 4294967296.0f;
		Xunit.Assert.Equal(expected, d.Invoke(r));
	}

	[Fact]
	public void IntDistributionInRangeAndDeterministic()
	{
		var r1 = new Mt19937(7);
		var r2 = new Mt19937(7);
		var r3 = new Mt19937(8);
		var i1 = new UniformIntDistribution<int>(-5, 5);
		var i2 = new UniformIntDistribution<int>(-5, 5);
		var u = new UniformIntDistribution<uint>(0, 9);
		var s = new UniformIntDistribution<nuint>(0, 99);
		var all = new UniformIntDistribution<uint>();
		var counts = new int[11];
		for (int i = 0; i < 11000; ++i)
		{
			int x = i1.Invoke(r1);
			Xunit.Assert.InRange(x, -5, 5);
			Xunit.Assert.Equal(x, i2.Invoke(r2));
			++counts[x + 5];
			Xunit.Assert.InRange(u.Invoke(r3), 0u, 9u);
			Xunit.Assert.True(s.Invoke(r3) <= 99u);
			all.Invoke(r3);
		}
		foreach (int c in counts)
			Xunit.Assert.InRange(c, 800, 1200);
	}

	[Fact]
	public void IntDistributionWideRanges()
	{
		var r = new Mt19937(1);
		var big = new UniformIntDistribution<ulong>(10, ulong.MaxValue - 10);
		var full = new UniformIntDistribution<uint>(0, uint.MaxValue);
		var one = new UniformIntDistribution<int>(3, 3);
		var wide = new UniformIntDistribution<long>(-(1L << 40), 1L << 40);
		for (int i = 0; i < 1000; ++i)
		{
			Xunit.Assert.InRange(big.Invoke(r), 10ul, ulong.MaxValue - 10);
			full.Invoke(r);
			Xunit.Assert.Equal(3, one.Invoke(r));
			Xunit.Assert.InRange(wide.Invoke(r), -(1L << 40), 1L << 40);
		}
		var r2 = new Mt19937();
		Xunit.Assert.Equal(3499211612u, full.Invoke(r2));
	}
}

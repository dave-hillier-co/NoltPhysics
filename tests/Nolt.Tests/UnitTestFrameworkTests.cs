using System;
using XAssert = Xunit.Assert;

namespace Nolt.Tests;

public class UnitTestFrameworkTests
{
	[Fact]
	public void CheckPasses()
	{
		CHECK(1 + 1 == 2);
		CHECK_FALSE(1 + 1 == 3);
	}

	[Fact]
	public void CheckFailsWithExpression()
	{
		var ex = XAssert.ThrowsAny<Exception>(() => CHECK(1 + 1 == 3));
		XAssert.Contains("1 + 1 == 3", ex.Message);
		XAssert.Contains("UnitTestFrameworkTests.cs", ex.Message);
	}

	[Fact]
	public void CheckFalseFails()
	{
		XAssert.ThrowsAny<Exception>(() => CHECK_FALSE(true));
	}

	[Fact]
	public void FailFailsWithMessage()
	{
		var ex = XAssert.ThrowsAny<Exception>(() => FAIL("boom"));
		XAssert.Contains("boom", ex.Message);
	}

	[Fact]
	public void ApproxEqualFloat()
	{
		CHECK_APPROX_EQUAL(1.0f, 1.0f);
		CHECK_APPROX_EQUAL(1.0f, 1.0f + 5.0e-7f);
		CHECK_APPROX_EQUAL(1.0f, 1.5f, 0.5f);
		XAssert.ThrowsAny<Exception>(() => CHECK_APPROX_EQUAL(1.0f, 1.0f + 1.0e-5f));
		XAssert.ThrowsAny<Exception>(() => CHECK_APPROX_EQUAL(1.0f, 1.6f, 0.5f));
		XAssert.ThrowsAny<Exception>(() => CHECK_APPROX_EQUAL(float.NaN, 1.0f));
	}

	[Fact]
	public void ApproxEqualDouble()
	{
		CHECK_APPROX_EQUAL(1.0, 1.0 + 5.0e-7);
		CHECK_APPROX_EQUAL(1.0, 1.5, 0.5);
		XAssert.ThrowsAny<Exception>(() => CHECK_APPROX_EQUAL(1.0, 1.0 + 1.0e-5));
		XAssert.ThrowsAny<Exception>(() => CHECK_APPROX_EQUAL(1.0, 1.0 + 1.0e-9, 1.0e-12));
	}

	[Fact]
	public void UnitTestRandomIsMt19937()
	{
		// The 10000th output of a default constructed std::mt19937 is 4123659995
		var random = new UnitTestRandom();
		uint32 v = 0;
		for (int i = 0; i < 10000; ++i)
			v = random.Invoke();
		CHECK(v == 4123659995u);
	}

#if JPH_ENABLE_ASSERTS
	[Fact]
	public void ExpectAssertCountsAsserts()
	{
		using (var expect_assert = new ExpectAssert(2))
		{
			Assert(false);
			Assert(false, "second");
		}

		// Handler restored: asserts fail loudly again
		XAssert.Throws<AssertFailedException>(() => Assert(false));
	}

	[Fact]
	public void MissingExpectedAssertFails()
	{
		XAssert.ThrowsAny<Exception>(() =>
		{
			using var expect_assert = new ExpectAssert(1);
		});
		// Handler and counter must be restored for the following tests
		Assert(true);
	}

	[Fact]
	public void PlainAssertThrows()
	{
		XAssert.Throws<AssertFailedException>(() => Assert(1 > 2));
	}
#endif

	[Fact]
	public void ConfigurationStringReportsPinnedConfiguration()
	{
		string s = GetConfigurationString();
		CHECK(s.Contains("precision 64-bit"));
#if JPH_CROSS_PLATFORM_DETERMINISTIC
		CHECK(s.Contains("(Cross Platform Deterministic)"));
#else
		CHECK(!s.Contains("(Cross Platform Deterministic)"));
		CHECK(s.Contains("FMADD"));
#endif
		CHECK(s.Contains("(16-bit ObjectLayer)"));
	}

	[Fact]
	public void VersionId()
	{
		CHECK((JPH_VERSION_ID & 0xFFFFFF) == 0x050700);
		CHECK((JPH_VERSION_ID >> 24) == JPH_VERSION_FEATURES);
	}

	[Fact]
	public void ScopeTypesWorkAsLocalsAndUsing()
	{
		FPFlushDenormals flush = new FPFlushDenormals();
		using var enable = new FPExceptionsEnable();
		using var disable = new FPExceptionDisableInvalid();
		PrefetchL1(flush);
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

using System.Threading;

public class FlushDenormalsTests
{
	// Implemented as a global atomic so the compiler can't optimize it to a constant
	// extern atomic<float> TestFltMin;
	private static float TestFltMin = FLT_MIN;

	[Fact]
	public void TestFlushDenormals()
	{
		// By default flush denormals should be off
		{
			float value = Volatile.Read(ref TestFltMin) * 0.1f;
			CHECK(value > 0.0f);
		}

		// Turn flush denormal on
		{
			using FPFlushDenormals flush_denormals = new FPFlushDenormals();

			float value = Volatile.Read(ref TestFltMin) * 0.1f;
			CHECK(value == 0.0f);
		}

		// Check if state was properly restored
		{
			float value = Volatile.Read(ref TestFltMin) * 0.1f;
			CHECK(value > 0.0f);
		}

		// Update TestFltMin to prevent the compiler from optimizing away TestFltMin and replace all calculations above with 0
		Volatile.Write(ref TestFltMin, 1.0f);
	}
}

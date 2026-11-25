// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Numerics;

namespace Nolt;

// Hand-written unit: the replacement of <random> (std::mt19937, std::default_random_engine,
// std::uniform_real_distribution, std::uniform_int_distribution). See "random engines and distributions" in port/types.json.

/// <summary>A 32 bit random engine: random() of the source is Invoke()</summary>
public interface IRandomEngine { uint32 Invoke(); uint32 min(); uint32 max(); }

/// <summary>The standard 32 bit Mersenne Twister (std::mt19937)</summary>
public class Mt19937 : IRandomEngine
{
	// using result_type = uint32;
	private const int N = 624;
	private const int M = 397;

	/// <summary>Default seed of std::mt19937</summary>
	public const uint32 default_seed = 5489u;

	private readonly uint32[] mState = new uint32[N];
	private int mIndex;

	public Mt19937() : this(default_seed)
	{
	}

	public Mt19937(uint32 inSeed)
	{
		seed(inSeed);
	}

	public Mt19937(Mt19937 inRHS)
	{
		Array.Copy(inRHS.mState, mState, N);
		mIndex = inRHS.mIndex;
	}

	public uint32 min() => 0u;
	public uint32 max() => 0xFFFFFFFFu;

	/// <summary>Reinitialise the engine from a seed</summary>
	public void seed(uint32 inSeed)
	{
		mState[0] = inSeed;
		for (int i = 1; i < N; ++i)
			mState[i] = 1812433253u * (mState[i - 1] ^ (mState[i - 1] >> 30)) + (uint32)i;
		mIndex = N;
	}

	/// <summary>Generate the next number: random() of the source</summary>
	public uint32 Invoke()
	{
		if (mIndex >= N)
		{
			for (int k = 0; k < N; ++k)
			{
				uint32 y = (mState[k] & 0x80000000u) | (mState[(k + 1) % N] & 0x7FFFFFFFu);
				mState[k] = mState[(k + M) % N] ^ (y >> 1) ^ ((y & 1u) != 0 ? 0x9908B0DFu : 0u);
			}
			mIndex = 0;
		}

		uint32 r = mState[mIndex++];
		r ^= r >> 11;
		r ^= (r << 7) & 0x9D2C5680u;
		r ^= (r << 15) & 0xEFC60000u;
		r ^= r >> 18;
		return r;
	}
}

/// <summary>std::uniform_real_distribution for float and double, following libstdc++ (generate_canonical)</summary>
public class UniformRealDistribution<T> where T : IFloatingPointIeee754<T>
{
	private readonly T mA;
	private readonly T mB;

	/// <summary>Range 0 to 1</summary>
	public UniformRealDistribution() : this(T.Zero, T.One)
	{
	}

	public UniformRealDistribution(T inA, T inB)
	{
		mA = inA;
		mB = inB;
	}

	public T min() => mA;
	public T max() => mB;

	public T Invoke(IRandomEngine inRandom)
	{
		return (GenerateCanonical(inRandom) * (mB - mA)) + mA;
	}

	/// <summary>std::generate_canonical with the full mantissa: float needs 1 draw of the 32 bit engine, double 2</summary>
	private static T GenerateCanonical(IRandomEngine inRandom)
	{
		int k = System.Runtime.CompilerServices.Unsafe.SizeOf<T>() <= 4 ? 1 : 2;
		T r = T.CreateChecked(4294967296.0);
		T sum = T.Zero;
		T tmp = T.One;
		for (int i = 0; i < k; ++i)
		{
			sum += T.CreateChecked(inRandom.Invoke()) * tmp;
			tmp *= r;
		}
		T ret = sum / tmp;
		if (ret >= T.One)
			ret = T.BitDecrement(T.One);
		return ret;
	}
}

/// <summary>std::uniform_int_distribution for the integer types, following libstdc++ (downscaling with rejection)</summary>
public class UniformIntDistribution<T> where T : IBinaryInteger<T>, IMinMaxValue<T>
{
	private readonly T mA;
	private readonly T mB;

	/// <summary>Range 0 to the maximum of the type</summary>
	public UniformIntDistribution() : this(T.Zero, T.MaxValue)
	{
	}

	public UniformIntDistribution(T inA, T inB)
	{
		mA = inA;
		mB = inB;
	}

	public T min() => mA;
	public T max() => mB;

	public T Invoke(IRandomEngine inRandom)
	{
		Int128 a = Int128.CreateTruncating(mA);
		Int128 b = Int128.CreateTruncating(mB);
		uint64 urange = (uint64)(b - a);
		return T.CreateTruncating(a + (Int128)Draw(inRandom, urange));
	}

	// Result in [0, inURange] using a 32 bit engine, the algorithm of libstdc++'s uniform_int_distribution::operator()
	private static uint64 Draw(IRandomEngine inRandom, uint64 inURange)
	{
		const uint64 urngrange = 0xFFFFFFFFu;
		uint64 ret;
		if (urngrange > inURange)
		{
			// Downscaling
			uint64 uerange = inURange + 1; // inURange can't wrap here
			uint64 scaling = urngrange / uerange;
			uint64 past = uerange * scaling;
			do
				ret = inRandom.Invoke();
			while (ret >= past);
			ret /= scaling;
		}
		else if (urngrange < inURange)
		{
			// Upscaling
			const uint64 uerngrange = urngrange + 1;
			uint64 tmp;
			do
			{
				tmp = uerngrange * Draw(inRandom, inURange / uerngrange);
				ret = tmp + inRandom.Invoke();
			}
			while (ret > inURange || ret < tmp);
		}
		else
			ret = inRandom.Invoke();
		return ret;
	}
}

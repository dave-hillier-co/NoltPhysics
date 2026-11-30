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

	private readonly uint32[] _state = new uint32[N];
	private int _index;

	public Mt19937() : this(default_seed)
	{
	}

	public Mt19937(uint32 inSeed)
	{
		seed(inSeed);
	}

	public Mt19937(Mt19937 rhs)
	{
		Array.Copy(rhs._state, _state, N);
		_index = rhs._index;
	}

	public uint32 min() => 0u;
	public uint32 max() => 0xFFFFFFFFu;

	/// <summary>Reinitialise the engine from a seed</summary>
	public void seed(uint32 seed)
	{
		_state[0] = seed;
		for (int i = 1; i < N; ++i)
			_state[i] = 1812433253u * (_state[i - 1] ^ (_state[i - 1] >> 30)) + (uint32)i;
		_index = N;
	}

	/// <summary>Generate the next number: random() of the source</summary>
	public uint32 Invoke()
	{
		if (_index >= N)
		{
			for (int k = 0; k < N; ++k)
			{
				uint32 y = (_state[k] & 0x80000000u) | (_state[(k + 1) % N] & 0x7FFFFFFFu);
				_state[k] = _state[(k + M) % N] ^ (y >> 1) ^ ((y & 1u) != 0 ? 0x9908B0DFu : 0u);
			}
			_index = 0;
		}

		uint32 r = _state[_index++];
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
	private readonly T _a;
	private readonly T _b;

	/// <summary>Range 0 to 1</summary>
	public UniformRealDistribution() : this(T.Zero, T.One)
	{
	}

	public UniformRealDistribution(T a, T b)
	{
		_a = a;
		_b = b;
	}

	public T min() => _a;
	public T max() => _b;

	public T Invoke(IRandomEngine random) => (GenerateCanonical(random) * (_b - _a)) + _a;

	/// <summary>std::generate_canonical with the full mantissa: float needs 1 draw of the 32 bit engine, double 2</summary>
	private static T GenerateCanonical(IRandomEngine random)
	{
		int k = System.Runtime.CompilerServices.Unsafe.SizeOf<T>() <= 4 ? 1 : 2;
		T r = T.CreateChecked(4294967296.0);
		T sum = T.Zero;
		T tmp = T.One;
		for (int i = 0; i < k; ++i)
		{
			sum += T.CreateChecked(random.Invoke()) * tmp;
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
	private readonly T _a;
	private readonly T _b;

	/// <summary>Range 0 to the maximum of the type</summary>
	public UniformIntDistribution() : this(T.Zero, T.MaxValue)
	{
	}

	public UniformIntDistribution(T a, T b)
	{
		_a = a;
		_b = b;
	}

	public T min() => _a;
	public T max() => _b;

	public T Invoke(IRandomEngine random)
	{
		Int128 a = Int128.CreateTruncating(_a);
		Int128 b = Int128.CreateTruncating(_b);
		uint64 urange = (uint64)(b - a);
		return T.CreateTruncating(a + (Int128)Draw(random, urange));
	}

	// Result in [0, inURange] using a 32 bit engine, the algorithm of libstdc++'s uniform_int_distribution::operator()
	private static uint64 Draw(IRandomEngine random, uint64 uRange)
	{
		const uint64 urngrange = 0xFFFFFFFFu;
		uint64 ret;
		if (urngrange > uRange)
		{
			// Downscaling
			uint64 uerange = uRange + 1; // inURange can't wrap here
			uint64 scaling = urngrange / uerange;
			uint64 past = uerange * scaling;
			do
				ret = random.Invoke();
			while (ret >= past);
			ret /= scaling;
		}
		else if (urngrange < uRange)
		{
			// Upscaling
			const uint64 uerngrange = urngrange + 1;
			uint64 tmp;
			do
			{
				tmp = uerngrange * Draw(random, uRange / uerngrange);
				ret = tmp + random.Invoke();
			}
			while (ret > uRange || ret < tmp);
		}
		else
			ret = random.Invoke();
		return ret;
	}
}

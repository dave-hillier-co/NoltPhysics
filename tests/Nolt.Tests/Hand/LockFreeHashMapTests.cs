// Tests for the hand-written LockFreeHashMap (src/Nolt/Core/LockFreeHashMap.cs).

using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;

namespace Nolt.Tests.Hand;

public unsafe class LockFreeHashMapTests
{
	// A key shaped as the translator emits one: operator ==, Equals(object), no IEquatable
	[StructLayout(LayoutKind.Sequential)]
	private struct TestKey
	{
		public TestKey(uint a, uint b) { A = a; B = b; }

		public static bool operator ==(in TestKey lhs, in TestKey rhs) => lhs.A == rhs.A && lhs.B == rhs.B;
		public static bool operator !=(in TestKey lhs, in TestKey rhs) => !(lhs == rhs);
		public override readonly bool Equals(object obj) => obj is TestKey other && this == other;
		public override int GetHashCode() => throw new System.NotSupportedException();

		public readonly ulong GetHash() => ((ulong)A * 0x9E3779B97F4A7C15UL) ^ B;

		public uint A;
		public uint B;
	}

	// A value with a variable-length tail, like CachedManifold
	[StructLayout(LayoutKind.Sequential)]
	private struct TestValue
	{
		public TestValue() { }

		public static int GetRequiredExtraSize(int numPoints) => System.Math.Max(0, numPoints - 1) * sizeof(float);

		public int NumPoints = 0;
		public float Points0 = 0.0f;					// First element of the tail
	}

	private static float* GetPoints(LockFreeHashMap<TestKey, TestValue>.KeyValue* kv) => (float*)Unsafe.AsPointer(ref kv->GetValue().Points0);

	[Fact]
	public void CreateFindIterate()
	{
		LFHMAllocator allocator = new();
		allocator.Init(64 * 1024);
		LockFreeHashMap<TestKey, TestValue> map = new(allocator);
		map.Init(64);
		LFHMAllocatorContext context = new(allocator, 1024);

		const int Num = 200;
		List<uint> handles = new();
		for (uint i = 0; i < Num; ++i)
		{
			TestKey key = new(i, i * 7);
			int numPoints = (int)(i % 5) + 1;
			LockFreeHashMap<TestKey, TestValue>.KeyValue *kv = map.Create(context, key, key.GetHash(), TestValue.GetRequiredExtraSize(numPoints));
			Xunit.Assert.True(kv != null);
			Xunit.Assert.Equal(0, kv->GetValue().NumPoints); // Default constructed
			kv->GetValue().NumPoints = numPoints;
			float *points = GetPoints(kv);
			for (int p = 0; p < numPoints; ++p)
				points[p] = i * 10 + p;
			handles.Add(map.ToHandle(kv));
		}
#if JPH_ENABLE_ASSERTS
		Xunit.Assert.Equal((uint)Num, map.GetNumKeyValues());
#endif

		// Find and tail contents
		for (uint i = 0; i < Num; ++i)
		{
			TestKey key = new(i, i * 7);
			LockFreeHashMap<TestKey, TestValue>.KeyValue *kv = map.Find(key, key.GetHash());
			Xunit.Assert.True(kv != null);
			Xunit.Assert.True(kv->GetKey() == key);
			Xunit.Assert.True(kv == map.FromHandle(handles[(int)i]));
			float *points = GetPoints(kv);
			for (int p = 0; p < kv->GetValue().NumPoints; ++p)
				Xunit.Assert.Equal(i * 10 + p, points[p]);
		}
		TestKey missing = new(1000, 0);
		Xunit.Assert.True(map.Find(missing, missing.GetHash()) == null);

		// Iterate
		HashSet<uint> seen = new();
		foreach (ref LockFreeHashMap<TestKey, TestValue>.KeyValue kv in map)
			Xunit.Assert.True(seen.Add(kv.GetKey().A));
		Xunit.Assert.Equal(Num, seen.Count);

		// Iterator in the source's shape
		int count = 0;
		for (LockFreeHashMap<TestKey, TestValue>.Iterator it = map.begin(); it != map.end(); ++it)
		{
			Xunit.Assert.Equal((int)(it.Dereference().GetKey().A % 5) + 1, it.Dereference().GetValue().NumPoints);
			++count;
		}
		Xunit.Assert.Equal(Num, count);

		// All key values
		List<LockFreeHashMap<TestKey, TestValue>.KeyValuePtr> all = new();
		map.GetAllKeyValues(all);
		Xunit.Assert.Equal(Num, all.Count);
		seen.Clear();
		foreach (LockFreeHashMap<TestKey, TestValue>.KeyValue *kv in all)
			Xunit.Assert.True(seen.Add(kv->GetKey().A));
		Xunit.Assert.Equal(all[0].GetKey().A * 7, all[0].GetKey().B);

		// Clear empties the map
		map.Clear();
		allocator.Clear();
		Xunit.Assert.True(map.begin() == map.end());
		map.Dispose();
		allocator.Dispose();
	}

	[Fact]
	public void FullReturnsNull()
	{
		LFHMAllocator allocator = new();
		allocator.Init(256);
		LockFreeHashMap<TestKey, TestValue> map = new(allocator);
		map.Init(4);
		LFHMAllocatorContext context = new(allocator, 64);

		int created = 0;
		for (uint i = 0; i < 100; ++i)
		{
			TestKey key = new(i, 0);
			if (map.Create(context, key, key.GetHash(), 0) == null)
				break;
			++created;
		}
		Xunit.Assert.True(created > 0 && created < 100);
	}

	[Fact]
	public void ConcurrentCreate()
	{
		const int NumThreads = 8;
		const int PerThread = 5000;
		const int MaxPoints = 4;

		LFHMAllocator allocator = new();
		allocator.Init(NumThreads * PerThread * (uint)(sizeof(LockFreeHashMap<TestKey, TestValue>.KeyValue) + TestValue.GetRequiredExtraSize(MaxPoints)) + NumThreads * 4096);
		LockFreeHashMap<TestKey, TestValue> map = new(allocator);
		map.Init(1024);

		int failures = 0;
		Thread[] threads = new Thread[NumThreads];
		for (int t = 0; t < NumThreads; ++t)
		{
			uint threadId = (uint)t;
			threads[t] = new Thread(() =>
			{
				LFHMAllocatorContext context = new(allocator, 4096);
				for (uint i = 0; i < PerThread; ++i)
				{
					TestKey key = new(threadId, i);
					int numPoints = (int)(i % MaxPoints) + 1;
					LockFreeHashMap<TestKey, TestValue>.KeyValue *kv = map.Create(context, key, key.GetHash(), TestValue.GetRequiredExtraSize(numPoints));
					if (kv == null)
					{
						Interlocked.Increment(ref failures);
						continue;
					}
					kv->GetValue().NumPoints = numPoints;
					float *points = GetPoints(kv);
					for (int p = 0; p < numPoints; ++p)
						points[p] = threadId * 100000 + i + p;
				}
			});
		}
		foreach (Thread t in threads)
			t.Start();
		foreach (Thread t in threads)
			t.Join();
		Xunit.Assert.Equal(0, failures);

		int count = 0;
		foreach (ref LockFreeHashMap<TestKey, TestValue>.KeyValue kv in map)
			++count;
		Xunit.Assert.Equal(NumThreads * PerThread, count);

		for (uint t = 0; t < NumThreads; ++t)
			for (uint i = 0; i < PerThread; ++i)
			{
				TestKey key = new(t, i);
				LockFreeHashMap<TestKey, TestValue>.KeyValue *kv = map.Find(key, key.GetHash());
				Xunit.Assert.True(kv != null);
				Xunit.Assert.Equal((int)(i % MaxPoints) + 1, kv->GetValue().NumPoints);
				float *points = GetPoints(kv);
				for (int p = 0; p < kv->GetValue().NumPoints; ++p)
					Xunit.Assert.Equal(t * 100000 + i + p, points[p]);
			}
	}
}

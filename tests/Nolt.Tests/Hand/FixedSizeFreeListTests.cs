// Tests for the hand-written FixedSizeFreeList (src/Nolt/Core/FixedSizeFreeList.cs).

using System.Collections.Generic;
using System.Threading;

namespace Nolt.Tests.Hand;

public class FixedSizeFreeListTests
{
	private struct TestNode
	{
		public TestNode(int inA, long inB) { mA = inA; mB = inB; }

		public int mA;
		public long mB;
	}

	private class TestJob
	{
		public TestJob(int inOwner, int inValue) { mOwner = inOwner; mValue = inValue; }

		public int mOwner;
		public int mValue;
	}

	[Fact]
	public void ConstructGetDestructStruct()
	{
		FixedSizeFreeList<TestNode> list = new FixedSizeFreeList<TestNode>();
		list.Init(16, 4);

		HashSet<uint> indices = new HashSet<uint>();
		for (int i = 0; i < 16; ++i)
		{
			uint index = list.ConstructObject(new TestNode(i, 100 + i));
			Xunit.Assert.NotEqual(FixedSizeFreeList<TestNode>.cInvalidObjectIndex, index);
			Xunit.Assert.True(indices.Add(index));
			Xunit.Assert.Equal(i, list.Get(index).mA);
			Xunit.Assert.Equal(index, list.GetObjectIndex(list.Get(index)));
		}

		// Full
		Xunit.Assert.Equal(FixedSizeFreeList<TestNode>.cInvalidObjectIndex, list.ConstructObject(new TestNode(-1, -1)));

		// Write through the returned reference
		ref TestNode node = ref list.Get(5);
		node.mB = 12345;
		Xunit.Assert.Equal(12345, list.Get(5).mB);

		// Free one by index and one by object, they are reused
		list.DestructObject(3);
		list.DestructObject(in list.Get(7));
		HashSet<uint> reused = new HashSet<uint> { list.ConstructObject(new TestNode(50, 0)), list.ConstructObject(new TestNode(51, 0)) };
		Xunit.Assert.Equal(new HashSet<uint> { 3, 7 }, reused);
		Xunit.Assert.Equal(FixedSizeFreeList<TestNode>.cInvalidObjectIndex, list.ConstructObject(new TestNode(-1, -1)));

		// Plain data is not touched by destruction
		list.DestructObject(5);
		Xunit.Assert.Equal(12345, list.Get(5).mB);
	}

	[Fact]
	public void BatchStruct()
	{
		FixedSizeFreeList<TestNode> list = new FixedSizeFreeList<TestNode>();
		list.Init(8, 8);

		uint[] indices = new uint[8];
		for (int i = 0; i < 8; ++i)
			indices[i] = list.ConstructObject(new TestNode(i, i));

		FixedSizeFreeList<TestNode>.Batch batch = new FixedSizeFreeList<TestNode>.Batch();
		Xunit.Assert.Equal(FixedSizeFreeList<TestNode>.cInvalidObjectIndex, batch.mFirstObjectIndex);
		list.AddObjectToBatch(ref batch, indices[1]);
		list.AddObjectToBatch(ref batch, indices[4]);
		list.AddObjectToBatch(ref batch, indices[6]);
		Xunit.Assert.Equal(3u, batch.mNumObjects);
		list.DestructObjectBatch(ref batch);

		HashSet<uint> reused = new HashSet<uint>();
		for (int i = 0; i < 3; ++i)
			reused.Add(list.ConstructObject(new TestNode(0, 0)));
		Xunit.Assert.Equal(new HashSet<uint> { indices[1], indices[4], indices[6] }, reused);
		Xunit.Assert.Equal(FixedSizeFreeList<TestNode>.cInvalidObjectIndex, list.ConstructObject(new TestNode(0, 0)));
	}

	[Fact]
	public void ClassElementsAreClearedOnDestruct()
	{
		FixedSizeFreeList<TestJob> list = new FixedSizeFreeList<TestJob>();
		list.Init(4, 2);

		TestJob job = new TestJob(1, 2);
		uint index = list.ConstructObject(job);
		Xunit.Assert.Same(job, list.Get(index));
		Xunit.Assert.Equal(index, list.GetObjectIndex(job));

		uint index2 = list.ConstructObject(new TestJob(3, 4));
		list.DestructObject(job);
		Xunit.Assert.Null(list.Get(index));
		Xunit.Assert.Equal(FixedSizeFreeList<TestJob>.cInvalidObjectIndex, list.GetObjectIndex(job));

		FixedSizeFreeList<TestJob>.Batch batch = new FixedSizeFreeList<TestJob>.Batch();
		list.AddObjectToBatch(ref batch, index2);
		list.DestructObjectBatch(ref batch);
		Xunit.Assert.Null(list.Get(index2));
	}

	private static void Stress<T>(FixedSizeFreeList<T> inList, int inMaxObjects, System.Func<int, int, T> inCreate, System.Func<T, int> inGetOwner, System.Func<T, int> inGetValue)
	{
		const int cNumThreads = 8;
		const int cIterations = 20000;

		// Ownership per slot: -1 is free. Two threads holding the same slot at once is a failure.
		int[] owner = new int[inMaxObjects];
		System.Array.Fill(owner, -1);
		int failures = 0;

		Thread[] threads = new Thread[cNumThreads];
		for (int t = 0; t < cNumThreads; ++t)
		{
			int thread_id = t;
			threads[t] = new Thread(() =>
			{
				List<uint> held = new List<uint>();
				for (int i = 0; i < cIterations; ++i)
				{
					uint index = inList.ConstructObject(inCreate(thread_id, i));
					if (index != FixedSizeFreeList<T>.cInvalidObjectIndex)
					{
						if (Interlocked.CompareExchange(ref owner[index], thread_id, -1) != -1)
							Interlocked.Increment(ref failures);
						held.Add(index);
					}

					// Check what we hold is ours, then free some of it, alternating single frees and batches
					if (held.Count >= 4 || (index == FixedSizeFreeList<T>.cInvalidObjectIndex && held.Count > 0))
					{
						foreach (uint h in held)
							if (inGetOwner(inList.Get(h)) != thread_id || Volatile.Read(ref owner[h]) != thread_id)
								Interlocked.Increment(ref failures);
						foreach (uint h in held)
							Volatile.Write(ref owner[h], -1);
						if ((i & 1) == 0)
						{
							foreach (uint h in held)
								inList.DestructObject(h);
						}
						else
						{
							FixedSizeFreeList<T>.Batch batch = new FixedSizeFreeList<T>.Batch();
							foreach (uint h in held)
								inList.AddObjectToBatch(ref batch, h);
							inList.DestructObjectBatch(ref batch);
						}
						held.Clear();
					}
				}
				foreach (uint h in held)
				{
					Volatile.Write(ref owner[h], -1);
					inList.DestructObject(h);
				}
			});
		}
		foreach (Thread t in threads)
			t.Start();
		foreach (Thread t in threads)
			t.Join();

		Xunit.Assert.Equal(0, failures);

		// Everything was returned: all slots can be taken again exactly once
		HashSet<uint> all = new HashSet<uint>();
		for (int i = 0; i < inMaxObjects; ++i)
		{
			uint index = inList.ConstructObject(inCreate(99, i));
			Xunit.Assert.NotEqual(FixedSizeFreeList<T>.cInvalidObjectIndex, index);
			Xunit.Assert.True(all.Add(index));
			Xunit.Assert.Equal(i, inGetValue(inList.Get(index)));
		}
		Xunit.Assert.Equal(FixedSizeFreeList<T>.cInvalidObjectIndex, inList.ConstructObject(inCreate(99, -1)));
	}

	[Fact]
	public void MultiThreadedStressStruct()
	{
		const int cMaxObjects = 256;
		FixedSizeFreeList<TestNode> list = new FixedSizeFreeList<TestNode>();
		list.Init(cMaxObjects, 16);
		Stress(list, cMaxObjects, (t, i) => new TestNode(t, i), n => n.mA, n => (int)n.mB);
	}

	[Fact]
	public void MultiThreadedStressClass()
	{
		const int cMaxObjects = 256;
		FixedSizeFreeList<TestJob> list = new FixedSizeFreeList<TestJob>();
		list.Init(cMaxObjects, 16);
		Stress(list, cMaxObjects, (t, i) => new TestJob(t, i), j => j.mOwner, j => j.mValue);
	}
}

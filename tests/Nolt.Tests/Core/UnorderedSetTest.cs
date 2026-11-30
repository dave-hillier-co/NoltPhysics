// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class UnorderedSetTest
{
	[Fact]
	public void TestUnorderedSet()
	{
		UnorderedSet<int> set = new UnorderedSet<int>();
		CHECK(set.bucket_count() == 0);
		set.reserve(10);
		CHECK(set.bucket_count() == 16);

		// Check system limits
		CHECK(set.max_bucket_count() == 0x80000000);
		CHECK(set.max_size() == (uint64)0x80000000 * 7 / 8);

		// Insert some entries
		CHECK(set.insert(1).Item1.GetValue() == 1);
		CHECK(set.insert(3).Item2);
		CHECK(!set.insert(3).Item2);
		CHECK(set.size() == 2);
		CHECK(set.find(1).GetValue() == 1);
		CHECK(set.find(3).GetValue() == 3);
		CHECK(set.find(5) == set.cend());

		// Validate all elements are visited by a visitor
		int count = 0;
		bool[] visited = new bool[10];
		for (UnorderedSet<int>.const_iterator i = set.cbegin(); i != set.cend(); ++i)
		{
			visited[i.GetValue()] = true;
			++count;
		}
		CHECK(count == 2);
		CHECK(visited[1]);
		CHECK(visited[3]);
		for (UnorderedSet<int>.iterator i = set.begin(); i != set.end(); ++i)
		{
			visited[i.GetValue()] = false;
			--count;
		}
		CHECK(count == 0);
		CHECK(!visited[1]);
		CHECK(!visited[3]);

		// Copy the set
		UnorderedSet<int> set2 = new UnorderedSet<int>();
		set2.Assign(set);
		CHECK(set2.find(1).GetValue() == 1);
		CHECK(set2.find(3).GetValue() == 3);
		CHECK(set2.find(5) == set2.cend());

		// The copy is independent
		set2.insert(5);
		CHECK(set.find(5) == set.cend());

		// Swap
		UnorderedSet<int> set3 = new UnorderedSet<int>();
		set3.swap(set);
		CHECK(set3.find(1).GetValue() == 1);
		CHECK(set3.find(3).GetValue() == 3);
		CHECK(set3.find(5) == set3.cend());
		CHECK(set.empty());

		// Copy construct
		UnorderedSet<int> set4 = new UnorderedSet<int>(set3);
		CHECK(set4.find(1).GetValue() == 1);
		CHECK(set4.find(3).GetValue() == 3);
		CHECK(set4.find(5) == set4.cend());
		CHECK(set4.size() == 2);
	}

	[Fact]
	public void TestUnorderedSetGrow()
	{
		UnorderedSet<int> set = new UnorderedSet<int>();
		for (int i = 0; i < 10000; ++i)
			CHECK(set.insert(i).Item2);

		CHECK(set.size() == 10000);

		for (int i = 0; i < 10000; ++i)
			CHECK(set.find(i).GetValue() == i);

		CHECK(set.find(10001) == set.cend());

		for (int i = 0; i < 5000; ++i)
			CHECK(set.erase(i) == 1);

		CHECK(set.size() == 5000);

		for (int i = 0; i < 5000; ++i)
			CHECK(set.find(i) == set.cend());

		for (int i = 5000; i < 10000; ++i)
			CHECK(set.find(i).GetValue() == i);

		CHECK(set.find(10001) == set.cend());

		for (int i = 0; i < 5000; ++i)
			CHECK(set.insert(i).Item2);

		CHECK(!set.insert(0).Item2);

		CHECK(set.size() == 10000);

		for (int i = 0; i < 10000; ++i)
			CHECK(set.find(i).GetValue() == i);

		CHECK(set.find(10001) == set.cend());
	}

	private readonly struct ConstantHash : IHashFunction<int>
	{
		public uint64 Invoke(in int inValue) => 0;
	}

	[Fact]
	public void TestUnorderedSetHashCollision()
	{
		// A hash function that's guaranteed to collide
		UnorderedSet<int, ConstantHash, DefaultKeyEqual<int>> set = new UnorderedSet<int, ConstantHash, DefaultKeyEqual<int>>();
		for (int i = 0; i < 10; ++i)
			CHECK(set.insert(i).Item2);

		CHECK(set.size() == 10);

		for (int i = 0; i < 10; ++i)
			CHECK(set.find(i).GetValue() == i);

		CHECK(set.find(11) == set.cend());

		for (int i = 0; i < 5; ++i)
			CHECK(set.erase(i) == 1);

		CHECK(set.size() == 5);

		for (int i = 0; i < 5; ++i)
			CHECK(set.find(i) == set.cend());

		for (int i = 5; i < 10; ++i)
			CHECK(set.find(i).GetValue() == i);

		CHECK(set.find(11) == set.cend());

		for (int i = 0; i < 5; ++i)
			CHECK(set.insert(i).Item2);

		CHECK(!set.insert(0).Item2);

		CHECK(set.size() == 10);

		for (int i = 0; i < 10; ++i)
			CHECK(set.find(i).GetValue() == i);

		CHECK(set.find(11) == set.cend());
	}

	[Fact]
	public void TestUnorderedSetAddRemoveCyles()
	{
		UnorderedSet<int> set = new UnorderedSet<int>();
		const int cBucketCount = 64;
		set.reserve((uint32)(set.max_load_factor() * cBucketCount));
		CHECK(set.bucket_count() == cBucketCount);

		// Repeatedly add and remove elements to see if the set cleans up tombstones
		const int cNumElements = 64 * 6 / 8; // We make sure that the map is max 6/8 full to ensure that we never grow the map but rehash it instead
		int add_counter = 0;
		int remove_counter = 0;
		for (int i = 0; i < 100; ++i)
		{
			for (int j = 0; j < cNumElements; ++j)
			{
				CHECK(set.find(add_counter) == set.cend());
				CHECK(set.insert(add_counter).Item2);
				CHECK(set.find(add_counter) != set.cend());
				++add_counter;
			}

			CHECK(set.size() == cNumElements);

			for (int j = 0; j < cNumElements; ++j)
			{
				CHECK(set.find(remove_counter) != set.cend());
				CHECK(set.erase(remove_counter) == 1);
				CHECK(set.erase(remove_counter) == 0);
				CHECK(set.find(remove_counter) == set.cend());
				++remove_counter;
			}

			CHECK(set.size() == 0);
			CHECK(set.empty());
		}

		// Test that adding and removing didn't resize the set
		CHECK(set.bucket_count() == cBucketCount);
	}

	// A hash function that makes sure that consecutive ints end up in consecutive buckets starting at bucket 63
	private readonly struct ConsecutiveFrom63Hash : IHashFunction<int>
	{
		public uint64 Invoke(in int inValue) => (uint64)(uint32)((inValue + 63) << 7);
	}

	[Fact]
	public void TestUnorderedSetManyTombStones()
	{
		UnorderedSet<int, ConsecutiveFrom63Hash, DefaultKeyEqual<int>> set = new UnorderedSet<int, ConsecutiveFrom63Hash, DefaultKeyEqual<int>>();
		const int cBucketCount = 64;
		set.reserve((uint32)(set.max_load_factor() * cBucketCount));
		CHECK(set.bucket_count() == cBucketCount);

		// Fill 32 buckets
		int add_counter = 0;
		for (int i = 0; i < 32; ++i)
			CHECK(set.insert(add_counter++).Item2);

		// Since we control the hash, we know in which order we'll visit the elements
		// The first element was inserted in bucket 63, so we start at 1
		int expected = 1;
		foreach (int i in set)
		{
			CHECK(i == expected);
			expected = (expected + 1) & 31;
		}
		expected = 1;
		foreach (int i in set)
		{
			CHECK(i == expected);
			expected = (expected + 1) & 31;
		}

		// Remove a bucket in the middle with so that the number of occupied slots
		// surrounding the bucket exceed 16 to force creating a tombstone,
		// then add one at the end
		int remove_counter = 16;
		for (int i = 0; i < 100; ++i)
		{
			CHECK(set.find(remove_counter) != set.cend());
			CHECK(set.erase(remove_counter) == 1);
			CHECK(set.find(remove_counter) == set.cend());

			CHECK(set.find(add_counter) == set.cend());
			CHECK(set.insert(add_counter).Item2);
			CHECK(set.find(add_counter) != set.cend());

			++add_counter;
			++remove_counter;
		}

		// Check that the elements we inserted are still there
		CHECK(set.size() == 32);
		for (int i = 0; i < 16; ++i)
			CHECK(set.find(i).GetValue() == i);
		for (int i = 0; i < 16; ++i)
			CHECK(set.find(add_counter - 1 - i).GetValue() == add_counter - 1 - i);

		// Test that adding and removing didn't resize the set
		CHECK(set.bucket_count() == cBucketCount);
	}

	private static bool sReversedHash = false;

	// A hash function for which we can switch the hashing algorithm
	private readonly struct SwitchableHash : IHashFunction<int>
	{
		public uint64 Invoke(in int inValue) => (uint64)(uint32)((sReversedHash ? 127 - inValue : inValue) << 7);
	}

	[Fact]
	public void TestUnorderedSetRehash()
	{
		UnorderedSet<int, SwitchableHash, DefaultKeyEqual<int>> set = new UnorderedSet<int, SwitchableHash, DefaultKeyEqual<int>>();
		const int cBucketCount = 128;
		set.reserve((uint32)(set.max_load_factor() * cBucketCount));
		CHECK(set.bucket_count() == cBucketCount);

		// Fill buckets
		sReversedHash = false;
		const int cNumElements = 96;
		for (int i = 0; i < cNumElements; ++i)
			CHECK(set.insert(i).Item2);

		// Check that we get the elements in the expected order
		int expected = 0;
		foreach (int i in set)
			CHECK(i == expected++);

		// Change the hashing algorithm so that a rehash is forced to move elements.
		// The test is designed in such a way that it will both need to move elements to empty slots
		// and to move elements to slots that currently already have another element.
		sReversedHash = true;
		set.rehash(0);

		// Check that all elements are still there
		for (int i = 0; i < cNumElements; ++i)
			CHECK(set.find(i).GetValue() == i);

		// The hash went from filling buckets 0 .. 95 with values 0 .. 95 to bucket 127 .. 31 with values 0 .. 95
		// However, we don't move elements if they still fall within the same batch, this means that the first 8
		// elements didn't move
		UnorderedSet<int, SwitchableHash, DefaultKeyEqual<int>>.iterator it = set.begin();
		for (int i = 0; i < 8; ++i, ++it)
			CHECK(it.GetValue() == i);

		// The rest will have been reversed
		for (int i = 95; i > 7; --i, ++it)
			CHECK(it.GetValue() == i);

		// Test that adding and removing didn't resize the set
		CHECK(set.bucket_count() == cBucketCount);
		sReversedHash = false;
	}

	[Fact]
	public void TestUnorderedSetEraseDuringIteration()
	{
		UnorderedSet<int> set = new UnorderedSet<int>();
		for (int i = 0; i < 200; ++i)
			set.insert(i);

		// Erase the even elements while walking the table: the postfix increment moves on before the erase, like erase(it++)
		for (UnorderedSet<int>.iterator it = set.begin(); it != set.end();)
		{
			UnorderedSet<int>.iterator current = it++;
			if ((current.GetValue() & 1) == 0)
				set.erase(current);
		}

		CHECK(set.size() == 100);
		for (int i = 0; i < 200; ++i)
			CHECK((set.find(i) != set.cend()) == ((i & 1) == 1));

		// Visit what is left exactly once
		int count = 0;
		foreach (int i in set)
		{
			CHECK((i & 1) == 1);
			++count;
		}
		CHECK(count == 100);

		// Erase everything while iterating
		for (UnorderedSet<int>.iterator it = set.begin(); it != set.end();)
			set.erase(it++);
		CHECK(set.empty());
		CHECK(set.begin() == set.end());
	}

	// The iteration order of int keys with the default hash (FNV-1a over the bytes of the value), derived by hand from the
	// algorithm: the bucket is (hash >> 7) & (buckets - 1), a collision takes the next free bucket, and a growth re-inserts the
	// elements in bucket order into a table of twice the size
	[Fact]
	public void TestUnorderedSetIterationOrder()
	{
		UnorderedSet<int> set = new UnorderedSet<int>();
		foreach (int i in new int[] { 1, 3, 5, 7 })
			set.insert(i);
		AssertOrder(set, 3, 5, 7, 1);

		set = new UnorderedSet<int>();
		for (int i = 0; i < 10; ++i)
			set.insert(i);
		AssertOrder(set, 8, 3, 4, 6, 0, 9, 2, 5, 7, 1);

		// The 15th element does not fit in 16 buckets (maximum load 14), the table grows to 32 buckets
		set = new UnorderedSet<int>();
		for (int i = 0; i < 14; ++i)
			set.insert(i);
		CHECK(set.bucket_count() == 16);
		set.insert(14);
		CHECK(set.bucket_count() == 32);
		AssertOrder(set, 3, 4, 10, 0, 5, 11, 12, 1, 8, 13, 6, 9, 2, 7, 14);

		// A copy keeps the order
		AssertOrder(new UnorderedSet<int>(set), 3, 4, 10, 0, 5, 11, 12, 1, 8, 13, 6, 9, 2, 7, 14);
	}

	private static void AssertOrder(UnorderedSet<int> inSet, params int[] inExpected)
	{
		CHECK(inSet.size() == inExpected.Length);
		int index = 0;
		foreach (int i in inSet)
			CHECK(i == inExpected[index++]);
		CHECK(index == inExpected.Length);
	}
}

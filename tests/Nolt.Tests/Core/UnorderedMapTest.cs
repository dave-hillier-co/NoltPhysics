// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2024 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class UnorderedMapTest
{
	[Fact]
	public void TestUnorderedMap()
	{
		UnorderedMap<int, int> map = new UnorderedMap<int, int>();
		map.reserve(10);

		// Insert some entries
		CHECK(map.insert((1, 2)).Item1.GetValue().Item1 == 1);
		CHECK(map.insert((3, 4)).Item2);
		CHECK(!map.insert((3, 5)).Item2);
		CHECK(map.size() == 2);
		CHECK(map.find(1).GetValue().Item2 == 2);
		CHECK(map.find(3).GetValue().Item2 == 4);
		CHECK(map.find(5) == map.end());

		// Use operator []
		map[5] = 6;
		CHECK(map.size() == 3);
		CHECK(map.find(5).GetValue().Item2 == 6);
		map[5] = 7;
		CHECK(map.size() == 3);
		CHECK(map.find(5).GetValue().Item2 == 7);

		// Validate all elements are visited by a visitor
		int count = 0;
		bool[] visited = new bool[10];
		for (UnorderedMap<int, int>.const_iterator i = map.cbegin(); i != map.cend(); ++i)
		{
			visited[i.GetValue().Item1] = true;
			++count;
		}
		CHECK(count == 3);
		CHECK(visited[1]);
		CHECK(visited[3]);
		CHECK(visited[5]);
		for (UnorderedMap<int, int>.iterator i = map.begin(); i != map.end(); ++i)
		{
			visited[i.GetValue().Item1] = false;
			--count;
		}
		CHECK(count == 0);
		CHECK(!visited[1]);
		CHECK(!visited[3]);
		CHECK(!visited[5]);

		// Copy the map
		UnorderedMap<int, int> map2 = new UnorderedMap<int, int>();
		map2.Assign(map);
		CHECK(map2.find(1).GetValue().Item2 == 2);
		CHECK(map2.find(3).GetValue().Item2 == 4);
		CHECK(map2.find(5).GetValue().Item2 == 7);
		CHECK(map2.find(7) == map2.end());

		// Try emplace
		map.try_emplace(7, 8);
		CHECK(map.size() == 4);
		CHECK(map.find(7).GetValue().Item2 == 8);

		// Swap
		UnorderedMap<int, int> map3 = new UnorderedMap<int, int>();
		map3.swap(map);
		CHECK(map3.find(1).GetValue().Item2 == 2);
		CHECK(map3.find(3).GetValue().Item2 == 4);
		CHECK(map3.find(5).GetValue().Item2 == 7);
		CHECK(map3.find(7).GetValue().Item2 == 8);
		CHECK(map3.find(9) == map3.end());
		CHECK(map.empty());

		// Copy construct
		UnorderedMap<int, int> map4 = new UnorderedMap<int, int>(map3);
		CHECK(map4.find(1).GetValue().Item2 == 2);
		CHECK(map4.find(3).GetValue().Item2 == 4);
		CHECK(map4.find(5).GetValue().Item2 == 7);
		CHECK(map4.find(7).GetValue().Item2 == 8);
		CHECK(map4.find(9) == map4.end());
	}

	[Fact]
	public void TestUnorderedMapGrow()
	{
		UnorderedMap<int, int> map = new UnorderedMap<int, int>();
		for (int i = 0; i < 10000; ++i)
			CHECK(map.try_emplace(i, ~i).Item2);

		CHECK(map.size() == 10000);

		for (int i = 0; i < 10000; ++i)
			CHECK(map.find(i).GetValue().Item2 == ~i);

		CHECK(map.find(10001) == map.end());

		for (int i = 0; i < 5000; ++i)
			CHECK(map.erase(i) == 1);

		CHECK(map.size() == 5000);

		for (int i = 0; i < 5000; ++i)
			CHECK(map.find(i) == map.end());

		for (int i = 5000; i < 10000; ++i)
			CHECK(map.find(i).GetValue().Item2 == ~i);

		CHECK(map.find(10001) == map.end());

		for (int i = 0; i < 5000; ++i)
			CHECK(map.try_emplace(i, i + 1).Item2);

		CHECK(!map.try_emplace(0, 0).Item2);

		CHECK(map.size() == 10000);

		for (int i = 0; i < 5000; ++i)
			CHECK(map.find(i).GetValue().Item2 == i + 1);

		for (int i = 5000; i < 10000; ++i)
			CHECK(map.find(i).GetValue().Item2 == ~i);

		CHECK(map.find(10001) == map.end());
	}

	[Fact]
	public void TestUnorderedMapModifyThroughIterator()
	{
		UnorderedMap<int, int> map = new UnorderedMap<int, int>();
		for (int i = 0; i < 20; ++i)
			map.insert((i, i));

		// A non-const range-for and an iterator both modify the second of the pair in place
		foreach (ref (int, int) kv in map)
			kv.Item2 *= 2;
		for (UnorderedMap<int, int>.iterator it = map.begin(); it != map.end(); ++it)
			it.GetValue().Item2 += 1;

		for (int i = 0; i < 20; ++i)
			CHECK(map.find(i).GetValue().Item2 == i * 2 + 1);

		// Erase during iteration, and ClearAndKeepMemory keeps the buckets
		for (UnorderedMap<int, int>.iterator it = map.begin(); it != map.end();)
		{
			UnorderedMap<int, int>.iterator current = it++;
			if (current.GetValue().Item1 >= 10)
				map.erase(current);
		}
		CHECK(map.size() == 10);
		uint32 buckets = map.bucket_count();
		map.ClearAndKeepMemory();
		CHECK(map.empty());
		CHECK(map.bucket_count() == buckets);
		CHECK(map.begin() == map.end());
		CHECK(map.insert((1, 1)).Item2);
		CHECK(map.size() == 1);
	}

	// The iteration order of int keys with the default hash, derived by hand (see UnorderedSetTest)
	[Fact]
	public void TestUnorderedMapIterationOrder()
	{
		UnorderedMap<int, int> map = new UnorderedMap<int, int>();
		for (int i = 0; i < 10; ++i)
			map[i] = i * 10;
		int[] expected = { 8, 3, 4, 6, 0, 9, 2, 5, 7, 1 };
		int index = 0;
		foreach ((int, int) kv in map)
		{
			CHECK(kv.Item1 == expected[index]);
			CHECK(kv.Item2 == expected[index] * 10);
			++index;
		}
		CHECK(index == 10);
	}

	// A struct key with its own hash, like the keys the port uses (CharacterContactKey)
	[Fact]
	public void TestUnorderedMapStructKey()
	{
		UnorderedMap<BodyID, uint32> map = new UnorderedMap<BodyID, uint32>();
		map[new BodyID()] = 7;
		for (uint32 i = 0; i < 100; ++i)
			map[new BodyID(i, 1)] = i;
		CHECK(map.size() == 101);
		CHECK(map.find(new BodyID()).GetValue().Item2 == 7);
		for (uint32 i = 0; i < 100; ++i)
			CHECK(map.find(new BodyID(i, 1)).GetValue().Item2 == i);
		CHECK(map.find(new BodyID(100, 1)) == map.end());
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public class CollisionGroupTests
{
	[Fact]
	public void TestCollisionGroup1()
	{
		// Test group filter with no sub groups
		GroupFilterTable group_filter = new GroupFilterTable();

		// Check that doesn't collide with self
		CollisionGroup g1 = new CollisionGroup(group_filter, 0, 0);
		CHECK(!g1.CanCollide(g1));

		// Check that collides with other group
		CollisionGroup g2 = new CollisionGroup(group_filter, 1, 0);
		CHECK(g1.CanCollide(g2));
		CHECK(g2.CanCollide(g1));
	}

	[Fact]
	public void TestCollisionGroup2()
	{
		// Test group filter with no sub groups
		GroupFilterTable group_filter1 = new GroupFilterTable(10);
		GroupFilterTable group_filter2 = new GroupFilterTable(10);

		// Disable some pairs
		// using SubGroupPair = pair<CollisionGroup::SubGroupID, CollisionGroup::SubGroupID>;
		List<ValueTuple<uint32, uint32>> pairs = [
			new ValueTuple<uint32, uint32>((uint32)1, (uint32)2),
			new ValueTuple<uint32, uint32>((uint32)9, (uint32)5),
			new ValueTuple<uint32, uint32>((uint32)3, (uint32)7),
			new ValueTuple<uint32, uint32>((uint32)6, (uint32)1),
			new ValueTuple<uint32, uint32>((uint32)8, (uint32)1)
		];
		foreach (ValueTuple<uint32, uint32> p in pairs)
		{
			group_filter1.DisableCollision(p.Item1, p.Item2);
			group_filter2.DisableCollision(p.Item1, p.Item2);
		}

		for (uint32 i = 0; i < 10; ++i)
			for (uint32 j = 0; j < 10; ++j)
			{
				// Check that doesn't collide with self
				CollisionGroup g1 = new CollisionGroup(group_filter1, 0, i);
				CHECK(!g1.CanCollide(g1));

				// Same filter, same group, check if pairs collide
				CollisionGroup g2 = new CollisionGroup(group_filter1, 0, j);
				if (i == j
					|| pairs.Contains(new ValueTuple<uint32, uint32>(i, j))
					|| pairs.Contains(new ValueTuple<uint32, uint32>(j, i)))
				{
					CHECK(!g1.CanCollide(g2));
					CHECK(!g2.CanCollide(g1));
				}
				else
				{
					CHECK(g1.CanCollide(g2));
					CHECK(g2.CanCollide(g1));
				}

				// Using different group always collides
				CollisionGroup g3 = new CollisionGroup(group_filter1, 1, j);
				CHECK(g1.CanCollide(g3));
				CHECK(g3.CanCollide(g1));

				// Using different filter with equal group should not collide
				CollisionGroup g4 = new CollisionGroup(group_filter2, 0, j);
				CHECK(!g1.CanCollide(g4));
				CHECK(!g4.CanCollide(g1));

				// Using different filter with non-equal group should collide
				CollisionGroup g5 = new CollisionGroup(group_filter2, 1, j);
				CHECK(g1.CanCollide(g5));
				CHECK(g5.CanCollide(g1));
			}
	}
}

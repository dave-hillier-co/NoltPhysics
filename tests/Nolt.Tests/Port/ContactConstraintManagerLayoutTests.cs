using System;
using System.Reflection;
using System.Runtime.CompilerServices;

namespace Nolt.Tests;

// The source's static_asserts on the contact cache records (ContactConstraintManager.h). The manifold cache is a byte buffer
// sized from these records, so a larger record fills the cache, and reports ManifoldCacheFull, earlier than the source.
public class ContactConstraintManagerLayoutTests
{
	private static Type NestedType(string inName)
	{
		Type type = typeof(ContactConstraintManager).GetNestedType(inName, BindingFlags.NonPublic | BindingFlags.Public);
		Xunit.Assert.NotNull(type);
		return type;
	}

	private static int SizeOf(Type inType)
	{
		return (int)typeof(Unsafe).GetMethod(nameof(Unsafe.SizeOf))!.MakeGenericMethod(inType).Invoke(null, null)!;
	}

	[Fact]
	public void CachedContactPointIs28Bytes()
	{
		Xunit.Assert.Equal(28, SizeOf(NestedType("CachedContactPoint")));
	}

	[Fact]
	public void CachedManifoldIs60Bytes()
	{
		Xunit.Assert.Equal(60, SizeOf(NestedType("CachedManifold")));
	}

	[Fact]
	public void CachedBodyPairIs28Bytes()
	{
		Xunit.Assert.Equal(28, SizeOf(NestedType("CachedBodyPair")));
	}

	[Fact]
	public void ManifoldMapEntryIs80Bytes()
	{
		// sizeof(MKeyValue) in the source: SubShapeIDPair (16), next offset (4), CachedManifold (60)
		Type key_value = typeof(LockFreeHashMap<,>).GetNestedType("KeyValue")!.MakeGenericType(typeof(SubShapeIDPair), NestedType("CachedManifold"));
		Xunit.Assert.Equal(80, SizeOf(key_value));
	}

	[Fact]
	public void RequiredTotalSizeMatchesSource()
	{
		MethodInfo total_size = NestedType("CachedManifold").GetMethod("sGetRequiredTotalSize")!;
		for (int num_contact_points = 1; num_contact_points <= 4; ++num_contact_points)
			Xunit.Assert.Equal(60 + (num_contact_points - 1) * 28, (int)total_size.Invoke(null, new object[] { num_contact_points })!);
	}
}

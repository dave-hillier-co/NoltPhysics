using System;
using System.Reflection;
using System.Runtime.CompilerServices;

namespace Nolt.Tests;

// The source's static_asserts on the contact cache records (ContactConstraintManager.h). The manifold cache is a byte buffer
// sized from these records, so a larger record fills the cache, and reports ManifoldCacheFull, earlier than the source.
public class ContactConstraintManagerLayoutTests
{
	private static Type NestedType(string name)
	{
		Type type = typeof(ContactConstraintManager).GetNestedType(name, BindingFlags.NonPublic | BindingFlags.Public);
		Xunit.Assert.NotNull(type);
		return type;
	}

	private static int SizeOf(Type type) => (int)typeof(Unsafe).GetMethod(nameof(Unsafe.SizeOf))!.MakeGenericMethod(type).Invoke(null, null)!;

	[Fact]
	public void CachedContactPointIs28Bytes() => Xunit.Assert.Equal(28, SizeOf(NestedType("CachedContactPoint")));

	[Fact]
	public void CachedManifoldIs60Bytes() => Xunit.Assert.Equal(60, SizeOf(NestedType("CachedManifold")));

	[Fact]
	public void CachedBodyPairIs28Bytes() => Xunit.Assert.Equal(28, SizeOf(NestedType("CachedBodyPair")));

	[Fact]
	public void ManifoldMapEntryIs80Bytes()
	{
		// sizeof(MKeyValue) in the source: SubShapeIDPair (16), next offset (4), CachedManifold (60)
		Type keyValue = typeof(LockFreeHashMap<,>).GetNestedType("KeyValue")!.MakeGenericType(typeof(SubShapeIDPair), NestedType("CachedManifold"));
		Xunit.Assert.Equal(80, SizeOf(keyValue));
	}

	[Fact]
	public void RequiredTotalSizeMatchesSource()
	{
		MethodInfo totalSize = NestedType("CachedManifold").GetMethod("sGetRequiredTotalSize")!;
		for (int numContactPoints = 1; numContactPoints <= 4; ++numContactPoints)
			Xunit.Assert.Equal(60 + (numContactPoints - 1) * 28, (int)totalSize.Invoke(null, new object[] { numContactPoints })!);
	}
}

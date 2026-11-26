using System;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;

namespace Nolt.Tests;

// The object stream only reflects over types declared with PortRTTI (so that it works after trimming and under Native AOT).
// This finds, by reflection over the library, every type the stream can reach and checks that PortRTTIDeclarations.cs lists it.
public class PortRTTIDeclarationTests
{
	private const BindingFlags cDeclaredFields = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly;

	private static bool IsSerialized(FieldInfo inField)
	{
		return inField.IsDefined(typeof(SerializeAttribute), false) || inField.IsDefined(typeof(SerializeMemberAttribute), false);
	}

	// The types a field of type inType makes the stream reflect over or create: unwraps arrays, lists and inline arrays
	private static void AddFieldType(Type inType, HashSet<Type> ioTypes, Queue<Type> ioQueue)
	{
		Type type = inType;
		for (;;)
		{
			if (type.IsPrimitive || type.IsEnum || type == typeof(string) || OSType.sGetPrimitiveDataType(type) != EOSDataType.Invalid)
				return;
			if (type.IsArray)
				type = type.GetElementType()!;
			else if (type.IsGenericType && (type.GetGenericTypeDefinition() == typeof(List<>) || typeof(IStaticArray).IsAssignableFrom(type)))
				type = type.GetGenericArguments()[0];
			else if (type.IsValueType && type.GetCustomAttribute<InlineArrayAttribute>() != null)
			{
				ioTypes.Add(type);
				type = type.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)[0].FieldType;
			}
			else if (type.BaseType is Type base_type && base_type.IsGenericType && base_type.GetGenericTypeDefinition() == typeof(List<>))
			{
				ioTypes.Add(type);
				type = base_type.GetGenericArguments()[0];
			}
			else
				break;
		}
		ioQueue.Enqueue(type);
	}

	[Fact]
	public void EveryReachableLibraryTypeIsDeclared()
	{
		Assembly library = typeof(PortRTTI).Assembly;
		Queue<Type> queue = new Queue<Type>();
		foreach (Type t in library.GetTypes())
			if (t.GetFields(cDeclaredFields).Any(IsSerialized))
				queue.Enqueue(t);
		foreach (Type t in Factory.sInstance.GetAllClasses())
			queue.Enqueue(t);
		foreach (string name in new[] { "Color", "AABox", "Triangle", "IndexedTriangleNoMaterial", "IndexedTriangle", "Plane" }) // TypeDeclarations.cpp
			queue.Enqueue(library.GetType("Nolt." + name)!);

		HashSet<Type> types = new HashSet<Type>();
		HashSet<Type> visited = new HashSet<Type>();
		while (queue.Count > 0)
		{
			Type t = queue.Dequeue();
			if (t == typeof(object) || t == typeof(ValueType) || !visited.Add(t))
				continue;
			types.Add(t);
			if (t.BaseType != null)
				queue.Enqueue(t.BaseType);
			foreach (FieldInfo f in t.GetFields(cDeclaredFields))
			{
				if (f.IsDefined(typeof(SerializeAttribute), false) || (!t.IsNested && t.Namespace == "Nolt" && t.IsValueType))
					AddFieldType(f.FieldType, types, queue);
				foreach (SerializeMemberAttribute m in f.GetCustomAttributes<SerializeMemberAttribute>(false))
				{
					queue.Enqueue(f.FieldType);
					AddFieldType(f.FieldType.GetField(m.Member, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)!.FieldType, types, queue);
				}
			}
		}

		string[] missing = types.Where(t => t.Assembly == library && !PortRTTI.IsDeclared(t)).Select(t => PortRTTI.GetName(t)).OrderBy(n => n).ToArray();
		Xunit.Assert.Empty(missing);
	}

	[Fact]
	public void UndeclaredTypeHasNoAttributesAndCannotBeCreated()
	{
		Xunit.Assert.False(PortRTTI.IsDeclared(typeof(Undeclared)));
		Xunit.Assert.Empty(PortRTTI.GetAttributes(typeof(Undeclared)));
		Xunit.Assert.Null(PortRTTI.CreateObject(typeof(Undeclared)));
		Xunit.Assert.IsType<BoxShapeSettings>(PortRTTI.CreateObject(typeof(BoxShapeSettings)));
		Xunit.Assert.Null(PortRTTI.CreateObject(typeof(ShapeSettings))); // abstract
	}

	private class Undeclared
	{
		[Serialize(0)] public int mValue = 0;
	}
}

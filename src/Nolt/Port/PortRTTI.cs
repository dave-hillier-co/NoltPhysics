using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Linq;
using System.Reflection;

namespace Nolt;

/// Marks a field for serialization. The order is the position of the JPH_ADD_ATTRIBUTE line in the source, which is
/// the order the source writes fields in. The optional alias is the name the field is written under; without it
/// the field name is used.
[AttributeUsage(AttributeTargets.Field, AllowMultiple = false, Inherited = false)]
public sealed class SerializeAttribute : Attribute
{
	public int Order { get; }
	public string? Alias { get; }

	public SerializeAttribute(int inOrder)
	{
		Order = inOrder;
	}

	public SerializeAttribute(int inOrder, string inAlias)
	{
		Order = inOrder;
		Alias = inAlias;
	}
}

/// Marks an attribute that is a member of a member of the class, as JPH_ADD_ATTRIBUTE_WITH_ALIAS(Class, mOuter.mInner, "alias") does.
/// Placed on the outer field (any number of times). The order is the position in the class's attribute list, member is the name of
/// the field inside the outer field's value and alias is the name the attribute is written under.
/// Example (MotorSettings): [SerializeMember(0, nameof(SpringSettings.mMode), "mSpringMode")] on the field mSpringSettings
[AttributeUsage(AttributeTargets.Field, AllowMultiple = true, Inherited = false)]
public sealed class SerializeMemberAttribute : Attribute
{
	public int Order { get; }
	public string Member { get; }
	public string Alias { get; }

	public SerializeMemberAttribute(int order, string member, string alias)
	{
		Order = order;
		Member = member;
		Alias = alias;
	}
}

/// A field that carries [Serialize], as returned by PortRTTI.GetAttributes (the source's SerializableAttribute)
public sealed class PortSerializableField
{
	/// The field that carries the attribute. For a member of a member this is the outer field (e.g. mSpringSettings)
	public FieldInfo Field { get; }

	/// For a member of a member, the field inside the value of Field, otherwise null
	public FieldInfo? Member { get; }
	public int Order { get; }

	/// The alias if the attribute has one, otherwise the name of the field
	public string Name { get; }

	/// The type of the value the attribute reads and writes (for a member of a member, the type of the inner member)
	public Type FieldType => (Member ?? Field).FieldType;
	public Type DeclaringType => Field.DeclaringType!;

	public PortSerializableField(FieldInfo inField, int inOrder, string inName)
	{
		Field = inField;
		Order = inOrder;
		Name = inName;
	}

	/// An attribute that is a member of the value of inOuterField
	public PortSerializableField(FieldInfo inOuterField, FieldInfo inMember, int inOrder, string inName) : this(inOuterField, inOrder, inName)
	{
		Member = inMember;
	}

	/// In case this attribute contains an RTTI type, return it (a list or array of some type returns the type of the element).
	/// Math and other value types that the object stream writes as primitives have no RTTI and return null.
	public Type? GetMemberPrimitiveType()
	{
		Type type = FieldType;
		for (;;)
		{
			if (type.IsArray)
				type = type.GetElementType()!;
			else if (type.IsGenericType && type.GetGenericArguments().Length == 1 && (type.Namespace != "Nolt" || type.Name.StartsWith("StaticArray_")))
				type = type.GetGenericArguments()[0];
			else
				break;
		}
		if (type.Namespace != "Nolt" || type.IsEnum || type.IsPrimitive)
			return null;
		return type.IsClass || PortRTTI.GetAttributes(type).Length > 0 ? type : null;
	}

	public object? GetValue(object inObject)
	{
		object? outer = Field.GetValue(inObject);
		return Member == null ? outer : Member.GetValue(outer);
	}

	/// For a struct-kind owner, inObject is a box: copy it back to the owner afterwards.
	/// For a member of a member the inner field is set on the outer value, which is written back to the outer field when it is a struct.
	public void SetValue(object inObject, object? inValue)
	{
		if (Member == null)
		{
			Field.SetValue(inObject, inValue);
			return;
		}
		object? outer = Field.GetValue(inObject);
		Member.SetValue(outer, inValue);
		if (Field.FieldType.IsValueType)
			Field.SetValue(inObject, outer);
	}
}

/// Replaces the parts of the source's RTTI class that System.Type does not provide
public static class PortRTTI
{
	private static readonly ConcurrentDictionary<Type, PortSerializableField[]> sAttributes = new ConcurrentDictionary<Type, PortSerializableField[]>();

	/// RTTI::GetHash: the FNV-1a 64 bit hash of the class name, folded to 32 bits. Written to binary state, so bit-identical to the source.
	public static uint32 GetHash(string inName)
	{
		// Perform diffusion step to get from 64 to 32 bits (see https://en.wikipedia.org/wiki/Fowler%E2%80%93Noll%E2%80%93Vo_hash_function)
		uint64 hash = HashString(inName);
		return (uint32)(hash ^ (hash >> 32));
	}

	/// RTTI::GetHash: the C# type name equals the Jolt class name
	/// The class name as the source's RTTI gives it: a nested type is Outer::Inner
	public static string GetName(Type inType)
	{
		return inType.IsNested && !inType.IsGenericParameter ? GetName(inType.DeclaringType!) + "::" + inType.Name : inType.Name;
	}

	public static uint32 GetHash(Type inType)
	{
		return GetHash(GetName(inType));
	}

	/// RTTI::GetBaseClassCount: 1 when the type derives from another model class, otherwise 0 (C# has single inheritance)
	public static int GetBaseClassCount(Type inType)
	{
		Type? base_type = inType.BaseType;
		return base_type == null || base_type == typeof(object) || base_type == typeof(ValueType) || base_type == typeof(Enum) ? 0 : 1;
	}

	/// RTTI::GetAttributeCount and GetAttribute: the fields marked [Serialize] in write order.
	/// Fields of base classes come first (outermost base first), each class sorted by its Order.
	public static PortSerializableField[] GetAttributes(Type inType)
	{
		return sAttributes.GetOrAdd(inType, Collect);
	}

	private static PortSerializableField[] Collect(Type inType)
	{
		var chain = new List<Type>();
		for (Type? t = inType; t != null && t != typeof(object) && t != typeof(ValueType); t = t.BaseType)
			chain.Add(t);
		chain.Reverse();

		var result = new List<PortSerializableField>();
		foreach (Type t in chain)
		{
			var own = new List<PortSerializableField>();
			foreach (FieldInfo f in t.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly))
			{
				SerializeAttribute? a = f.GetCustomAttribute<SerializeAttribute>(false);
				if (a != null)
					own.Add(new PortSerializableField(f, a.Order, a.Alias ?? f.Name));
				foreach (SerializeMemberAttribute m in f.GetCustomAttributes<SerializeMemberAttribute>(false))
				{
					FieldInfo inner = f.FieldType.GetField(m.Member, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)
						?? throw new InvalidOperationException($"{t.Name}.{f.Name} has no member {m.Member}");
					own.Add(new PortSerializableField(f, inner, m.Order, m.Alias));
				}
			}
			result.AddRange(own.OrderBy(a => a.Order));
		}
		return result.ToArray();
	}
}

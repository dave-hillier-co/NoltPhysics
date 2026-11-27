using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Diagnostics.CodeAnalysis;
using System.Linq;
using System.Reflection;
using System.Runtime.CompilerServices;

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

	/// The position of Field among the fields its type declares (metadata order), which orders flattened struct members
	public int DeclarationIndex { get; internal set; }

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
			else if (type.IsGenericType && (typeof(IStaticArray).IsAssignableFrom(type) || (type.GetGenericArguments().Length == 1 && type.Namespace != "Nolt")))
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

/// Replaces the parts of the source's RTTI class that System.Type does not provide.
///
/// The source builds an RTTI object per serializable class with JPH_IMPLEMENT_SERIALIZABLE_* and reaches the members through
/// it. Here the object stream reflects over the [Serialize] fields of a type and constructs it, which a trimmed or Native AOT
/// application can only do for a type whose fields and constructors were kept and whose generic helpers were compiled. A type
/// is therefore declared once, by a call that names it statically: Declare<T>() (and DeclareInlineArray<T>() for an inline
/// array that a serialized struct holds). The DynamicallyAccessedMembers annotation on T keeps the fields and constructors,
/// and every reflective use afterwards takes the type from the declaration, so the trim analysis can prove it safe.
/// The library's own types are declared in PortRTTIDeclarations.cs; a type of the application calls Declare<T>() before
/// it registers the type with the Factory, as it would add JPH_IMPLEMENT_SERIALIZABLE_* in the source. Every type the stream
/// reaches must be declared: the type, its base classes, the structs and classes its attributes hold and the inline arrays
/// among them. An undeclared type has no attributes and cannot be created.
public static partial class PortRTTI
{
	/// What a declared type keeps after trimming: its fields (the attributes) and its constructors (CreateObject)
	public const DynamicallyAccessedMemberTypes cDeclaredMembers =
		DynamicallyAccessedMemberTypes.PublicFields | DynamicallyAccessedMemberTypes.NonPublicFields
		| DynamicallyAccessedMemberTypes.PublicParameterlessConstructor | DynamicallyAccessedMemberTypes.NonPublicConstructors;

	private static readonly ConcurrentDictionary<Type, PortDeclaredType> sDeclared = new ConcurrentDictionary<Type, PortDeclaredType>();
	private static readonly ConcurrentDictionary<Type, PortSerializableField[]> sAttributes = new ConcurrentDictionary<Type, PortSerializableField[]>();

	static PortRTTI()
	{
		sDeclareLibraryTypes();
	}

	/// <summary>
	/// Declare a serializable class or struct (JPH_IMPLEMENT_SERIALIZABLE_*): its [Serialize] fields can be read and written and it can be created
	/// </summary>
	public static void Declare<[DynamicallyAccessedMembers(cDeclaredMembers)] T>()
	{
		sDeclared.TryAdd(typeof(T), new PortDeclaredType(typeof(T), new OSElementAccess<T>(), null));
	}

	/// <summary>
	/// Declare an [InlineArray] struct (a C array T[N] held by a serializable struct) so its elements can be read and written
	/// </summary>
	public static void DeclareInlineArray<[DynamicallyAccessedMembers(cDeclaredMembers)] T>() where T : struct
	{
		InlineArrayAttribute? inline_array = typeof(T).GetCustomAttribute<InlineArrayAttribute>(false);
		FieldInfo[] fields = typeof(T).GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
		if (inline_array == null || fields.Length != 1)
			throw new ArgumentException($"{typeof(T).Name} is not an inline array");
		sDeclared.TryAdd(typeof(T), new PortDeclaredType(typeof(T), new OSElementAccess<T>(), new OSInlineArrayAccess<T>(fields[0].FieldType, inline_array.Length)));
	}

	/// <summary>
	/// True if the type was declared with Declare or DeclareInlineArray
	/// </summary>
	public static bool IsDeclared(Type inType)
	{
		return sDeclared.ContainsKey(inType);
	}

	internal static PortDeclaredType? FindDeclared(Type inType)
	{
		return sDeclared.TryGetValue(inType, out PortDeclaredType? declared) ? declared : null;
	}

	/// <summary>
	/// RTTI::CreateObject: a new default constructed instance (boxed for a struct), null for an abstract or undeclared type
	/// </summary>
	public static object? CreateObject(Type inRTTI)
	{
		return FindDeclared(inRTTI)?.CreateObject();
	}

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

	/// RTTI::GetBaseClassCount: 1 when the type derives from another model class, otherwise 0 (C# has single inheritance).
	/// A base class of the runtime library (object, ValueType, Enum, or List<T> for RagdollSettings::PartVector) has no RTTI in the source.
	public static int GetBaseClassCount(Type inType)
	{
		Type? base_type = inType.BaseType;
		return base_type == null || base_type.Assembly == typeof(object).Assembly ? 0 : 1;
	}

	/// RTTI::GetAttributeCount and GetAttribute: the fields marked [Serialize] in write order.
	/// Fields of base classes come first (outermost base first), each class sorted by its Order.
	/// A class in the chain that was not declared contributes no fields.
	public static PortSerializableField[] GetAttributes(Type inType)
	{
		if (!IsDeclared(inType))
			return Array.Empty<PortSerializableField>();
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
			PortDeclaredType? declared = FindDeclared(t);
			if (declared == null)
				continue;

			var own = new List<PortSerializableField>();
			FieldInfo[] fields = declared.mType.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly);
			for (int i = 0; i < fields.Length; ++i)
			{
				FieldInfo f = fields[i];
				SerializeAttribute? a = f.GetCustomAttribute<SerializeAttribute>(false);
				if (a != null)
					own.Add(new PortSerializableField(f, a.Order, a.Alias ?? f.Name) { DeclarationIndex = i });
				foreach (SerializeMemberAttribute m in f.GetCustomAttributes<SerializeMemberAttribute>(false))
				{
					PortDeclaredType? outer = FindDeclared(f.FieldType)
						?? throw new InvalidOperationException($"{t.Name}.{f.Name}: {f.FieldType.Name} is not declared, call PortRTTI.Declare<{f.FieldType.Name}>()");
					FieldInfo inner = outer.mType.GetField(m.Member, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)
						?? throw new InvalidOperationException($"{t.Name}.{f.Name} has no member {m.Member}");
					own.Add(new PortSerializableField(f, inner, m.Order, m.Alias) { DeclarationIndex = i });
				}
			}
			result.AddRange(own.OrderBy(a => a.Order));
		}
		return result.ToArray();
	}
}

/// <summary>
/// A declared type (see PortRTTI): the type with its fields and constructors kept, and the helpers that need it as a type argument
/// </summary>
internal sealed class PortDeclaredType
{
	[DynamicallyAccessedMembers(PortRTTI.cDeclaredMembers)]
	public readonly Type mType;

	/// Values of the type in contiguous storage, and the List<T> that holds them
	public readonly OSElementAccess mAccess;

	/// When the type is an inline array: its element type, length and storage in a box
	public readonly OSInlineArrayAccess? mInlineArray;

	public PortDeclaredType([DynamicallyAccessedMembers(PortRTTI.cDeclaredMembers)] Type inType, OSElementAccess inAccess, OSInlineArrayAccess? inInlineArray)
	{
		mType = inType;
		mAccess = inAccess;
		mInlineArray = inInlineArray;
	}

	/// RTTI::CreateObject
	public object? CreateObject()
	{
		if (mType.IsAbstract || mType.IsInterface)
			return null;
		return Activator.CreateInstance(mType, true);
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written unit for Jolt/ObjectStream/SerializableAttribute. The source builds one attribute per JPH_ADD_ATTRIBUTE line
// with function pointers generated for the member type; here an attribute is a [Serialize] field (PortSerializableField)
// and the functions come from the field's declared type (OSType).

using System.Collections.Concurrent;
using System.Reflection;

namespace Nolt;

/// <summary>
/// Data type
/// </summary>
public enum OSDataType
{
	/// Control codes
	Declare,																		///< Used to declare the attributes of a new object type
	Object,																			///< Start of a new object
	Instance,																		///< Used in attribute declaration, indicates that an object is an instanced attribute (no pointer)
	Pointer,																		///< Used in attribute declaration, indicates that an object is a pointer attribute
	Array,																			///< Used in attribute declaration, indicates that this is an array of objects

	// Basic types (primitives)
	// Note: Order is important, an enum is created and its value is stored in a binary stream!
	T_uint8,
	T_uint16,
	T_int,
	T_uint32,
	T_uint64,
	T_float,
	T_bool,
	T_String,
	T_Float3,
	T_Vec3,
	T_Vec4,
	T_Quat,
	T_Mat44,
	T_double,
	T_DVec3,
	T_DMat44,
	T_Double3,
	T_Float4,
	T_UVec4,

	// Error values for read functions
	Invalid,																		///< Next token on the stream was not a valid data type
}

/// <summary>
/// On a [Serialize] field whose type (or innermost array element type) is a class kind: the source holds it as a raw pointer `T *`,
/// declared in the stream as "pointer T". Without a marker a class-kind field is taken to be a Ref&lt;T&gt; or RefConst&lt;T&gt;, which the
/// source declares as "instance T" and writes as an identifier.
/// </summary>
[AttributeUsage(AttributeTargets.Field, AllowMultiple = false, Inherited = false)]
public sealed class SerializePointerAttribute : Attribute
{
}

/// <summary>
/// On a [Serialize] field whose type (or innermost array element type) is a class kind: the source holds the object by value
/// (`T mX;`, `Array&lt;T&gt; mX;`), so its attributes are written inline. Struct kinds are always written inline and need no marker.
/// </summary>
[AttributeUsage(AttributeTargets.Field, AllowMultiple = false, Inherited = false)]
public sealed class SerializeInstanceAttribute : Attribute
{
}

/// <summary>
/// Attributes are members of classes that need to be serialized.
/// </summary>
public sealed class SerializableAttribute
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SerializableAttribute(PortSerializableField field)
	{
		_field = field;
		_name = field.Name;
		FieldInfo marked = field.Member ?? field.Field;
		OSClassMode mode = marked.GetCustomAttribute<SerializePointerAttribute>(false) != null ? OSClassMode.Pointer
			: marked.GetCustomAttribute<SerializeInstanceAttribute>(false) != null ? OSClassMode.Instance
			: OSClassMode.Reference;
		_type = OSType.Get(field.FieldType, mode);
	}

	/// <summary>
	/// Name of the attribute
	/// </summary>
	public void SetName(string name) => _name = name;
	public string GetName() => _name;

	/// <summary>
	/// The field this attribute reads and writes (the source's member offset)
	/// </summary>
	public PortSerializableField GetField() => _field;

	/// <summary>
	/// In case this attribute contains an RTTI type, return it (note that a Array&lt;sometype&gt; will return the rtti of sometype)
	/// </summary>
	public System.Type? GetMemberPrimitiveType() => _type.GetPrimitiveTypeOfType();

	/// <summary>
	/// Check if this attribute is of a specific type
	/// </summary>
	public bool IsType(int arrayDepth, OSDataType dataType, string className) => _type.IsType(arrayDepth, dataType, className);

	/// <summary>
	/// Read the data for this attribute into attribute containing class inObject (a class instance, or a boxed struct that is modified in place)
	/// </summary>
	public bool ReadData(IObjectStreamIn stream, object inObject) => ReadData(stream, inObject, null);

	internal bool ReadData(IObjectStreamIn stream, object inObject, OSLocation? objectLocation) => _type.ReadData(stream, sLocation(inObject, objectLocation));

	/// <summary>
	/// Write the data for this attribute from attribute containing class inObject
	/// </summary>
	public void WriteData(IObjectStreamOut stream, object inObject) => _type.WriteData(stream, _field.GetValue(inObject));

	/// <summary>
	/// Write the data type of this attribute to a stream
	/// </summary>
	public void WriteDataType(IObjectStreamOut stream) => _type.WriteDataType(stream);

	private OSLocation sLocation(object inObject, OSLocation? objectLocation)
	{
		return _field.Member != null ? new OSNestedFieldLocation(inObject, _field.Field, _field.Member, objectLocation)
			: new OSFieldLocation(inObject, _field.Field, objectLocation);
	}

	// Store a converted value in the member (the source writes through GetMemberPointer)
	internal void SetMemberValue(object inObject, OSLocation? objectLocation, object value) => sLocation(inObject, objectLocation).Set(value);

	/// <summary>
	/// RTTI::GetAttributeCount and RTTI::GetAttribute: the attributes of a class in the order the source writes them, attributes of base classes first
	/// </summary>
	public static SerializableAttribute[] GetAttributes(System.Type rtti)
	{
		// A type that is not declared with PortRTTI has no attributes (and is not cached, it may be declared later)
		if (!PortRTTI.IsDeclared(rtti))
			return System.Array.Empty<SerializableAttribute>();
		return s_attributes.GetOrAdd(rtti, Collect);
	}

	private static SerializableAttribute[] Collect(System.Type rtti)
	{
		PortSerializableField[] fields = PortRTTI.GetAttributes(rtti);

		// Types registered by TypeDeclarations.cpp, whose attribute list the translated units do not carry
		if (fields.Length == 0 && rtti.Namespace == "Nolt" && !rtti.IsNested && s_typeDeclarations.TryGetValue(rtti.Name, out (string Name, string Field)[]? names)
			&& PortRTTI.FindDeclared(rtti) is PortDeclaredType declaredType)
		{
			var declared = new List<PortSerializableField>();
			for (int i = 0; i < names.Length; ++i)
			{
				FieldInfo? f = declaredType.Type.GetField(names[i].Field, BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
				if (f != null)
					declared.Add(new PortSerializableField(f, i, names[i].Name) { DeclarationIndex = i });
			}
			fields = declared.ToArray();
		}

		fields = OrderFlattenedFields(fields);

		var result = new SerializableAttribute[fields.Length];
		for (int i = 0; i < fields.Length; ++i)
			result[i] = new SerializableAttribute(fields[i]);
		return result;
	}

	// A struct that derives from another struct in the source repeats the members of its base, with the base's [Serialize] numbers.
	// Within one declaring type, when numbers repeat, the fields are split into runs in declaration order (a run ends where the number
	// does not increase past the run's largest), so the base's attributes stay in front of the struct's own, as JPH_ADD_BASE_CLASS puts them.
	private static PortSerializableField[] OrderFlattenedFields(PortSerializableField[] fields)
	{
		var result = new List<PortSerializableField>(fields.Length);
		int start = 0;
		while (start < fields.Length)
		{
			int end = start;
			while (end < fields.Length && fields[end].DeclaringType == fields[start].DeclaringType)
				++end;

			var group = new List<PortSerializableField>(end - start);
			for (int i = start; i < end; ++i)
				group.Add(fields[i]);

			var orders = new HashSet<int>();
			bool duplicates = false;
			foreach (PortSerializableField f in group)
				duplicates |= !orders.Add(f.Order);

			if (duplicates)
			{
				group.Sort((a, b) => a.DeclarationIndex != b.DeclarationIndex ? a.DeclarationIndex.CompareTo(b.DeclarationIndex) : a.Order.CompareTo(b.Order));
				var run = new List<PortSerializableField>();
				int maxOrder = int.MinValue;
				foreach (PortSerializableField f in group)
				{
					if (run.Count > 0 && f.Order <= maxOrder)
					{
						run.Sort((a, b) => a.Order.CompareTo(b.Order));
						result.AddRange(run);
						run.Clear();
						maxOrder = int.MinValue;
					}
					run.Add(f);
					maxOrder = Math.Max(maxOrder, f.Order);
				}
				run.Sort((a, b) => a.Order.CompareTo(b.Order));
				result.AddRange(run);
			}
			else
				result.AddRange(group);

			start = end;
		}
		return result.ToArray();
	}

	// JPH_IMPLEMENT_SERIALIZABLE_OUTSIDE_CLASS blocks of TypeDeclarations.cpp (IndexedTriangle repeats the members of IndexedTriangleNoMaterial first):
	// the name each attribute is written under, and the field that holds it
	private static readonly Dictionary<string, (string Name, string Field)[]> s_typeDeclarations = new()
	{
		{ "Color", new[] { ("r", nameof(Color.r)), ("g", nameof(Color.g)), ("b", nameof(Color.b)), ("a", nameof(Color.a)) } },
		{ "AABox", new[] { ("mMin", nameof(AABox.Min)), ("mMax", nameof(AABox.Max)) } },
		{ "Triangle", new[] { ("mV", nameof(Triangle.V)), ("mMaterialIndex", nameof(Triangle.MaterialIndex)), ("mUserData", nameof(Triangle.UserData)) } },
		{ "IndexedTriangleNoMaterial", new[] { ("mIdx", nameof(IndexedTriangleNoMaterial.Idx)) } },
		{ "IndexedTriangle", new[] { ("mIdx", nameof(IndexedTriangle.Idx)), ("mMaterialIndex", nameof(IndexedTriangle.MaterialIndex)), ("mUserData", nameof(IndexedTriangle.UserData)) } },
		{ "Plane", new[] { ("mNormalAndConstant", nameof(Plane._normalAndConstant)) } },
	};

	private static readonly ConcurrentDictionary<System.Type, SerializableAttribute[]> s_attributes = new();

	// Name of the attribute
	private string _name;

	// The field (the source's offset of the member relative to the class)
	private readonly PortSerializableField _field;

	// Serialization operations
	private readonly OSType _type;
}

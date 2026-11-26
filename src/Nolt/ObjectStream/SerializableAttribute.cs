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
public enum EOSDataType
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
	public SerializableAttribute(PortSerializableField inField)
	{
		mField = inField;
		mName = inField.Name;
		FieldInfo marked = inField.Member ?? inField.Field;
		EOSClassMode mode = marked.GetCustomAttribute<SerializePointerAttribute>(false) != null ? EOSClassMode.Pointer
			: marked.GetCustomAttribute<SerializeInstanceAttribute>(false) != null ? EOSClassMode.Instance
			: EOSClassMode.Reference;
		mType = OSType.sGet(inField.FieldType, mode);
	}

	/// <summary>
	/// Name of the attribute
	/// </summary>
	public void SetName(string inName) { mName = inName; }
	public string GetName() { return mName; }

	/// <summary>
	/// The field this attribute reads and writes (the source's member offset)
	/// </summary>
	public PortSerializableField GetField() { return mField; }

	/// <summary>
	/// In case this attribute contains an RTTI type, return it (note that a Array&lt;sometype&gt; will return the rtti of sometype)
	/// </summary>
	public System.Type? GetMemberPrimitiveType()
	{
		return mType.GetPrimitiveTypeOfType();
	}

	/// <summary>
	/// Check if this attribute is of a specific type
	/// </summary>
	public bool IsType(int inArrayDepth, EOSDataType inDataType, string inClassName)
	{
		return mType.IsType(inArrayDepth, inDataType, inClassName);
	}

	/// <summary>
	/// Read the data for this attribute into attribute containing class inObject (a class instance, or a boxed struct that is modified in place)
	/// </summary>
	public bool ReadData(IObjectStreamIn ioStream, object inObject)
	{
		return ReadData(ioStream, inObject, null);
	}

	internal bool ReadData(IObjectStreamIn ioStream, object inObject, OSLocation? inObjectLocation)
	{
		return mType.ReadData(ioStream, sLocation(inObject, inObjectLocation));
	}

	/// <summary>
	/// Write the data for this attribute from attribute containing class inObject
	/// </summary>
	public void WriteData(IObjectStreamOut ioStream, object inObject)
	{
		mType.WriteData(ioStream, mField.GetValue(inObject));
	}

	/// <summary>
	/// Write the data type of this attribute to a stream
	/// </summary>
	public void WriteDataType(IObjectStreamOut ioStream)
	{
		mType.WriteDataType(ioStream);
	}

	private OSLocation sLocation(object inObject, OSLocation? inObjectLocation)
	{
		return mField.Member != null ? new OSNestedFieldLocation(inObject, mField.Field, mField.Member, inObjectLocation)
			: new OSFieldLocation(inObject, mField.Field, inObjectLocation);
	}

	// Store a converted value in the member (the source writes through GetMemberPointer)
	internal void SetMemberValue(object inObject, OSLocation? inObjectLocation, object inValue)
	{
		sLocation(inObject, inObjectLocation).Set(inValue);
	}

	/// <summary>
	/// RTTI::GetAttributeCount and RTTI::GetAttribute: the attributes of a class in the order the source writes them, attributes of base classes first
	/// </summary>
	public static SerializableAttribute[] sGetAttributes(System.Type inRTTI)
	{
		// A type that is not declared with PortRTTI has no attributes (and is not cached, it may be declared later)
		if (!PortRTTI.IsDeclared(inRTTI))
			return System.Array.Empty<SerializableAttribute>();
		return sAttributes.GetOrAdd(inRTTI, sCollect);
	}

	private static SerializableAttribute[] sCollect(System.Type inRTTI)
	{
		PortSerializableField[] fields = PortRTTI.GetAttributes(inRTTI);

		// Types registered by TypeDeclarations.cpp, whose attribute list the translated units do not carry
		if (fields.Length == 0 && inRTTI.Namespace == "Nolt" && !inRTTI.IsNested && sTypeDeclarations.TryGetValue(inRTTI.Name, out string[]? names)
			&& PortRTTI.FindDeclared(inRTTI) is PortDeclaredType declared_type)
		{
			var declared = new List<PortSerializableField>();
			for (int i = 0; i < names.Length; ++i)
			{
				FieldInfo? f = declared_type.mType.GetField(names[i], BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic);
				if (f != null)
					declared.Add(new PortSerializableField(f, i, names[i]) { DeclarationIndex = i });
			}
			fields = declared.ToArray();
		}

		fields = sOrderFlattenedFields(fields);

		var result = new SerializableAttribute[fields.Length];
		for (int i = 0; i < fields.Length; ++i)
			result[i] = new SerializableAttribute(fields[i]);
		return result;
	}

	// A struct that derives from another struct in the source repeats the members of its base, with the base's [Serialize] numbers.
	// Within one declaring type, when numbers repeat, the fields are split into runs in declaration order (a run ends where the number
	// does not increase past the run's largest), so the base's attributes stay in front of the struct's own, as JPH_ADD_BASE_CLASS puts them.
	private static PortSerializableField[] sOrderFlattenedFields(PortSerializableField[] inFields)
	{
		var result = new List<PortSerializableField>(inFields.Length);
		int start = 0;
		while (start < inFields.Length)
		{
			int end = start;
			while (end < inFields.Length && inFields[end].DeclaringType == inFields[start].DeclaringType)
				++end;

			var group = new List<PortSerializableField>(end - start);
			for (int i = start; i < end; ++i)
				group.Add(inFields[i]);

			var orders = new HashSet<int>();
			bool duplicates = false;
			foreach (PortSerializableField f in group)
				duplicates |= !orders.Add(f.Order);

			if (duplicates)
			{
				group.Sort((a, b) => a.DeclarationIndex != b.DeclarationIndex ? a.DeclarationIndex.CompareTo(b.DeclarationIndex) : a.Order.CompareTo(b.Order));
				var run = new List<PortSerializableField>();
				int max_order = int.MinValue;
				foreach (PortSerializableField f in group)
				{
					if (run.Count > 0 && f.Order <= max_order)
					{
						run.Sort((a, b) => a.Order.CompareTo(b.Order));
						result.AddRange(run);
						run.Clear();
						max_order = int.MinValue;
					}
					run.Add(f);
					max_order = Math.Max(max_order, f.Order);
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

	// JPH_IMPLEMENT_SERIALIZABLE_OUTSIDE_CLASS blocks of TypeDeclarations.cpp (IndexedTriangle repeats the members of IndexedTriangleNoMaterial first)
	private static readonly Dictionary<string, string[]> sTypeDeclarations = new Dictionary<string, string[]>
	{
		{ "Color", new[] { "r", "g", "b", "a" } },
		{ "AABox", new[] { "mMin", "mMax" } },
		{ "Triangle", new[] { "mV", "mMaterialIndex", "mUserData" } },
		{ "IndexedTriangleNoMaterial", new[] { "mIdx" } },
		{ "IndexedTriangle", new[] { "mIdx", "mMaterialIndex", "mUserData" } },
		{ "Plane", new[] { "mNormalAndConstant" } },
	};

	private static readonly ConcurrentDictionary<System.Type, SerializableAttribute[]> sAttributes = new ConcurrentDictionary<System.Type, SerializableAttribute[]>();

	// Name of the attribute
	private string mName;

	// The field (the source's offset of the member relative to the class)
	private readonly PortSerializableField mField;

	// Serialization operations
	private readonly OSType mType;
}

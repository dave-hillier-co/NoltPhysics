// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

// Hand-written unit for Jolt/ObjectStream/ObjectStream. The per-type templates of the source (OSIsType, OSReadData,
// OSWriteData and OSWriteDataType, generated for every primitive by JPH_DECLARE_PRIMITIVE and for every serializable
// class by JPH_IMPLEMENT_SERIALIZATION_FUNCTIONS) are replaced by OSType, which derives the same behaviour from the
// declared type of a [Serialize] field:
//   uint8, uint16, int, uint32, uint64, float, double, bool, string, Float3, Float4, Double3, Vec3, DVec3, Vec4,
//   UVec4, Quat, Mat44, DMat44                 -> the primitive data type of the same name
//   enum                                       -> T_uint32 when it fits in 4 bytes, T_uint64 otherwise (JPH_ADD_ENUM_ATTRIBUTE)
//   List<T>, T[], StaticArray<T, Storage_N<T>>, inline C array buffer -> Array of the element type
//   class kind (default)                       -> Ref<T> / RefConst<T>: declared "instance T", written as an identifier
//   class kind with [SerializePointer]         -> T *: declared "pointer T", written as an identifier
//   class kind with [SerializeInstance], or any other struct kind -> T by value: declared "instance T", written inline
// Every class, struct and inline array the stream reflects over or creates is declared with PortRTTI (see PortRTTI.cs); the
// helpers that need the type as a type argument (OSElementAccess<T>, OSInlineArrayAccess<T>) come from that declaration or,
// for the primitives, from the table below, so nothing is instantiated at run time.

using System.Collections;
using System.Reflection;

namespace Nolt;

/// <summary>
/// Base class for object stream input and output streams.
/// </summary>
public abstract class ObjectStream
{
	/// <summary>
	/// Stream type
	/// </summary>
	public enum StreamType
	{
		Text,
		Binary,
	}

	// Identifier for objects

	protected const int Version = 1;
	protected const int Revision = 0;
	protected const uint NullIdentifier = 0;
}

/// <summary>
/// Interface class for reading from an object stream
/// </summary>
public abstract class IObjectStreamIn : ObjectStream
{
	///@name Input type specific operations
	public abstract bool ReadDataType(out OSDataType type);
	public abstract bool ReadName(out string name);
	public abstract bool ReadIdentifier(out uint identifier);
	public abstract bool ReadCount(out uint count);

	///@name Read primitives
	public abstract bool ReadPrimitiveData(out byte primitive);
	public abstract bool ReadPrimitiveData(out ushort primitive);
	public abstract bool ReadPrimitiveData(out int primitive);
	public abstract bool ReadPrimitiveData(out uint primitive);
	public abstract bool ReadPrimitiveData(out ulong primitive);
	public abstract bool ReadPrimitiveData(out float primitive);
	public abstract bool ReadPrimitiveData(out double primitive);
	public abstract bool ReadPrimitiveData(out bool primitive);
	public abstract bool ReadPrimitiveData(out string primitive);
	public abstract bool ReadPrimitiveData(out Float3 primitive);
	public abstract bool ReadPrimitiveData(out Float4 primitive);
	public abstract bool ReadPrimitiveData(out Double3 primitive);
	public abstract bool ReadPrimitiveData(out Vec3 primitive);
	public abstract bool ReadPrimitiveData(out DVec3 primitive);
	public abstract bool ReadPrimitiveData(out Vec4 primitive);
	public abstract bool ReadPrimitiveData(out UVec4 primitive);
	public abstract bool ReadPrimitiveData(out Quat primitive);
	public abstract bool ReadPrimitiveData(out Mat44 primitive);
	public abstract bool ReadPrimitiveData(out DMat44 primitive);

	///@name Read compounds
	/// <summary>
	/// Read the attributes of class className into instance (a class instance, or a boxed struct that is modified in place)
	/// </summary>
	public abstract bool ReadClassData(string className, object? instance);

	/// <summary>
	/// Read an identifier and resolve it when the whole stream has been read: pointer is called with the object (the source passes void **).
	/// The source's inRefCountOffset is gone: there is no reference count to increment.
	/// </summary>
	public abstract bool ReadPointerData(System.Type rtti, Action<object?> pointer);

	// Reads class data into an instance whose location is known, so that pointers resolved later can be stored into a boxed struct and copied back to its owner
	internal virtual bool ReadClassData(string className, object? instance, OSLocation? instanceLocation) => ReadClassData(className, instance);

	// Reads a pointer whose location is known (see above)
	internal virtual bool ReadPointerData(System.Type rtti, OSLocation pointer) => ReadPointerData(rtti, pointer.SetDeferred);
}

/// <summary>
/// Interface class for writing to an object stream
/// </summary>
public abstract class IObjectStreamOut : ObjectStream
{
	///@name Output type specific operations
	public abstract void WriteDataType(OSDataType type);
	public abstract void WriteName(string name);
	public abstract void WriteIdentifier(uint identifier);
	public abstract void WriteCount(uint count);

	///@name Write primitives
	public abstract void WritePrimitiveData(byte primitive);
	public abstract void WritePrimitiveData(ushort primitive);
	public abstract void WritePrimitiveData(int primitive);
	public abstract void WritePrimitiveData(uint primitive);
	public abstract void WritePrimitiveData(ulong primitive);
	public abstract void WritePrimitiveData(float primitive);
	public abstract void WritePrimitiveData(double primitive);
	public abstract void WritePrimitiveData(bool primitive);
	public abstract void WritePrimitiveData(string primitive);
	public abstract void WritePrimitiveData(in Float3 primitive);
	public abstract void WritePrimitiveData(in Float4 primitive);
	public abstract void WritePrimitiveData(in Double3 primitive);
	public abstract void WritePrimitiveData(in Vec3 primitive);
	public abstract void WritePrimitiveData(in DVec3 primitive);
	public abstract void WritePrimitiveData(in Vec4 primitive);
	public abstract void WritePrimitiveData(in UVec4 primitive);
	public abstract void WritePrimitiveData(in Quat primitive);
	public abstract void WritePrimitiveData(in Mat44 primitive);
	public abstract void WritePrimitiveData(in DMat44 primitive);

	///@name Write compounds
	public abstract void WritePointerData(System.Type? rtti, object? pointer);
	public abstract void WriteClassData(System.Type rtti, object instance);

	///@name Layout hints (for text output)
	public virtual void HintNextItem() { /* Default is do nothing */ }
	public virtual void HintIndentUp() { /* Default is do nothing */ }
	public virtual void HintIndentDown() { /* Default is do nothing */ }
}

/// <summary>
/// How a [Serialize] field of a class-kind type is stored in the source (see SerializePointerAttribute and SerializeInstanceAttribute)
/// </summary>
internal enum OSClassMode
{
	/// <summary>Ref&lt;T&gt; or RefConst&lt;T&gt; (default for class kinds)</summary>
	Reference,
	/// <summary>T *</summary>
	Pointer,
	/// <summary>T by value</summary>
	Instance,
}

/// <summary>
/// What OSType does with a type
/// </summary>
internal enum OSKind
{
	Unsupported,
	Primitive,
	Enum,
	/// <summary>Array&lt;T&gt;: List&lt;T&gt;</summary>
	DynamicArray,
	/// <summary>T[N] in a class kind: T[]</summary>
	CArray,
	/// <summary>T[N] in a struct kind: [InlineArray(N)] struct</summary>
	InlineArray,
	/// <summary>StaticArray&lt;T, N&gt;: StaticArray&lt;T, Storage_N&lt;T&gt;&gt;</summary>
	StaticArray,
	/// <summary>Ref&lt;T&gt;, RefConst&lt;T&gt;</summary>
	Reference,
	/// <summary>T *</summary>
	Pointer,
	/// <summary>Serializable class or struct by value</summary>
	Instance,
}

/// <summary>
/// The serialization behaviour of one C# type: the source's OSIsType, OSReadData, OSWriteData, OSWriteDataType and GetPrimitiveTypeOfType for it
/// </summary>
internal sealed class OSType
{
	public readonly System.Type Type;
	public readonly OSKind Kind;
	/// <summary>Primitive or enum: the type on the stream</summary>
	public readonly OSDataType DataType = OSDataType.Invalid;
	/// <summary>Arrays: the element</summary>
	public readonly OSType? Element;
	/// <summary>InlineArray: length</summary>
	public readonly int FixedCount;
	/// <summary>The declaration of the type, if it has one</summary>
	private readonly PortDeclaredType? _declared;
	/// <summary>Values of the type in contiguous storage and in a List&lt;T&gt;</summary>
	private readonly OSElementAccess? _access;
	/// <summary>InlineArray and StaticArray: element access in a box</summary>
	private readonly OSSpanAccessor? _spanAccessor;

	private static readonly Dictionary<System.Type, OSDataType> s_primitives = new()
	{
		{ typeof(byte), OSDataType.T_uint8 },
		{ typeof(ushort), OSDataType.T_uint16 },
		{ typeof(int), OSDataType.T_int },
		{ typeof(uint), OSDataType.T_uint32 },
		{ typeof(ulong), OSDataType.T_uint64 },
		{ typeof(float), OSDataType.T_float },
		{ typeof(bool), OSDataType.T_bool },
		{ typeof(string), OSDataType.T_String },
		{ typeof(Float3), OSDataType.T_Float3 },
		{ typeof(Vec3), OSDataType.T_Vec3 },
		{ typeof(Vec4), OSDataType.T_Vec4 },
		{ typeof(Quat), OSDataType.T_Quat },
		{ typeof(Mat44), OSDataType.T_Mat44 },
		{ typeof(double), OSDataType.T_double },
		{ typeof(DVec3), OSDataType.T_DVec3 },
		{ typeof(DMat44), OSDataType.T_DMat44 },
		{ typeof(Double3), OSDataType.T_Double3 },
		{ typeof(Float4), OSDataType.T_Float4 },
		{ typeof(UVec4), OSDataType.T_UVec4 },
	};

	private static readonly Dictionary<System.Type, OSElementAccess> s_primitiveAccess = new()
	{
		{ typeof(byte), new OSElementAccess<byte>() },
		{ typeof(ushort), new OSElementAccess<ushort>() },
		{ typeof(int), new OSElementAccess<int>() },
		{ typeof(uint), new OSElementAccess<uint>() },
		{ typeof(ulong), new OSElementAccess<ulong>() },
		{ typeof(float), new OSElementAccess<float>() },
		{ typeof(bool), new OSElementAccess<bool>() },
		{ typeof(string), new OSElementAccess<string>() },
		{ typeof(Float3), new OSElementAccess<Float3>() },
		{ typeof(Vec3), new OSElementAccess<Vec3>() },
		{ typeof(Vec4), new OSElementAccess<Vec4>() },
		{ typeof(Quat), new OSElementAccess<Quat>() },
		{ typeof(Mat44), new OSElementAccess<Mat44>() },
		{ typeof(double), new OSElementAccess<double>() },
		{ typeof(DVec3), new OSElementAccess<DVec3>() },
		{ typeof(DMat44), new OSElementAccess<DMat44>() },
		{ typeof(Double3), new OSElementAccess<Double3>() },
		{ typeof(Float4), new OSElementAccess<Float4>() },
		{ typeof(UVec4), new OSElementAccess<UVec4>() },
	};

	private static readonly System.Collections.Concurrent.ConcurrentDictionary<(System.Type, OSClassMode), OSType> s_cache = new();

	/// <summary>
	/// Get the behaviour for a type. mode says how a class kind (as the type or as the innermost element of an array) is held.
	/// </summary>
	public static OSType Get(System.Type type, OSClassMode mode) => s_cache.GetOrAdd((type, mode), static key => new OSType(key.Item1, key.Item2));

	/// <summary>
	/// The primitive data type of a type, Invalid if it is not one of the source's primitives
	/// </summary>
	public static OSDataType GetPrimitiveDataType(System.Type inType) => s_primitives.TryGetValue(inType, out OSDataType type) ? type : OSDataType.Invalid;

	/// <summary>
	/// Name of a class in the stream: the Jolt class name, Outer::Inner for a nested type (the name JPH_IMPLEMENT_SERIALIZABLE_* registers)
	/// </summary>
	public static string GetClassName(System.Type type)
	{
		string name = type.Name;
		int tick = name.IndexOf('`');
		if (tick >= 0)
			name = name.Substring(0, tick);
		return type.IsNested && !type.IsGenericParameter ? GetClassName(type.DeclaringType!) + "::" + name : name;
	}

	/// <summary>
	/// The List<T> that inType is or derives from, or null
	/// </summary>
	private static System.Type? GetListBase(System.Type type)
	{
		for (System.Type? t = type; t != null && t != typeof(object); t = t.BaseType)
			if (t.IsGenericType && t.GetGenericTypeDefinition() == typeof(List<>))
				return t;
		return null;
	}

	private OSType(System.Type type, OSClassMode mode)
	{
		Type = type;
		_declared = PortRTTI.FindDeclared(type);
		_access = _declared?.Access;

		OSDataType primitive = GetPrimitiveDataType(type);
		if (primitive != OSDataType.Invalid)
		{
			Kind = OSKind.Primitive;
			DataType = primitive;
			_access = s_primitiveAccess[type];
		}
		else if (type.IsEnum)
		{
			Kind = OSKind.Enum;
			TypeCode underlying = System.Type.GetTypeCode(Enum.GetUnderlyingType(type));
			DataType = underlying == TypeCode.Int64 || underlying == TypeCode.UInt64 ? OSDataType.T_uint64 : OSDataType.T_uint32;
		}
		else if (GetListBase(type) is System.Type listType)
		{
			// Array<T> is List<T>, or a class derived from List<T> where the element needs construction on resize (RagdollSettings::PartVector)
			Kind = OSKind.DynamicArray;
			Element = Get(listType.GetGenericArguments()[0], mode);
		}
		else if (type.IsArray && type.GetArrayRank() == 1)
		{
			Kind = OSKind.CArray;
			Element = Get(type.GetElementType()!, mode);
		}
		else if (_declared?.InlineArray is OSInlineArrayAccess inlineArray)
		{
			// An inline array is known through its declaration (PortRTTI.DeclareInlineArray), which gives its element type and length
			FixedCount = inlineArray.Length;
			Element = Get(inlineArray.ElementType, mode);
			if (Element._access != null)
			{
				Kind = OSKind.InlineArray;
				_spanAccessor = new OSInlineArrayAccessor(inlineArray, Element._access);
			}
			else
				Kind = OSKind.Unsupported;
		}
		else if (type.IsValueType && type.IsGenericType && typeof(IStaticArray).IsAssignableFrom(type))
		{
			Kind = OSKind.StaticArray;
			Element = Get(type.GetGenericArguments()[0], mode);
			_spanAccessor = OSStaticArrayAccessor.Instance;
		}
		else if (type.IsClass && !type.IsArray && type != typeof(string) && !typeof(Delegate).IsAssignableFrom(type))
		{
			Kind = mode switch
			{
				OSClassMode.Pointer => OSKind.Pointer,
				OSClassMode.Instance => OSKind.Instance,
				_ => OSKind.Reference,
			};
		}
		else if (type.IsValueType && !type.IsPrimitive && SerializableAttribute.GetAttributes(type).Length > 0)
		{
			Kind = OSKind.Instance;
		}
		else
		{
			Kind = OSKind.Unsupported;
		}
	}

	/// <summary>
	/// The message for a type that the stream cannot handle
	/// </summary>
	private string UnsupportedMessage => "ObjectStream: type " + Type.FullName + " cannot be serialized (declare it with PortRTTI.Declare or PortRTTI.DeclareInlineArray)";

	/// <summary>
	/// GetPrimitiveTypeOfType: the class this type refers to or contains (the element of an array), null for primitives and enums
	/// </summary>
	public System.Type? GetPrimitiveTypeOfType()
	{
		return Kind switch
		{
			OSKind.DynamicArray or OSKind.CArray or OSKind.InlineArray or OSKind.StaticArray => Element!.GetPrimitiveTypeOfType(),
			OSKind.Reference or OSKind.Pointer or OSKind.Instance => Type,
			_ => null,
		};
	}

	/// <summary>
	/// OSIsType
	/// </summary>
	public bool IsType(int arrayDepth, OSDataType dataType, string className)
	{
		return Kind switch
		{
			OSKind.Primitive or OSKind.Enum => arrayDepth == 0 && dataType == DataType,
			OSKind.DynamicArray or OSKind.CArray or OSKind.InlineArray or OSKind.StaticArray => arrayDepth > 0 && Element!.IsType(arrayDepth - 1, dataType, className),
			OSKind.Reference or OSKind.Instance => arrayDepth == 0 && dataType == OSDataType.Instance && className == GetClassName(Type),
			OSKind.Pointer => arrayDepth == 0 && dataType == OSDataType.Pointer && className == GetClassName(Type),
			_ => false,
		};
	}

	/// <summary>
	/// OSWriteDataType
	/// </summary>
	public void WriteDataType(IObjectStreamOut stream)
	{
		switch (Kind)
		{
		case OSKind.Primitive:
		case OSKind.Enum:
			stream.WriteDataType(DataType);
			break;

		case OSKind.DynamicArray:
		case OSKind.CArray:
		case OSKind.InlineArray:
		case OSKind.StaticArray:
			stream.WriteDataType(OSDataType.Array);
			Element!.WriteDataType(stream);
			break;

		case OSKind.Reference:
			// OSWriteDataType(Ref<T> *) forwards to OSWriteDataType(T *), which writes Instance
		case OSKind.Instance:
			stream.WriteDataType(OSDataType.Instance);
			stream.WriteName(GetClassName(Type));
			break;

		case OSKind.Pointer:
			stream.WriteDataType(OSDataType.Pointer);
			stream.WriteName(GetClassName(Type));
			break;

		case OSKind.Unsupported:
		default:
			Assert(false, UnsupportedMessage);
			break;
		}
	}

	/// <summary>
	/// OSWriteData
	/// </summary>
	public void WriteData(IObjectStreamOut stream, object? value)
	{
		switch (Kind)
		{
		case OSKind.Primitive:
			stream.HintNextItem();
			WritePrimitive(stream, value);
			break;

		case OSKind.Enum:
			{
				ulong temporary = EnumToUInt64(value!);
				stream.HintNextItem();
				if (DataType == OSDataType.T_uint32)
					stream.WritePrimitiveData((uint)temporary);
				else
					stream.WritePrimitiveData(temporary);
				break;
			}

		case OSKind.DynamicArray:
			{
				IList? array = (IList?)value;

				// Write size of array
				stream.HintNextItem();
				stream.WriteCount(array != null ? (uint)array.Count : 0);

				// Write data in array
				stream.HintIndentUp();
				if (array != null)
					foreach (object? v in array)
						Element!.WriteData(stream, v);
				stream.HintIndentDown();
				break;
			}

		case OSKind.CArray:
			{
				Array? array = (Array?)value;

				// Write size of array
				stream.HintNextItem();
				stream.WriteCount(array != null ? (uint)array.Length : 0);

				// Write data in array
				stream.HintIndentUp();
				if (array != null)
					foreach (object? v in array)
						Element!.WriteData(stream, v);
				stream.HintIndentDown();
				break;
			}

		case OSKind.InlineArray:
		case OSKind.StaticArray:
			{
				object box = value ?? CreateDefault()!;
				int count = Kind == OSKind.InlineArray ? FixedCount : (int)((IStaticArray)box).size();

				// Write size of array
				stream.HintNextItem();
				stream.WriteCount((uint)count);

				// Write data in array
				stream.HintIndentUp();
				for (int i = 0; i < count; ++i)
					Element!.WriteData(stream, _spanAccessor!.Get(box, i));
				stream.HintIndentDown();
				break;
			}

		case OSKind.Reference:
		case OSKind.Pointer:
			if (value != null)
				stream.WritePointerData(value.GetType(), value);
			else
				stream.WritePointerData(null, null);
			break;

		case OSKind.Instance:
			stream.WriteClassData(Type, value ?? CreateDefault()!);
			break;

		case OSKind.Unsupported:
		default:
			Assert(false, UnsupportedMessage);
			break;
		}
	}

	/// <summary>
	/// OSReadData: read a value and store it in location
	/// </summary>
	public bool ReadData(IObjectStreamIn stream, OSLocation location)
	{
		switch (Kind)
		{
		case OSKind.Primitive:
			return ReadPrimitive(stream, location);

		case OSKind.Enum:
			if (DataType == OSDataType.T_uint32)
			{
				if (stream.ReadPrimitiveData(out uint temporary))
				{
					location.Set(Enum.ToObject(Type, (ulong)temporary));
					return true;
				}
			}
			else
			{
				if (stream.ReadPrimitiveData(out ulong temporary))
				{
					location.Set(Enum.ToObject(Type, temporary));
					return true;
				}
			}
			return false;

		case OSKind.DynamicArray:
			{
				bool continueReading = true;

				// Read array length
				uint arrayLength;
				continueReading = stream.ReadCount(out arrayLength);

				// Read array items
				if (continueReading)
				{
					IList array = location.Get() as IList ?? (IList)CreateDefault()!;
					array.Clear();
					for (uint el = 0; el < arrayLength; ++el)
						array.Add(Element!.CreateDefault());
					location.Set(array);
					for (uint el = 0; el < arrayLength && continueReading; ++el)
						continueReading = Element!.ReadData(stream, new OSListElementLocation(array, (int)el));
				}

				return continueReading;
			}

		case OSKind.CArray:
			{
				bool continueReading = true;

				// Read array length
				uint arrayLength;
				continueReading = stream.ReadCount(out arrayLength);

					// The length of a C array is part of its type in the source; here it is the length of the array the field holds
					if (location.Get() is not Array array)
					{
						array = Array.CreateInstanceFromArrayType(Type, (int)arrayLength);
						for (int el = 0; el < array.Length; ++el)
							array.SetValue(Element.CreateDefault(), el);
						location.Set(array);
					}
					if (arrayLength != (uint)array.Length)
					return false;

				// Read array items
				for (uint el = 0; el < arrayLength && continueReading; ++el)
					continueReading = Element!.ReadData(stream, new OSArrayElementLocation(array, (int)el));

				return continueReading;
			}

		case OSKind.InlineArray:
			{
				bool continueReading = true;

				// Read array length
				uint arrayLength;
				continueReading = stream.ReadCount(out arrayLength);
				if (arrayLength != (uint)FixedCount)
					return false;

				// Read array items
				object box = location.Get() ?? CreateDefault()!;
				for (int el = 0; el < FixedCount && continueReading; ++el)
					continueReading = Element!.ReadData(stream, new OSSpanElementLocation(_spanAccessor!, box, el, location));
				location.Set(box);

				return continueReading;
			}

		case OSKind.StaticArray:
			{
				bool continueReading = true;

				// Read array length
				uint arrayLength;
				continueReading = stream.ReadCount(out arrayLength);

				// Check if we can fit this many elements
				object box = location.Get() ?? CreateDefault()!;
				IStaticArray staticArray = (IStaticArray)box;
				if (arrayLength > staticArray.capacity())
					return false;

				// Read array items
				if (continueReading)
				{
					staticArray.clear();
					staticArray.resize(arrayLength);
					for (int el = 0; el < (int)arrayLength; ++el)
						_spanAccessor!.Set(box, el, Element!.CreateDefault());
					for (int el = 0; el < (int)arrayLength && continueReading; ++el)
						continueReading = Element!.ReadData(stream, new OSSpanElementLocation(_spanAccessor!, box, el, location));
					location.Set(box);
				}

				return continueReading;
			}

		case OSKind.Reference:
		case OSKind.Pointer:
			return stream.ReadPointerData(Type, location);

		case OSKind.Instance:
			{
				object? instance = location.Get();
				if (instance == null)
				{
					instance = CreateDefault()!;
					if (!Type.IsValueType)
						location.Set(instance);
				}
				bool result = stream.ReadClassData(GetClassName(Type), instance, Type.IsValueType ? location : null);
				if (Type.IsValueType)
					location.Set(instance);
				return result;
			}

		case OSKind.Unsupported:
		default:
			return false;
		}
	}

	/// <summary>
	/// The value a new element of an array gets (the source default constructs it)
	/// </summary>
	public object? CreateDefault()
	{
		object? result;
		switch (Kind)
		{
		case OSKind.Primitive:
			return _access!.CreateDefault();

		case OSKind.Enum:
			return Enum.ToObject(Type, 0);

		case OSKind.DynamicArray:
			// List<T> comes from the element, a class derived from it (RagdollSettings::PartVector) from its own declaration
			result = Type.IsGenericType && Type.GetGenericTypeDefinition() == typeof(List<>) ? Element!._access?.CreateList() : _declared?.CreateObject();
			break;

		case OSKind.CArray:
			return Array.CreateInstanceFromArrayType(Type, 0);

		case OSKind.InlineArray:
		case OSKind.StaticArray:
		case OSKind.Instance:
			result = _declared?.CreateObject();
			break;

		case OSKind.Reference:
		case OSKind.Pointer:
		case OSKind.Unsupported:
		default:
			return null;
		}

		Assert(result != null, UnsupportedMessage);
		return result;
	}

	private static ulong EnumToUInt64(object value)
	{
		return System.Type.GetTypeCode(Enum.GetUnderlyingType(value.GetType())) switch
		{
			TypeCode.SByte or TypeCode.Int16 or TypeCode.Int32 or TypeCode.Int64 => (ulong)Convert.ToInt64(value, System.Globalization.CultureInfo.InvariantCulture),
			_ => Convert.ToUInt64(value, System.Globalization.CultureInfo.InvariantCulture),
		};
	}

	private void WritePrimitive(IObjectStreamOut stream, object? value)
	{
		switch (DataType)
		{
		case OSDataType.T_uint8:		stream.WritePrimitiveData((byte)value!);				break;
		case OSDataType.T_uint16:		stream.WritePrimitiveData((ushort)value!);				break;
		case OSDataType.T_int:			stream.WritePrimitiveData((int)value!);					break;
		case OSDataType.T_uint32:		stream.WritePrimitiveData((uint)value!);				break;
		case OSDataType.T_uint64:		stream.WritePrimitiveData((ulong)value!);				break;
		case OSDataType.T_float:		stream.WritePrimitiveData((float)value!);				break;
		case OSDataType.T_double:		stream.WritePrimitiveData((double)value!);				break;
		case OSDataType.T_bool:		stream.WritePrimitiveData((bool)value!);				break;
		case OSDataType.T_String:		stream.WritePrimitiveData((string?)value ?? "");		break;
		case OSDataType.T_Float3:		stream.WritePrimitiveData((Float3)value!);				break;
		case OSDataType.T_Float4:		stream.WritePrimitiveData((Float4)value!);				break;
		case OSDataType.T_Double3:		stream.WritePrimitiveData((Double3)value!);				break;
		case OSDataType.T_Vec3:		stream.WritePrimitiveData((Vec3)value!);				break;
		case OSDataType.T_DVec3:		stream.WritePrimitiveData((DVec3)value!);				break;
		case OSDataType.T_Vec4:		stream.WritePrimitiveData((Vec4)value!);				break;
		case OSDataType.T_UVec4:		stream.WritePrimitiveData((UVec4)value!);				break;
		case OSDataType.T_Quat:		stream.WritePrimitiveData((Quat)value!);				break;
		case OSDataType.T_Mat44:		stream.WritePrimitiveData((Mat44)value!);				break;
		case OSDataType.T_DMat44:		stream.WritePrimitiveData((DMat44)value!);				break;
		default:						Assert(false);												break;
		}
	}

	private bool ReadPrimitive(IObjectStreamIn stream, OSLocation location)
	{
		switch (DataType)
		{
		case OSDataType.T_uint8:		{ if (!stream.ReadPrimitiveData(out byte v)) return false; location.Set(v); return true; }
		case OSDataType.T_uint16:		{ if (!stream.ReadPrimitiveData(out ushort v)) return false; location.Set(v); return true; }
		case OSDataType.T_int:			{ if (!stream.ReadPrimitiveData(out int v)) return false; location.Set(v); return true; }
		case OSDataType.T_uint32:		{ if (!stream.ReadPrimitiveData(out uint v)) return false; location.Set(v); return true; }
		case OSDataType.T_uint64:		{ if (!stream.ReadPrimitiveData(out ulong v)) return false; location.Set(v); return true; }
		case OSDataType.T_float:		{ if (!stream.ReadPrimitiveData(out float v)) return false; location.Set(v); return true; }
		case OSDataType.T_double:		{ if (!stream.ReadPrimitiveData(out double v)) return false; location.Set(v); return true; }
		case OSDataType.T_bool:		{ if (!stream.ReadPrimitiveData(out bool v)) return false; location.Set(v); return true; }
		case OSDataType.T_String:		{ if (!stream.ReadPrimitiveData(out string v)) return false; location.Set(v); return true; }
		case OSDataType.T_Float3:		{ if (!stream.ReadPrimitiveData(out Float3 v)) return false; location.Set(v); return true; }
		case OSDataType.T_Float4:		{ if (!stream.ReadPrimitiveData(out Float4 v)) return false; location.Set(v); return true; }
		case OSDataType.T_Double3:		{ if (!stream.ReadPrimitiveData(out Double3 v)) return false; location.Set(v); return true; }
		case OSDataType.T_Vec3:		{ if (!stream.ReadPrimitiveData(out Vec3 v)) return false; location.Set(v); return true; }
		case OSDataType.T_DVec3:		{ if (!stream.ReadPrimitiveData(out DVec3 v)) return false; location.Set(v); return true; }
		case OSDataType.T_Vec4:		{ if (!stream.ReadPrimitiveData(out Vec4 v)) return false; location.Set(v); return true; }
		case OSDataType.T_UVec4:		{ if (!stream.ReadPrimitiveData(out UVec4 v)) return false; location.Set(v); return true; }
		case OSDataType.T_Quat:		{ if (!stream.ReadPrimitiveData(out Quat v)) return false; location.Set(v); return true; }
		case OSDataType.T_Mat44:		{ if (!stream.ReadPrimitiveData(out Mat44 v)) return false; location.Set(v); return true; }
		case OSDataType.T_DMat44:		{ if (!stream.ReadPrimitiveData(out DMat44 v)) return false; location.Set(v); return true; }
		default:						return false;
		}
	}
}

/// <summary>
/// Where a value read from the stream goes: the source's member pointer. A location inside a boxed struct knows the location of
/// the box, so a pointer resolved after the struct has been copied to its owner can be copied there again (SetDeferred).
/// </summary>
internal abstract class OSLocation
{
	public abstract object? Get();
	public abstract void Set(object? value);

	/// <summary>
	/// Set the value and copy the box that holds it back to its owner
	/// </summary>
	public abstract void SetDeferred(object? value);
}

/// <summary>
/// A field of a class instance or of a boxed struct
/// </summary>
internal sealed class OSFieldLocation : OSLocation
{
	private readonly object _owner;
	private readonly FieldInfo _field;
	/// <summary>Set when _owner is a boxed struct</summary>
	private readonly OSLocation? _ownerLocation;

	public OSFieldLocation(object owner, FieldInfo field, OSLocation? ownerLocation)
	{
		_owner = owner;
		_field = field;
		_ownerLocation = owner.GetType().IsValueType ? ownerLocation : null;
	}

	public override object? Get() => _field.GetValue(_owner);
	public override void Set(object? value) => _field.SetValue(_owner, value);

	public override void SetDeferred(object? value)
	{
		Set(value);
		_ownerLocation?.SetDeferred(_owner);
	}
}

/// <summary>
/// A field inside the value of a field of a class instance or of a boxed struct (a member of a member)
/// </summary>
internal sealed class OSNestedFieldLocation : OSLocation
{
	private readonly object _owner;
	private readonly FieldInfo _outer;
	private readonly FieldInfo _member;
	/// <summary>Set when _owner is a boxed struct</summary>
	private readonly OSLocation? _ownerLocation;

	public OSNestedFieldLocation(object owner, FieldInfo outer, FieldInfo member, OSLocation? ownerLocation)
	{
		_owner = owner;
		_outer = outer;
		_member = member;
		_ownerLocation = owner.GetType().IsValueType ? ownerLocation : null;
	}

	public override object? Get() => _member.GetValue(_outer.GetValue(_owner));

	public override void Set(object? value)
	{
		object? outer = _outer.GetValue(_owner);
		_member.SetValue(outer, value);
		if (_outer.FieldType.IsValueType)
			_outer.SetValue(_owner, outer);
	}

	public override void SetDeferred(object? value)
	{
		Set(value);
		_ownerLocation?.SetDeferred(_owner);
	}
}

/// <summary>
/// An element of a List
/// </summary>
internal sealed class OSListElementLocation : OSLocation
{
	private readonly IList _list;
	private readonly int _index;

	public OSListElementLocation(IList list, int index)
	{
		_list = list;
		_index = index;
	}

	public override object? Get() => _list[_index];
	public override void Set(object? value) => _list[_index] = value;
	public override void SetDeferred(object? value) => Set(value);
}

/// <summary>
/// An element of an array
/// </summary>
internal sealed class OSArrayElementLocation : OSLocation
{
	private readonly Array _array;
	private readonly int _index;

	public OSArrayElementLocation(Array array, int index)
	{
		_array = array;
		_index = index;
	}

	public override object? Get() => _array.GetValue(_index);
	public override void Set(object? value) => _array.SetValue(value, _index);
	public override void SetDeferred(object? value) => Set(value);
}

/// <summary>
/// An element of a boxed inline array or StaticArray
/// </summary>
internal sealed class OSSpanElementLocation : OSLocation
{
	private readonly OSSpanAccessor _accessor;
	private readonly object _box;
	private readonly int _index;
	private readonly OSLocation _boxLocation;

	public OSSpanElementLocation(OSSpanAccessor accessor, object box, int index, OSLocation boxLocation)
	{
		_accessor = accessor;
		_box = box;
		_index = index;
		_boxLocation = boxLocation;
	}

	public override object? Get() => _accessor.Get(_box, _index);
	public override void Set(object? value) => _accessor.Set(_box, _index, value);

	public override void SetDeferred(object? value)
	{
		Set(value);
		_boxLocation.SetDeferred(_box);
	}
}

/// <summary>
/// A value that is not stored anywhere else yet (the main object)
/// </summary>
internal sealed class OSValueLocation : OSLocation
{
	public object? Value;

	public OSValueLocation(object? value)
	{
		Value = value;
	}

	public override object? Get() => Value;
	public override void Set(object? value) => Value = value;
	public override void SetDeferred(object? value) => Set(value);
}

/// <summary>
/// Element access in a boxed inline array or StaticArray, modifying the box in place
/// </summary>
internal abstract class OSSpanAccessor
{
	public abstract object? Get(object box, int index);
	public abstract void Set(object box, int index, object? value);
}

/// <summary>
/// The elements of a boxed inline array: its storage from the array's declaration, each element through the element's access
/// </summary>
internal sealed class OSInlineArrayAccessor : OSSpanAccessor
{
	private readonly OSInlineArrayAccess _array;
	private readonly OSElementAccess _element;

	public OSInlineArrayAccessor(OSInlineArrayAccess array, OSElementAccess element)
	{
		_array = array;
		_element = element;
	}

	public override object? Get(object box, int index)
	{
		Assert((uint)index < (uint)_array.Length);
		return _element.Get(ref _array.GetStorage(box), index);
	}

	public override void Set(object box, int index, object? value)
	{
		Assert((uint)index < (uint)_array.Length);
		_element.Set(ref _array.GetStorage(box), index, value);
	}
}

/// <summary>
/// The elements of a boxed StaticArray, through IStaticArray
/// </summary>
internal sealed class OSStaticArrayAccessor : OSSpanAccessor
{
	public static readonly OSStaticArrayAccessor Instance = new();

	public override object? Get(object box, int index) => ((IStaticArray)box).GetElement(index);
	public override void Set(object box, int index, object? value) => ((IStaticArray)box).SetElement(index, value);
}

/// <summary>
/// Values of one type without knowing it as a type argument: an element of contiguous storage (an inline array) as an object,
/// and the List<T> of the type. Created where the type is known statically (PortRTTI.Declare and the primitive table of OSType).
/// </summary>
internal abstract class OSElementAccess
{
	public abstract object? Get(ref byte storage, int index);
	public abstract void Set(ref byte storage, int index, object? value);
	public abstract IList CreateList();

	/// default(T) as an object, "" for a string
	public abstract object? CreateDefault();
}

internal sealed class OSElementAccess<T> : OSElementAccess
{
	public override object? Get(ref byte storage, int index) => Unsafe.Add(ref Unsafe.As<byte, T>(ref storage), index);
	public override void Set(ref byte storage, int index, object? value) => Unsafe.Add(ref Unsafe.As<byte, T>(ref storage), index) = (T)value!;
	public override IList CreateList() => new List<T>();
	public override object? CreateDefault() => typeof(T) == typeof(string) ? "" : default(T);
}

/// <summary>
/// An inline array (T[N] in a struct kind): its element type, its length and the storage of a boxed value
/// </summary>
internal abstract class OSInlineArrayAccess
{
	public readonly System.Type ElementType;
	public readonly int Length;

	protected OSInlineArrayAccess(System.Type elementType, int length)
	{
		ElementType = elementType;
		Length = length;
	}

	/// The first element of the array in the box, modified in place
	public abstract ref byte GetStorage(object box);
}

internal sealed class OSInlineArrayAccess<TArr> : OSInlineArrayAccess where TArr : struct
{
	public OSInlineArrayAccess(System.Type elementType, int length) : base(elementType, length)
	{
	}

	public override ref byte GetStorage(object box) => ref Unsafe.As<TArr, byte>(ref Unsafe.Unbox<TArr>(box));
}

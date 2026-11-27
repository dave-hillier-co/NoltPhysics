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
	public enum EStreamType
	{
		Text,
		Binary,
	}

	// Identifier for objects
	// using Identifier = uint32;

	protected const int sVersion = 1;
	protected const int sRevision = 0;
	protected const uint32 sNullIdentifier = 0;
}

/// <summary>
/// Interface class for reading from an object stream
/// </summary>
public abstract class IObjectStreamIn : ObjectStream
{
	///@name Input type specific operations
	public abstract bool ReadDataType(out EOSDataType outType);
	public abstract bool ReadName(out string outName);
	public abstract bool ReadIdentifier(out uint32 outIdentifier);
	public abstract bool ReadCount(out uint32 outCount);

	///@name Read primitives
	public abstract bool ReadPrimitiveData(out uint8 outPrimitive);
	public abstract bool ReadPrimitiveData(out uint16 outPrimitive);
	public abstract bool ReadPrimitiveData(out int outPrimitive);
	public abstract bool ReadPrimitiveData(out uint32 outPrimitive);
	public abstract bool ReadPrimitiveData(out uint64 outPrimitive);
	public abstract bool ReadPrimitiveData(out float outPrimitive);
	public abstract bool ReadPrimitiveData(out double outPrimitive);
	public abstract bool ReadPrimitiveData(out bool outPrimitive);
	public abstract bool ReadPrimitiveData(out string outPrimitive);
	public abstract bool ReadPrimitiveData(out Float3 outPrimitive);
	public abstract bool ReadPrimitiveData(out Float4 outPrimitive);
	public abstract bool ReadPrimitiveData(out Double3 outPrimitive);
	public abstract bool ReadPrimitiveData(out Vec3 outPrimitive);
	public abstract bool ReadPrimitiveData(out DVec3 outPrimitive);
	public abstract bool ReadPrimitiveData(out Vec4 outPrimitive);
	public abstract bool ReadPrimitiveData(out UVec4 outPrimitive);
	public abstract bool ReadPrimitiveData(out Quat outPrimitive);
	public abstract bool ReadPrimitiveData(out Mat44 outPrimitive);
	public abstract bool ReadPrimitiveData(out DMat44 outPrimitive);

	///@name Read compounds
	/// <summary>
	/// Read the attributes of class inClassName into inInstance (a class instance, or a boxed struct that is modified in place)
	/// </summary>
	public abstract bool ReadClassData(string inClassName, object? inInstance);

	/// <summary>
	/// Read an identifier and resolve it when the whole stream has been read: inPointer is called with the object (the source passes void **).
	/// The source's inRefCountOffset is gone: there is no reference count to increment.
	/// </summary>
	public abstract bool ReadPointerData(System.Type inRTTI, Action<object?> inPointer);

	// Reads class data into an instance whose location is known, so that pointers resolved later can be stored into a boxed struct and copied back to its owner
	internal virtual bool ReadClassData(string inClassName, object? inInstance, OSLocation? inInstanceLocation)
	{
		return ReadClassData(inClassName, inInstance);
	}

	// Reads a pointer whose location is known (see above)
	internal virtual bool ReadPointerData(System.Type inRTTI, OSLocation inPointer)
	{
		return ReadPointerData(inRTTI, inPointer.SetDeferred);
	}
}

/// <summary>
/// Interface class for writing to an object stream
/// </summary>
public abstract class IObjectStreamOut : ObjectStream
{
	///@name Output type specific operations
	public abstract void WriteDataType(EOSDataType inType);
	public abstract void WriteName(string inName);
	public abstract void WriteIdentifier(uint32 inIdentifier);
	public abstract void WriteCount(uint32 inCount);

	///@name Write primitives
	public abstract void WritePrimitiveData(uint8 inPrimitive);
	public abstract void WritePrimitiveData(uint16 inPrimitive);
	public abstract void WritePrimitiveData(int inPrimitive);
	public abstract void WritePrimitiveData(uint32 inPrimitive);
	public abstract void WritePrimitiveData(uint64 inPrimitive);
	public abstract void WritePrimitiveData(float inPrimitive);
	public abstract void WritePrimitiveData(double inPrimitive);
	public abstract void WritePrimitiveData(bool inPrimitive);
	public abstract void WritePrimitiveData(string inPrimitive);
	public abstract void WritePrimitiveData(in Float3 inPrimitive);
	public abstract void WritePrimitiveData(in Float4 inPrimitive);
	public abstract void WritePrimitiveData(in Double3 inPrimitive);
	public abstract void WritePrimitiveData(in Vec3 inPrimitive);
	public abstract void WritePrimitiveData(in DVec3 inPrimitive);
	public abstract void WritePrimitiveData(in Vec4 inPrimitive);
	public abstract void WritePrimitiveData(in UVec4 inPrimitive);
	public abstract void WritePrimitiveData(in Quat inPrimitive);
	public abstract void WritePrimitiveData(in Mat44 inPrimitive);
	public abstract void WritePrimitiveData(in DMat44 inPrimitive);

	///@name Write compounds
	public abstract void WritePointerData(System.Type? inRTTI, object? inPointer);
	public abstract void WriteClassData(System.Type inRTTI, object inInstance);

	///@name Layout hints (for text output)
	public virtual void HintNextItem() { /* Default is do nothing */ }
	public virtual void HintIndentUp() { /* Default is do nothing */ }
	public virtual void HintIndentDown() { /* Default is do nothing */ }
}

/// <summary>
/// How a [Serialize] field of a class-kind type is stored in the source (see SerializePointerAttribute and SerializeInstanceAttribute)
/// </summary>
internal enum EOSClassMode
{
	Reference,																		///< Ref<T> or RefConst<T> (default for class kinds)
	Pointer,																		///< T *
	Instance,																		///< T by value
}

/// <summary>
/// What OSType does with a type
/// </summary>
internal enum EOSKind
{
	Unsupported,
	Primitive,
	Enum,
	DynamicArray,																	///< Array<T>: List<T>
	CArray,																			///< T[N] in a class kind: T[]
	InlineArray,																	///< T[N] in a struct kind: [InlineArray(N)] struct
	StaticArray,																	///< StaticArray<T, N>: StaticArray<T, Storage_N<T>>
	Reference,																		///< Ref<T>, RefConst<T>
	Pointer,																		///< T *
	Instance,																		///< Serializable class or struct by value
}

/// <summary>
/// The serialization behaviour of one C# type: the source's OSIsType, OSReadData, OSWriteData, OSWriteDataType and GetPrimitiveTypeOfType for it
/// </summary>
internal sealed class OSType
{
	public readonly System.Type mType;
	public readonly EOSKind mKind;
	public readonly EOSDataType mDataType = EOSDataType.Invalid;					///< Primitive or enum: the type on the stream
	public readonly OSType? mElement;												///< Arrays: the element
	public readonly int mFixedCount;												///< InlineArray: length
	private readonly PortDeclaredType? mDeclared;									///< The declaration of the type, if it has one
	private readonly OSElementAccess? mAccess;										///< Values of the type in contiguous storage and in a List<T>
	private readonly OSSpanAccessor? mSpanAccessor;									///< InlineArray and StaticArray: element access in a box

	private static readonly Dictionary<System.Type, EOSDataType> sPrimitives = new Dictionary<System.Type, EOSDataType>
	{
		{ typeof(uint8), EOSDataType.T_uint8 },
		{ typeof(uint16), EOSDataType.T_uint16 },
		{ typeof(int), EOSDataType.T_int },
		{ typeof(uint32), EOSDataType.T_uint32 },
		{ typeof(uint64), EOSDataType.T_uint64 },
		{ typeof(float), EOSDataType.T_float },
		{ typeof(bool), EOSDataType.T_bool },
		{ typeof(string), EOSDataType.T_String },
		{ typeof(Float3), EOSDataType.T_Float3 },
		{ typeof(Vec3), EOSDataType.T_Vec3 },
		{ typeof(Vec4), EOSDataType.T_Vec4 },
		{ typeof(Quat), EOSDataType.T_Quat },
		{ typeof(Mat44), EOSDataType.T_Mat44 },
		{ typeof(double), EOSDataType.T_double },
		{ typeof(DVec3), EOSDataType.T_DVec3 },
		{ typeof(DMat44), EOSDataType.T_DMat44 },
		{ typeof(Double3), EOSDataType.T_Double3 },
		{ typeof(Float4), EOSDataType.T_Float4 },
		{ typeof(UVec4), EOSDataType.T_UVec4 },
	};

	private static readonly Dictionary<System.Type, OSElementAccess> sPrimitiveAccess = new Dictionary<System.Type, OSElementAccess>
	{
		{ typeof(uint8), new OSElementAccess<uint8>() },
		{ typeof(uint16), new OSElementAccess<uint16>() },
		{ typeof(int), new OSElementAccess<int>() },
		{ typeof(uint32), new OSElementAccess<uint32>() },
		{ typeof(uint64), new OSElementAccess<uint64>() },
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

	private static readonly System.Collections.Concurrent.ConcurrentDictionary<(System.Type, EOSClassMode), OSType> sCache = new System.Collections.Concurrent.ConcurrentDictionary<(System.Type, EOSClassMode), OSType>();

	/// <summary>
	/// Get the behaviour for a type. inMode says how a class kind (as the type or as the innermost element of an array) is held.
	/// </summary>
	public static OSType sGet(System.Type inType, EOSClassMode inMode)
	{
		return sCache.GetOrAdd((inType, inMode), static key => new OSType(key.Item1, key.Item2));
	}

	/// <summary>
	/// The primitive data type of a type, Invalid if it is not one of the source's primitives
	/// </summary>
	public static EOSDataType sGetPrimitiveDataType(System.Type inType)
	{
		return sPrimitives.TryGetValue(inType, out EOSDataType type) ? type : EOSDataType.Invalid;
	}

	/// <summary>
	/// Name of a class in the stream: the Jolt class name, Outer::Inner for a nested type (the name JPH_IMPLEMENT_SERIALIZABLE_* registers)
	/// </summary>
	public static string sGetClassName(System.Type inType)
	{
		string name = inType.Name;
		int tick = name.IndexOf('`');
		if (tick >= 0)
			name = name.Substring(0, tick);
		return inType.IsNested && !inType.IsGenericParameter ? sGetClassName(inType.DeclaringType!) + "::" + name : name;
	}

	/// <summary>
	/// The List<T> that inType is or derives from, or null
	/// </summary>
	private static System.Type? sGetListBase(System.Type inType)
	{
		for (System.Type? t = inType; t != null && t != typeof(object); t = t.BaseType)
			if (t.IsGenericType && t.GetGenericTypeDefinition() == typeof(List<>))
				return t;
		return null;
	}

	private OSType(System.Type inType, EOSClassMode inMode)
	{
		mType = inType;
		mDeclared = PortRTTI.FindDeclared(inType);
		mAccess = mDeclared?.mAccess;

		EOSDataType primitive = sGetPrimitiveDataType(inType);
		if (primitive != EOSDataType.Invalid)
		{
			mKind = EOSKind.Primitive;
			mDataType = primitive;
			mAccess = sPrimitiveAccess[inType];
		}
		else if (inType.IsEnum)
		{
			mKind = EOSKind.Enum;
			TypeCode underlying = System.Type.GetTypeCode(Enum.GetUnderlyingType(inType));
			mDataType = underlying == TypeCode.Int64 || underlying == TypeCode.UInt64 ? EOSDataType.T_uint64 : EOSDataType.T_uint32;
		}
		else if (sGetListBase(inType) is System.Type list_type)
		{
			// Array<T> is List<T>, or a class derived from List<T> where the element needs construction on resize (RagdollSettings::PartVector)
			mKind = EOSKind.DynamicArray;
			mElement = sGet(list_type.GetGenericArguments()[0], inMode);
		}
		else if (inType.IsArray && inType.GetArrayRank() == 1)
		{
			mKind = EOSKind.CArray;
			mElement = sGet(inType.GetElementType()!, inMode);
		}
		else if (mDeclared?.mInlineArray is OSInlineArrayAccess inline_array)
		{
			// An inline array is known through its declaration (PortRTTI.DeclareInlineArray), which gives its element type and length
			mFixedCount = inline_array.mLength;
			mElement = sGet(inline_array.mElementType, inMode);
			if (mElement.mAccess != null)
			{
				mKind = EOSKind.InlineArray;
				mSpanAccessor = new OSInlineArrayAccessor(inline_array, mElement.mAccess);
			}
			else
				mKind = EOSKind.Unsupported;
		}
		else if (inType.IsValueType && inType.IsGenericType && typeof(IStaticArray).IsAssignableFrom(inType))
		{
			mKind = EOSKind.StaticArray;
			mElement = sGet(inType.GetGenericArguments()[0], inMode);
			mSpanAccessor = OSStaticArrayAccessor.sInstance;
		}
		else if (inType.IsClass && !inType.IsArray && inType != typeof(string) && !typeof(Delegate).IsAssignableFrom(inType))
		{
			mKind = inMode switch
			{
				EOSClassMode.Pointer => EOSKind.Pointer,
				EOSClassMode.Instance => EOSKind.Instance,
				_ => EOSKind.Reference,
			};
		}
		else if (inType.IsValueType && !inType.IsPrimitive && SerializableAttribute.sGetAttributes(inType).Length > 0)
		{
			mKind = EOSKind.Instance;
		}
		else
		{
			mKind = EOSKind.Unsupported;
		}
	}

	/// <summary>
	/// The message for a type that the stream cannot handle
	/// </summary>
	private string GetUnsupportedMessage()
	{
		return "ObjectStream: type " + mType.FullName + " cannot be serialized (declare it with PortRTTI.Declare or PortRTTI.DeclareInlineArray)";
	}

	/// <summary>
	/// GetPrimitiveTypeOfType: the class this type refers to or contains (the element of an array), null for primitives and enums
	/// </summary>
	public System.Type? GetPrimitiveTypeOfType()
	{
		switch (mKind)
		{
		case EOSKind.DynamicArray:
		case EOSKind.CArray:
		case EOSKind.InlineArray:
		case EOSKind.StaticArray:
			return mElement!.GetPrimitiveTypeOfType();

		case EOSKind.Reference:
		case EOSKind.Pointer:
		case EOSKind.Instance:
			return mType;

		case EOSKind.Unsupported:
		case EOSKind.Primitive:
		case EOSKind.Enum:
		default:
			return null;
		}
	}

	/// <summary>
	/// OSIsType
	/// </summary>
	public bool IsType(int inArrayDepth, EOSDataType inDataType, string inClassName)
	{
		switch (mKind)
		{
		case EOSKind.Primitive:
		case EOSKind.Enum:
			return inArrayDepth == 0 && inDataType == mDataType;

		case EOSKind.DynamicArray:
		case EOSKind.CArray:
		case EOSKind.InlineArray:
		case EOSKind.StaticArray:
			return inArrayDepth > 0 && mElement!.IsType(inArrayDepth - 1, inDataType, inClassName);

		case EOSKind.Reference:
			// OSIsType(Ref<T> *) forwards to OSIsType(T *), the instance overload
		case EOSKind.Instance:
			return inArrayDepth == 0 && inDataType == EOSDataType.Instance && inClassName == sGetClassName(mType);

		case EOSKind.Pointer:
			return inArrayDepth == 0 && inDataType == EOSDataType.Pointer && inClassName == sGetClassName(mType);

		case EOSKind.Unsupported:
		default:
			return false;
		}
	}

	/// <summary>
	/// OSWriteDataType
	/// </summary>
	public void WriteDataType(IObjectStreamOut ioStream)
	{
		switch (mKind)
		{
		case EOSKind.Primitive:
		case EOSKind.Enum:
			ioStream.WriteDataType(mDataType);
			break;

		case EOSKind.DynamicArray:
		case EOSKind.CArray:
		case EOSKind.InlineArray:
		case EOSKind.StaticArray:
			ioStream.WriteDataType(EOSDataType.Array);
			mElement!.WriteDataType(ioStream);
			break;

		case EOSKind.Reference:
			// OSWriteDataType(Ref<T> *) forwards to OSWriteDataType(T *), which writes Instance
		case EOSKind.Instance:
			ioStream.WriteDataType(EOSDataType.Instance);
			ioStream.WriteName(sGetClassName(mType));
			break;

		case EOSKind.Pointer:
			ioStream.WriteDataType(EOSDataType.Pointer);
			ioStream.WriteName(sGetClassName(mType));
			break;

		case EOSKind.Unsupported:
		default:
			Assert(false, GetUnsupportedMessage());
			break;
		}
	}

	/// <summary>
	/// OSWriteData
	/// </summary>
	public void WriteData(IObjectStreamOut ioStream, object? inValue)
	{
		switch (mKind)
		{
		case EOSKind.Primitive:
			ioStream.HintNextItem();
			WritePrimitive(ioStream, inValue);
			break;

		case EOSKind.Enum:
			{
				uint64 temporary = sEnumToUInt64(inValue!);
				ioStream.HintNextItem();
				if (mDataType == EOSDataType.T_uint32)
					ioStream.WritePrimitiveData((uint32)temporary);
				else
					ioStream.WritePrimitiveData(temporary);
				break;
			}

		case EOSKind.DynamicArray:
			{
				IList? array = (IList?)inValue;

				// Write size of array
				ioStream.HintNextItem();
				ioStream.WriteCount(array != null ? (uint32)array.Count : 0);

				// Write data in array
				ioStream.HintIndentUp();
				if (array != null)
					foreach (object? v in array)
						mElement!.WriteData(ioStream, v);
				ioStream.HintIndentDown();
				break;
			}

		case EOSKind.CArray:
			{
				Array? array = (Array?)inValue;

				// Write size of array
				ioStream.HintNextItem();
				ioStream.WriteCount(array != null ? (uint32)array.Length : 0);

				// Write data in array
				ioStream.HintIndentUp();
				if (array != null)
					foreach (object? v in array)
						mElement!.WriteData(ioStream, v);
				ioStream.HintIndentDown();
				break;
			}

		case EOSKind.InlineArray:
		case EOSKind.StaticArray:
			{
				object box = inValue ?? CreateDefault()!;
				int count = mKind == EOSKind.InlineArray ? mFixedCount : (int)((IStaticArray)box).size();

				// Write size of array
				ioStream.HintNextItem();
				ioStream.WriteCount((uint32)count);

				// Write data in array
				ioStream.HintIndentUp();
				for (int i = 0; i < count; ++i)
					mElement!.WriteData(ioStream, mSpanAccessor!.Get(box, i));
				ioStream.HintIndentDown();
				break;
			}

		case EOSKind.Reference:
		case EOSKind.Pointer:
			if (inValue != null)
				ioStream.WritePointerData(inValue.GetType(), inValue);
			else
				ioStream.WritePointerData(null, null);
			break;

		case EOSKind.Instance:
			ioStream.WriteClassData(mType, inValue ?? CreateDefault()!);
			break;

		case EOSKind.Unsupported:
		default:
			Assert(false, GetUnsupportedMessage());
			break;
		}
	}

	/// <summary>
	/// OSReadData: read a value and store it in inLocation
	/// </summary>
	public bool ReadData(IObjectStreamIn ioStream, OSLocation inLocation)
	{
		switch (mKind)
		{
		case EOSKind.Primitive:
			return ReadPrimitive(ioStream, inLocation);

		case EOSKind.Enum:
			if (mDataType == EOSDataType.T_uint32)
			{
				if (ioStream.ReadPrimitiveData(out uint32 temporary))
				{
					inLocation.Set(Enum.ToObject(mType, (uint64)temporary));
					return true;
				}
			}
			else
			{
				if (ioStream.ReadPrimitiveData(out uint64 temporary))
				{
					inLocation.Set(Enum.ToObject(mType, temporary));
					return true;
				}
			}
			return false;

		case EOSKind.DynamicArray:
			{
				bool continue_reading = true;

				// Read array length
				uint32 array_length;
				continue_reading = ioStream.ReadCount(out array_length);

				// Read array items
				if (continue_reading)
				{
					IList array = inLocation.Get() as IList ?? (IList)CreateDefault()!;
					array.Clear();
					for (uint32 el = 0; el < array_length; ++el)
						array.Add(mElement!.CreateDefault());
					inLocation.Set(array);
					for (uint32 el = 0; el < array_length && continue_reading; ++el)
						continue_reading = mElement!.ReadData(ioStream, new OSListElementLocation(array, (int)el));
				}

				return continue_reading;
			}

		case EOSKind.CArray:
			{
				bool continue_reading = true;

				// Read array length
				uint32 array_length;
				continue_reading = ioStream.ReadCount(out array_length);

				// The length of a C array is part of its type in the source; here it is the length of the array the field holds
				Array? array = inLocation.Get() as Array;
				if (array == null)
				{
					array = Array.CreateInstanceFromArrayType(mType, (int)array_length);
					for (int el = 0; el < array.Length; ++el)
						array.SetValue(mElement.CreateDefault(), el);
					inLocation.Set(array);
				}
				if (array_length != (uint32)array.Length)
					return false;

				// Read array items
				for (uint32 el = 0; el < array_length && continue_reading; ++el)
					continue_reading = mElement!.ReadData(ioStream, new OSArrayElementLocation(array, (int)el));

				return continue_reading;
			}

		case EOSKind.InlineArray:
			{
				bool continue_reading = true;

				// Read array length
				uint32 array_length;
				continue_reading = ioStream.ReadCount(out array_length);
				if (array_length != (uint32)mFixedCount)
					return false;

				// Read array items
				object box = inLocation.Get() ?? CreateDefault()!;
				for (int el = 0; el < mFixedCount && continue_reading; ++el)
					continue_reading = mElement!.ReadData(ioStream, new OSSpanElementLocation(mSpanAccessor!, box, el, inLocation));
				inLocation.Set(box);

				return continue_reading;
			}

		case EOSKind.StaticArray:
			{
				bool continue_reading = true;

				// Read array length
				uint32 array_length;
				continue_reading = ioStream.ReadCount(out array_length);

				// Check if we can fit this many elements
				object box = inLocation.Get() ?? CreateDefault()!;
				IStaticArray static_array = (IStaticArray)box;
				if (array_length > static_array.capacity())
					return false;

				// Read array items
				if (continue_reading)
				{
					static_array.clear();
					static_array.resize(array_length);
					for (int el = 0; el < (int)array_length; ++el)
						mSpanAccessor!.Set(box, el, mElement!.CreateDefault());
					for (int el = 0; el < (int)array_length && continue_reading; ++el)
						continue_reading = mElement!.ReadData(ioStream, new OSSpanElementLocation(mSpanAccessor!, box, el, inLocation));
					inLocation.Set(box);
				}

				return continue_reading;
			}

		case EOSKind.Reference:
		case EOSKind.Pointer:
			return ioStream.ReadPointerData(mType, inLocation);

		case EOSKind.Instance:
			{
				object? instance = inLocation.Get();
				if (instance == null)
				{
					instance = CreateDefault()!;
					if (!mType.IsValueType)
						inLocation.Set(instance);
				}
				bool result = ioStream.ReadClassData(sGetClassName(mType), instance, mType.IsValueType ? inLocation : null);
				if (mType.IsValueType)
					inLocation.Set(instance);
				return result;
			}

		case EOSKind.Unsupported:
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
		switch (mKind)
		{
		case EOSKind.Primitive:
			return mAccess!.CreateDefault();

		case EOSKind.Enum:
			return Enum.ToObject(mType, 0);

		case EOSKind.DynamicArray:
			// List<T> comes from the element, a class derived from it (RagdollSettings::PartVector) from its own declaration
			result = mType.IsGenericType && mType.GetGenericTypeDefinition() == typeof(List<>) ? mElement!.mAccess?.CreateList() : mDeclared?.CreateObject();
			break;

		case EOSKind.CArray:
			return Array.CreateInstanceFromArrayType(mType, 0);

		case EOSKind.InlineArray:
		case EOSKind.StaticArray:
		case EOSKind.Instance:
			result = mDeclared?.CreateObject();
			break;

		case EOSKind.Reference:
		case EOSKind.Pointer:
		case EOSKind.Unsupported:
		default:
			return null;
		}

		Assert(result != null, GetUnsupportedMessage());
		return result;
	}

	private static uint64 sEnumToUInt64(object inValue)
	{
		switch (System.Type.GetTypeCode(Enum.GetUnderlyingType(inValue.GetType())))
		{
		case TypeCode.SByte:
		case TypeCode.Int16:
		case TypeCode.Int32:
		case TypeCode.Int64:
			return (uint64)Convert.ToInt64(inValue, System.Globalization.CultureInfo.InvariantCulture);

		default:
			return Convert.ToUInt64(inValue, System.Globalization.CultureInfo.InvariantCulture);
		}
	}

	private void WritePrimitive(IObjectStreamOut ioStream, object? inValue)
	{
		switch (mDataType)
		{
		case EOSDataType.T_uint8:		ioStream.WritePrimitiveData((uint8)inValue!);				break;
		case EOSDataType.T_uint16:		ioStream.WritePrimitiveData((uint16)inValue!);				break;
		case EOSDataType.T_int:			ioStream.WritePrimitiveData((int)inValue!);					break;
		case EOSDataType.T_uint32:		ioStream.WritePrimitiveData((uint32)inValue!);				break;
		case EOSDataType.T_uint64:		ioStream.WritePrimitiveData((uint64)inValue!);				break;
		case EOSDataType.T_float:		ioStream.WritePrimitiveData((float)inValue!);				break;
		case EOSDataType.T_double:		ioStream.WritePrimitiveData((double)inValue!);				break;
		case EOSDataType.T_bool:		ioStream.WritePrimitiveData((bool)inValue!);				break;
		case EOSDataType.T_String:		ioStream.WritePrimitiveData((string?)inValue ?? "");		break;
		case EOSDataType.T_Float3:		ioStream.WritePrimitiveData((Float3)inValue!);				break;
		case EOSDataType.T_Float4:		ioStream.WritePrimitiveData((Float4)inValue!);				break;
		case EOSDataType.T_Double3:		ioStream.WritePrimitiveData((Double3)inValue!);				break;
		case EOSDataType.T_Vec3:		ioStream.WritePrimitiveData((Vec3)inValue!);				break;
		case EOSDataType.T_DVec3:		ioStream.WritePrimitiveData((DVec3)inValue!);				break;
		case EOSDataType.T_Vec4:		ioStream.WritePrimitiveData((Vec4)inValue!);				break;
		case EOSDataType.T_UVec4:		ioStream.WritePrimitiveData((UVec4)inValue!);				break;
		case EOSDataType.T_Quat:		ioStream.WritePrimitiveData((Quat)inValue!);				break;
		case EOSDataType.T_Mat44:		ioStream.WritePrimitiveData((Mat44)inValue!);				break;
		case EOSDataType.T_DMat44:		ioStream.WritePrimitiveData((DMat44)inValue!);				break;
		default:						Assert(false);												break;
		}
	}

	private bool ReadPrimitive(IObjectStreamIn ioStream, OSLocation inLocation)
	{
		switch (mDataType)
		{
		case EOSDataType.T_uint8:		{ if (!ioStream.ReadPrimitiveData(out uint8 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_uint16:		{ if (!ioStream.ReadPrimitiveData(out uint16 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_int:			{ if (!ioStream.ReadPrimitiveData(out int v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_uint32:		{ if (!ioStream.ReadPrimitiveData(out uint32 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_uint64:		{ if (!ioStream.ReadPrimitiveData(out uint64 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_float:		{ if (!ioStream.ReadPrimitiveData(out float v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_double:		{ if (!ioStream.ReadPrimitiveData(out double v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_bool:		{ if (!ioStream.ReadPrimitiveData(out bool v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_String:		{ if (!ioStream.ReadPrimitiveData(out string v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_Float3:		{ if (!ioStream.ReadPrimitiveData(out Float3 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_Float4:		{ if (!ioStream.ReadPrimitiveData(out Float4 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_Double3:		{ if (!ioStream.ReadPrimitiveData(out Double3 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_Vec3:		{ if (!ioStream.ReadPrimitiveData(out Vec3 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_DVec3:		{ if (!ioStream.ReadPrimitiveData(out DVec3 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_Vec4:		{ if (!ioStream.ReadPrimitiveData(out Vec4 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_UVec4:		{ if (!ioStream.ReadPrimitiveData(out UVec4 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_Quat:		{ if (!ioStream.ReadPrimitiveData(out Quat v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_Mat44:		{ if (!ioStream.ReadPrimitiveData(out Mat44 v)) return false; inLocation.Set(v); return true; }
		case EOSDataType.T_DMat44:		{ if (!ioStream.ReadPrimitiveData(out DMat44 v)) return false; inLocation.Set(v); return true; }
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
	public abstract void Set(object? inValue);

	/// <summary>
	/// Set the value and copy the box that holds it back to its owner
	/// </summary>
	public abstract void SetDeferred(object? inValue);
}

/// <summary>
/// A field of a class instance or of a boxed struct
/// </summary>
internal sealed class OSFieldLocation : OSLocation
{
	private readonly object mOwner;
	private readonly FieldInfo mField;
	private readonly OSLocation? mOwnerLocation;									///< Set when mOwner is a boxed struct

	public OSFieldLocation(object inOwner, FieldInfo inField, OSLocation? inOwnerLocation)
	{
		mOwner = inOwner;
		mField = inField;
		mOwnerLocation = inOwner.GetType().IsValueType ? inOwnerLocation : null;
	}

	public override object? Get() => mField.GetValue(mOwner);
	public override void Set(object? inValue) => mField.SetValue(mOwner, inValue);

	public override void SetDeferred(object? inValue)
	{
		Set(inValue);
		mOwnerLocation?.SetDeferred(mOwner);
	}
}

/// <summary>
/// A field inside the value of a field of a class instance or of a boxed struct (a member of a member)
/// </summary>
internal sealed class OSNestedFieldLocation : OSLocation
{
	private readonly object mOwner;
	private readonly FieldInfo mOuter;
	private readonly FieldInfo mMember;
	private readonly OSLocation? mOwnerLocation;									///< Set when mOwner is a boxed struct

	public OSNestedFieldLocation(object inOwner, FieldInfo inOuter, FieldInfo inMember, OSLocation? inOwnerLocation)
	{
		mOwner = inOwner;
		mOuter = inOuter;
		mMember = inMember;
		mOwnerLocation = inOwner.GetType().IsValueType ? inOwnerLocation : null;
	}

	public override object? Get() => mMember.GetValue(mOuter.GetValue(mOwner));

	public override void Set(object? inValue)
	{
		object? outer = mOuter.GetValue(mOwner);
		mMember.SetValue(outer, inValue);
		if (mOuter.FieldType.IsValueType)
			mOuter.SetValue(mOwner, outer);
	}

	public override void SetDeferred(object? inValue)
	{
		Set(inValue);
		mOwnerLocation?.SetDeferred(mOwner);
	}
}

/// <summary>
/// An element of a List
/// </summary>
internal sealed class OSListElementLocation : OSLocation
{
	private readonly IList mList;
	private readonly int mIndex;

	public OSListElementLocation(IList inList, int inIndex)
	{
		mList = inList;
		mIndex = inIndex;
	}

	public override object? Get() => mList[mIndex];
	public override void Set(object? inValue) => mList[mIndex] = inValue;
	public override void SetDeferred(object? inValue) => Set(inValue);
}

/// <summary>
/// An element of an array
/// </summary>
internal sealed class OSArrayElementLocation : OSLocation
{
	private readonly Array mArray;
	private readonly int mIndex;

	public OSArrayElementLocation(Array inArray, int inIndex)
	{
		mArray = inArray;
		mIndex = inIndex;
	}

	public override object? Get() => mArray.GetValue(mIndex);
	public override void Set(object? inValue) => mArray.SetValue(inValue, mIndex);
	public override void SetDeferred(object? inValue) => Set(inValue);
}

/// <summary>
/// An element of a boxed inline array or StaticArray
/// </summary>
internal sealed class OSSpanElementLocation : OSLocation
{
	private readonly OSSpanAccessor mAccessor;
	private readonly object mBox;
	private readonly int mIndex;
	private readonly OSLocation mBoxLocation;

	public OSSpanElementLocation(OSSpanAccessor inAccessor, object inBox, int inIndex, OSLocation inBoxLocation)
	{
		mAccessor = inAccessor;
		mBox = inBox;
		mIndex = inIndex;
		mBoxLocation = inBoxLocation;
	}

	public override object? Get() => mAccessor.Get(mBox, mIndex);
	public override void Set(object? inValue) => mAccessor.Set(mBox, mIndex, inValue);

	public override void SetDeferred(object? inValue)
	{
		Set(inValue);
		mBoxLocation.SetDeferred(mBox);
	}
}

/// <summary>
/// A value that is not stored anywhere else yet (the main object)
/// </summary>
internal sealed class OSValueLocation : OSLocation
{
	public object? mValue;

	public OSValueLocation(object? inValue)
	{
		mValue = inValue;
	}

	public override object? Get() => mValue;
	public override void Set(object? inValue) => mValue = inValue;
	public override void SetDeferred(object? inValue) => Set(inValue);
}

/// <summary>
/// Element access in a boxed inline array or StaticArray, modifying the box in place
/// </summary>
internal abstract class OSSpanAccessor
{
	public abstract object? Get(object inBox, int inIndex);
	public abstract void Set(object inBox, int inIndex, object? inValue);
}

/// <summary>
/// The elements of a boxed inline array: its storage from the array's declaration, each element through the element's access
/// </summary>
internal sealed class OSInlineArrayAccessor : OSSpanAccessor
{
	private readonly OSInlineArrayAccess mArray;
	private readonly OSElementAccess mElement;

	public OSInlineArrayAccessor(OSInlineArrayAccess inArray, OSElementAccess inElement)
	{
		mArray = inArray;
		mElement = inElement;
	}

	public override object? Get(object inBox, int inIndex)
	{
		Assert((uint)inIndex < (uint)mArray.mLength);
		return mElement.Get(ref mArray.GetStorage(inBox), inIndex);
	}

	public override void Set(object inBox, int inIndex, object? inValue)
	{
		Assert((uint)inIndex < (uint)mArray.mLength);
		mElement.Set(ref mArray.GetStorage(inBox), inIndex, inValue);
	}
}

/// <summary>
/// The elements of a boxed StaticArray, through IStaticArray
/// </summary>
internal sealed class OSStaticArrayAccessor : OSSpanAccessor
{
	public static readonly OSStaticArrayAccessor sInstance = new OSStaticArrayAccessor();

	public override object? Get(object inBox, int inIndex) => ((IStaticArray)inBox).GetElement(inIndex);
	public override void Set(object inBox, int inIndex, object? inValue) => ((IStaticArray)inBox).SetElement(inIndex, inValue);
}

/// <summary>
/// Values of one type without knowing it as a type argument: an element of contiguous storage (an inline array) as an object,
/// and the List<T> of the type. Created where the type is known statically (PortRTTI.Declare and the primitive table of OSType).
/// </summary>
internal abstract class OSElementAccess
{
	public abstract object? Get(ref byte inStorage, int inIndex);
	public abstract void Set(ref byte inStorage, int inIndex, object? inValue);
	public abstract IList CreateList();

	/// default(T) as an object, "" for a string
	public abstract object? CreateDefault();
}

internal sealed class OSElementAccess<T> : OSElementAccess
{
	public override object? Get(ref byte inStorage, int inIndex) => Unsafe.Add(ref Unsafe.As<byte, T>(ref inStorage), inIndex);
	public override void Set(ref byte inStorage, int inIndex, object? inValue) => Unsafe.Add(ref Unsafe.As<byte, T>(ref inStorage), inIndex) = (T)inValue!;
	public override IList CreateList() => new List<T>();
	public override object? CreateDefault() => typeof(T) == typeof(string) ? "" : default(T);
}

/// <summary>
/// An inline array (T[N] in a struct kind): its element type, its length and the storage of a boxed value
/// </summary>
internal abstract class OSInlineArrayAccess
{
	public readonly System.Type mElementType;
	public readonly int mLength;

	protected OSInlineArrayAccess(System.Type inElementType, int inLength)
	{
		mElementType = inElementType;
		mLength = inLength;
	}

	/// The first element of the array in the box, modified in place
	public abstract ref byte GetStorage(object inBox);
}

internal sealed class OSInlineArrayAccess<TArr> : OSInlineArrayAccess where TArr : struct
{
	public OSInlineArrayAccess(System.Type inElementType, int inLength) : base(inElementType, inLength)
	{
	}

	public override ref byte GetStorage(object inBox) => ref Unsafe.As<TArr, byte>(ref Unsafe.Unbox<TArr>(inBox));
}

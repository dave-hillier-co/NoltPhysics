// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

/// <summary>
/// ObjectStreamIn contains all logic for reading an object from disk. It is the base
/// class for the text and binary input streams (ObjectStreamTextIn and ObjectStreamBinaryIn).
/// </summary>
public abstract class ObjectStreamIn : IObjectStreamIn
{
	/// <summary>
	/// Main function to read an object from a stream
	/// </summary>
	public static bool sReadObject<T>(Stream inStream, out T? outObject)
	{
		outObject = default;

		// Create the input stream
		bool result = false;
		ObjectStreamIn? stream = ObjectStreamIn.Open(inStream);
		if (stream != null)
		{
			// Read the object
			object? o = stream.Read(typeof(T));
			outObject = o is T t ? t : default;
			result = (o != null);
		}
		return result;
	}

	// Main function to read an object from a stream (reference counting pointer version): the same function in C#

	/// <summary>
	/// Main function to read an object from a file
	/// </summary>
	public static bool sReadObject<T>(string fileName, out T? outObject)
	{
		outObject = default;
		FileStream stream;
		try
		{
			stream = new FileStream(fileName, FileMode.Open, FileAccess.Read, FileShare.Read);
		}
		catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException)
		{
			return false;
		}
		using (stream)
			return sReadObject(stream, out outObject);
	}

	// Main function to read an object from a file (reference counting pointer version): the same function in C#

	/// <summary>
	/// Main function to read an object from a string stream. The builder holds one byte per char (as std::string holds the bytes of a
	/// stringstream), which is how ObjectStreamOut.sWriteObject writes to a StringBuilder, so binary streams survive.
	/// </summary>
	public static bool sReadObject<T>(StringBuilder inStream, out T? outObject)
	{
		byte[] bytes = new byte[inStream.Length];
		for (int i = 0; i < bytes.Length; ++i)
			bytes[i] = (byte)inStream[i];
		using MemoryStream stream = new(bytes, false);
		return sReadObject(stream, out outObject);
	}

	//////////////////////////////////////////////////////
	// EVERYTHING BELOW THIS SHOULD NOT DIRECTLY BE CALLED
	//////////////////////////////////////////////////////

	///@name Serialization operations
	public object? Read(System.Type inRTTI)
	{
		// using ObjectSet = UnorderedSet<void *>;

		// Read all information on the stream
		object? mainObject = null;
		bool continueReading = true;
		for (;;)
		{
			// Get type of next operation
			EOSDataType dataType;
			if (!ReadDataType(out dataType))
				break;

			if (dataType == EOSDataType.Declare)
			{
				// Read type declaration
				if (!ReadRTTI())
				{
					Trace($"ObjectStreamIn: Fatal error while reading class description for class {OSType.sGetClassName(inRTTI)}.");
					continueReading = false;
					break;
				}
			}
			else if (dataType == EOSDataType.Object)
			{
				System.Type? rtti;
				object? @object = ReadObject(out rtti);
				if (mainObject == null && @object != null)
				{
					// This is the first and thus main object of the file.
					if (rtti!.IsAssignableTo(inRTTI))
					{
						// Object is of correct type
						mainObject = @object;
					}
					else
					{
						Trace($"ObjectStreamIn: Main object of different type. Expected {OSType.sGetClassName(inRTTI)}, but found {OSType.sGetClassName(rtti)}.");
						continueReading = false;
						break;
					}
				}
			}
			else
			{
				// Invalid or out of place token found
				Trace("ObjectStreamIn: Invalid or out of place token found.");
				continueReading = false;
				break;
			}
		}

		// Resolve links (pointer, references)
		if (continueReading)
		{
			// Resolve links
			HashSet<object> referencedObjects = new(ReferenceEqualityComparer.Instance);
			foreach (Link link in mUnresolvedLinks)
			{
				if (mIdentifierMap.TryGetValue(link.mIdentifier, out ObjectInfo objInfo) && objInfo.mRTTI.IsAssignableTo(link.mRTTI))
				{
					// Set pointer
					link.mPointer(objInfo.mInstance);

					// Increment refcount if it was a referencing pointer: there is no reference count in C#

					// Add referenced object to the list
					referencedObjects.Add(objInfo.mInstance);
				}
				else
				{
					// Referenced object not found, set pointer to nullptr
					Trace($"ObjectStreamIn: Setting incorrect pointer to class of type {OSType.sGetClassName(link.mRTTI)} to nullptr.");
					link.mPointer(null);
				}
			}

			// Release unreferenced objects except the main object
			foreach (KeyValuePair<uint32, ObjectInfo> j in mIdentifierMap)
			{
				ObjectInfo objInfo = j.Value;

				if (objInfo.mInstance != mainObject)
				{
					if (!referencedObjects.Contains(objInfo.mInstance))
					{
						Trace($"ObjectStreamIn: Releasing unreferenced object of type {OSType.sGetClassName(objInfo.mRTTI)}.");
						// obj_info.mRTTI->DestructObject(obj_info.mInstance): the garbage collector releases it
					}
				}
			}

			return mainObject;
		}
		else
		{
			// Release all objects if a fatal error occurred: the garbage collector releases them
			return null;
		}
	}

	public object? ReadObject(out System.Type? rtti)
	{
		rtti = null;

		// Read the object class
		object? @object = null;
		string className;
		if (ReadName(out className))
		{
			// Get class description
			if (mClassDescriptionMap.TryGetValue(className, out ClassDescription? classDesc))
			{
				// Read object identifier
				uint32 identifier;
				if (ReadIdentifier(out identifier))
				{
					// Check if this object can be read or must be skipped
					if (identifier != sNullIdentifier
						&& classDesc.mRTTI != null
						&& !classDesc.mRTTI.IsAbstract
						&& !classDesc.mRTTI.IsInterface)
					{
						// Create object instance
						rtti = classDesc.mRTTI;
						@object = PortRTTI.CreateObject(rtti)!;

						// Read object attributes
						if (ReadClassData(classDesc, @object, null))
						{
							// Add object to identifier map
							mIdentifierMap.TryAdd(identifier, new ObjectInfo(@object, rtti));
						}
						else
						{
							// Fatal error while reading attributes, release object
							@object = null;
						}
					}
					else
					{
						// Skip this object
						// TODO: This operation can fail, but there is no check yet
						Trace($"ObjectStreamIn: Found uncreatable object {className}.");
						ReadClassData(classDesc, null, null);
					}
				}
			}
			else
			{
				// TODO: This is a fatal error, but this function has no way of indicating this
				Trace($"ObjectStreamIn: Found object of unknown class {className}.");
			}
		}

		return @object;
	}

	public bool ReadRTTI()
	{
		// Read class name and find it's attribute info
		string className;
		if (!ReadName(out className))
			return false;

		// Find class
		System.Type? rtti = FindRTTI(className);
		if (rtti == null)
			Trace($"ObjectStreamIn: Unknown class: \"{className}\".");

		// Insert class description
		if (!mClassDescriptionMap.TryGetValue(className, out ClassDescription? classDesc))
		{
			classDesc = new ClassDescription(rtti);
			mClassDescriptionMap.Add(className, classDesc);
		}

		// Read the number of entries in the description
		uint32 count;
		if (!ReadCount(out count))
			return false;

		// Read the entries
		SerializableAttribute[]? attributes = classDesc.mRTTI != null ? SerializableAttribute.sGetAttributes(classDesc.mRTTI) : null;
		for (uint32 i = 0; i < count; ++i)
		{
			AttributeDescription attribute = new();

			// Read name
			string attributeName;
			if (!ReadName(out attributeName))
				return false;

			// Read type
			if (!ReadDataType(out attribute.mSourceType))
				return false;

			// Read array depth
			while (attribute.mSourceType == EOSDataType.Array)
			{
				++attribute.mArrayDepth;
				if (!ReadDataType(out attribute.mSourceType))
					return false;
			}

			// Read instance/pointer class name
			if ((attribute.mSourceType == EOSDataType.Instance || attribute.mSourceType == EOSDataType.Pointer)
				&& !ReadName(out attribute.mClassName))
				return false;

			// Find attribute in rtti
			if (attributes != null)
			{
				// Find attribute index
				for (int idx = 0; idx < attributes.Length; ++idx)
				{
					SerializableAttribute attr = attributes[idx];
					if (string.CompareOrdinal(attributeName, attr.GetName()) == 0)
					{
						attribute.mIndex = idx;
						break;
					}
				}

				// Check if attribute is of expected type
				if (attribute.mIndex >= 0)
				{
					SerializableAttribute attr = attributes[attribute.mIndex];
					if (attr.IsType(attribute.mArrayDepth, attribute.mSourceType, attribute.mClassName))
					{
						// No conversion needed
						attribute.mDestinationType = attribute.mSourceType;
					}
					else if (attribute.mArrayDepth == 0 && attribute.mClassName.Length == 0)
					{
						// Try to apply type conversions
						if (attribute.mSourceType == EOSDataType.T_Vec3 && attr.IsType(0, EOSDataType.T_DVec3, ""))
							attribute.mDestinationType = EOSDataType.T_DVec3;
						else if (attribute.mSourceType == EOSDataType.T_DVec3 && attr.IsType(0, EOSDataType.T_Vec3, ""))
							attribute.mDestinationType = EOSDataType.T_Vec3;
						else
							attribute.mIndex = -1;
					}
					else
					{
						// No conversion exists
						attribute.mIndex = -1;
					}
				}
			}

			// Add attribute to the class description
			classDesc.mAttributes.Add(attribute);
		}

		return true;
	}

	public override bool ReadClassData(string className, object? instance) => ReadClassData(className, instance, null);

	internal override bool ReadClassData(string className, object? instance, OSLocation? instanceLocation)
	{
		// Find the class description
		if (mClassDescriptionMap.TryGetValue(className, out ClassDescription? i))
			return ReadClassData(i, instance, instanceLocation);

		return false;
	}

	private bool ReadClassData(ClassDescription classDesc, object? instance, OSLocation? instanceLocation)
	{
		// Read data for this class
		bool continueReading = true;

		SerializableAttribute[]? attributes = classDesc.mRTTI != null ? SerializableAttribute.sGetAttributes(classDesc.mRTTI) : null;
		foreach (AttributeDescription attrDesc in classDesc.mAttributes)
		{
			// Read or skip the attribute data
			if (attrDesc.mIndex >= 0 && instance != null)
			{
				SerializableAttribute attr = attributes![attrDesc.mIndex];
				if (attrDesc.mSourceType == attrDesc.mDestinationType)
				{
					continueReading = attr.ReadData(this, instance, instanceLocation);
				}
				else if (attrDesc.mSourceType == EOSDataType.T_Vec3 && attrDesc.mDestinationType == EOSDataType.T_DVec3)
				{
					// Vec3 to DVec3
					Vec3 tmp;
					continueReading = ReadPrimitiveData(out tmp);
					if (continueReading)
						attr.SetMemberValue(instance, instanceLocation, new DVec3(tmp));
				}
				else if (attrDesc.mSourceType == EOSDataType.T_DVec3 && attrDesc.mDestinationType == EOSDataType.T_Vec3)
				{
					// DVec3 to Vec3
					DVec3 tmp;
					continueReading = ReadPrimitiveData(out tmp);
					if (continueReading)
						attr.SetMemberValue(instance, instanceLocation, (Vec3)tmp);
				}
				else
				{
					Assert(false); // Unknown conversion
					continueReading = SkipAttributeData(attrDesc.mArrayDepth, attrDesc.mSourceType, attrDesc.mClassName);
				}
			}
			else
				continueReading = SkipAttributeData(attrDesc.mArrayDepth, attrDesc.mSourceType, attrDesc.mClassName);

			if (!continueReading)
				break;
		}

		return continueReading;
	}

	public override bool ReadPointerData(System.Type rtti, Action<object?> pointer)
	{
		uint32 identifier;
		if (ReadIdentifier(out identifier))
		{
			if (identifier == sNullIdentifier)
			{
				// Set nullptr pointer: the source assigns its local parameter, so the member keeps its value
			}
			else
			{
				// Put pointer on the list to be resolved later on
				Link link = new();
				link.mPointer = pointer;
				link.mIdentifier = identifier;
				link.mRTTI = rtti;
				mUnresolvedLinks.Add(link);
			}

			return true;
		}

		return false;
	}

	public bool SkipAttributeData(int arrayDepth, EOSDataType dataType, string className)
	{
		bool continueReading = true;

		// Get number of items to read
		uint32 count = 1;
		for (; arrayDepth > 0; --arrayDepth)
		{
			uint32 temporary;
			if (ReadCount(out temporary))
			{
				// Multiply for multi dimensional arrays
				count *= temporary;
			}
			else
			{
				// Fatal error while reading array size
				continueReading = false;
				break;
			}
		}

		// Read data for all items
		if (continueReading)
		{
			if (dataType == EOSDataType.Instance)
			{
				// Get the class description
				if (mClassDescriptionMap.TryGetValue(className, out ClassDescription? i))
				{
					for (; count > 0 && continueReading; --count)
						continueReading = ReadClassData(i, null, null);
				}
				else
				{
					continueReading = false;
					Trace($"ObjectStreamIn: Found instance of unknown class {className}.");
				}
			}
			else
			{
				for (; count > 0 && continueReading; --count)
				{
					switch (dataType)
					{
					case EOSDataType.Pointer:
						{
							uint32 temporary;
							continueReading = ReadIdentifier(out temporary);
							break;
						}

					case EOSDataType.T_uint8:
						{
							uint8 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_uint16:
						{
							uint16 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_int:
						{
							int temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_uint32:
						{
							uint32 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_uint64:
						{
							uint64 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_float:
						{
							float temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_double:
						{
							double temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_bool:
						{
							bool temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_String:
						{
							string temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Float3:
						{
							Float3 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Float4:
						{
							Float4 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Double3:
						{
							Double3 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Vec3:
						{
							Vec3 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_DVec3:
						{
							DVec3 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Vec4:
						{
							Vec4 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_UVec4:
						{
							UVec4 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Quat:
						{
							Quat temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Mat44:
						{
							Mat44 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_DMat44:
						{
							DMat44 temporary;
							continueReading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.Array:
					case EOSDataType.Object:
					case EOSDataType.Declare:
					case EOSDataType.Instance:
					case EOSDataType.Invalid:
					default:
						continueReading = false;
						break;
					}
				}
			}
		}

		return continueReading;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	protected ObjectStreamIn(Stream stream)
	{
		mStream = stream;
	}

	/// <summary>
	/// Determine the type and version of an object stream
	/// </summary>
	protected static bool GetInfo(Stream stream, out EStreamType type, out int version, out int revision)
	{
		type = EStreamType.Text;
		version = 0;
		revision = 0;

		// Read header and check if it is the correct format, e.g. "TOS 1.00"
		byte[] header = new byte[9];
		try
		{
			stream.ReadAtLeast(header.AsSpan(0, 8), 8, false);
		}
		catch (Exception e) when (e is IOException || e is NotSupportedException || e is ObjectDisposedException)
		{
		}
		if ((header[0] == 'B' || header[0] == 'T') && header[1] == 'O' && header[2] == 'S'
			&& (header[3] == ' ' || sIsDigit(header[3])) && sIsDigit(header[4])
			&& header[5] == '.' && sIsDigit(header[6]) && sIsDigit(header[7]))
		{
			// Check if this is a binary or text objectfile
			switch (header[0])
			{
			case (byte)'T':	type = ObjectStream.EStreamType.Text;		break;
			case (byte)'B':	type = ObjectStream.EStreamType.Binary;		break;
			default:		Assert(false);									break;
			}

			// Extract version and revision
			header[5] = 0;
			version = sAtoi(header, 3);
			revision = sAtoi(header, 6);

			return true;
		}

		Trace("ObjectStreamIn: Not a valid object stream.");
		return false;
	}

	/// <summary>
	/// Static constructor
	/// </summary>
	protected static ObjectStreamIn? Open(Stream stream)
	{
		// Check if file is an ObjectStream of the correct version and revision
		EStreamType type;
		int version;
		int revision;
		if (GetInfo(stream, out type, out version, out revision))
		{
			if (version == sVersion && revision == sRevision)
			{
				// Create an input stream of the correct type
				switch (type)
				{
				case EStreamType.Text:		return new ObjectStreamTextIn(stream);
				case EStreamType.Binary:	return new ObjectStreamBinaryIn(stream);
				default:					Assert(false); break;
				}
			}
			else
			{
				Trace($"ObjectStreamIn: Different version stream ({version}.{revision:00}, expected {sVersion}.{sRevision:00}).");
			}
		}

		return null;
	}

	protected Stream mStream;

	// The source's istream fail state: .NET streams throw or return short counts instead
	private bool mFail;

	/// <summary>
	/// istream::read: true when all bytes were read. A short read puts the stream in the fail state, after which every read fails.
	/// </summary>
	protected bool StreamRead(Span<byte> data)
	{
		if (mFail)
			return false;
		try
		{
			if (mStream.ReadAtLeast(data, data.Length, false) == data.Length)
				return true;
		}
		catch (Exception e) when (e is IOException || e is NotSupportedException || e is ObjectDisposedException)
		{
		}
		mFail = true;
		return false;
	}

	/// <summary>
	/// istream::get followed by an eof test: false at the end of the stream
	/// </summary>
	protected bool StreamGet(out byte outByte)
	{
		outByte = 0;
		if (mFail)
			return false;
		int b;
		try
		{
			b = mStream.ReadByte();
		}
		catch (Exception e) when (e is IOException || e is NotSupportedException || e is ObjectDisposedException)
		{
			b = -1;
		}
		if (b < 0)
		{
			mFail = true;
			return false;
		}
		outByte = (byte)b;
		return true;
	}

	private static bool sIsDigit(byte c) => c >= '0' && c <= '9';

	// atoi on a zero terminated run of the header
	private static int sAtoi(byte[] buffer, int start)
	{
		int i = start;
		while (i < buffer.Length && buffer[i] == ' ')
			++i;
		int result = 0;
		while (i < buffer.Length && sIsDigit(buffer[i]))
			result = result * 10 + (buffer[i++] - '0');
		return result;
	}

	// Factory::sInstance->Find(name). Factory keys a type by its C# name and registers only the attribute types it recognises, so a
	// nested class (stream name Outer::Inner) or a type reachable only through attributes is also searched for among the attribute
	// types of the registered classes, which is the set the source's Factory::Register reaches.
	private System.Type? FindRTTI(string name)
	{
		if (Factory.sInstance == null)
			return null;
		Factory factory = Factory.sInstance;

		System.Type? rtti = factory.Find(name);
		if (rtti != null && OSType.sGetClassName(rtti) == name)
			return rtti;

		if (mReachableClasses == null)
		{
			mReachableClasses = new Dictionary<string, System.Type>();
			Queue<System.Type> queue = new(factory.GetAllClasses());
			HashSet<System.Type> visited = new();
			while (queue.Count > 0)
			{
				System.Type t = queue.Dequeue();
				if (!visited.Add(t))
					continue;
				mReachableClasses.TryAdd(OSType.sGetClassName(t), t);
				if (PortRTTI.GetBaseClassCount(t) > 0)
					queue.Enqueue(t.BaseType!);
				foreach (SerializableAttribute a in SerializableAttribute.sGetAttributes(t))
				{
					System.Type? m = a.GetMemberPrimitiveType();
					if (m != null)
						queue.Enqueue(m);
				}
			}
		}

		return mReachableClasses.TryGetValue(name, out System.Type? found) ? found : null;
	}

	private Dictionary<string, System.Type>? mReachableClasses;

	/// Class descriptions
	private sealed class AttributeDescription
	{
		public int mArrayDepth = 0;
		public EOSDataType mSourceType = EOSDataType.Invalid;
		public EOSDataType mDestinationType = EOSDataType.Invalid;
		public string mClassName = "";
		public int mIndex = -1;
	}

	private sealed class ClassDescription
	{
		public ClassDescription(System.Type? rtti)
		{
			mRTTI = rtti;
		}

		public System.Type? mRTTI = null;
		public List<AttributeDescription> mAttributes = new();
	}

	private struct ObjectInfo
	{
		public ObjectInfo(object instance, System.Type rtti)
		{
			mInstance = instance;
			mRTTI = rtti;
		}

		public object mInstance;
		public System.Type mRTTI;
	}

	private struct Link
	{
		public Action<object?> mPointer;
		public uint32 mIdentifier;
		public System.Type mRTTI;
	}

	// using IdentifierMap = UnorderedMap<Identifier, ObjectInfo>;
	// using ClassDescriptionMap = UnorderedMap<String, ClassDescription>;

	private readonly Dictionary<string, ClassDescription> mClassDescriptionMap = new();
	private readonly Dictionary<uint32, ObjectInfo> mIdentifierMap = new();			///< Links identifier to an object pointer
	private readonly List<Link> mUnresolvedLinks = new();												///< All pointers (links) are resolved after reading the entire file, e.g. when all object exist
}

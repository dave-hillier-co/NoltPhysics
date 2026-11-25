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
	public static bool sReadObject<T>(string inFileName, out T? outObject)
	{
		outObject = default;
		FileStream stream;
		try
		{
			stream = new FileStream(inFileName, FileMode.Open, FileAccess.Read, FileShare.Read);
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
		using MemoryStream stream = new MemoryStream(bytes, false);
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
		object? main_object = null;
		bool continue_reading = true;
		for (;;)
		{
			// Get type of next operation
			EOSDataType data_type;
			if (!ReadDataType(out data_type))
				break;

			if (data_type == EOSDataType.Declare)
			{
				// Read type declaration
				if (!ReadRTTI())
				{
					Trace("ObjectStreamIn: Fatal error while reading class description for class %s.", OSType.sGetClassName(inRTTI));
					continue_reading = false;
					break;
				}
			}
			else if (data_type == EOSDataType.Object)
			{
				System.Type? rtti;
				object? @object = ReadObject(out rtti);
				if (main_object == null && @object != null)
				{
					// This is the first and thus main object of the file.
					if (rtti!.IsAssignableTo(inRTTI))
					{
						// Object is of correct type
						main_object = @object;
					}
					else
					{
						Trace("ObjectStreamIn: Main object of different type. Expected %s, but found %s.", OSType.sGetClassName(inRTTI), OSType.sGetClassName(rtti));
						continue_reading = false;
						break;
					}
				}
			}
			else
			{
				// Invalid or out of place token found
				Trace("ObjectStreamIn: Invalid or out of place token found.");
				continue_reading = false;
				break;
			}
		}

		// Resolve links (pointer, references)
		if (continue_reading)
		{
			// Resolve links
			HashSet<object> referenced_objects = new HashSet<object>(ReferenceEqualityComparer.Instance);
			foreach (Link link in mUnresolvedLinks)
			{
				if (mIdentifierMap.TryGetValue(link.mIdentifier, out ObjectInfo obj_info) && obj_info.mRTTI.IsAssignableTo(link.mRTTI))
				{
					// Set pointer
					link.mPointer(obj_info.mInstance);

					// Increment refcount if it was a referencing pointer: there is no reference count in C#

					// Add referenced object to the list
					referenced_objects.Add(obj_info.mInstance);
				}
				else
				{
					// Referenced object not found, set pointer to nullptr
					Trace("ObjectStreamIn: Setting incorrect pointer to class of type %s to nullptr.", OSType.sGetClassName(link.mRTTI));
					link.mPointer(null);
				}
			}

			// Release unreferenced objects except the main object
			foreach (KeyValuePair<uint32, ObjectInfo> j in mIdentifierMap)
			{
				ObjectInfo obj_info = j.Value;

				if (obj_info.mInstance != main_object)
				{
					if (!referenced_objects.Contains(obj_info.mInstance))
					{
						Trace("ObjectStreamIn: Releasing unreferenced object of type %s.", OSType.sGetClassName(obj_info.mRTTI));
						// obj_info.mRTTI->DestructObject(obj_info.mInstance): the garbage collector releases it
					}
				}
			}

			return main_object;
		}
		else
		{
			// Release all objects if a fatal error occurred: the garbage collector releases them
			return null;
		}
	}

	public object? ReadObject(out System.Type? outRTTI)
	{
		outRTTI = null;

		// Read the object class
		object? @object = null;
		string class_name;
		if (ReadName(out class_name))
		{
			// Get class description
			if (mClassDescriptionMap.TryGetValue(class_name, out ClassDescription? class_desc))
			{
				// Read object identifier
				uint32 identifier;
				if (ReadIdentifier(out identifier))
				{
					// Check if this object can be read or must be skipped
					if (identifier != sNullIdentifier
						&& class_desc.mRTTI != null
						&& !class_desc.mRTTI.IsAbstract
						&& !class_desc.mRTTI.IsInterface)
					{
						// Create object instance
						outRTTI = class_desc.mRTTI;
						@object = Activator.CreateInstance(outRTTI, true)!;

						// Read object attributes
						if (ReadClassData(class_desc, @object, null))
						{
							// Add object to identifier map
							mIdentifierMap.TryAdd(identifier, new ObjectInfo(@object, outRTTI));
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
						Trace("ObjectStreamIn: Found uncreatable object %s.", class_name);
						ReadClassData(class_desc, null, null);
					}
				}
			}
			else
			{
				// TODO: This is a fatal error, but this function has no way of indicating this
				Trace("ObjectStreamIn: Found object of unknown class %s.", class_name);
			}
		}

		return @object;
	}

	public bool ReadRTTI()
	{
		// Read class name and find it's attribute info
		string class_name;
		if (!ReadName(out class_name))
			return false;

		// Find class
		System.Type? rtti = FindRTTI(class_name);
		if (rtti == null)
			Trace("ObjectStreamIn: Unknown class: \"%s\".", class_name);

		// Insert class description
		if (!mClassDescriptionMap.TryGetValue(class_name, out ClassDescription? class_desc))
		{
			class_desc = new ClassDescription(rtti);
			mClassDescriptionMap.Add(class_name, class_desc);
		}

		// Read the number of entries in the description
		uint32 count;
		if (!ReadCount(out count))
			return false;

		// Read the entries
		SerializableAttribute[]? attributes = class_desc.mRTTI != null ? SerializableAttribute.sGetAttributes(class_desc.mRTTI) : null;
		for (uint32 i = 0; i < count; ++i)
		{
			AttributeDescription attribute = new AttributeDescription();

			// Read name
			string attribute_name;
			if (!ReadName(out attribute_name))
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
					if (string.CompareOrdinal(attribute_name, attr.GetName()) == 0)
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
			class_desc.mAttributes.Add(attribute);
		}

		return true;
	}

	public override bool ReadClassData(string inClassName, object? inInstance)
	{
		return ReadClassData(inClassName, inInstance, null);
	}

	internal override bool ReadClassData(string inClassName, object? inInstance, OSLocation? inInstanceLocation)
	{
		// Find the class description
		if (mClassDescriptionMap.TryGetValue(inClassName, out ClassDescription? i))
			return ReadClassData(i, inInstance, inInstanceLocation);

		return false;
	}

	private bool ReadClassData(ClassDescription inClassDesc, object? inInstance, OSLocation? inInstanceLocation)
	{
		// Read data for this class
		bool continue_reading = true;

		SerializableAttribute[]? attributes = inClassDesc.mRTTI != null ? SerializableAttribute.sGetAttributes(inClassDesc.mRTTI) : null;
		foreach (AttributeDescription attr_desc in inClassDesc.mAttributes)
		{
			// Read or skip the attribute data
			if (attr_desc.mIndex >= 0 && inInstance != null)
			{
				SerializableAttribute attr = attributes![attr_desc.mIndex];
				if (attr_desc.mSourceType == attr_desc.mDestinationType)
				{
					continue_reading = attr.ReadData(this, inInstance, inInstanceLocation);
				}
				else if (attr_desc.mSourceType == EOSDataType.T_Vec3 && attr_desc.mDestinationType == EOSDataType.T_DVec3)
				{
					// Vec3 to DVec3
					Vec3 tmp;
					continue_reading = ReadPrimitiveData(out tmp);
					if (continue_reading)
						attr.SetMemberValue(inInstance, inInstanceLocation, new DVec3(tmp));
				}
				else if (attr_desc.mSourceType == EOSDataType.T_DVec3 && attr_desc.mDestinationType == EOSDataType.T_Vec3)
				{
					// DVec3 to Vec3
					DVec3 tmp;
					continue_reading = ReadPrimitiveData(out tmp);
					if (continue_reading)
						attr.SetMemberValue(inInstance, inInstanceLocation, (Vec3)tmp);
				}
				else
				{
					Assert(false); // Unknown conversion
					continue_reading = SkipAttributeData(attr_desc.mArrayDepth, attr_desc.mSourceType, attr_desc.mClassName);
				}
			}
			else
				continue_reading = SkipAttributeData(attr_desc.mArrayDepth, attr_desc.mSourceType, attr_desc.mClassName);

			if (!continue_reading)
				break;
		}

		return continue_reading;
	}

	public override bool ReadPointerData(System.Type inRTTI, Action<object?> inPointer)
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
				Link link = new Link();
				link.mPointer = inPointer;
				link.mIdentifier = identifier;
				link.mRTTI = inRTTI;
				mUnresolvedLinks.Add(link);
			}

			return true;
		}

		return false;
	}

	public bool SkipAttributeData(int inArrayDepth, EOSDataType inDataType, string inClassName)
	{
		bool continue_reading = true;

		// Get number of items to read
		uint32 count = 1;
		for (; inArrayDepth > 0; --inArrayDepth)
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
				continue_reading = false;
				break;
			}
		}

		// Read data for all items
		if (continue_reading)
		{
			if (inDataType == EOSDataType.Instance)
			{
				// Get the class description
				if (mClassDescriptionMap.TryGetValue(inClassName, out ClassDescription? i))
				{
					for (; count > 0 && continue_reading; --count)
						continue_reading = ReadClassData(i, null, null);
				}
				else
				{
					continue_reading = false;
					Trace("ObjectStreamIn: Found instance of unknown class %s.", inClassName);
				}
			}
			else
			{
				for (; count > 0 && continue_reading; --count)
				{
					switch (inDataType)
					{
					case EOSDataType.Pointer:
						{
							uint32 temporary;
							continue_reading = ReadIdentifier(out temporary);
							break;
						}

					case EOSDataType.T_uint8:
						{
							uint8 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_uint16:
						{
							uint16 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_int:
						{
							int temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_uint32:
						{
							uint32 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_uint64:
						{
							uint64 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_float:
						{
							float temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_double:
						{
							double temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_bool:
						{
							bool temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_String:
						{
							string temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Float3:
						{
							Float3 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Float4:
						{
							Float4 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Double3:
						{
							Double3 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Vec3:
						{
							Vec3 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_DVec3:
						{
							DVec3 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Vec4:
						{
							Vec4 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_UVec4:
						{
							UVec4 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Quat:
						{
							Quat temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_Mat44:
						{
							Mat44 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.T_DMat44:
						{
							DMat44 temporary;
							continue_reading = ReadPrimitiveData(out temporary);
							break;
						}

					case EOSDataType.Array:
					case EOSDataType.Object:
					case EOSDataType.Declare:
					case EOSDataType.Instance:
					case EOSDataType.Invalid:
					default:
						continue_reading = false;
						break;
					}
				}
			}
		}

		return continue_reading;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	protected ObjectStreamIn(Stream inStream)
	{
		mStream = inStream;
	}

	/// <summary>
	/// Determine the type and version of an object stream
	/// </summary>
	protected static bool GetInfo(Stream inStream, out EStreamType outType, out int outVersion, out int outRevision)
	{
		outType = EStreamType.Text;
		outVersion = 0;
		outRevision = 0;

		// Read header and check if it is the correct format, e.g. "TOS 1.00"
		byte[] header = new byte[9];
		try
		{
			inStream.ReadAtLeast(header.AsSpan(0, 8), 8, false);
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
			case (byte)'T':	outType = ObjectStream.EStreamType.Text;		break;
			case (byte)'B':	outType = ObjectStream.EStreamType.Binary;		break;
			default:		Assert(false);									break;
			}

			// Extract version and revision
			header[5] = 0;
			outVersion = sAtoi(header, 3);
			outRevision = sAtoi(header, 6);

			return true;
		}

		Trace("ObjectStreamIn: Not a valid object stream.");
		return false;
	}

	/// <summary>
	/// Static constructor
	/// </summary>
	protected static ObjectStreamIn? Open(Stream inStream)
	{
		// Check if file is an ObjectStream of the correct version and revision
		EStreamType type;
		int version;
		int revision;
		if (GetInfo(inStream, out type, out version, out revision))
		{
			if (version == sVersion && revision == sRevision)
			{
				// Create an input stream of the correct type
				switch (type)
				{
				case EStreamType.Text:		return new ObjectStreamTextIn(inStream);
				case EStreamType.Binary:	return new ObjectStreamBinaryIn(inStream);
				default:					Assert(false); break;
				}
			}
			else
			{
				Trace("ObjectStreamIn: Different version stream (%d.%02d, expected %d.%02d).", version, revision, sVersion, sRevision);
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
	protected bool StreamRead(Span<byte> outData)
	{
		if (mFail)
			return false;
		try
		{
			if (mStream.ReadAtLeast(outData, outData.Length, false) == outData.Length)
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

	private static bool sIsDigit(byte inC) => inC >= '0' && inC <= '9';

	// atoi on a zero terminated run of the header
	private static int sAtoi(byte[] inBuffer, int inStart)
	{
		int i = inStart;
		while (i < inBuffer.Length && inBuffer[i] == ' ')
			++i;
		int result = 0;
		while (i < inBuffer.Length && sIsDigit(inBuffer[i]))
			result = result * 10 + (inBuffer[i++] - '0');
		return result;
	}

	// Factory::sInstance->Find(name). Factory keys a type by its C# name and registers only the attribute types it recognises, so a
	// nested class (stream name Outer::Inner) or a type reachable only through attributes is also searched for among the attribute
	// types of the registered classes, which is the set the source's Factory::Register reaches.
	private System.Type? FindRTTI(string inName)
	{
		if (Factory.sInstance == null)
			return null;
		Factory factory = Factory.sInstance;

		System.Type? rtti = factory.Find(inName);
		if (rtti != null && OSType.sGetClassName(rtti) == inName)
			return rtti;

		if (mReachableClasses == null)
		{
			mReachableClasses = new Dictionary<string, System.Type>();
			Queue<System.Type> queue = new Queue<System.Type>(factory.GetAllClasses());
			HashSet<System.Type> visited = new HashSet<System.Type>();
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

		return mReachableClasses.TryGetValue(inName, out System.Type? found) ? found : null;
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
		public ClassDescription(System.Type? inRTTI)
		{
			mRTTI = inRTTI;
		}

		public System.Type? mRTTI = null;
		public List<AttributeDescription> mAttributes = new List<AttributeDescription>();
	}

	private struct ObjectInfo
	{
		public ObjectInfo(object inInstance, System.Type inRTTI)
		{
			mInstance = inInstance;
			mRTTI = inRTTI;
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

	private Dictionary<string, ClassDescription> mClassDescriptionMap = new Dictionary<string, ClassDescription>();
	private Dictionary<uint32, ObjectInfo> mIdentifierMap = new Dictionary<uint32, ObjectInfo>();			///< Links identifier to an object pointer
	private List<Link> mUnresolvedLinks = new List<Link>();												///< All pointers (links) are resolved after reading the entire file, e.g. when all object exist
}

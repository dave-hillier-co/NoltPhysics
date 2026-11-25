// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System.Text;

namespace Nolt;

/// <summary>
/// ObjectStreamOut contains all logic for writing an object to disk. It is the base
/// class for the text and binary output streams (ObjectStreamTextOut and ObjectStreamBinaryOut).
/// </summary>
public abstract class ObjectStreamOut : IObjectStreamOut
{
	/// <summary>
	/// Main function to write an object to a stream
	/// </summary>
	public static bool sWriteObject<T>(Stream inStream, ObjectStream.EStreamType inType, T inObject)
	{
		// Create the output stream
		bool result = false;
		ObjectStreamOut? stream = ObjectStreamOut.Open(inType, inStream);
		if (stream != null)
		{
			// Write the object to the stream
			object @object = inObject!;
			result = stream.Write(@object, @object.GetType());
		}

		return result;
	}

	/// <summary>
	/// Main function to write an object to a file
	/// </summary>
	public static bool sWriteObject<T>(string inFileName, ObjectStream.EStreamType inType, T inObject)
	{
		FileStream stream;
		try
		{
			stream = new FileStream(inFileName, FileMode.Create, FileAccess.Write, FileShare.None);
		}
		catch (Exception e) when (e is IOException || e is UnauthorizedAccessException || e is ArgumentException || e is NotSupportedException)
		{
			return false;
		}
		using (stream)
			return sWriteObject(stream, inType, inObject);
	}

	/// <summary>
	/// Main function to write an object to a string stream: each byte of the stream is appended as one char (as std::string holds the
	/// bytes of a stringstream), so binary streams survive. ObjectStreamIn.sReadObject reads it back.
	/// </summary>
	public static bool sWriteObject<T>(StringBuilder inStream, ObjectStream.EStreamType inType, T inObject)
	{
		using MemoryStream stream = new MemoryStream();
		bool result = sWriteObject(stream, inType, inObject);
		foreach (byte b in stream.ToArray())
			inStream.Append((char)b);
		return result;
	}

	//////////////////////////////////////////////////////
	// EVERYTHING BELOW THIS SHOULD NOT DIRECTLY BE CALLED
	//////////////////////////////////////////////////////

	///@name Serialization operations
	public bool Write(object inObject, System.Type inRTTI)
	{
		// Assign a new identifier to the object and write it
		mIdentifierMap.TryAdd(inObject, new ObjectInfo(mNextIdentifier, inRTTI));
		mNextIdentifier++;
		WriteObject(inObject);

		// Write all linked objects
		int cur = 0;
		for (; cur < mObjectQueue.Count && !mFail; ++cur)
			WriteObject(mObjectQueue[cur]);
		mObjectQueue.RemoveRange(0, cur);

		return !mFail;
	}

	public void WriteObject(object inObject)
	{
		// Find object identifier
		bool found = mIdentifierMap.TryGetValue(inObject, out ObjectInfo i);
		Assert(found);

		// Write class description and associated descriptions
		QueueRTTI(i.mRTTI);
		int cur = 0;
		for (; cur < mClassQueue.Count && !mFail; ++cur)
			WriteRTTI(mClassQueue[cur]);
		mClassQueue.RemoveRange(0, cur);

		HintNextItem();
		HintNextItem();

		// Write object header.
		WriteDataType(EOSDataType.Object);
		WriteName(OSType.sGetClassName(i.mRTTI));
		WriteIdentifier(i.mIdentifier);

		// Write attribute data
		WriteClassData(i.mRTTI, inObject);
	}

	public void QueueRTTI(System.Type inRTTI)
	{
		if (!mClassSet.Contains(inRTTI))
		{
			mClassSet.Add(inRTTI);
			mClassQueue.Add(inRTTI);
		}
	}

	public void WriteRTTI(System.Type inRTTI)
	{
		HintNextItem();
		HintNextItem();

		SerializableAttribute[] attributes = SerializableAttribute.sGetAttributes(inRTTI);

		// Write class header. E.g. in text mode: "class <name> <attr-count>"
		WriteDataType(EOSDataType.Declare);
		WriteName(OSType.sGetClassName(inRTTI));
		WriteCount((uint32)attributes.Length);

		// Write class attribute info
		HintIndentUp();
		for (int attr_index = 0; attr_index < attributes.Length; ++attr_index)
		{
			// Get attribute
			SerializableAttribute attr = attributes[attr_index];

			// Write definition of attribute class if undefined
			System.Type? rtti = attr.GetMemberPrimitiveType();
			if (rtti != null)
				QueueRTTI(rtti);

			HintNextItem();

			// Write attribute information.
			WriteName(attr.GetName());
			attr.WriteDataType(this);
		}
		HintIndentDown();
	}

	public override void WriteClassData(System.Type inRTTI, object inInstance)
	{
		Assert(inInstance != null);

		// Write attributes
		HintIndentUp();
		SerializableAttribute[] attributes = SerializableAttribute.sGetAttributes(inRTTI);
		for (int attr_index = 0; attr_index < attributes.Length; ++attr_index)
		{
			// Get attribute
			SerializableAttribute attr = attributes[attr_index];
			attr.WriteData(this, inInstance!);
		}
		HintIndentDown();
	}

	public override void WritePointerData(System.Type? inRTTI, object? inPointer)
	{
		uint32 identifier;

		if (inPointer != null)
		{
			// Check if this object has an identifier
			if (mIdentifierMap.TryGetValue(inPointer, out ObjectInfo i))
			{
				// Object already has an identifier
				identifier = i.mIdentifier;
			}
			else
			{
				// Assign a new identifier to this object and queue it for serialization
				identifier = mNextIdentifier++;
				mIdentifierMap.TryAdd(inPointer, new ObjectInfo(identifier, inRTTI!));
				mObjectQueue.Add(inPointer);
			}
		}
		else
		{
			// Write nullptr pointer
			identifier = sNullIdentifier;
		}

		// Write the identifier
		HintNextItem();
		WriteIdentifier(identifier);
	}

	/// <summary>
	/// Static constructor
	/// </summary>
	protected static ObjectStreamOut? Open(EStreamType inType, Stream inStream)
	{
		switch (inType)
		{
		case EStreamType.Text:		return new ObjectStreamTextOut(inStream);
		case EStreamType.Binary:	return new ObjectStreamBinaryOut(inStream);
		default:					Assert(false); break;
		}
		return null;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	protected ObjectStreamOut(Stream inStream)
	{
		mStream = inStream;

		// Add all primitives to the class set: the primitives have no class here, GetMemberPrimitiveType returns null for them
	}

	protected Stream mStream;

	// The source's ostream fail state: .NET streams throw instead
	private bool mFail;

	/// <summary>
	/// ostream::write. A failed write puts the stream in the fail state, after which nothing more is written.
	/// </summary>
	protected void StreamWrite(ReadOnlySpan<byte> inData)
	{
		if (mFail)
			return;
		try
		{
			mStream.Write(inData);
		}
		catch (Exception e) when (e is IOException || e is NotSupportedException || e is ObjectDisposedException)
		{
			mFail = true;
		}
	}

	private struct ObjectInfo
	{
		public ObjectInfo(uint32 inIdentifier, System.Type inRTTI)
		{
			mIdentifier = inIdentifier;
			mRTTI = inRTTI;
		}

		public uint32 mIdentifier;
		public System.Type mRTTI;
	}

	// using IdentifierMap = UnorderedMap<const void *, ObjectInfo>;
	// using ClassSet = UnorderedSet<const RTTI *>;
	// using ObjectQueue = Array<const void *>;
	// using ClassQueue = Array<const RTTI *>;

	private uint32 mNextIdentifier = sNullIdentifier + 1;															///< Next free identifier for this stream
	private Dictionary<object, ObjectInfo> mIdentifierMap = new Dictionary<object, ObjectInfo>(ReferenceEqualityComparer.Instance);	///< Links object pointer to an identifier
	private List<object> mObjectQueue = new List<object>();														///< Queue of objects to be written
	private HashSet<System.Type> mClassSet = new HashSet<System.Type>();											///< List of classes already written
	private List<System.Type> mClassQueue = new List<System.Type>();												///< List of classes waiting to be written
}

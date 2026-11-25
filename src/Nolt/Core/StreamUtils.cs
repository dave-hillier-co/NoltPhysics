// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class StreamUtils
{
	// Restore a single object by reading the hash of the type, constructing it and then calling the restore function
	public static Result<Type> RestoreObject<Type>(StreamIn inStream, System.Action<Type, StreamIn> inRestoreBinaryStateFunction)
	{
		Result<Type> result = new Result<Type>();

		// Read the hash of the type
		uint32 hash = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
		inStream.Read(ref hash);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to read type hash");
			return result;
		}

		// Get the RTTI for the type
		System.Type? rtti = Factory.sInstance.Find(hash);
		if (rtti == null)
		{
			result.SetError("Failed to create instance of type");
			return result;
		}

		// Construct and read the data of the type
		Type @object = (Type)Activator.CreateInstance(rtti);
		inRestoreBinaryStateFunction(@object, inStream);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to restore object");
			return result;
		}

		result.Set(@object);
		return result;
	}

	/// <summary>
	/// Save an object reference to a stream. Uses a map to map objects to IDs which is also used to prevent writing duplicates.
	/// </summary>
	public static void SaveObjectReference<Type>(StreamOut inStream, Type? inObject, Dictionary<Type, uint32>? ioObjectToIDMap) where Type : class, IBinarySaveable<Type>
	{
		if (ioObjectToIDMap == null || inObject == null)
		{
			// Write null ID
			inStream.Write(~(uint32)0);
		}
		else
		{
			if (ioObjectToIDMap.TryGetValue(inObject, out uint32 id))
			{
				// Existing object, write ID
				inStream.Write(id);
			}
			else
			{
				// New object, write the ID
				uint32 new_id = (uint32)ioObjectToIDMap.Count;
				CollectionsMarshal.GetValueRefOrAddDefault(ioObjectToIDMap, inObject, out _) = new_id;
				inStream.Write(new_id);

				// Write the object
				inObject.SaveBinaryState(inStream);
			}
		}
	}

	/// <summary>
	/// Restore an object reference from stream.
	/// </summary>
	public static Result<Type> RestoreObjectReference<Type>(StreamIn inStream, ref List<Type> ioIDToObjectMap) where Type : class, IBinarySaveable<Type>
	{
		Result<Type> result = new Result<Type>();

		// Read id
		uint32 id = ~(uint32)0;
		inStream.Read(ref id);

		// Check null
		if (id == ~(uint32)0)
		{
			result.Set(null);
			return result;
		}

		// Check if it already exists
		if (id >= (uint32)ioIDToObjectMap.Count)
		{
			// New object, restore it
			result = Type.sRestoreFromBinaryState(inStream);
			if (result.HasError())
				return result;
			JPH.Assert(id == (uint32)ioIDToObjectMap.Count);
			ioIDToObjectMap.Add(result.Get());
		}
		else
		{
			// Existing object filter
			result.Set(ioIDToObjectMap[(int)id]);
		}

		return result;
	}

	// Save an array of objects to a stream.
	public static void SaveObjectArray<ValueType>(StreamOut inStream, List<ValueType> inArray, Dictionary<ValueType, uint32>? ioObjectToIDMap) where ValueType : class, IBinarySaveable<ValueType>
	{
		uint32 len = (uint32)inArray.Count;
		inStream.Write(len);
		foreach (ValueType? value in inArray)
			SaveObjectReference(inStream, value, ioObjectToIDMap);
	}

	// Restore an array of objects from a stream.
	public static Result<List<ValueType>> RestoreObjectArray<ValueType>(StreamIn inStream, ref List<ValueType> ioIDToObjectMap) where ValueType : class, IBinarySaveable<ValueType>
	{
		Result<List<ValueType>> result = new Result<List<ValueType>>();

		uint32 len = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
		inStream.Read(ref len);
		if (inStream.IsEOF() || inStream.IsFailed())
		{
			result.SetError("Failed to read stream");
			return result;
		}

		List<ValueType> values = new List<ValueType>();
		values.EnsureCapacity((int)len);
		for (size_t i = 0; i < len; ++i)
		{
			Result<ValueType> value = RestoreObjectReference(inStream, ref ioIDToObjectMap);
			if (value.HasError())
			{
				result.SetError(value.GetError());
				return result;
			}
			values.Add(value.Get());
		}

		result.Set(values);
		return result;
	}
} // StreamUtils

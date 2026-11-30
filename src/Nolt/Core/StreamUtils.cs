// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

public static partial class StreamUtils
{
	// Restore a single object by reading the hash of the type, constructing it and then calling the restore function
	public static Result<Type> RestoreObject<Type>(StreamIn stream, System.Action<Type, StreamIn> restoreBinaryStateFunction)
	{
		Result<Type> result = new();

		// Read the hash of the type
		uint32 hash = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
		stream.Read(ref hash);
		if (stream.IsEOF() || stream.IsFailed())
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
		Type @object = (Type)PortRTTI.CreateObject(rtti);
		restoreBinaryStateFunction(@object, stream);
		if (stream.IsEOF() || stream.IsFailed())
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
	public static void SaveObjectReference<Type>(StreamOut stream, Type? inObject, Dictionary<Type, uint32>? objectToIDMap) where Type : class, IBinarySaveable<Type>
	{
		if (objectToIDMap == null || inObject == null)
		{
			// Write null ID
			stream.Write(~(uint32)0);
		}
		else
		{
			if (objectToIDMap.TryGetValue(inObject, out uint32 id))
			{
				// Existing object, write ID
				stream.Write(id);
			}
			else
			{
				// New object, write the ID
				uint32 new_id = (uint32)objectToIDMap.Count;
				CollectionsMarshal.GetValueRefOrAddDefault(objectToIDMap, inObject, out _) = new_id;
				stream.Write(new_id);

				// Write the object
				inObject.SaveBinaryState(stream);
			}
		}
	}

	/// <summary>
	/// Restore an object reference from stream.
	/// </summary>
	public static Result<Type> RestoreObjectReference<Type>(StreamIn stream, ref List<Type> idToObjectMap) where Type : class, IBinarySaveable<Type>
	{
		Result<Type> result = new();

		// Read id
		uint32 id = ~(uint32)0;
		stream.Read(ref id);

		// Check null
		if (id == ~(uint32)0)
		{
			result.Set(null);
			return result;
		}

		// Check if it already exists
		if (id >= (uint32)idToObjectMap.Count)
		{
			// New object, restore it
			result = Type.sRestoreFromBinaryState(stream);
			if (result.HasError())
				return result;
			JPH.Assert(id == (uint32)idToObjectMap.Count);
			idToObjectMap.Add(result.Get());
		}
		else
		{
			// Existing object filter
			result.Set(idToObjectMap[(int)id]);
		}

		return result;
	}

	// Save an array of objects to a stream.
	public static void SaveObjectArray<ValueType>(StreamOut stream, List<ValueType> array, Dictionary<ValueType, uint32>? objectToIDMap) where ValueType : class, IBinarySaveable<ValueType>
	{
		uint32 len = (uint32)array.Count;
		stream.Write(len);
		foreach (ValueType? value in array)
			SaveObjectReference(stream, value, objectToIDMap);
	}

	// Restore an array of objects from a stream.
	public static Result<List<ValueType>> RestoreObjectArray<ValueType>(StreamIn stream, ref List<ValueType> idToObjectMap) where ValueType : class, IBinarySaveable<ValueType>
	{
		Result<List<ValueType>> result = new();

		uint32 len = default; // C#: zeroed for definite assignment, uninitialised in the source; Read now takes ref
		stream.Read(ref len);
		if (stream.IsEOF() || stream.IsFailed())
		{
			result.SetError("Failed to read stream");
			return result;
		}

		List<ValueType> values = new();
		values.EnsureCapacity((int)len);
		for (size_t i = 0; i < len; ++i)
		{
			Result<ValueType> value = RestoreObjectReference(stream, ref idToObjectMap);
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

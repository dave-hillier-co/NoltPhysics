// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

using System;
using System.Collections.Generic;

namespace Nolt;

/// <summary>
/// This class is responsible for creating instances of classes based on their name or hash and is mainly used for deserialization of saved data.
/// </summary>
public class Factory
{
	/// <summary>
	/// Create an object
	/// </summary>
	public object? CreateObject(string inName)
	{
		Type? ci = Find(inName);
		return ci != null ? PortRTTI.CreateObject(ci) : null;
	}

	/// <summary>
	/// Find type info for a specific class by name
	/// </summary>
	public Type? Find(string inName)
	{
		bool found = mClassNameMap.TryGetValue(inName, out Type? c);
		return found ? c : null;
	}

	/// <summary>
	/// Find type info for a specific class by hash
	/// </summary>
	public Type? Find(uint32 inHash)
	{
		bool found = mClassHashMap.TryGetValue(inHash, out Type? c);
		return found ? c : null;
	}

	/// <summary>
	/// Register an object with the factory. Returns false on failure.
	/// </summary>
	public bool Register(Type inRTTI)
	{
		// C#: the object stream can only reflect over and create a type declared with PortRTTI (the source's JPH_IMPLEMENT_SERIALIZABLE_*)
		if (!PortRTTI.IsDeclared(inRTTI))
		{
			JPH.Assert(false, "Type " + PortRTTI.GetName(inRTTI) + " is not declared, call PortRTTI.Declare<T>() before registering it");
			return false;
		}

		// Check if we already know the type
		if (Find(PortRTTI.GetName(inRTTI)) != null)
			return true;

		// Insert this class by name
		mClassNameMap.TryAdd(PortRTTI.GetName(inRTTI), inRTTI);

		// Insert this class by hash
		if (!mClassHashMap.TryAdd(PortRTTI.GetHash(inRTTI), inRTTI))
		{
			JPH.Assert(false, "Hash collision registering type!");
			return false;
		}

		// Register base classes
		for (int i = 0; i < PortRTTI.GetBaseClassCount(inRTTI); ++i)
			if (!Register(inRTTI.BaseType!))
				return false;

		// Register attribute classes
		for (int i = 0; i < PortRTTI.GetAttributes(inRTTI).Length; ++i)
		{
			Type? rtti = PortRTTI.GetAttributes(inRTTI)[i].GetMemberPrimitiveType();
			if (rtti != null && !Register(rtti))
				return false;
		}

		return true;
	}

	/// <summary>
	/// Register a list of objects with the factory. Returns false on failure.
	/// </summary>
	public bool Register(ReadOnlySpan<Type> inRTTIs)
	{
		mClassHashMap.EnsureCapacity(mClassHashMap.Count + inRTTIs.Length);
		mClassNameMap.EnsureCapacity(mClassNameMap.Count + inRTTIs.Length);

		for (int rtti = 0; rtti < inRTTIs.Length; ++rtti)
			if (!Register(inRTTIs[rtti]))
				return false;

		return true;
	}

	/// <summary>
	/// Unregisters all types
	/// </summary>
	public void Clear()
	{
		mClassNameMap.Clear();
		mClassHashMap.Clear();
	}

	/// <summary>
	/// Get all registered classes
	/// </summary>
	public List<Type> GetAllClasses()
	{
		List<Type> all_classes = new List<Type>();
		all_classes.EnsureCapacity(mClassNameMap.Count);
		foreach (KeyValuePair<string, Type> c in mClassNameMap)
			all_classes.Add(c.Value);
		return all_classes;
	}

	/// <summary>
	/// Singleton factory instance
	/// </summary>
	public static Factory sInstance = null;

	// using ClassNameMap = UnorderedMap<string_view, const RTTI *>;

	// using ClassHashMap = UnorderedMap<uint32, const RTTI *>;

	/// <summary>
	/// Map of class names to type info
	/// </summary>
	private Dictionary<string, Type> mClassNameMap = new Dictionary<string, Type>();

	// Map of class hash to type info
	private Dictionary<uint32, Type> mClassHashMap = new Dictionary<uint32, Type>();
}

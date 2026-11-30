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
		UnorderedMap<string, Type>.iterator c = mClassNameMap.find(inName);
		return c != mClassNameMap.end() ? c.GetValue().Item2 : null;
	}

	/// <summary>
	/// Find type info for a specific class by hash
	/// </summary>
	public Type? Find(uint32 inHash)
	{
		UnorderedMap<uint32, Type>.iterator c = mClassHashMap.find(inHash);
		return c != mClassHashMap.end() ? c.GetValue().Item2 : null;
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
		mClassNameMap.try_emplace(PortRTTI.GetName(inRTTI), inRTTI);

		// Insert this class by hash
		if (!mClassHashMap.try_emplace(PortRTTI.GetHash(inRTTI), inRTTI).Item2)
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
		mClassHashMap.reserve(mClassHashMap.size() + (uint32)inRTTIs.Length);
		mClassNameMap.reserve(mClassNameMap.size() + (uint32)inRTTIs.Length);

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
		mClassNameMap.clear();
		mClassHashMap.clear();
	}

	/// <summary>
	/// Get all registered classes
	/// </summary>
	public List<Type> GetAllClasses()
	{
		List<Type> all_classes = new List<Type>();
		all_classes.EnsureCapacity((int)mClassNameMap.size());
		foreach ((string, Type) c in mClassNameMap)
			all_classes.Add(c.Item2);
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
	private UnorderedMap<string, Type> mClassNameMap = new UnorderedMap<string, Type>();

	// Map of class hash to type info
	private UnorderedMap<uint32, Type> mClassHashMap = new UnorderedMap<uint32, Type>();
}

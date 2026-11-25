// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Classes must be derived from SerializableObject if you want to be able to save pointers or
/// reference counting pointers to objects of this or derived classes. The type will automatically
/// be determined during serialization and upon deserialization it will be restored correctly.
/// </summary>
public abstract class SerializableObject
{
	// JPH_DECLARE_SERIALIZABLE_ABSTRACT_BASE(JPH_EXPORT, SerializableObject): the type is its own RTTI, and it has no attributes

	/// <summary>
	/// Don't allow (copy) constructing this base class, but allow derived classes to (copy) construct themselves
	/// </summary>
	protected SerializableObject()
	{
	}

	protected SerializableObject(SerializableObject inRHS)
	{
	}
}

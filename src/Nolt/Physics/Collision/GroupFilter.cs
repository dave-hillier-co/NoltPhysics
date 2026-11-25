// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Abstract class that checks if two CollisionGroups collide
/// </summary>
public abstract class GroupFilter : SerializableObject, IBinarySaveable<GroupFilter>
{
	// Virtual destructor

	/// <summary>
	/// Check if two groups collide
	/// </summary>
	public abstract bool CanCollide(in CollisionGroup inGroup1, in CollisionGroup inGroup2);

	/// <summary>
	/// Saves the contents of the group filter in binary form to inStream.
	/// </summary>
	public virtual void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(PortRTTI.GetHash(GetType()));
	}

	// using GroupFilterResult = Result<Ref<GroupFilter>>;

	/// <summary>
	/// Creates a GroupFilter of the correct type and restores its contents from the binary stream inStream.
	/// </summary>
	public static Result<GroupFilter> sRestoreFromBinaryState(StreamIn inStream)
	{
		return StreamUtils.RestoreObject<GroupFilter>(inStream, (inObject, inRestoreStream) => inObject.RestoreBinaryState(inRestoreStream));
	}

	// Don't allow (copy) constructing this base class, but allow derived classes to (copy) construct themselves

	/// <summary>
	/// This function should not be called directly, it is used by sRestoreFromBinaryState.
	/// </summary>
	protected virtual void RestoreBinaryState(StreamIn inStream)
	{
		// RTTI hash is read in sRestoreFromBinaryState
	}
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// This structure describes the surface of (part of) a shape. You should inherit from it to define additional
/// information that is interesting for the simulation. The 2 materials involved in a contact could be used
/// to decide which sound or particle effects to play.
///
/// If you inherit from this material, don't forget to create a suitable default material in sDefault
/// </summary>
public class PhysicsMaterial : SerializableObject
{
	/// <summary>
	/// Constructor
	/// </summary>

	/// <summary>
	/// Don't allow copy constructing this base class, but allow derived classes to copy themselves
	/// </summary>
	// protected PhysicsMaterial(const PhysicsMaterial &) = default;
	// PhysicsMaterial &operator = (const PhysicsMaterial &) = default;

	/// <summary>
	/// Default material that is used when a shape has no materials defined
	/// </summary>
	public static PhysicsMaterial sDefault;

	// Properties
	public virtual string GetDebugName() { return "Unknown"; }
	public virtual Color GetDebugColor() { return Color.sGrey; }

	/// <summary>
	/// Saves the contents of the material in binary form to inStream.
	/// </summary>
	public virtual void SaveBinaryState(StreamOut inStream)
	{
		inStream.Write(PortRTTI.GetHash(GetType()));
	}

	// using PhysicsMaterialResult = Result<Ref<PhysicsMaterial>>;

	/// <summary>
	/// Creates a PhysicsMaterial of the correct type and restores its contents from the binary stream inStream.
	/// </summary>
	public static Result<PhysicsMaterial> sRestoreFromBinaryState(StreamIn inStream)
	{
		// PORT-TODO(other): &PhysicsMaterial::RestoreBinaryState is a pointer to a member function; the conventions give no delegate form for it
		return StreamUtils.RestoreObject<PhysicsMaterial>(inStream, PhysicsMaterial.RestoreBinaryState);
	}

	/// <summary>
	/// This function should not be called directly, it is used by sRestoreFromBinaryState.
	/// </summary>
	protected virtual void RestoreBinaryState(StreamIn inStream)
	{
		// RTTI hash is read in sRestoreFromBinaryState
	}
}

// using PhysicsMaterialList = Array<RefConst<PhysicsMaterial>>;

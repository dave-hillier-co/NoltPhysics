// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Base class for configuration of a character
/// </summary>
public class CharacterBaseSettings
{
	// Constructor
	public CharacterBaseSettings()
	{
	}

	public CharacterBaseSettings(CharacterBaseSettings inRHS)
	{
		mUp = inRHS.mUp;
		mSupportingVolume = inRHS.mSupportingVolume;
		mMaxSlopeAngle = inRHS.mMaxSlopeAngle;
		mEnhancedInternalEdgeRemoval = inRHS.mEnhancedInternalEdgeRemoval;
		mShape = inRHS.mShape;
	}

	// Virtual destructor

	/// <summary>
	/// Vector indicating the up direction of the character
	/// </summary>
	public Vec3 mUp = Vec3.sAxisY();

	/// <summary>
	/// Plane, defined in local space relative to the character. Every contact behind this plane can support the
	/// character, every contact in front of this plane is treated as only colliding with the player.
	/// Default: Accept any contact.
	/// </summary>
	public Plane mSupportingVolume = new Plane(Vec3.sAxisY(), -1.0e10f);

	/// <summary>
	/// Maximum angle of slope that character can still walk on (radians).
	/// </summary>
	public float mMaxSlopeAngle = DegreesToRadians(50.0f);

	/// <summary>
	/// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.
	/// </summary>
	public bool mEnhancedInternalEdgeRemoval = false;

	/// <summary>
	/// Initial shape that represents the character's volume.
	/// Usually this is a capsule, make sure the shape is made so that the bottom of the shape is at (0, 0, 0).
	/// </summary>
	public Shape mShape;

	// CharacterBaseSettings &operator = (const CharacterBaseSettings &) = default;
}

/// <summary>
/// Base class for character class
/// </summary>
public class CharacterBase
{
	/// <summary>
	/// Constructor
	/// </summary>
	public CharacterBase(CharacterBaseSettings inSettings, PhysicsSystem inSystem)
	{
		mSystem = inSystem;
		mShape = inSettings.mShape;
		mUp = inSettings.mUp;
		mSupportingVolume = inSettings.mSupportingVolume;

		// Initialize max slope angle
		SetMaxSlopeAngle(inSettings.mMaxSlopeAngle);
	}

	// Virtual destructor

	/// <summary>
	/// Set the maximum angle of slope that character can still walk on (radians)
	/// </summary>
	public void SetMaxSlopeAngle(float inMaxSlopeAngle)
	{
		mCosMaxSlopeAngle = Cos(inMaxSlopeAngle);
	}

	public float GetCosMaxSlopeAngle()
	{
		return mCosMaxSlopeAngle;
	}

	/// <summary>
	/// Set the up vector for the character
	/// </summary>
	public void SetUp(Vec3Arg inUp)
	{
		mUp = inUp;
	}

	public Vec3 GetUp()
	{
		return mUp;
	}

	// Every contact behind this plane can support the character
	public ref readonly Plane GetSupportingVolume()
	{
		return ref mSupportingVolume;
	}

	public void SetSupportingVolume(in Plane inPlane)
	{
		mSupportingVolume = inPlane;
	}

	/// <summary>
	/// Check if the normal of the ground surface is too steep to walk on
	/// </summary>
	public bool IsSlopeTooSteep(Vec3Arg inNormal)
	{
		// If cos max slope angle is close to one the system is turned off,
		// otherwise check the angle between the up and normal vector
		return mCosMaxSlopeAngle < cNoMaxSlopeAngle && inNormal.Dot(mUp) < mCosMaxSlopeAngle;
	}

	/// <summary>
	/// Get the current shape that the character is using.
	/// </summary>
	public Shape GetShape()
	{
		return mShape;
	}

	public enum EGroundState
	{
		/// <summary>
		/// Character is on the ground and can move freely.
		/// </summary>
		OnGround,

		/// <summary>
		/// Character is on a slope that is too steep and can't climb up any further. The caller should start applying downward velocity if sliding from the slope is desired.
		/// </summary>
		OnSteepGround,

		/// <summary>
		/// Character is touching an object, but is not supported by it and should fall. The GetGroundXXX functions will return information about the touched object.
		/// </summary>
		NotSupported,

		/// <summary>
		/// Character is in the air and is not touching anything.
		/// </summary>
		InAir,
	}

	/// <summary>
	/// Debug function to convert enum values to string
	/// </summary>
	public static string sToString(EGroundState inState)
	{
		switch (inState)
		{
		case EGroundState.OnGround:
			return "OnGround";
		case EGroundState.OnSteepGround:
			return "OnSteepGround";
		case EGroundState.NotSupported:
			return "NotSupported";
		case EGroundState.InAir:
			return "InAir";
		}

		JPH.Assert(false);
		return "Unknown";
	}

	// @name Properties of the ground this character is standing on

	/// <summary>
	/// Current ground state
	/// </summary>
	public EGroundState GetGroundState()
	{
		return mGroundState;
	}

	/// <summary>
	/// Returns true if the player is supported by normal or steep ground
	/// </summary>
	public bool IsSupported()
	{
		return mGroundState == EGroundState.OnGround || mGroundState == EGroundState.OnSteepGround;
	}

	/// <summary>
	/// Get the contact point with the ground
	/// </summary>
	public RVec3 GetGroundPosition()
	{
		return mGroundPosition;
	}

	/// <summary>
	/// Get the contact normal with the ground
	/// </summary>
	public Vec3 GetGroundNormal()
	{
		return mGroundNormal;
	}

	/// <summary>
	/// Velocity in world space of ground
	/// </summary>
	public Vec3 GetGroundVelocity()
	{
		return mGroundVelocity;
	}

	/// <summary>
	/// Material that the character is standing on
	/// </summary>
	public PhysicsMaterial GetGroundMaterial()
	{
		return mGroundMaterial;
	}

	/// <summary>
	/// BodyID of the object the character is standing on. Note may have been removed!
	/// </summary>
	public BodyID GetGroundBodyID()
	{
		return mGroundBodyID;
	}

	/// <summary>
	/// Sub part of the body that we're standing on.
	/// </summary>
	public SubShapeID GetGroundSubShapeID()
	{
		return mGroundBodySubShapeID;
	}

	/// <summary>
	/// User data value of the body that we're standing on
	/// </summary>
	public uint64 GetGroundUserData()
	{
		return mGroundUserData;
	}

	// Saving / restoring state for replay
	public virtual void SaveState(StateRecorder inStream)
	{
		inStream.Write(mGroundState);
		inStream.Write(mGroundBodyID);
		inStream.Write(mGroundBodySubShapeID);
		inStream.Write(mGroundPosition);
		inStream.Write(mGroundNormal);
		inStream.Write(mGroundVelocity);
		// Can't save user data (may be a pointer) and material
	}

	public virtual void RestoreState(StateRecorder inStream)
	{
		inStream.Read(ref mGroundState);
		inStream.Read(ref mGroundBodyID);
		inStream.Read(ref mGroundBodySubShapeID);
		inStream.Read(ref mGroundPosition);
		inStream.Read(ref mGroundNormal);
		inStream.Read(ref mGroundVelocity);
		mGroundUserData = 0; // Cannot restore user data
		mGroundMaterial = PhysicsMaterial.sDefault; // Cannot restore material
	}

	// Cached physics system
	protected PhysicsSystem mSystem;

	// The shape that the body currently has
	protected Shape mShape;

	// The character's world space up axis
	protected Vec3 mUp;

	// Every contact behind this plane can support the character
	protected Plane mSupportingVolume;

	// Beyond this value there is no max slope
	protected const float cNoMaxSlopeAngle = 0.9999f;

	// Cosine of the maximum angle of slope that character can still walk on
	protected float mCosMaxSlopeAngle;

	// Ground properties
	protected EGroundState mGroundState = EGroundState.InAir;
	protected BodyID mGroundBodyID = new BodyID();
	protected SubShapeID mGroundBodySubShapeID;
	protected RVec3 mGroundPosition = RVec3.sZero();
	protected Vec3 mGroundNormal = Vec3.sZero();
	protected Vec3 mGroundVelocity = Vec3.sZero();
	protected PhysicsMaterial mGroundMaterial = PhysicsMaterial.sDefault;
	protected uint64 mGroundUserData = 0;
}

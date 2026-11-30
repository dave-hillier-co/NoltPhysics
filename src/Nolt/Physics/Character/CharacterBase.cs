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

	public CharacterBaseSettings(CharacterBaseSettings rhs)
	{
		Up = rhs.Up;
		SupportingVolume = rhs.SupportingVolume;
		MaxSlopeAngle = rhs.MaxSlopeAngle;
		EnhancedInternalEdgeRemoval = rhs.EnhancedInternalEdgeRemoval;
		Shape = rhs.Shape;
	}

	// Virtual destructor

	/// <summary>
	/// Vector indicating the up direction of the character
	/// </summary>
	public Vec3 Up = Vec3.AxisY();

	/// <summary>
	/// Plane, defined in local space relative to the character. Every contact behind this plane can support the
	/// character, every contact in front of this plane is treated as only colliding with the player.
	/// Default: Accept any contact.
	/// </summary>
	public Plane SupportingVolume = new(Vec3.AxisY(), -1.0e10f);

	/// <summary>
	/// Maximum angle of slope that character can still walk on (radians).
	/// </summary>
	public float MaxSlopeAngle = DegreesToRadians(50.0f);

	/// <summary>
	/// Set to indicate that extra effort should be made to try to remove ghost contacts (collisions with internal edges of a mesh). This is more expensive but makes bodies move smoother over a mesh with convex edges.
	/// </summary>
	public bool EnhancedInternalEdgeRemoval = false;

	/// <summary>
	/// Initial shape that represents the character's volume.
	/// Usually this is a capsule, make sure the shape is made so that the bottom of the shape is at (0, 0, 0).
	/// </summary>
	public Shape Shape;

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
	public CharacterBase(CharacterBaseSettings settings, PhysicsSystem system)
	{
		mSystem = system;
		Shape = settings.Shape;
		Up = settings.Up;
		SupportingVolume = settings.SupportingVolume;

		// Initialize max slope angle
		SetMaxSlopeAngle(settings.MaxSlopeAngle);
	}

	// Virtual destructor

	/// <summary>
	/// Set the maximum angle of slope that character can still walk on (radians)
	/// </summary>
	public void SetMaxSlopeAngle(float maxSlopeAngle) => CosMaxSlopeAngle = Cos(maxSlopeAngle);

	public float GetCosMaxSlopeAngle() => CosMaxSlopeAngle;

	/// <summary>
	/// Set the up vector for the character
	/// </summary>
	public void SetUp(Vec3 up) => Up = up;

	public Vec3 GetUp() => Up;

	// Every contact behind this plane can support the character
	public ref readonly Plane GetSupportingVolume() => ref SupportingVolume;

	public void SetSupportingVolume(in Plane plane) => SupportingVolume = plane;

	/// <summary>
	/// Check if the normal of the ground surface is too steep to walk on
	/// </summary>
	public bool IsSlopeTooSteep(Vec3 normal) =>
		// If cos max slope angle is close to one the system is turned off,
		// otherwise check the angle between the up and normal vector
		CosMaxSlopeAngle < NoMaxSlopeAngle && normal.Dot(Up) < CosMaxSlopeAngle;

	/// <summary>
	/// Get the current shape that the character is using.
	/// </summary>
	public Shape GetShape() => Shape;

	public enum GroundState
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
	public static string sToString(GroundState state)
	{
		switch (state)
		{
		case GroundState.OnGround:
			return "OnGround";
		case GroundState.OnSteepGround:
			return "OnSteepGround";
		case GroundState.NotSupported:
			return "NotSupported";
		case GroundState.InAir:
			return "InAir";
		}

		JPH.Assert(false);
		return "Unknown";
	}

	// @name Properties of the ground this character is standing on

	/// <summary>
	/// Current ground state
	/// </summary>
	public GroundState GetGroundState() => mGroundState;

	/// <summary>
	/// Returns true if the player is supported by normal or steep ground
	/// </summary>
	public bool IsSupported() => mGroundState == GroundState.OnGround || mGroundState == GroundState.OnSteepGround;

	/// <summary>
	/// Get the contact point with the ground
	/// </summary>
	public RVec3 GetGroundPosition() => GroundPosition;

	/// <summary>
	/// Get the contact normal with the ground
	/// </summary>
	public Vec3 GetGroundNormal() => GroundNormal;

	/// <summary>
	/// Velocity in world space of ground
	/// </summary>
	public Vec3 GetGroundVelocity() => GroundVelocity;

	/// <summary>
	/// Material that the character is standing on
	/// </summary>
	public PhysicsMaterial GetGroundMaterial() => GroundMaterial;

	/// <summary>
	/// BodyID of the object the character is standing on. Note may have been removed!
	/// </summary>
	public BodyID GetGroundBodyID() => GroundBodyID;

	/// <summary>
	/// Sub part of the body that we're standing on.
	/// </summary>
	public SubShapeID GetGroundSubShapeID() => GroundBodySubShapeID;

	/// <summary>
	/// User data value of the body that we're standing on
	/// </summary>
	public ulong GetGroundUserData() => GroundUserData;

	// Saving / restoring state for replay
	public virtual void SaveState(StateRecorder stream)
	{
		stream.Write(mGroundState);
		stream.Write(GroundBodyID);
		stream.Write(GroundBodySubShapeID);
		stream.Write(GroundPosition);
		stream.Write(GroundNormal);
		stream.Write(GroundVelocity);
		// Can't save user data (may be a pointer) and material
	}

	public virtual void RestoreState(StateRecorder stream)
	{
		stream.Read(ref mGroundState);
		stream.Read(ref GroundBodyID);
		stream.Read(ref GroundBodySubShapeID);
		stream.Read(ref GroundPosition);
		stream.Read(ref GroundNormal);
		stream.Read(ref GroundVelocity);
		GroundUserData = 0; // Cannot restore user data
		GroundMaterial = PhysicsMaterial.Default; // Cannot restore material
	}

	// Cached physics system
	protected PhysicsSystem mSystem;

	// The shape that the body currently has
	protected Shape Shape;

	// The character's world space up axis
	protected Vec3 Up;

	// Every contact behind this plane can support the character
	protected Plane SupportingVolume;

	// Beyond this value there is no max slope
	protected const float NoMaxSlopeAngle = 0.9999f;

	// Cosine of the maximum angle of slope that character can still walk on
	protected float CosMaxSlopeAngle;

	// Ground properties
	protected GroundState mGroundState = GroundState.InAir;
	protected BodyID GroundBodyID = new();
	protected SubShapeID GroundBodySubShapeID;
	protected RVec3 GroundPosition = RVec3.Zero();
	protected Vec3 GroundNormal = Vec3.Zero();
	protected Vec3 GroundVelocity = Vec3.Zero();
	protected PhysicsMaterial GroundMaterial = PhysicsMaterial.Default;
	protected ulong GroundUserData = 0;
}

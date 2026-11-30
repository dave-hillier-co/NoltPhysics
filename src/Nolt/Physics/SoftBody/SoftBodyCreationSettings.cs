// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2023 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// This class contains the information needed to create a soft body object
/// Note: Soft bodies are still in development and come with several caveats. Read the Architecture and API documentation for more information!
/// </summary>
public struct SoftBodyCreationSettings
{
	/// <summary>
	/// Constructor
	/// </summary>
	public SoftBodyCreationSettings()
	{
	}

	public SoftBodyCreationSettings(SoftBodySharedSettings settings, RVec3Arg position, Quat rotation, ObjectLayer objectLayer)
	{
		Settings = settings;
		Position = position;
		Rotation = rotation;
		mObjectLayer = objectLayer;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Doesn't store the shared settings nor the group filter.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut stream)
	{
		stream.Write(Position);
		stream.Write(Rotation);
		stream.Write(UserData);
		stream.Write(mObjectLayer);
		CollisionGroup.SaveBinaryState(stream);
		stream.Write(NumIterations);
		stream.Write(LinearDamping);
		stream.Write(MaxLinearVelocity);
		stream.Write(Restitution);
		stream.Write(Friction);
		stream.Write(Pressure);
		stream.Write(GravityFactor);
		stream.Write(VertexRadius);
		stream.Write(UpdatePosition);
		stream.Write(MakeRotationIdentity);
		stream.Write(AllowSleeping);
		stream.Write(FacesDoubleSided);
	}

	/// <summary>
	/// Restore the state of this object from inStream. Doesn't restore the shared settings nor the group filter.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref Position);
		stream.Read(ref Rotation);
		stream.Read(ref UserData);
		stream.Read(ref mObjectLayer);
		CollisionGroup.RestoreBinaryState(stream);
		stream.Read(ref NumIterations);
		stream.Read(ref LinearDamping);
		stream.Read(ref MaxLinearVelocity);
		stream.Read(ref Restitution);
		stream.Read(ref Friction);
		stream.Read(ref Pressure);
		stream.Read(ref GravityFactor);
		stream.Read(ref VertexRadius);
		stream.Read(ref UpdatePosition);
		stream.Read(ref MakeRotationIdentity);
		stream.Read(ref AllowSleeping);
		stream.Read(ref FacesDoubleSided);
	}

	// using GroupFilterToIDMap = StreamUtils::ObjectToIDMap<GroupFilter>;
	// using IDToGroupFilterMap = StreamUtils::IDToObjectMap<GroupFilter>;
	// using SharedSettingsToIDMap = SoftBodySharedSettings::SharedSettingsToIDMap;
	// using IDToSharedSettingsMap = SoftBodySharedSettings::IDToSharedSettingsMap;
	// using MaterialToIDMap = StreamUtils::ObjectToIDMap<PhysicsMaterial>;
	// using IDToMaterialMap = StreamUtils::IDToObjectMap<PhysicsMaterial>;

	/// <summary>
	/// Save this body creation settings, its shared settings and group filter. Pass in an empty map in ioSharedSettingsMap / ioMaterialMap / ioGroupFilterMap or reuse the same map while saving multiple shapes to the same stream in order to avoid writing duplicates.
	/// Pass nullptr to ioSharedSettingsMap and ioMaterial map to skip saving shared settings and materials
	/// Pass nullptr to ioGroupFilterMap to skip saving group filters
	/// </summary>
	public readonly void SaveWithChildren(StreamOut stream, Dictionary<SoftBodySharedSettings, uint>? sharedSettingsMap, Dictionary<PhysicsMaterial, uint>? materialMap, Dictionary<GroupFilter, uint>? groupFilterMap)
	{
		// Save creation settings
		SaveBinaryState(stream);

		// Save shared settings
		if (sharedSettingsMap != null && materialMap != null)
			Settings.SaveWithMaterials(stream, sharedSettingsMap, materialMap);
		else
			stream.Write(~(uint)0);

		// Save group filter
		StreamUtils.SaveObjectReference(stream, CollisionGroup.GetGroupFilter(), groupFilterMap);
	}

	// using SBCSResult = Result<SoftBodyCreationSettings>;

	/// <summary>
	/// Restore a shape, all its children and materials. Pass in an empty map in ioSharedSettingsMap / ioMaterialMap / ioGroupFilterMap or reuse the same map while reading multiple shapes from the same stream in order to restore duplicates.
	/// </summary>
	public static Result<SoftBodyCreationSettings> RestoreWithChildren(StreamIn stream, ref List<SoftBodySharedSettings> sharedSettingsMap, ref List<PhysicsMaterial> materialMap, ref List<GroupFilter> groupFilterMap)
	{
		Result<SoftBodyCreationSettings> result = new();

		// Read creation settings
		SoftBodyCreationSettings settings = new();
		settings.RestoreBinaryState(stream);
		if (stream.IsEOF() || stream.IsFailed())
		{
			result.SetError("Error reading body creation settings");
			return result;
		}

		// Read shared settings
		Result<SoftBodySharedSettings> settingsResult = SoftBodySharedSettings.RestoreWithMaterials(stream, sharedSettingsMap, materialMap);
		if (settingsResult.HasError())
		{
			result.SetError(settingsResult.GetError());
			return result;
		}
		settings.Settings = settingsResult.Get();

		// Read group filter
		Result<GroupFilter> gfresult = StreamUtils.RestoreObjectReference(stream, ref groupFilterMap);
		if (gfresult.HasError())
		{
			result.SetError(gfresult.GetError());
			return result;
		}
		settings.CollisionGroup.SetGroupFilter(gfresult.Get());

		result.Set(settings);
		return result;
	}

	/// <summary>
	/// Defines the configuration of this soft body
	/// </summary>
	[Serialize(0, "mSettings")]
	public SoftBodySharedSettings Settings;

	/// <summary>
	/// Initial position of the soft body
	/// </summary>
	[Serialize(1, "mPosition")]
	public RVec3 Position = RVec3.Zero();

	/// <summary>
	/// Initial rotation of the soft body
	/// </summary>
	[Serialize(2, "mRotation")]
	public Quat Rotation = Quat.Identity();

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	[Serialize(3, "mUserData")]
	public ulong UserData = 0;

	/// <summary>
	/// @name Collision settings
	/// </summary>

	/// <summary>
	/// The collision layer this body belongs to (determines if two objects can collide)
	/// </summary>
	[Serialize(4)]
	public ObjectLayer mObjectLayer = 0;

	/// <summary>
	/// The collision group this body belongs to (determines if two objects can collide)
	/// </summary>
	[Serialize(5, "mCollisionGroup")]
	public CollisionGroup CollisionGroup;

	/// <summary>
	/// Number of solver iterations
	/// </summary>
	[Serialize(6, "mNumIterations")]
	public uint NumIterations = 5;

	/// <summary>
	/// Linear damping: dv/dt = -mLinearDamping * v. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(7, "mLinearDamping")]
	public float LinearDamping = 0.1f;

	/// <summary>
	/// Maximum linear velocity that a vertex can reach (m/s)
	/// </summary>
	[Serialize(8, "mMaxLinearVelocity")]
	public float MaxLinearVelocity = 500.0f;

	/// <summary>
	/// Restitution when colliding
	/// </summary>
	[Serialize(9, "mRestitution")]
	public float Restitution = 0.0f;

	/// <summary>
	/// Friction coefficient when colliding
	/// </summary>
	[Serialize(10, "mFriction")]
	public float Friction = 0.2f;

	/// <summary>
	/// n * R * T, amount of substance * ideal gas constant * absolute temperature, see https://en.wikipedia.org/wiki/Pressure
	/// </summary>
	[Serialize(11, "mPressure")]
	public float Pressure = 0.0f;

	/// <summary>
	/// Value to multiply gravity with for this body
	/// </summary>
	[Serialize(12, "mGravityFactor")]
	public float GravityFactor = 1.0f;

	/// <summary>
	/// How big the particles are, can be used to push the vertices a little bit away from the surface of other bodies to prevent z-fighting
	/// </summary>
	[Serialize(13, "mVertexRadius")]
	public float VertexRadius = 0.0f;

	/// <summary>
	/// Update the position of the body while simulating (set to false for something that is attached to the static world)
	/// </summary>
	[Serialize(14, "mUpdatePosition")]
	public bool UpdatePosition = true;

	/// <summary>
	/// Bake specified mRotation in the vertices and set the body rotation to identity (simulation is slightly more accurate if the rotation of a soft body is kept to identity)
	/// </summary>
	[Serialize(15, "mMakeRotationIdentity")]
	public bool MakeRotationIdentity = true;

	/// <summary>
	/// If this body can go to sleep or not
	/// </summary>
	[Serialize(16, "mAllowSleeping")]
	public bool AllowSleeping = true;

	/// <summary>
	/// If the faces in this soft body should be treated as double sided for the purpose of collision detection (ray cast / collide shape / cast shape)
	/// </summary>
	[Serialize(17, "mFacesDoubleSided")]
	public bool FacesDoubleSided = false;
}

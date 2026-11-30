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

	public SoftBodyCreationSettings(SoftBodySharedSettings settings, RVec3Arg position, QuatArg rotation, ObjectLayer objectLayer)
	{
		mSettings = settings;
		mPosition = position;
		mRotation = rotation;
		mObjectLayer = objectLayer;
	}

	/// <summary>
	/// Saves the state of this object in binary form to inStream. Doesn't store the shared settings nor the group filter.
	/// </summary>
	public readonly void SaveBinaryState(StreamOut stream)
	{
		stream.Write(mPosition);
		stream.Write(mRotation);
		stream.Write(mUserData);
		stream.Write(mObjectLayer);
		mCollisionGroup.SaveBinaryState(stream);
		stream.Write(mNumIterations);
		stream.Write(mLinearDamping);
		stream.Write(mMaxLinearVelocity);
		stream.Write(mRestitution);
		stream.Write(mFriction);
		stream.Write(mPressure);
		stream.Write(mGravityFactor);
		stream.Write(mVertexRadius);
		stream.Write(mUpdatePosition);
		stream.Write(mMakeRotationIdentity);
		stream.Write(mAllowSleeping);
		stream.Write(mFacesDoubleSided);
	}

	/// <summary>
	/// Restore the state of this object from inStream. Doesn't restore the shared settings nor the group filter.
	/// </summary>
	public void RestoreBinaryState(StreamIn stream)
	{
		stream.Read(ref mPosition);
		stream.Read(ref mRotation);
		stream.Read(ref mUserData);
		stream.Read(ref mObjectLayer);
		mCollisionGroup.RestoreBinaryState(stream);
		stream.Read(ref mNumIterations);
		stream.Read(ref mLinearDamping);
		stream.Read(ref mMaxLinearVelocity);
		stream.Read(ref mRestitution);
		stream.Read(ref mFriction);
		stream.Read(ref mPressure);
		stream.Read(ref mGravityFactor);
		stream.Read(ref mVertexRadius);
		stream.Read(ref mUpdatePosition);
		stream.Read(ref mMakeRotationIdentity);
		stream.Read(ref mAllowSleeping);
		stream.Read(ref mFacesDoubleSided);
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
	public readonly void SaveWithChildren(StreamOut stream, Dictionary<SoftBodySharedSettings, uint32>? sharedSettingsMap, Dictionary<PhysicsMaterial, uint32>? materialMap, Dictionary<GroupFilter, uint32>? groupFilterMap)
	{
		// Save creation settings
		SaveBinaryState(stream);

		// Save shared settings
		if (sharedSettingsMap != null && materialMap != null)
			mSettings.SaveWithMaterials(stream, sharedSettingsMap, materialMap);
		else
			stream.Write(~(uint32)0);

		// Save group filter
		StreamUtils.SaveObjectReference(stream, mCollisionGroup.GetGroupFilter(), groupFilterMap);
	}

	// using SBCSResult = Result<SoftBodyCreationSettings>;

	/// <summary>
	/// Restore a shape, all its children and materials. Pass in an empty map in ioSharedSettingsMap / ioMaterialMap / ioGroupFilterMap or reuse the same map while reading multiple shapes from the same stream in order to restore duplicates.
	/// </summary>
	public static Result<SoftBodyCreationSettings> sRestoreWithChildren(StreamIn stream, ref List<SoftBodySharedSettings> sharedSettingsMap, ref List<PhysicsMaterial> materialMap, ref List<GroupFilter> groupFilterMap)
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
		Result<SoftBodySharedSettings> settings_result = SoftBodySharedSettings.sRestoreWithMaterials(stream, sharedSettingsMap, materialMap);
		if (settings_result.HasError())
		{
			result.SetError(settings_result.GetError());
			return result;
		}
		settings.mSettings = settings_result.Get();

		// Read group filter
		Result<GroupFilter> gfresult = StreamUtils.RestoreObjectReference(stream, ref groupFilterMap);
		if (gfresult.HasError())
		{
			result.SetError(gfresult.GetError());
			return result;
		}
		settings.mCollisionGroup.SetGroupFilter(gfresult.Get());

		result.Set(settings);
		return result;
	}

	/// <summary>
	/// Defines the configuration of this soft body
	/// </summary>
	[Serialize(0)]
	public SoftBodySharedSettings mSettings;

	/// <summary>
	/// Initial position of the soft body
	/// </summary>
	[Serialize(1)]
	public RVec3 mPosition = RVec3.sZero();

	/// <summary>
	/// Initial rotation of the soft body
	/// </summary>
	[Serialize(2)]
	public Quat mRotation = Quat.sIdentity();

	/// <summary>
	/// User data value (can be used by application)
	/// </summary>
	[Serialize(3)]
	public uint64 mUserData = 0;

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
	[Serialize(5)]
	public CollisionGroup mCollisionGroup;

	/// <summary>
	/// Number of solver iterations
	/// </summary>
	[Serialize(6)]
	public uint32 mNumIterations = 5;

	/// <summary>
	/// Linear damping: dv/dt = -mLinearDamping * v. Value should be zero or positive and is usually close to 0.
	/// </summary>
	[Serialize(7)]
	public float mLinearDamping = 0.1f;

	/// <summary>
	/// Maximum linear velocity that a vertex can reach (m/s)
	/// </summary>
	[Serialize(8)]
	public float mMaxLinearVelocity = 500.0f;

	/// <summary>
	/// Restitution when colliding
	/// </summary>
	[Serialize(9)]
	public float mRestitution = 0.0f;

	/// <summary>
	/// Friction coefficient when colliding
	/// </summary>
	[Serialize(10)]
	public float mFriction = 0.2f;

	/// <summary>
	/// n * R * T, amount of substance * ideal gas constant * absolute temperature, see https://en.wikipedia.org/wiki/Pressure
	/// </summary>
	[Serialize(11)]
	public float mPressure = 0.0f;

	/// <summary>
	/// Value to multiply gravity with for this body
	/// </summary>
	[Serialize(12)]
	public float mGravityFactor = 1.0f;

	/// <summary>
	/// How big the particles are, can be used to push the vertices a little bit away from the surface of other bodies to prevent z-fighting
	/// </summary>
	[Serialize(13)]
	public float mVertexRadius = 0.0f;

	/// <summary>
	/// Update the position of the body while simulating (set to false for something that is attached to the static world)
	/// </summary>
	[Serialize(14)]
	public bool mUpdatePosition = true;

	/// <summary>
	/// Bake specified mRotation in the vertices and set the body rotation to identity (simulation is slightly more accurate if the rotation of a soft body is kept to identity)
	/// </summary>
	[Serialize(15)]
	public bool mMakeRotationIdentity = true;

	/// <summary>
	/// If this body can go to sleep or not
	/// </summary>
	[Serialize(16)]
	public bool mAllowSleeping = true;

	/// <summary>
	/// If the faces in this soft body should be treated as double sided for the purpose of collision detection (ray cast / collide shape / cast shape)
	/// </summary>
	[Serialize(17)]
	public bool mFacesDoubleSided = false;
}

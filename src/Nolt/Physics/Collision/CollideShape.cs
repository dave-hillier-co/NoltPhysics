// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

/// <summary>
/// Class that contains all information of two colliding shapes
/// </summary>
public struct CollideShapeResult : ICollisionCollectorResult
{
	// Default constructor
	// CollideShapeResult() = default;

	/// <summary>
	/// Constructor
	/// </summary>
	// Perf: the IDs are taken by value (4 byte types, the source's const & has the same meaning): with `in` parameters C# builds the
	// result in a temporary that the JIT zeroes and then copies (1.1 KB); without them `var r = new CollideShapeResult(...)` is built in place
	public CollideShapeResult(Vec3Arg inContactPointOn1, Vec3Arg inContactPointOn2, Vec3Arg inPenetrationAxis, float inPenetrationDepth, SubShapeID inSubShapeID1, SubShapeID inSubShapeID2, BodyID inBodyID2)
	{
		// Perf: the C++ constructor default constructs the two faces (size 0, storage uninitialised). All fields are
		// unmanaged; the face storage is left uninitialised and only the face sizes are set, below.
		System.Runtime.CompilerServices.Unsafe.SkipInit(out this);
		mShape1Face.InitUninitialized();
		mShape2Face.InitUninitialized();
		mContactPointOn1 = inContactPointOn1;
		mContactPointOn2 = inContactPointOn2;
		mPenetrationAxis = inPenetrationAxis;
		mPenetrationDepth = inPenetrationDepth;
		mSubShapeID1 = inSubShapeID1;
		mSubShapeID2 = inSubShapeID2;
		mBodyID2 = inBodyID2;
	}

	/// <summary>
	/// Function required by the CollisionCollector. A smaller fraction is considered to be a 'better hit'. We use -penetration depth to get the hit with the biggest penetration depth
	/// </summary>
	public readonly float GetEarlyOutFraction() { return -mPenetrationDepth; }

	/// <summary>
	/// Reverses the hit result, swapping contact point 1 with contact point 2 etc.
	/// </summary>
	public readonly CollideShapeResult Reversed()
	{
		CollideShapeResult result = new CollideShapeResult();
		result.mContactPointOn2 = mContactPointOn1;
		result.mContactPointOn1 = mContactPointOn2;
		result.mPenetrationAxis = -mPenetrationAxis;
		result.mPenetrationDepth = mPenetrationDepth;
		result.mSubShapeID2 = mSubShapeID1;
		result.mSubShapeID1 = mSubShapeID2;
		result.mBodyID2 = mBodyID2;
		result.mShape2Face = mShape1Face;
		result.mShape1Face = mShape2Face;
		return result;
	}

	// using Face = StaticArray<Vec3, 32>;

	/// <summary>
	/// Contact point on the surface of shape 1 (in world space or relative to base offset)
	/// </summary>
	public Vec3 mContactPointOn1;

	/// <summary>
	/// Contact point on the surface of shape 2 (in world space or relative to base offset). If the penetration depth is 0, this will be the same as mContactPointOn1.
	/// </summary>
	public Vec3 mContactPointOn2;

	/// <summary>
	/// Direction to move shape 2 out of collision along the shortest path (magnitude is meaningless, in world space). You can use -mPenetrationAxis.Normalized() as contact normal.
	/// </summary>
	public Vec3 mPenetrationAxis;

	/// <summary>
	/// Penetration depth (move shape 2 by this distance to resolve the collision). If CollideShapeSettings::mMaxSeparationDistance &gt; 0 this number can be negative to indicate that the objects are separated by -mPenetrationDepth. The contact points are the closest points in that case.
	/// </summary>
	public float mPenetrationDepth;

	/// <summary>
	/// Sub shape ID that identifies the face on shape 1
	/// </summary>
	public SubShapeID mSubShapeID1;

	/// <summary>
	/// Sub shape ID that identifies the face on shape 2
	/// </summary>
	public SubShapeID mSubShapeID2;

	/// <summary>
	/// BodyID to which shape 2 belongs to
	/// </summary>
	public BodyID mBodyID2 = new BodyID();

	/// <summary>
	/// Colliding face on shape 1 (optional result, in world space or relative to base offset)
	/// </summary>
	public StaticArray<Vec3, Storage_32<Vec3>> mShape1Face;

	/// <summary>
	/// Colliding face on shape 2 (optional result, in world space or relative to base offset)
	/// </summary>
	public StaticArray<Vec3, Storage_32<Vec3>> mShape2Face;
}

/// <summary>
/// Settings to be passed with a collision query
/// </summary>
public struct CollideSettingsBase
{
	public CollideSettingsBase() { }

	/// <summary>
	/// How active edges (edges that a moving object should bump into) are handled
	/// </summary>
	public EActiveEdgeMode mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;

	/// <summary>
	/// If colliding faces should be collected or only the collision point
	/// </summary>
	public ECollectFacesMode mCollectFacesMode = ECollectFacesMode.NoFaces;

	/// <summary>
	/// If objects are closer than this distance, they are considered to be colliding (used for GJK) (unit: meter)
	/// </summary>
	public float mCollisionTolerance = cDefaultCollisionTolerance;

	/// <summary>
	/// A factor that determines the accuracy of the penetration depth calculation. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. (unit: dimensionless)
	/// </summary>
	public float mPenetrationTolerance = cDefaultPenetrationTolerance;

	/// <summary>
	/// When mActiveEdgeMode is CollideOnlyWithActive a movement direction can be provided. When hitting an inactive edge, the system will select the triangle normal as penetration depth only if it impedes the movement less than with the calculated penetration depth.
	/// </summary>
	public Vec3 mActiveEdgeMovementDirection = Vec3.sZero();
}

/// <summary>
/// Settings to be passed with a collision query
/// </summary>
public struct CollideShapeSettings
{
	// Members of CollideSettingsBase

	/// <summary>
	/// How active edges (edges that a moving object should bump into) are handled
	/// </summary>
	public EActiveEdgeMode mActiveEdgeMode = EActiveEdgeMode.CollideOnlyWithActive;

	/// <summary>
	/// If colliding faces should be collected or only the collision point
	/// </summary>
	public ECollectFacesMode mCollectFacesMode = ECollectFacesMode.NoFaces;

	/// <summary>
	/// If objects are closer than this distance, they are considered to be colliding (used for GJK) (unit: meter)
	/// </summary>
	public float mCollisionTolerance = cDefaultCollisionTolerance;

	/// <summary>
	/// A factor that determines the accuracy of the penetration depth calculation. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. (unit: dimensionless)
	/// </summary>
	public float mPenetrationTolerance = cDefaultPenetrationTolerance;

	/// <summary>
	/// When mActiveEdgeMode is CollideOnlyWithActive a movement direction can be provided. When hitting an inactive edge, the system will select the triangle normal as penetration depth only if it impedes the movement less than with the calculated penetration depth.
	/// </summary>
	public Vec3 mActiveEdgeMovementDirection = Vec3.sZero();

	// Members of CollideShapeSettings

	public CollideShapeSettings() { }

	public static implicit operator CollideSettingsBase(in CollideShapeSettings inValue)
	{
		CollideSettingsBase result = new CollideSettingsBase();
		result.mActiveEdgeMode = inValue.mActiveEdgeMode;
		result.mCollectFacesMode = inValue.mCollectFacesMode;
		result.mCollisionTolerance = inValue.mCollisionTolerance;
		result.mPenetrationTolerance = inValue.mPenetrationTolerance;
		result.mActiveEdgeMovementDirection = inValue.mActiveEdgeMovementDirection;
		return result;
	}

	/// <summary>
	/// When &gt; 0 contacts in the vicinity of the query shape can be found. All nearest contacts that are not further away than this distance will be found.
	/// Note that in this case CollideShapeResult::mPenetrationDepth can become negative to indicate that objects are not overlapping. (unit: meter)
	/// </summary>
	public float mMaxSeparationDistance = 0.0f;

	/// <summary>
	/// How backfacing triangles should be treated
	/// </summary>
	public EBackFaceMode mBackFaceMode = EBackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// Max squared distance to consider a vertex to be the same as another vertex, used by the internal edge removal algorithm to determine if two edges are shared. (unit: meter^2)
	/// </summary>
	public float mInternalEdgeRemovalVertexToleranceSq = cDefaultInternalEdgeRemovalVertexToleranceSq;
}

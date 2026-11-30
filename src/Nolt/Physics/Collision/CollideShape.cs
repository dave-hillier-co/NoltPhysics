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
	public CollideShapeResult(Vec3 contactPointOn1, Vec3 contactPointOn2, Vec3 penetrationAxis, float penetrationDepth, SubShapeID subShapeID1, SubShapeID subShapeID2, BodyID bodyID2)
	{
		// Perf: the C++ constructor default constructs the two faces (size 0, storage uninitialised). All fields are
		// unmanaged; the face storage is left uninitialised and only the face sizes are set, below.
		System.Runtime.CompilerServices.Unsafe.SkipInit(out this);
		Shape1Face.InitUninitialized();
		Shape2Face.InitUninitialized();
		ContactPointOn1 = contactPointOn1;
		ContactPointOn2 = contactPointOn2;
		PenetrationAxis = penetrationAxis;
		PenetrationDepth = penetrationDepth;
		SubShapeID1 = subShapeID1;
		SubShapeID2 = subShapeID2;
		BodyID2 = bodyID2;
	}

	/// <summary>
	/// Function required by the CollisionCollector. A smaller fraction is considered to be a 'better hit'. We use -penetration depth to get the hit with the biggest penetration depth
	/// </summary>
	public readonly float GetEarlyOutFraction() => -PenetrationDepth;

	/// <summary>
	/// Reverses the hit result, swapping contact point 1 with contact point 2 etc.
	/// </summary>
	public readonly CollideShapeResult Reversed()
	{
		CollideShapeResult result = new();
		result.ContactPointOn2 = ContactPointOn1;
		result.ContactPointOn1 = ContactPointOn2;
		result.PenetrationAxis = -PenetrationAxis;
		result.PenetrationDepth = PenetrationDepth;
		result.SubShapeID2 = SubShapeID1;
		result.SubShapeID1 = SubShapeID2;
		result.BodyID2 = BodyID2;
		result.Shape2Face = Shape1Face;
		result.Shape1Face = Shape2Face;
		return result;
	}

	// using Face = StaticArray<Vec3, 32>;

	/// <summary>
	/// Contact point on the surface of shape 1 (in world space or relative to base offset)
	/// </summary>
	public Vec3 ContactPointOn1;

	/// <summary>
	/// Contact point on the surface of shape 2 (in world space or relative to base offset). If the penetration depth is 0, this will be the same as mContactPointOn1.
	/// </summary>
	public Vec3 ContactPointOn2;

	/// <summary>
	/// Direction to move shape 2 out of collision along the shortest path (magnitude is meaningless, in world space). You can use -mPenetrationAxis.Normalized() as contact normal.
	/// </summary>
	public Vec3 PenetrationAxis;

	/// <summary>
	/// Penetration depth (move shape 2 by this distance to resolve the collision). If CollideShapeSettings::mMaxSeparationDistance &gt; 0 this number can be negative to indicate that the objects are separated by -mPenetrationDepth. The contact points are the closest points in that case.
	/// </summary>
	public float PenetrationDepth;

	/// <summary>
	/// Sub shape ID that identifies the face on shape 1
	/// </summary>
	public SubShapeID SubShapeID1;

	/// <summary>
	/// Sub shape ID that identifies the face on shape 2
	/// </summary>
	public SubShapeID SubShapeID2;

	/// <summary>
	/// BodyID to which shape 2 belongs to
	/// </summary>
	public BodyID BodyID2 = new();

	/// <summary>
	/// Colliding face on shape 1 (optional result, in world space or relative to base offset)
	/// </summary>
	public StaticArray<Vec3, Storage_32<Vec3>> Shape1Face;

	/// <summary>
	/// Colliding face on shape 2 (optional result, in world space or relative to base offset)
	/// </summary>
	public StaticArray<Vec3, Storage_32<Vec3>> Shape2Face;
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
	public ActiveEdgeMode ActiveEdgeMode = ActiveEdgeMode.CollideOnlyWithActive;

	/// <summary>
	/// If colliding faces should be collected or only the collision point
	/// </summary>
	public CollectFacesMode CollectFacesMode = CollectFacesMode.NoFaces;

	/// <summary>
	/// If objects are closer than this distance, they are considered to be colliding (used for GJK) (unit: meter)
	/// </summary>
	public float CollisionTolerance = DefaultCollisionTolerance;

	/// <summary>
	/// A factor that determines the accuracy of the penetration depth calculation. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. (unit: dimensionless)
	/// </summary>
	public float PenetrationTolerance = DefaultPenetrationTolerance;

	/// <summary>
	/// When mActiveEdgeMode is CollideOnlyWithActive a movement direction can be provided. When hitting an inactive edge, the system will select the triangle normal as penetration depth only if it impedes the movement less than with the calculated penetration depth.
	/// </summary>
	public Vec3 ActiveEdgeMovementDirection = Vec3.Zero();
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
	public ActiveEdgeMode ActiveEdgeMode = ActiveEdgeMode.CollideOnlyWithActive;

	/// <summary>
	/// If colliding faces should be collected or only the collision point
	/// </summary>
	public CollectFacesMode CollectFacesMode = CollectFacesMode.NoFaces;

	/// <summary>
	/// If objects are closer than this distance, they are considered to be colliding (used for GJK) (unit: meter)
	/// </summary>
	public float CollisionTolerance = DefaultCollisionTolerance;

	/// <summary>
	/// A factor that determines the accuracy of the penetration depth calculation. If the change of the squared distance is less than tolerance * current_penetration_depth^2 the algorithm will terminate. (unit: dimensionless)
	/// </summary>
	public float PenetrationTolerance = DefaultPenetrationTolerance;

	/// <summary>
	/// When mActiveEdgeMode is CollideOnlyWithActive a movement direction can be provided. When hitting an inactive edge, the system will select the triangle normal as penetration depth only if it impedes the movement less than with the calculated penetration depth.
	/// </summary>
	public Vec3 ActiveEdgeMovementDirection = Vec3.Zero();

	// Members of CollideShapeSettings

	public CollideShapeSettings() { }

	public static implicit operator CollideSettingsBase(in CollideShapeSettings value)
	{
		CollideSettingsBase result = new();
		result.ActiveEdgeMode = value.ActiveEdgeMode;
		result.CollectFacesMode = value.CollectFacesMode;
		result.CollisionTolerance = value.CollisionTolerance;
		result.PenetrationTolerance = value.PenetrationTolerance;
		result.ActiveEdgeMovementDirection = value.ActiveEdgeMovementDirection;
		return result;
	}

	/// <summary>
	/// When &gt; 0 contacts in the vicinity of the query shape can be found. All nearest contacts that are not further away than this distance will be found.
	/// Note that in this case CollideShapeResult::mPenetrationDepth can become negative to indicate that objects are not overlapping. (unit: meter)
	/// </summary>
	public float MaxSeparationDistance = 0.0f;

	/// <summary>
	/// How backfacing triangles should be treated
	/// </summary>
	public BackFaceMode BackFaceMode = BackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// Max squared distance to consider a vertex to be the same as another vertex, used by the internal edge removal algorithm to determine if two edges are shared. (unit: meter^2)
	/// </summary>
	public float InternalEdgeRemovalVertexToleranceSq = DefaultInternalEdgeRemovalVertexToleranceSq;
}

// Jolt Physics Library (https://github.com/jrouwe/JoltPhysics)
// SPDX-FileCopyrightText: 2021 Jorrit Rouwe
// SPDX-License-Identifier: MIT

namespace Nolt;

// /// <summary>
// /// Structure that holds a single shape cast (a shape moving along a linear path in 3d space with no rotation)
// /// </summary>
// public struct ShapeCastT<Vec, Mat, ShapeCastType>
// {
// 	/// <summary>
// 	/// Constructor
// 	/// </summary>
// 	public ShapeCastT(Shape inShape, Vec3Arg inScale, Mat inCenterOfMassStart, Vec3Arg inDirection, in AABox inWorldSpaceBounds)
// 	{
// 		mShape = inShape;
// 		mScale = inScale;
// 		mCenterOfMassStart = inCenterOfMassStart;
// 		mDirection = inDirection;
// 		mShapeWorldBounds = inWorldSpaceBounds;
// 	}
//
// 	/// <summary>
// 	/// Constructor
// 	/// </summary>
// 	public ShapeCastT(Shape inShape, Vec3Arg inScale, Mat inCenterOfMassStart, Vec3Arg inDirection) :
// 		this(inShape, inScale, inCenterOfMassStart, inDirection, inShape.GetWorldSpaceBounds(inCenterOfMassStart, inScale))
// 	{
// 	}
//
// 	/// <summary>
// 	/// Construct a shape cast using a world transform for a shape instead of a center of mass transform
// 	/// </summary>
// 	public static ShapeCastType sFromWorldTransform(Shape inShape, Vec3Arg inScale, Mat inWorldTransform, Vec3Arg inDirection)
// 	{
// 		return new ShapeCastType(inShape, inScale, inWorldTransform.PreTranslated(inShape.GetCenterOfMass()), inDirection);
// 	}
//
// 	/// <summary>
// 	/// Transform this shape cast using inTransform. Multiply transform on the left left hand side.
// 	/// </summary>
// 	public readonly ShapeCastType PostTransformed(Mat inTransform)
// 	{
// 		Mat44 start = inTransform * mCenterOfMassStart;
// 		Vec3 direction = inTransform.Multiply3x3(mDirection);
// 		return new ShapeCastType(mShape, mScale, start, direction);
// 	}
//
// 	/// <summary>
// 	/// Translate this shape cast by inTranslation.
// 	/// </summary>
// 	public readonly ShapeCastType PostTranslated(Vec3Arg inTranslation)
// 	{
// 		return new ShapeCastType(mShape, mScale, mCenterOfMassStart.PostTranslated(inTranslation), mDirection);
// 	}
//
// 	/// <summary>
// 	/// Get point with fraction inFraction on ray from mCenterOfMassStart to mCenterOfMassStart + mDirection (0 = start of ray, 1 = end of ray)
// 	/// </summary>
// 	public readonly Vec GetPointOnRay(float inFraction)
// 	{
// 		return mCenterOfMassStart.GetTranslation() + inFraction * mDirection;
// 	}
//
// 	/// <summary>
// 	/// Shape that's being cast (cannot be mesh shape). Note that this structure does not assume ownership over the shape for performance reasons.
// 	/// </summary>
// 	public readonly Shape mShape;
//
// 	/// <summary>
// 	/// Scale in local space of the shape being cast (scales relative to its center of mass)
// 	/// </summary>
// 	public readonly Vec3 mScale;
//
// 	/// <summary>
// 	/// Start position and orientation of the center of mass of the shape (construct using sFromWorldTransform if you have a world transform for your shape)
// 	/// </summary>
// 	public readonly Mat mCenterOfMassStart;
//
// 	/// <summary>
// 	/// Direction and length of the cast (anything beyond this length will not be reported as a hit)
// 	/// </summary>
// 	public readonly Vec3 mDirection;
//
// 	/// <summary>
// 	/// Cached shape's world bounds, calculated in constructor
// 	/// </summary>
// 	public readonly AABox mShapeWorldBounds;
// }

public readonly struct ShapeCast
{
	// Members of ShapeCastT

	/// <summary>
	/// Shape that's being cast (cannot be mesh shape). Note that this structure does not assume ownership over the shape for performance reasons.
	/// </summary>
	public readonly Shape Shape;

	/// <summary>
	/// Scale in local space of the shape being cast (scales relative to its center of mass)
	/// </summary>
	public readonly Vec3 Scale;

	/// <summary>
	/// Start position and orientation of the center of mass of the shape (construct using sFromWorldTransform if you have a world transform for your shape)
	/// </summary>
	public readonly Mat44 CenterOfMassStart;

	/// <summary>
	/// Direction and length of the cast (anything beyond this length will not be reported as a hit)
	/// </summary>
	public readonly Vec3 Direction;

	/// <summary>
	/// Cached shape's world bounds, calculated in constructor
	/// </summary>
	public readonly AABox ShapeWorldBounds = new();

	/// <summary>
	/// Constructor
	/// </summary>
	public ShapeCast(Shape shape, Vec3 scale, Mat44 centerOfMassStart, Vec3 direction, in AABox worldSpaceBounds)
	{
		Shape = shape;
		Scale = scale;
		CenterOfMassStart = centerOfMassStart;
		Direction = direction;
		ShapeWorldBounds = worldSpaceBounds;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public ShapeCast(Shape shape, Vec3 scale, Mat44 centerOfMassStart, Vec3 direction)
	{
		// Inlined from ShapeCastT(inShape, inScale, inCenterOfMassStart, inDirection, inShape->GetWorldSpaceBounds(inCenterOfMassStart, inScale))
		Shape = shape;
		Scale = scale;
		CenterOfMassStart = centerOfMassStart;
		Direction = direction;
		ShapeWorldBounds = shape.GetWorldSpaceBounds(centerOfMassStart, scale);
	}

	/// <summary>
	/// Transform this shape cast using inTransform. Multiply transform on the left left hand side.
	/// </summary>
	public readonly ShapeCast PostTransformed(Mat44 transform)
	{
		Mat44 start = transform * CenterOfMassStart;
		Vec3 direction = transform.Multiply3x3(Direction);
		return new ShapeCast(Shape, Scale, start, direction);
	}

	/// <summary>
	/// Translate this shape cast by inTranslation.
	/// </summary>
	public readonly ShapeCast PostTranslated(Vec3 translation) => new ShapeCast(Shape, Scale, CenterOfMassStart.PostTranslated(translation), Direction);

	/// <summary>
	/// Get point with fraction inFraction on ray from mCenterOfMassStart to mCenterOfMassStart + mDirection (0 = start of ray, 1 = end of ray)
	/// </summary>
	public readonly Vec3 GetPointOnRay(float fraction) => CenterOfMassStart.GetTranslation() + fraction * Direction;

	/// <summary>
	/// Construct a shape cast using a world transform for a shape instead of a center of mass transform
	/// </summary>
	public static ShapeCast FromWorldTransform(Shape shape, Vec3 scale, Mat44 worldTransform, Vec3 direction) => new ShapeCast(shape, scale, worldTransform.PreTranslated(shape.GetCenterOfMass()), direction);

	// 	/// <summary>
	// 	/// Implicit conversion to the flattened base ShapeCastT, a copy of the repeated fields
	// 	/// </summary>
	// 	public static implicit operator ShapeCastT<Vec3, Mat44, ShapeCast>(in ShapeCast inValue)
	// 	{
	// 		return new ShapeCastT<Vec3, Mat44, ShapeCast>(inValue.mShape, inValue.mScale, inValue.mCenterOfMassStart, inValue.mDirection, inValue.mShapeWorldBounds);
	// 	}

	// using ShapeCastT<Vec3, Mat44, ShapeCast>::ShapeCastT;
}

public readonly struct RShapeCast
{
	// Members of ShapeCastT

	/// <summary>
	/// Shape that's being cast (cannot be mesh shape). Note that this structure does not assume ownership over the shape for performance reasons.
	/// </summary>
	public readonly Shape Shape;

	/// <summary>
	/// Scale in local space of the shape being cast (scales relative to its center of mass)
	/// </summary>
	public readonly RVec3 Scale;

	/// <summary>
	/// Start position and orientation of the center of mass of the shape (construct using sFromWorldTransform if you have a world transform for your shape)
	/// </summary>
	public readonly RMat44 CenterOfMassStart;

	/// <summary>
	/// Direction and length of the cast (anything beyond this length will not be reported as a hit)
	/// </summary>
	public readonly RVec3 Direction;

	/// <summary>
	/// Cached shape's world bounds, calculated in constructor
	/// </summary>
	public readonly AABox ShapeWorldBounds = new();

	/// <summary>
	/// Constructor
	/// </summary>
	public RShapeCast(Shape shape, Vec3 scale, Mat44 centerOfMassStart, Vec3 direction, in AABox worldSpaceBounds)
	{
		Shape = shape;
		Scale = scale;
		CenterOfMassStart = centerOfMassStart;
		Direction = direction;
		ShapeWorldBounds = worldSpaceBounds;
	}

	/// <summary>
	/// Constructor
	/// </summary>
	public RShapeCast(Shape shape, Vec3 scale, Mat44 centerOfMassStart, Vec3 direction)
	{
		// Inlined from ShapeCastT(inShape, inScale, inCenterOfMassStart, inDirection, inShape->GetWorldSpaceBounds(inCenterOfMassStart, inScale))
		Shape = shape;
		Scale = scale;
		CenterOfMassStart = centerOfMassStart;
		Direction = direction;
		ShapeWorldBounds = shape.GetWorldSpaceBounds(centerOfMassStart, scale);
	}

	/// <summary>
	/// Transform this shape cast using inTransform. Multiply transform on the left left hand side.
	/// </summary>
	public readonly RShapeCast PostTransformed(Mat44 transform)
	{
		Mat44 start = transform * CenterOfMassStart;
		Vec3 direction = transform.Multiply3x3(Direction);
		return new RShapeCast(Shape, Scale, start, direction);
	}

	/// <summary>
	/// Translate this shape cast by inTranslation.
	/// </summary>
	public readonly RShapeCast PostTranslated(Vec3 translation) => new RShapeCast(Shape, Scale, CenterOfMassStart.PostTranslated(translation), Direction);

	/// <summary>
	/// Get point with fraction inFraction on ray from mCenterOfMassStart to mCenterOfMassStart + mDirection (0 = start of ray, 1 = end of ray)
	/// </summary>
	public readonly RVec3 GetPointOnRay(float fraction) => CenterOfMassStart.GetTranslation() + fraction * Direction;

	/// <summary>
	/// Construct a shape cast using a world transform for a shape instead of a center of mass transform
	/// </summary>
	public static RShapeCast FromWorldTransform(Shape shape, Vec3 scale, Mat44 worldTransform, Vec3 direction) => new RShapeCast(shape, scale, worldTransform.PreTranslated(shape.GetCenterOfMass()), direction);

	// 	/// <summary>
	// 	/// Implicit conversion to the flattened base ShapeCastT, a copy of the repeated fields
	// 	/// </summary>
	// 	public static implicit operator ShapeCastT<RVec3, RMat44, RShapeCast>(in RShapeCast inValue)
	// 	{
	// 		return new ShapeCastT<RVec3, RMat44, RShapeCast>(inValue.mShape, inValue.mScale, inValue.mCenterOfMassStart, inValue.mDirection, inValue.mShapeWorldBounds);
	// 	}

	// using ShapeCastT<RVec3, RMat44, RShapeCast>::ShapeCastT;

	// Members of RShapeCast

	/// <summary>
	/// Convert from ShapeCast, converts single to double precision
	/// </summary>
	public RShapeCast(in ShapeCast cast) :
		this(cast.Shape, cast.Scale, (RMat44)cast.CenterOfMassStart, cast.Direction, cast.ShapeWorldBounds)
	{
	}

	/// <summary>
	/// Convert to ShapeCast, which implies casting from double precision to single precision
	/// </summary>
	public static explicit operator ShapeCast(in RShapeCast lhs) => new ShapeCast(lhs.Shape, lhs.Scale, lhs.CenterOfMassStart.ToMat44(), lhs.Direction, lhs.ShapeWorldBounds);
}

/// <summary>
/// Settings to be passed with a shape cast
/// </summary>
public struct ShapeCastSettings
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

	/// <summary>
	/// Implicit conversion to the flattened base CollideSettingsBase, a copy of the repeated fields
	/// </summary>
	public static implicit operator CollideSettingsBase(in ShapeCastSettings value)
	{
		return new CollideSettingsBase
		{
			ActiveEdgeMode = value.ActiveEdgeMode,
			CollectFacesMode = value.CollectFacesMode,
			CollisionTolerance = value.CollisionTolerance,
			PenetrationTolerance = value.PenetrationTolerance,
			ActiveEdgeMovementDirection = value.ActiveEdgeMovementDirection
		};
	}

	// Members of ShapeCastSettings

	/// <summary>
	/// Constructor with the default member values of the source
	/// </summary>
	public ShapeCastSettings()
	{
	}

	/// <summary>
	/// Set the backfacing mode for all shapes
	/// </summary>
	public void SetBackFaceMode(BackFaceMode mode) => BackFaceModeTriangles = BackFaceModeConvex = mode;

	/// <summary>
	/// When &gt; 0 the query shape is inflated by an extra convex radius, this makes it bigger in every direction by this margin. (unit: meter)
	/// </summary>
	public float ExtraConvexRadius = 0.0f;

	/// <summary>
	/// How backfacing triangles should be treated (should we report moving from back to front for triangle based shapes, e.g. for MeshShape/HeightFieldShape?)
	/// </summary>
	public BackFaceMode BackFaceModeTriangles = BackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// How backfacing convex objects should be treated (should we report starting inside an object and moving out?)
	/// </summary>
	public BackFaceMode BackFaceModeConvex = BackFaceMode.IgnoreBackFaces;

	/// <summary>
	/// Indicates if we want to shrink the shape by the convex radius and then expand it again. This speeds up collision detection and gives a more accurate normal at the cost of a more 'rounded' shape.
	/// </summary>
	public bool UseShrunkenShapeAndConvexRadius = false;

	/// <summary>
	/// When true, and the shape is intersecting at the beginning of the cast (fraction = 0) then this will calculate the deepest penetration point (costing additional CPU time)
	/// </summary>
	public bool ReturnDeepestPoint = false;
}

/// <summary>
/// Result of a shape cast test
/// </summary>
public struct ShapeCastResult : ICollisionCollectorResult
{
	// Members of CollideShapeResult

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

	// using Face = StaticArray<Vec3, Storage_32<Vec3>>;  (alias written at each use above)

	// Members of ShapeCastResult

	/// <summary>
	/// Default constructor
	/// </summary>
	public ShapeCastResult()
	{
	}

	/// <summary>
	/// Constructor
	/// @param inFraction Fraction at which the cast hit
	/// @param inContactPoint1 Contact point on shape 1
	/// @param inContactPoint2 Contact point on shape 2
	/// @param inContactNormalOrPenetrationDepth Contact normal pointing from shape 1 to 2 or penetration depth vector when the objects are penetrating (also from 1 to 2)
	/// @param inBackFaceHit If this hit was a back face hit
	/// @param inSubShapeID1 Sub shape id for shape 1
	/// @param inSubShapeID2 Sub shape id for shape 2
	/// @param inBodyID2 BodyID that was hit
	/// </summary>
	[System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
	public ShapeCastResult(float fraction, Vec3 contactPoint1, Vec3 contactPoint2, Vec3 contactNormalOrPenetrationDepth, bool backFaceHit, SubShapeID subShapeID1, SubShapeID subShapeID2, BodyID bodyID2)
	{
		// Perf: the C++ constructor default constructs the two faces (size 0, storage uninitialised). All fields are unmanaged, so the
		// struct is not cleared (1 KB per cast otherwise): the face storage is left uninitialised and only the face sizes are set. The IDs are
		// taken by value, as in CollideShapeResult: with `in` parameters the result is built in a temporary and copied.
		System.Runtime.CompilerServices.Unsafe.SkipInit(out this);
		Shape1Face.InitUninitialized();
		Shape2Face.InitUninitialized();
		// Inlined from CollideShapeResult(inContactPoint1, inContactPoint2, inContactNormalOrPenetrationDepth, (inContactPoint2 - inContactPoint1).Length(), inSubShapeID1, inSubShapeID2, inBodyID2)
		ContactPointOn1 = contactPoint1;
		ContactPointOn2 = contactPoint2;
		PenetrationAxis = contactNormalOrPenetrationDepth;
		PenetrationDepth = (contactPoint2 - contactPoint1).Length();
		SubShapeID1 = subShapeID1;
		SubShapeID2 = subShapeID2;
		BodyID2 = bodyID2;
		Fraction = fraction;
		IsBackFaceHit = backFaceHit;
	}

	/// <summary>
	/// Function required by the CollisionCollector. A smaller fraction is considered to be a 'better hit'. For rays/cast shapes we can just use the collision fraction. The fraction and penetration depth are combined in such a way that deeper hits at fraction 0 go first.
	/// </summary>
	public readonly float GetEarlyOutFraction() => Fraction > 0.0f ? Fraction : -PenetrationDepth;

	/// <summary>
	/// Reverses the hit result, swapping contact point 1 with contact point 2 etc.
	/// @param inWorldSpaceCastDirection Direction of the shape cast in world space
	/// </summary>
	public readonly ShapeCastResult Reversed(Vec3 worldSpaceCastDirection)
	{
		// Calculate by how much to shift the contact points
		Vec3 delta = Fraction * worldSpaceCastDirection;

		ShapeCastResult result = new();
		result.ContactPointOn2 = ContactPointOn1 - delta;
		result.ContactPointOn1 = ContactPointOn2 - delta;
		result.PenetrationAxis = -PenetrationAxis;
		result.PenetrationDepth = PenetrationDepth;
		result.SubShapeID2 = SubShapeID1;
		result.SubShapeID1 = SubShapeID2;
		result.BodyID2 = BodyID2;
		result.Fraction = Fraction;
		result.IsBackFaceHit = IsBackFaceHit;

		result.Shape2Face.resize(Shape1Face.size());
		for (uint i = 0; i < Shape1Face.size(); ++i)
			result.Shape2Face[i] = Shape1Face[i] - delta;

		result.Shape1Face.resize(Shape2Face.size());
		for (uint i = 0; i < Shape2Face.size(); ++i)
			result.Shape1Face[i] = Shape2Face[i] - delta;

		return result;
	}

	/// <summary>
	/// This is the fraction where the shape hit the other shape: CenterOfMassOnHit = Start + value * (End - Start)
	/// </summary>
	public float Fraction;

	/// <summary>
	/// True if the shape was hit from the back side
	/// </summary>
	public bool IsBackFaceHit;

	/// <summary>
	/// Implicit conversion to the flattened base CollideShapeResult, a copy of the repeated fields
	/// </summary>
	public static implicit operator CollideShapeResult(in ShapeCastResult value)
	{
		return new CollideShapeResult
		{
			ContactPointOn1 = value.ContactPointOn1,
			ContactPointOn2 = value.ContactPointOn2,
			PenetrationAxis = value.PenetrationAxis,
			PenetrationDepth = value.PenetrationDepth,
			SubShapeID1 = value.SubShapeID1,
			SubShapeID2 = value.SubShapeID2,
			BodyID2 = value.BodyID2,
			Shape1Face = value.Shape1Face,
			Shape2Face = value.Shape2Face
		};
	}
}
